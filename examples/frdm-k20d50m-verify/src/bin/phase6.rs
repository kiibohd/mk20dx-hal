#![no_std]
#![no_main]

#[path = "../rtt.rs"]
mod rtt;

use core::panic::PanicInfo;
use embedded_hal::i2c::I2c as _;
use mk20dx_hal::{
    clocks::{ClockSpeed, OscConfig},
    delay::Delay,
    gpio::{
        configure_digital_filter, digital_filter_config, digital_filter_mask, DigitalFilterClock,
        DigitalFilterPort, DriveStrength, SlewRate,
    },
    i2c::{
        Config as I2cConfig, Error as I2cError, SlaveAddress, SlaveConfig as I2cSlaveConfig,
        SmbusClock, SmbusConfig,
    },
    pac,
    prelude::*,
    pwm::{FaultConfig, FaultMode, OutputLevel, PwmAlignment},
    spi::{BitOrder, Config as SpiConfig, Ctar, SlaveConfig as SpiSlaveConfig, MODE_0, MODE_1},
    time::U32Ext,
    uart::{Config as UartConfig, FlowControl, IrdaPulseWidth, Iso7816Config, WordLength},
};
use usb_device::{
    bus::UsbBusAllocator,
    class_prelude::*,
    device::{StringDescriptors, UsbDeviceBuilder, UsbDeviceState, UsbVidPid},
    endpoint::{IsochronousSynchronizationType, IsochronousUsageType},
};

// Disable the watchdog before RAM init (K20 RM §23.3.2: 256 bus-cycle window).
core::arch::global_asm!(
    r#"
    .section .text.__pre_init,"ax",%progbits
    .global __pre_init
    .thumb_func
__pre_init:
    ldr r0, =0x40052000
    movw r1, #0xc520
    strh r1, [r0, #0x0e]
    movw r1, #0xd928
    strh r1, [r0, #0x0e]
    nop
    nop
    ldrh r1, [r0]
    bic r1, r1, #1
    strh r1, [r0]
    bx lr
    .size __pre_init, .-__pre_init
"#
);

/// Minimal vendor class with one Bulk OUT/IN pair and one Isochronous IN endpoint
/// to test 8-byte EP0 enumeration + Isochronous endpoint hardware configuration.
struct VendorIsoClass<'a, B: UsbBus> {
    iface: InterfaceNumber,
    bulk_out: EndpointOut<'a, B>,
    iso_in: EndpointIn<'a, B>,
}

impl<'a, B: UsbBus> VendorIsoClass<'a, B> {
    fn new(alloc: &'a UsbBusAllocator<B>) -> Self {
        let iface = alloc.interface();
        let bulk_out = alloc.bulk(64);
        let iso_in = alloc
            .alloc(
                None,
                EndpointType::Isochronous {
                    synchronization: IsochronousSynchronizationType::NoSynchronization,
                    usage: IsochronousUsageType::Data,
                },
                32,
                1,
            )
            .expect("allocate Isochronous IN endpoint");
        Self {
            iface,
            bulk_out,
            iso_in,
        }
    }
}

impl<B: UsbBus> UsbClass<B> for VendorIsoClass<'_, B> {
    fn get_configuration_descriptors(
        &self,
        writer: &mut DescriptorWriter,
    ) -> usb_device::Result<()> {
        writer.interface(self.iface, 0xFF, 0x00, 0x00)?;
        writer.endpoint(&self.bulk_out)?;
        writer.endpoint(&self.iso_in)?;
        Ok(())
    }
}

#[panic_handler]
fn panic(info: &PanicInfo<'_>) -> ! {
    rtt_println!("PANIC: {}", info);
    cortex_m::asm::delay(2_000_000);
    loop {
        cortex_m::asm::bkpt();
    }
}

#[cortex_m_rt::entry]
fn main() -> ! {
    rtt::init();
    rtt_println!("=== FRDM-K20D50M (mk20d5) Phase 6 Driver Enhancements & USB EP0=8/Iso ===");

    let dp = pac::Peripherals::take().unwrap();
    let cp = cortex_m::Peripherals::take().unwrap();
    dp.wdog.disable();

    let clocks = dp.mcg.constrain().freeze_with_osc(
        ClockSpeed::Mhz48,
        OscConfig::frdm_8mhz(),
        dp.osc0,
        &dp.sim,
    );
    let mut delay = Delay::new(cp.SYST, &clocks);

    let porta = dp.porta.split(dp.pta, &dp.sim);
    let portb = dp.portb.split(dp.ptb, &dp.sim);
    let portc = dp.portc.split(dp.ptc, &dp.sim);
    let portd = dp.portd.split(dp.ptd, &dp.sim);

    // =========================================================================
    // 1. GPIO/PORT Pad Controls (DSE, SRE, PFE, LK) & PORTD Digital Filter
    // =========================================================================
    {
        let mut pd4 = portd.pd4.into_push_pull_output();
        pd4.set_high().unwrap(); // active-low Green LED off
        pd4.set_drive_strength(DriveStrength::High);
        assert_eq!(pd4.drive_strength(), DriveStrength::High);
        pd4.set_drive_strength(DriveStrength::Low);
        assert_eq!(pd4.drive_strength(), DriveStrength::Low);

        pd4.set_slew_rate(SlewRate::Slow);
        assert_eq!(pd4.slew_rate(), SlewRate::Slow);
        pd4.set_slew_rate(SlewRate::Fast);
        assert_eq!(pd4.slew_rate(), SlewRate::Fast);

        pd4.set_passive_filter(true);
        assert!(pd4.passive_filter());
        pd4.set_passive_filter(false);
        assert!(!pd4.passive_filter());

        configure_digital_filter(DigitalFilterPort::D, DigitalFilterClock::BusClock, 8);
        assert_eq!(
            digital_filter_config(DigitalFilterPort::D),
            (DigitalFilterClock::BusClock, 8)
        );
        pd4.set_digital_filter(true);
        assert!(pd4.digital_filter());
        assert_eq!(digital_filter_mask(DigitalFilterPort::D) & (1 << 4), 1 << 4);
        pd4.set_digital_filter(false);
        assert!(!pd4.digital_filter());

        // Verify PCR[LK] lock on an unused pin (PA12)
        let mut pa12 = porta.pa12.into_floating_input();
        assert!(!pa12.is_config_locked());
        pa12.lock_config();
        assert!(pa12.is_config_locked());
        rtt_println!("PASS: GPIO/PORT pad controls (DSE/SRE/PFE/LK) + PORTD digital filter");
    }

    // =========================================================================
    // 2. SPI0: 4-16 bit frames, LSB-first, CTAR1, and DSPI Slave mode
    // =========================================================================
    {
        let sck = portc.pc5.into_alternate::<2>();
        let mosi = portc.pc6.into_alternate::<2>();
        let miso = portc.pc7.into_alternate::<2>();

        let cfg0 = SpiConfig::new(1_000_000u32.Hz())
            .mode(MODE_0)
            .frame_bits(12)
            .bit_order(BitOrder::LsbFirst);
        let mut spi0 = dp.spi0.spi(sck, mosi, miso, cfg0, &clocks, &dp.sim);
        assert_eq!(spi0.frame_bits(Ctar::Ctar0), 12);
        assert_eq!(spi0.bit_order(Ctar::Ctar0), BitOrder::LsbFirst);

        let cfg1 = SpiConfig::new(2_000_000u32.Hz())
            .mode(MODE_1)
            .frame_bits(16)
            .bit_order(BitOrder::MsbFirst);
        spi0.configure_ctar(Ctar::Ctar1, &cfg1, &clocks);
        assert_eq!(spi0.frame_bits(Ctar::Ctar1), 16);
        assert_eq!(spi0.bit_order(Ctar::Ctar1), BitOrder::MsbFirst);

        // Execute live 12-bit CTAR0 and 16-bit CTAR1 transfers
        let _r12 = spi0.transfer_word(0x0ABC, Ctar::Ctar0).unwrap();
        let _r16 = spi0.transfer_word(0x55AA, Ctar::Ctar1).unwrap();

        let spi0_pac = unsafe { spi0.release() };

        // Switch SPI0 to Slave mode (MCR[MSTR]=0, CTAR0_SLAVE 16-bit)
        let sck_s = unsafe { pac::Peripherals::steal().portc };
        let _ = sck_s;
        // Re-construct SpiSlave directly using fresh pin markers (pins already ALT2)
        let sck_pin: mk20dx_hal::gpio::Pin<'C', 5, mk20dx_hal::gpio::Alternate<2>> =
            unsafe { core::mem::zeroed() };
        let mosi_pin: mk20dx_hal::gpio::Pin<'C', 6, mk20dx_hal::gpio::Alternate<2>> =
            unsafe { core::mem::zeroed() };
        let miso_pin: mk20dx_hal::gpio::Pin<'C', 7, mk20dx_hal::gpio::Alternate<2>> =
            unsafe { core::mem::zeroed() };
        let mut slave = spi0_pac.spi_slave(
            sck_pin,
            mosi_pin,
            miso_pin,
            SpiSlaveConfig::new().mode(MODE_1).frame_bits(16),
            &dp.sim,
        );
        assert_eq!(slave.frame_bits(), 16);
        slave.try_write(0x1234).unwrap();
        slave.try_write(0x5678).unwrap();
        // First word immediately loads the TX shift register; second remains in TX FIFO.
        assert_eq!(slave.tx_fifo_count(), 1);
        assert!(matches!(slave.try_read(), Err(nb::Error::WouldBlock)));
        slave.flush_fifos();
        assert_eq!(slave.tx_fifo_count(), 0);
        let _ = unsafe { slave.release() };
        rtt_println!("PASS: SPI0 12/16-bit frames, LSBFE, CTAR1, and DSPI Slave mode");
    }

    // =========================================================================
    // 3. I2C0: FLT glitch filter, SMBus timeout/A2, 10-bit master, Slave mode
    // =========================================================================
    {
        let scl = portb.pb0.into_alternate::<2>();
        let sda = portb.pb1.into_alternate::<2>();
        let mut i2c0 = dp.i2c0.i2c(
            scl,
            sda,
            I2cConfig::new(100_000u32.Hz()).glitch_filter(5),
            &clocks,
            &dp.sim,
        );
        assert_eq!(i2c0.glitch_filter(), 5);

        // Live MMA8451Q read with FLT=5
        let mut who = [0u8; 1];
        let mma_addr = if i2c0.write_read(0x1D, &[0x0D], &mut who).is_ok() {
            0x1D
        } else {
            i2c0.write_read(0x1C, &[0x0D], &mut who).unwrap();
            0x1C
        };
        assert_eq!(who[0], 0x1A);
        i2c0.set_glitch_filter(2);
        assert_eq!(i2c0.glitch_filter(), 2);

        // SMBus timeout + alert + secondary address config
        let smb = SmbusConfig {
            timeout: 0x1234,
            clock: SmbusClock::BusDiv64,
            fast_ack: true,
            alert_response: true,
            secondary_addr: Some(0x55),
        };
        i2c0.configure_smbus(smb);
        assert_eq!(i2c0.smbus_timeout(), 0x1234);
        assert!(!i2c0.smbus_scl_low_timeout());
        i2c0.clear_smbus_scl_low_timeout();
        // Disable timeout & FACK so normal I2C traffic runs cleanly
        i2c0.configure_smbus(SmbusConfig::new(0));
        assert_eq!(i2c0.smbus_timeout(), 0);

        // 10-bit master addressing probe (no 10-bit slave on bus -> clean AddressNack)
        let r10 = i2c0.write_10bit(0x2AB, &[0x01]);
        assert_eq!(r10, Err(I2cError::AddressNack));
        // Bus must remain healthy for 7-bit traffic after 10-bit NACK
        who[0] = 0;
        i2c0.write_read(mma_addr, &[0x0D], &mut who).unwrap();
        assert_eq!(who[0], 0x1A);

        // Release and test I2C0 Slave mode (10-bit + 7-bit + range address)
        let i2c0_pac = unsafe { i2c0.release() };
        let scl_pin: mk20dx_hal::gpio::Pin<'B', 0, mk20dx_hal::gpio::Alternate<2>> =
            unsafe { core::mem::zeroed() };
        let sda_pin: mk20dx_hal::gpio::Pin<'B', 1, mk20dx_hal::gpio::Alternate<2>> =
            unsafe { core::mem::zeroed() };
        let mut scfg = I2cSlaveConfig::new(SlaveAddress::Bits10(0x35A));
        scfg.general_call = true;
        scfg.range_address = Some(0x60);
        let mut i2c_slave = i2c0_pac.i2c_slave(scl_pin, sda_pin, scfg, &dp.sim);
        assert_eq!(i2c_slave.configured_address(), SlaveAddress::Bits10(0x35A));
        assert_eq!(i2c_slave.poll_event(), None);
        let i2c0_pac = unsafe { i2c_slave.release() };

        let scl_pin2: mk20dx_hal::gpio::Pin<'B', 0, mk20dx_hal::gpio::Alternate<2>> =
            unsafe { core::mem::zeroed() };
        let sda_pin2: mk20dx_hal::gpio::Pin<'B', 1, mk20dx_hal::gpio::Alternate<2>> =
            unsafe { core::mem::zeroed() };
        let i2c_slave7 = i2c0_pac.i2c_slave(
            scl_pin2,
            sda_pin2,
            I2cSlaveConfig::new(SlaveAddress::Bits7(0x42)),
            &dp.sim,
        );
        assert_eq!(i2c_slave7.configured_address(), SlaveAddress::Bits7(0x42));
        let _ = unsafe { i2c_slave7.release() };
        rtt_println!(
            "PASS: I2C0 FLT=5, SMBus, 10-bit master (clean NACK), and 7/10-bit Slave mode"
        );
    }

    // =========================================================================
    // 4. UART: Internal Loopback 9-bit, LIN 13-bit Break, Flow/RS485, IrDA, 7816, LON
    // =========================================================================
    {
        let tx2 = portd.pd3.into_alternate::<3>();
        let rx2 = portd.pd2.into_alternate::<3>();
        let mut uart2 = dp.uart2.serial(
            tx2,
            rx2,
            UartConfig::new(115_200u32.Hz()).word_length(WordLength::Bits9),
            &clocks,
            &dp.sim,
        );

        // Internal TX->RX loopback (zero external wires!)
        uart2.set_loopback(true);
        for &word in &[0x1A5u16, 0x05A, 0x1FF, 0x000, 0x123] {
            nb::block!(uart2.write_9bit(word)).unwrap();
            let got = nb::block!(uart2.read_9bit()).unwrap();
            assert_eq!(got, word, "9-bit UART loopback mismatch");
        }

        // LIN 11-bit break detect + 13-bit break TX over internal loopback!
        uart2.configure_lin_break(true, true);
        assert!(!uart2.lin_break_detected());
        uart2.send_break();
        let mut spins = 0u32;
        while !uart2.lin_break_detected() && spins < 500_000 {
            spins += 1;
        }
        assert!(uart2.lin_break_detected(), "LIN break was not detected on loopback");
        uart2.clear_lin_break();
        assert!(!uart2.lin_break_detected());
        uart2.set_loopback(false);

        // Flow control & RS-485 readback
        uart2.set_flow_control(FlowControl::RtsCts);
        assert_eq!(uart2.flow_control(), FlowControl::RtsCts);
        uart2.set_flow_control(FlowControl::Rs485 { active_high: true });
        assert_eq!(
            uart2.flow_control(),
            FlowControl::Rs485 { active_high: true }
        );
        uart2.set_flow_control(FlowControl::None);
        assert_eq!(uart2.flow_control(), FlowControl::None);

        // IrDA config readback
        uart2.configure_irda(true, IrdaPulseWidth::Div3_16);
        assert!(uart2.irda_enabled());
        uart2.configure_irda(false, IrdaPulseWidth::Div3_16);
        assert!(!uart2.irda_enabled());

        // UART0 ISO-7816 + mk20d5 LON/CEA709.1-B
        let tx0 = portb.pb17.into_alternate::<3>();
        let rx0 = portb.pb16.into_alternate::<3>();
        let mut uart0 = dp.uart0.serial(
            tx0,
            rx0,
            UartConfig::new(9_600u32.Hz()),
            &clocks,
            &dp.sim,
        );
        uart0.configure_iso7816(Iso7816Config::t0());
        assert!(uart0.iso7816_enabled());
        uart0.disable_iso7816();
        assert!(!uart0.iso7816_enabled());

        uart0.configure_lon(true, false, true, true);
        assert!(uart0.lon_enabled());
        uart0.configure_lon(false, false, false, false);
        assert!(!uart0.lon_enabled());

        rtt_println!(
            "PASS: UART 9-bit loopback (5/5), LIN 13-bit break detect, RTS/CTS, RS-485, IrDA, ISO-7816, LON"
        );
    }

    // =========================================================================
    // 5. FTM0: CPWMS, SWOCTRL, and Hardware Fault Control
    // =========================================================================
    {
        let mut ftm0 = dp.ftm0.split(&clocks, &dp.sim);
        ftm0.timer.set_frequency(20_000u32.Hz(), &clocks);
        ftm0.timer.set_alignment(PwmAlignment::CenterAligned);
        assert_eq!(ftm0.timer.alignment(), PwmAlignment::CenterAligned);
        ftm0.timer.set_alignment(PwmAlignment::EdgeAligned);

        let mut ch2 = ftm0.ch2;
        ch2.force_output(OutputLevel::High);
        assert!(ch2.is_output_forced());
        assert_eq!(ch2.forced_output(), Some(OutputLevel::High));
        ch2.release_output();
        assert!(!ch2.is_output_forced());

        let mut pair0 = ftm0.ch0.into_combined(ftm0.ch1);
        pair0.set_fault_enabled(true);
        assert!(pair0.is_fault_enabled());

        ftm0.timer.configure_fault(FaultConfig {
            mode: FaultMode::AllManualClear,
            enable_mask: 0b0011,
            filter_mask: 0b0001,
            filter_value: 4,
            active_low_mask: 0b0010,
            interrupt: false,
        });
        assert_eq!(ftm0.timer.fault_mode(), FaultMode::AllManualClear);
        assert_eq!(ftm0.timer.fault_filter_value(), 4);
        ftm0.timer.clear_fault_flags();
        ftm0.timer.configure_fault(FaultConfig::disabled());
        assert_eq!(ftm0.timer.fault_mode(), FaultMode::Disabled);
        rtt_println!("PASS: FTM0 CPWMS, SWOCTRL, and Fault Control (FLTCTRL/FLTPOL/MODE/FMS)");
    }

    // =========================================================================
    // 6. USB0: Live 8-byte EP0 + Isochronous Endpoint Enumeration on J11!
    // =========================================================================
    {
        let usb_bus = UsbBusAllocator::new(dp.usb0.usb_bus(&dp.sim, &clocks));
        let mut vendor = VendorIsoClass::new(&usb_bus);
        let iso_ep_idx = vendor.iso_in.address().index();

        let mut usb_dev = UsbDeviceBuilder::new(&usb_bus, UsbVidPid(0xCAFE, 0x4026))
            .max_packet_size_0(8)
            .expect("8-byte EP0 max_packet_size_0")
            .strings(&[StringDescriptors::default()
                .manufacturer("mk20dx-hal")
                .product("FRDM-K20D50M EP0-8 + Iso")
                .serial_number("PHASE6")])
            .unwrap()
            .build();

        rtt_println!(
            "USB0 enabled (VID:PID=cafe:4026, max_packet_size_0=8, iso_in=EP{}) — waiting for host...",
            iso_ep_idx
        );

        let mut configured = false;
        let mut resets = 0u32;
        let mut prev_state = usb_dev.state();
        let mut iso_frames_sent = 0u32;

        // Run up to ~6 seconds so we prove enumeration completes AND holds steady without reset loops!
        for tick in 0..600_000u32 {
            if usb_dev.poll(&mut [&mut vendor]) {
                let mut rx_buf = [0u8; 64];
                let _ = vendor.bulk_out.read(&mut rx_buf);
            }
            let st = usb_dev.state();
            if st != prev_state {
                rtt_println!("  USB state: {:?} -> {:?}", prev_state, st);
                if configured && st == UsbDeviceState::Default {
                    resets += 1;
                }
                if st == UsbDeviceState::Configured && !configured {
                    configured = true;
                    // Verify hardware ENDPT register for Isochronous endpoint has EPHSHK=0, EPTXEN=1, EPCTLDIS=1!
                    let endpt_iso = unsafe { (&*pac::Usb0::PTR).endpt(iso_ep_idx).read() };
                    assert!(
                        !endpt_iso.ephshk().bit_is_set(),
                        "Isochronous ENDPT must have EPHSHK=0"
                    );
                    assert!(endpt_iso.eptxen().bit_is_set());
                    assert!(endpt_iso.epctldis().bit_is_set());
                    rtt_println!(
                        "PASS: USB0 8-byte EP0 enumerated to Configured! Iso EP{} ENDPT={:#04X} (EPHSHK=0)",
                        iso_ep_idx,
                        endpt_iso.bits()
                    );
                }
                prev_state = st;
            }
            if configured {
                // Queue a test packet on the Isochronous IN endpoint if bank is free
                if vendor.iso_in.write(&[0xA5; 16]).is_ok() {
                    iso_frames_sent += 1;
                }
                // Hold Configured cleanly for ~2.5s to ensure zero host resets!
                if tick > 300_000 {
                    break;
                }
            }
            delay.delay_us(10);
        }

        assert!(configured, "USB0 with 8-byte EP0 did not reach Configured!");
        assert_eq!(resets, 0, "Unexpected USB bus resets after reaching Default");
        rtt_println!(
            "PASS: USB0 8-byte EP0 stayed Configured with 0 post-enum resets (iso queued={})",
            iso_frames_sent
        );
    }

    rtt_println!("=== ALL PHASE 6 CHECKS PASSED ===");
    delay.delay_ms(250);
    loop {
        cortex_m::asm::bkpt();
    }
}
