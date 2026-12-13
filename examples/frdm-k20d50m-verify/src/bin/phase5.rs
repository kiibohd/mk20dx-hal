#![no_std]
#![no_main]

#[path = "../rtt.rs"]
mod rtt;

use core::future::Future;
use core::panic::PanicInfo;
use core::pin::pin;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use core::task::{Context, Poll, RawWaker, RawWakerVTable, Waker};
use cortex_m::peripheral::NVIC;
use embedded_hal::i2c::I2c as _;
use mk20dx_hal::{
    adc::{channel, Averaging, Resolution},
    clocks::{ClockSpeed, OscConfig},
    cmp::{CmpDacVref, CmpEdge, Input as CmpInput},
    cmt::{Cmt, CmtConfig},
    delay::Delay,
    dma::{self, BandwidthControl, DmaSource, TransferConfig, TransferSize},
    gpio::DmaEdge,
    i2c::{self, Config as I2cConfig},
    i2s::{BitClockSource, I2sFormat, MclkSource, SaiConfig, SyncMode},
    interrupt, pac,
    pdb::{Multiplier, Prescaler as PdbPrescaler, TriggerSource},
    prelude::*,
    spi::{Config as SpiConfig, MODE_0},
    time::U32Ext,
    uart::Config as UartConfig,
    vref::VrefConfig,
};

static DMA0_IRQS: AtomicU32 = AtomicU32::new(0);
static DMA1_IRQS: AtomicU32 = AtomicU32::new(0);
static I2C0_IRQS: AtomicU32 = AtomicU32::new(0);

#[repr(C, align(16))]
struct Aligned4([u32; 4]);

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

#[cortex_m_rt::interrupt]
fn DMA0() {
    DMA0_IRQS.fetch_add(1, Ordering::Relaxed);
    dma::on_dma0_interrupt();
}

#[cortex_m_rt::interrupt]
fn DMA1() {
    DMA1_IRQS.fetch_add(1, Ordering::Relaxed);
    dma::on_dma1_interrupt();
}

#[cortex_m_rt::interrupt]
fn DMA_Error() {
    dma::on_dma_error_interrupt();
}

#[cortex_m_rt::interrupt]
fn I2C0() {
    I2C0_IRQS.fetch_add(1, Ordering::Relaxed);
    i2c::on_i2c0_interrupt();
}

fn block_on_wfe<F: Future>(fut: F) -> F::Output {
    static WOKE: AtomicBool = AtomicBool::new(false);
    fn clone(_: *const ()) -> RawWaker {
        RawWaker::new(core::ptr::null(), &VTABLE)
    }
    fn wake(_: *const ()) {
        WOKE.store(true, Ordering::Release);
        cortex_m::asm::sev();
    }
    fn drop_w(_: *const ()) {}
    static VTABLE: RawWakerVTable = RawWakerVTable::new(clone, wake, wake, drop_w);
    let waker = unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &VTABLE)) };
    let mut cx = Context::from_waker(&waker);
    let mut fut = pin!(fut);
    loop {
        WOKE.store(false, Ordering::Release);
        match fut.as_mut().poll(&mut cx) {
            Poll::Ready(val) => return val,
            Poll::Pending => {
                while !WOKE.load(Ordering::Acquire) {
                    cortex_m::asm::wfe();
                }
            }
        }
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
    rtt_println!("=== FRDM-K20D50M (mk20d5) Phase 5 Complete DMA Verification ===");

    let dp = pac::Peripherals::take().unwrap();
    let cp = cortex_m::Peripherals::take().unwrap();
    dp.wdog.disable();

    let clocks = dp.mcg.constrain().freeze_with_osc(
        ClockSpeed::Mhz48,
        OscConfig::frdm_8mhz(),
        dp.osc0,
        &dp.sim,
    );
    let bus_hz = clocks.bus_clk().to_raw();
    let mut delay = Delay::new(cp.SYST, &clocks);
    let mut pit = dp.pit.split(&dp.sim, &clocks);
    let mut dma = dp.dma.split(dp.dmamux, &dp.sim);

    let portb = dp.portb.split(dp.ptb, &dp.sim);
    let portc = dp.portc.split(dp.ptc, &dp.sim);
    let portd = dp.portd.split(dp.ptd, &dp.sim);

    unsafe {
        NVIC::unmask(interrupt::DMA0);
        NVIC::unmask(interrupt::DMA1);
        NVIC::unmask(interrupt::DMA_Error);
        NVIC::unmask(interrupt::I2C0);
    }

    // =========================================================================
    // 1. DMAMUX PIT Periodic Triggering (Ch0 + PIT0), BWC, SMOD
    // =========================================================================
    {
        let src: [u32; 8] = [10, 20, 30, 40, 50, 60, 70, 80];
        let mut dst = [0u32; 8];

        unsafe {
            dma.ch0.configure(&TransferConfig {
                source_addr: src.as_ptr() as u32,
                dest_addr: dst.as_mut_ptr() as u32,
                source_size: TransferSize::Bits32,
                dest_size: TransferSize::Bits32,
                source_offset: 4,
                dest_offset: 4,
                minor_loop_bytes: 4,
                major_loop_count: 8,
                source_last_adjust: -32,
                dest_last_adjust: -32,
                dest_modulo: 0,
                auto_disable: true,
            });
        }
        dma.ch0.set_bandwidth_control(BandwidthControl::Stall4);
        dma.ch0.set_source_periodic(DmaSource::ALWAYS_ON0);
        dma.ch0.clear_done();
        dma.ch0.enable_request();

        // Start PIT0 @ 250 us to trigger DMA0; time with PIT1.
        // Note (K20 RM §20.4.1): DMAMUX resets its periodic trigger latch when the
        // peripheral negates its DMA request. ALWAYS_ON0 waits for the FIRST PIT0
        // trigger (~250 us) and then completes the major loop continuously (whereas
        // a self-clearing peripheral like UART2_TX below paces every single byte).
        pit.ch1.start_ticks(u32::MAX);
        let t0 = pit.ch1.current();
        pit.ch0.start_ticks(bus_hz / 4_000 - 1); // 250 us
        block_on_wfe(dma.ch0.wait_complete()).unwrap();
        let elapsed_us = t0.wrapping_sub(pit.ch1.current()) / (bus_hz / 1_000_000);
        pit.ch0.cancel();
        pit.ch1.cancel();
        dma.ch0.disable_source();

        assert_eq!(dst, src);
        rtt_println!(
            "PASS: DMAMUX PIT0 trigger + ALWAYS_ON0 (250us holdoff took {} us, BWC=Stall4)",
            elapsed_us
        );
        assert!(
            (220..=320).contains(&elapsed_us),
            "PIT0 trigger holdoff took {} us (expected ~250 us)",
            elapsed_us
        );

        // Source Modulo (SMOD=4 -> 16-byte wrap) circular source ring test
        let ring = Aligned4([0xAAAA_0001, 0xAAAA_0002, 0xAAAA_0003, 0xAAAA_0004]);
        let mut out = [0u32; 8];
        unsafe {
            dma.ch0.configure(&TransferConfig {
                source_addr: ring.0.as_ptr() as u32,
                dest_addr: out.as_mut_ptr() as u32,
                source_size: TransferSize::Bits32,
                dest_size: TransferSize::Bits32,
                source_offset: 4,
                dest_offset: 4,
                minor_loop_bytes: 32,
                major_loop_count: 1,
                source_last_adjust: 0,
                dest_last_adjust: -32,
                dest_modulo: 0,
                auto_disable: true,
            });
        }
        dma.ch0.set_source_modulo(4); // wrap every 2^4 = 16 bytes
        dma.ch0.clear_done();
        dma.ch0.start();
        while !dma.ch0.is_complete() {}
        dma.ch0.clear_done();
        assert_eq!(
            out,
            [
                0xAAAA_0001,
                0xAAAA_0002,
                0xAAAA_0003,
                0xAAAA_0004,
                0xAAAA_0001,
                0xAAAA_0002,
                0xAAAA_0003,
                0xAAAA_0004
            ]
        );
        rtt_println!("PASS: eDMA SMOD circular source modulo wrap");
    }

    // =========================================================================
    // 2. I2C0 TX & RX DMA (slot 22) against onboard MMA8451Q accelerometer
    // =========================================================================
    {
        let scl = portb.pb0.into_alternate::<2>();
        let sda = portb.pb1.into_alternate::<2>();
        let mut i2c0 = dp
            .i2c0
            .i2c(scl, sda, I2cConfig::new(100_000u32.Hz()), &clocks, &dp.sim);

        // Probe MMA8451Q at 0x1D (FRDM-K20D50M default SA0=1) or 0x1C
        let mut who = [0u8; 1];
        let mma_addr = if i2c0.write_read(0x1D, &[0x0D], &mut who).is_ok() {
            0x1D
        } else {
            i2c0.write_read(0x1C, &[0x0D], &mut who)
                .expect("MMA8451Q did not respond on 0x1D or 0x1C");
            0x1C
        };
        assert_eq!(who[0], 0x1A, "Expected MMA8451Q WHO_AM_I = 0x1A");

        // Activate MMA8451Q via blocking I2C0 TX DMA: CTRL_REG1 (0x2A) = 0x01 (Active)
        i2c0.write_dma_blocking(mma_addr, &[0x2A, 0x01], &mut dma.ch0)
            .expect("I2C0 TX DMA failed");
        delay.delay_ms(20);

        // Read 6-byte XYZ burst via blocking I2C0 RX DMA
        let mut xyz_block = [0u8; 6];
        i2c0.write_read_dma_blocking(mma_addr, &[0x01], &mut xyz_block, &mut dma.ch0)
            .expect("I2C0 RX DMA blocking failed");

        // Read 6-byte XYZ burst via async I2C0 RX DMA (DMA0 + I2C0 IRQs)
        I2C0_IRQS.store(0, Ordering::SeqCst);
        DMA0_IRQS.store(0, Ordering::SeqCst);
        let mut xyz_async = [0u8; 6];
        block_on_wfe(i2c0.write_read_dma_async(mma_addr, &[0x01], &mut xyz_async, &mut dma.ch0))
            .expect("I2C0 RX DMA async failed");
        assert!(DMA0_IRQS.load(Ordering::SeqCst) >= 1);
        assert!(I2C0_IRQS.load(Ordering::SeqCst) >= 1);

        let decode14 = |hi: u8, lo: u8| -> i16 { (((hi as u16) << 8 | lo as u16) as i16) >> 2 };
        let (xb, yb, zb) = (
            decode14(xyz_block[0], xyz_block[1]),
            decode14(xyz_block[2], xyz_block[3]),
            decode14(xyz_block[4], xyz_block[5]),
        );
        let (xa, ya, za) = (
            decode14(xyz_async[0], xyz_async[1]),
            decode14(xyz_async[2], xyz_async[3]),
            decode14(xyz_async[4], xyz_async[5]),
        );
        // Put MMA8451Q back in standby
        i2c0.write_dma_blocking(mma_addr, &[0x2A, 0x00], &mut dma.ch0)
            .unwrap();
        rtt_println!(
            "PASS: I2C0 TX/RX DMA (slot 22) MMA8451Q @0x{:02X} WHO=0x{:02X} block=({},{},{}) async=({},{},{})",
            mma_addr,
            who[0],
            xb,
            yb,
            zb,
            xa,
            ya,
            za
        );
        assert!(
            xb != 0 || yb != 0 || zb != 0,
            "MMA8451Q XYZ burst returned all zeros"
        );
    }

    // =========================================================================
    // 3. FTM0_CH2 PWM Duty DMA (slot 26, Red LED PTC3)
    // =========================================================================
    {
        let _red_pin = portc.pc3.into_alternate::<4>();
        let mut ftm0 = dp.ftm0.split(&clocks, &dp.sim);
        ftm0.timer.set_frequency(10_000u32.Hz(), &clocks);
        let max_duty = ftm0.timer.modulo();
        let mut ch2 = ftm0.ch2;
        ch2.set_pwm_polarity(mk20dx_hal::pwm::PwmPolarity::LowTrue);
        ch2.set_value(max_duty / 4);
        ftm0.timer.start();

        let duties: [u16; 8] = [
            max_duty / 8,
            max_duty / 6,
            max_duty / 4,
            max_duty / 3,
            max_duty / 2,
            (max_duty * 2) / 3,
            (max_duty * 3) / 4,
            max_duty / 2,
        ];
        DMA0_IRQS.store(0, Ordering::SeqCst);
        block_on_wfe(ch2.write_duty_dma(&duties, &mut dma.ch0).wait_async())
            .expect("FTM0_CH2 duty DMA failed");
        // Wait >1 PWM period (100 us at 10 kHz) BEFORE writing CnSC (disable_dma),
        // because per K20 RM §35.3.7 writing CnSC while FTMEN=0 resets the CnV
        // write-buffer coherency latch and discards the last pending CnV update!
        delay.delay_us(150);
        ch2.disable_dma();
        let final_cv = ch2.value();
        ftm0.timer.stop();
        assert_eq!(final_cv, duties[7]);
        assert!(DMA0_IRQS.load(Ordering::SeqCst) >= 1);
        rtt_println!(
            "PASS: FTM0_CH2 PWM duty DMA (slot 26, 8 updates, final CnV={})",
            final_cv
        );
    }

    // =========================================================================
    // 4. ADC0 Async DMA Burst (slot 40)
    // =========================================================================
    {
        let mut vref = dp.vref.vref(&dp.sim);
        vref.enable(VrefConfig::default());
        let mut adc0 = dp.adc0.adc(&clocks, &dp.sim);
        adc0.calibrate().unwrap();
        adc0.set_resolution(Resolution::Bits12);
        adc0.set_averaging(Averaging::Avg4);

        let mut samples = [0u16; 16];
        DMA0_IRQS.store(0, Ordering::SeqCst);
        block_on_wfe(adc0.read_dma_async(channel::VREFSH, &mut samples, &mut dma.ch0))
            .expect("ADC0 async DMA failed");
        assert!(DMA0_IRQS.load(Ordering::SeqCst) >= 1);
        for &s in &samples {
            assert!(s > 4000, "ADC0 DMA sample {} below expected VREFSH", s);
        }
        rtt_println!(
            "PASS: ADC0 async DMA burst (slot 40, 16 samples, sample[0]={})",
            samples[0]
        );
    }

    // =========================================================================
    // 5. CMP0 Edge-Triggered DMA (slot 42 — internal 6-bit DAC vs VREF_OUT)
    // =========================================================================
    {
        let mut cmp0 = dp.cmp0.cmp(CmpInput::INTERNAL_DAC, CmpInput::IN5, &dp.sim);
        cmp0.set_internal_dac(8, CmpDacVref::Vin2); // < 1.2 V -> low
        delay.delay_us(100);

        let src: [u32; 4] = [0xC001, 0xC002, 0xC003, 0xC004];
        let mut dst = [0u32; 4];
        unsafe {
            dma.ch0.configure(&TransferConfig {
                source_addr: src.as_ptr() as u32,
                dest_addr: dst.as_mut_ptr() as u32,
                source_size: TransferSize::Bits32,
                dest_size: TransferSize::Bits32,
                source_offset: 4,
                dest_offset: 4,
                minor_loop_bytes: 4,
                major_loop_count: 4,
                source_last_adjust: -16,
                dest_last_adjust: -16,
                dest_modulo: 0,
                auto_disable: true,
            });
        }
        dma.ch0.set_source(mk20dx_hal::cmp::Cmp::<mk20dx_hal::cmp::Cmp0>::dma_source());
        dma.ch0.clear_done();
        dma.ch0.enable_request();
        cmp0.enable_dma(CmpEdge::Rising);

        for _ in 0..4 {
            cmp0.set_internal_dac(45, CmpDacVref::Vin2); // rising edge -> DMA req!
            delay.delay_us(100);
            cmp0.set_internal_dac(8, CmpDacVref::Vin2);
            delay.delay_us(100);
        }
        assert!(dma.ch0.is_complete(), "CMP0 DMA did not complete after 4 edges");
        dma.ch0.clear_done();
        dma.ch0.disable_source();
        cmp0.disable_dma();
        assert_eq!(dst, src);
        rtt_println!("PASS: CMP0 edge-triggered DMA (slot 42, 4/4 rising edges)");
    }

    // =========================================================================
    // 6. PDB0 Delay-Match DMA (slot 48)
    // =========================================================================
    {
        let mut pdb = dp.pdb0.constrain(&dp.sim);
        pdb.configure(
            TriggerSource::Software,
            PdbPrescaler::Div16,
            Multiplier::Mult1,
            600,
        );
        pdb.set_continuous(true);
        pdb.set_interrupt_delay(300);

        let src: [u32; 6] = [0xD001, 0xD002, 0xD003, 0xD004, 0xD005, 0xD006];
        let mut dst = [0u32; 6];
        unsafe {
            dma.ch0.configure(&TransferConfig {
                source_addr: src.as_ptr() as u32,
                dest_addr: dst.as_mut_ptr() as u32,
                source_size: TransferSize::Bits32,
                dest_size: TransferSize::Bits32,
                source_offset: 4,
                dest_offset: 4,
                minor_loop_bytes: 4,
                major_loop_count: 6,
                source_last_adjust: -24,
                dest_last_adjust: -24,
                dest_modulo: 0,
                auto_disable: true,
            });
        }
        dma.ch0.set_source(mk20dx_hal::pdb::Pdb::dma_source());
        dma.ch0.clear_done();
        dma.ch0.enable_request();

        pdb.enable();
        pdb.load_ok();
        pdb.enable_dma();
        pdb.software_trigger();

        block_on_wfe(dma.ch0.wait_complete()).expect("PDB0 DMA failed");
        pdb.disable_dma();
        pdb.disable();
        dma.ch0.disable_source();
        assert_eq!(dst, src);
        rtt_println!("PASS: PDB0 delay-match DMA (slot 48, 6/6 IDLY triggers)");
    }

    // =========================================================================
    // 7. PORTD Pin Edge-Triggered DMA (slot 52, PTD4 Green LED self-toggle)
    // =========================================================================
    {
        let mut pd4 = portd.pd4.into_push_pull_output();
        pd4.set_low().unwrap();
        delay.delay_us(20);
        pd4.set_dma_trigger(DmaEdge::Rising);

        let src: [u32; 4] = [0xE001, 0xE002, 0xE003, 0xE004];
        let mut dst = [0u32; 4];
        unsafe {
            dma.ch0.configure(&TransferConfig {
                source_addr: src.as_ptr() as u32,
                dest_addr: dst.as_mut_ptr() as u32,
                source_size: TransferSize::Bits32,
                dest_size: TransferSize::Bits32,
                source_offset: 4,
                dest_offset: 4,
                minor_loop_bytes: 4,
                major_loop_count: 4,
                source_last_adjust: -16,
                dest_last_adjust: -16,
                dest_modulo: 0,
                auto_disable: true,
            });
        }
        dma.ch0.set_source(pd4.dma_source());
        dma.ch0.clear_done();
        dma.ch0.enable_request();

        for _ in 0..4 {
            pd4.set_high().unwrap(); // pad rising edge -> PORTD DMA req!
            delay.delay_us(20);
            pd4.set_low().unwrap();
            delay.delay_us(20);
        }
        assert!(dma.ch0.is_complete(), "PORTD pin DMA did not complete after 4 edges");
        dma.ch0.clear_done();
        dma.ch0.disable_source();
        pd4.set_dma_trigger(DmaEdge::Disabled);
        pd4.set_high().unwrap(); // active-low Green LED off
        assert_eq!(dst, src);
        rtt_println!("PASS: PORTD GPIO edge DMA (slot 52, 4/4 rising edges on PTD4)");
    }

    // =========================================================================
    // 8. CMT Modulator DMA Streaming (slot 47 + eDMA MLOFF minor-loop offset)
    // =========================================================================
    {
        let mut cmt = dp.cmt.cmt(CmtConfig::ir_38khz(bus_hz), &dp.sim);
        let cycles = [
            Cmt::encode_cycle(20, 20),
            Cmt::encode_cycle(30, 10),
            Cmt::encode_cycle(15, 25),
            Cmt::encode_cycle(25, 15),
        ];
        DMA0_IRQS.store(0, Ordering::SeqCst);
        block_on_wfe(cmt.transmit_dma(&cycles, &mut dma.ch0).wait_async())
            .expect("CMT DMA failed");
        cmt.stop();
        cmt.set_dma_enabled(false);
        cmt.set_interrupt_enabled(false);
        cmt.clear_end_of_cycle();
        assert!(DMA0_IRQS.load(Ordering::SeqCst) >= 1);
        rtt_println!("PASS: CMT modulator DMA streaming (slot 47 + eDMA MLOFF -4)");
    }

    // =========================================================================
    // 9. I2S0 Full-Duplex TX + RX DMA (slots 15 & 14)
    // =========================================================================
    {
        let mut i2s = dp.i2s0.split(&dp.sim);
        i2s.mclk.configure(MclkSource::SystemClock, 1, 7, true);
        let tx_cfg = SaiConfig {
            format: I2sFormat::I2s,
            word_bits: 16,
            frame_size: 2,
            bit_clock_source: BitClockSource::Mclk1,
            bit_clock_div: 3,
            master: true,
            sync_mode: SyncMode::Async,
            watermark: 3,
            channel_mask: 0b01,
            debug_enable: true,
        };
        let rx_cfg = SaiConfig {
            sync_mode: SyncMode::SyncWithOther,
            watermark: 0,
            ..tx_cfg
        };
        i2s.tx.configure(tx_cfg);
        i2s.rx.configure(rx_cfg);

        let tx_words: [u32; 16] = [
            1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16,
        ];
        let mut rx_words = [0u32; 16];

        DMA0_IRQS.store(0, Ordering::SeqCst);
        DMA1_IRQS.store(0, Ordering::SeqCst);
        let tx_xfer = i2s.tx.write_dma(0, &tx_words, &mut dma.ch0);
        let rx_xfer = i2s.rx.read_dma(0, &mut rx_words, &mut dma.ch1);
        i2s.rx.enable();
        i2s.tx.enable();

        let (r_tx, r_rx) = block_on_wfe(embassy_futures::join::join(
            tx_xfer.wait_async(),
            rx_xfer.wait_async(),
        ));
        r_tx.expect("I2S0 TX DMA failed");
        r_rx.expect("I2S0 RX DMA failed");
        i2s.tx.set_dma_enabled(false);
        i2s.rx.set_dma_enabled(false);
        i2s.tx.disable();
        i2s.rx.disable();
        i2s.mclk.disable();
        assert!(DMA0_IRQS.load(Ordering::SeqCst) >= 1);
        assert!(DMA1_IRQS.load(Ordering::SeqCst) >= 1);
        rtt_println!("PASS: I2S0 full-duplex TX & RX DMA (slots 15 & 14, 16 words each)");
    }

    // =========================================================================
    // 10. SPI0 Full-Duplex Async DMA (slots 17 & 16) + UART2 TX DMA (slot 7)
    // =========================================================================
    {
        let sck = portc.pc5.into_alternate::<2>();
        let mosi = portc.pc6.into_alternate::<2>();
        let miso = portc.pc7.into_alternate::<2>();
        let mut spi0 = dp.spi0.spi(
            sck,
            mosi,
            miso,
            SpiConfig::new(1_000_000u32.Hz()).mode(MODE_0),
            &clocks,
            &dp.sim,
        );
        let tx_buf = [0x11u8, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
        let mut rx_buf = [0u8; 8];
        DMA1_IRQS.store(0, Ordering::SeqCst);
        block_on_wfe(spi0.transfer_dma_async(&mut rx_buf, &tx_buf, &mut dma.ch0, &mut dma.ch1))
            .expect("SPI0 transfer_dma_async failed");
        assert!(DMA1_IRQS.load(Ordering::SeqCst) >= 1);
        rtt_println!("PASS: SPI0 full-duplex async DMA (slots 17 & 16, 8 bytes)");

        let uart_tx = portd.pd3.into_alternate::<3>();
        let uart_rx = portd.pd2.into_alternate::<3>();
        let mut uart2 = dp.uart2.serial(
            uart_tx,
            uart_rx,
            UartConfig::new(115_200u32.Hz()),
            &clocks,
            &dp.sim,
        );
        let msg = b"MK20D5 UART2 DMA!";
        DMA0_IRQS.store(0, Ordering::SeqCst);
        block_on_wfe(uart2.write_dma(msg, &mut dma.ch0).wait_async())
            .expect("UART2 TX DMA failed");
        uart2.disable_dma_requests();
        uart2.wait_tx_complete();
        assert!(DMA0_IRQS.load(Ordering::SeqCst) >= 1);
        rtt_println!("PASS: UART2 TX DMA (slot 7, {} bytes)", msg.len());

        // Also verify per-byte PIT0 periodic pacing on UART2_TX (4 bytes x 300 us = ~1200 us)
        let paced = b"PACE";
        unsafe {
            dma.ch0.configure_peripheral_write(
                paced.as_ptr(),
                mk20dx_hal::uart::Serial::<mk20dx_hal::uart::Uart2>::data_dma_addr(),
                TransferSize::Bits8,
                paced.len() as u16,
            );
        }
        dma.ch0.set_source_periodic(DmaSource::UART2_TX);
        dma.ch0.clear_done();
        dma.ch0.enable_request();
        let u2 = unsafe { &*pac::Uart2::PTR };
        u2.c5().modify(|_, w| w.tdmas().dma());
        u2.c2().modify(|_, w| w.tie().enabled());
        pit.ch1.start_ticks(u32::MAX);
        let t0 = pit.ch1.current();
        pit.ch0.start_ticks((bus_hz / 1_000_000) * 300 - 1); // 300 us per byte
        block_on_wfe(dma.ch0.wait_complete()).expect("UART2 PIT0 periodic DMA failed");
        let paced_us = t0.wrapping_sub(pit.ch1.current()) / (bus_hz / 1_000_000);
        pit.ch0.cancel();
        pit.ch1.cancel();
        dma.ch0.disable_source();
        uart2.disable_dma_requests();
        uart2.wait_tx_complete();
        assert!(
            (1050..=1400).contains(&paced_us),
            "UART2_TX PIT0 periodic DMA took {} us (expected ~1200 us)",
            paced_us
        );
        rtt_println!(
            "PASS: DMAMUX PIT0 per-byte periodic pacing on UART2_TX (4 x 300us = {} us)",
            paced_us
        );
    }

    rtt_println!("=== ALL PHASE 5 DMA CHECKS PASSED ===");
    delay.delay_ms(250);
    loop {
        cortex_m::asm::bkpt();
    }
}
