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
use embedded_hal_async::digital::Wait as _;
use embedded_hal_async::spi::SpiBus as AsyncSpiBus;
use embedded_io_async::{Read as AsyncRead, Write as AsyncWrite};
use mk20dx_hal::{
    clocks::{ClockSpeed, OscConfig},
    delay::Delay,
    dma::{self, TransferConfig, TransferSize},
    gpio::{
        self, configure_digital_filter, DigitalFilterClock, DigitalFilterPort, DmaEdge,
    },
    i2s::{BitClockSource, I2sFormat, MclkSource, SaiConfig, SyncMode},
    interrupt,
    lptmr::{self, PulseFilter, PulsePin, PulsePolarity},
    pac,
    prelude::*,
    pwm::{CaptureEdge, PwmPolarity},
    spi::{self, BitOrder, Config as SpiConfig, Ctar, MODE_0},
    time::U32Ext,
    uart::{self, Config as UartConfig, WordLength},
};

static DMA0_IRQS: AtomicU32 = AtomicU32::new(0);
static DMA1_IRQS: AtomicU32 = AtomicU32::new(0);
static SPI0_IRQS: AtomicU32 = AtomicU32::new(0);
static UART2_IRQS: AtomicU32 = AtomicU32::new(0);
static PORTD_IRQS: AtomicU32 = AtomicU32::new(0);
static LPTMR0_IRQS: AtomicU32 = AtomicU32::new(0);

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
fn SPI0() {
    SPI0_IRQS.fetch_add(1, Ordering::Relaxed);
    spi::on_spi0_interrupt();
}

#[cortex_m_rt::interrupt]
fn UART2_RX_TX() {
    UART2_IRQS.fetch_add(1, Ordering::Relaxed);
    uart::on_uart2_rx_tx_interrupt();
}

#[cortex_m_rt::interrupt]
fn PORTD() {
    PORTD_IRQS.fetch_add(1, Ordering::Relaxed);
    gpio::on_portd_interrupt();
}

#[cortex_m_rt::interrupt]
fn LPTimer() {
    LPTMR0_IRQS.fetch_add(1, Ordering::Relaxed);
    lptmr::on_lptmr0_interrupt();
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
    rtt_println!("=== FRDM-K20D50M (mk20d5) Phase 7 Tier-3 Physical Loopback Suite ===");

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

    let porta = dp.porta.split(dp.pta, &dp.sim);
    let portc = dp.portc.split(dp.ptc, &dp.sim);
    let portd = dp.portd.split(dp.ptd, &dp.sim);

    unsafe {
        NVIC::unmask(interrupt::DMA0);
        NVIC::unmask(interrupt::DMA1);
        NVIC::unmask(interrupt::DMA_Error);
        NVIC::unmask(interrupt::SPI0);
        NVIC::unmask(interrupt::UART2_RX_TX);
        NVIC::unmask(interrupt::PORTD);
        NVIC::unmask(interrupt::LPTimer);
    }

    // =========================================================================
    // 0. Physical Jumper Continuity Check (PTD2<->PTD3, plus optional PTA12<->PTA13, PTC1<->PTC5)
    // =========================================================================
    let mut pd3 = portd.pd3.into_push_pull_output();
    let mut pd2 = portd.pd2.into_floating_input();
    pd3.set_high().unwrap();
    delay.delay_us(20);
    assert!(pd2.is_high().unwrap(), "Jumper 1 (PTD2<->PTD3, J2-8<->J2-10) did not read HIGH");
    pd3.set_low().unwrap();
    delay.delay_us(20);
    assert!(pd2.is_low().unwrap(), "Jumper 1 (PTD2<->PTD3, J2-8<->J2-10) did not read LOW");

    // Check whether PTA12<->PTA13 or PTC10<->PTA13 is wired
    let mut pa12 = porta.pa12.into_push_pull_output();
    let mut pa13 = porta.pa13.into_pull_down_input();
    pa12.set_high().unwrap();
    delay.delay_us(20);
    let has_pa12_pa13 = pa13.is_high().unwrap();
    pa12.set_low().unwrap();

    let mut pc10 = portc.pc10.into_push_pull_output();
    pc10.set_high().unwrap();
    delay.delay_us(20);
    let has_pc10_pa13 = !has_pa12_pa13 && pa13.is_high().unwrap();
    pc10.set_low().unwrap();

    let mut pc1 = portc.pc1.into_push_pull_output();
    let mut pc5 = portc.pc5.into_pull_down_input();
    pc1.set_high().unwrap();
    delay.delay_us(20);
    let has_pc1_pc5 = pc5.is_high().unwrap();
    pc1.set_low().unwrap();

    rtt_println!(
        "Jumpers detected: PTD2<->PTD3=true, PTA12<->PTA13={}, PTC10<->PTA13={}, PTC1<->PTC5={}",
        has_pa12_pa13,
        has_pc10_pa13,
        has_pc1_pc5
    );

    // =========================================================================
    // 1. GPIO External Edge Wait (embedded-hal-async) + PORTD Digital Filter + PORTD DMA
    // =========================================================================
    {
        configure_digital_filter(DigitalFilterPort::D, DigitalFilterClock::BusClock, 4);
        pd2.set_digital_filter(true);
        assert!(pd2.digital_filter());

        // 1a. External edge -> PORTD DMA (slot 52) triggered on PTD2 by PTD3
        pd2.set_dma_trigger(DmaEdge::Rising);
        let src: [u32; 4] = [0x1111, 0x2222, 0x3333, 0x4444];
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
        dma.ch0.set_source(pd2.dma_source());
        dma.ch0.clear_done();
        dma.ch0.enable_request();
        for _ in 0..4 {
            pd3.set_high().unwrap();
            delay.delay_us(20);
            pd3.set_low().unwrap();
            delay.delay_us(20);
        }
        assert!(dma.ch0.is_complete(), "External PORTD DMA did not complete");
        dma.ch0.clear_done();
        dma.ch0.disable_source();
        pd2.set_dma_trigger(DmaEdge::Disabled);
        assert_eq!(dst, src);

        // 1b. External edge -> embedded_hal_async::digital::Wait (PORTD NVIC IRQ)
        PORTD_IRQS.store(0, Ordering::SeqCst);
        {
            let mut wait_fut = pin!(pd2.wait_for_rising_edge());
            // Poll once to arm PORTD PCR[IRQC] = Rising; then drive PTD3 HIGH -> fires PORTD IRQ
            fn noop_clone(_: *const ()) -> RawWaker {
                RawWaker::new(core::ptr::null(), &NOOP_VT)
            }
            fn noop(_: *const ()) {}
            static NOOP_VT: RawWakerVTable = RawWakerVTable::new(noop_clone, noop, noop, noop);
            let w = unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &NOOP_VT)) };
            let mut cx = Context::from_waker(&w);
            assert!(matches!(wait_fut.as_mut().poll(&mut cx), Poll::Pending));
            pd3.set_high().unwrap();
            delay.delay_us(50);
            assert!(matches!(wait_fut.as_mut().poll(&mut cx), Poll::Ready(Ok(()))));
        }
        assert!(PORTD_IRQS.load(Ordering::SeqCst) >= 1);
        pd3.set_low().unwrap();
        pd2.set_digital_filter(false);
        rtt_println!(
            "PASS: External GPIO (PTD3->PTD2) PORTD digital filter, DMA (4/4), and async Wait IRQ"
        );
    }

    // =========================================================================
    // 2. SPI0 Physical Loopback (PTD2 MOSI -> PTD3 MISO, PTD1 SCK)
    // =========================================================================
    {
        let sck = portd.pd1.into_alternate::<2>();
        let mosi = pd2.into_alternate::<2>();
        let miso = pd3.into_alternate::<2>();
        let mut spi0 = dp.spi0.spi(
            sck,
            mosi,
            miso,
            SpiConfig::new(2_000_000u32.Hz()).mode(MODE_0),
            &clocks,
            &dp.sim,
        );

        // 2a. Blocking 8-bit full-duplex transfer
        let tx = [0xA5u8, 0x5A, 0x01, 0xFE, 0x42, 0x99, 0xC3, 0x3C];
        let mut rx = [0u8; 8];
        embedded_hal::spi::SpiBus::transfer(&mut spi0, &mut rx, &tx).unwrap();
        assert_eq!(rx, tx, "SPI0 8-bit blocking loopback mismatch");

        // 2b. 12-bit LSB-first (CTAR0) & 16-bit MSB-first (CTAR1)
        let cfg12 = SpiConfig::new(1_000_000u32.Hz())
            .frame_bits(12)
            .bit_order(BitOrder::LsbFirst);
        let cfg16 = SpiConfig::new(2_000_000u32.Hz())
            .frame_bits(16)
            .bit_order(BitOrder::MsbFirst);
        spi0.configure_ctar(Ctar::Ctar0, &cfg12, &clocks);
        spi0.configure_ctar(Ctar::Ctar1, &cfg16, &clocks);
        assert_eq!(spi0.transfer_word(0x0ABC, Ctar::Ctar0).unwrap(), 0x0ABC);
        assert_eq!(spi0.transfer_word(0x05A3, Ctar::Ctar0).unwrap(), 0x05A3);
        assert_eq!(spi0.transfer_word(0xDEAD, Ctar::Ctar1).unwrap(), 0xDEAD);
        assert_eq!(spi0.transfer_word(0xBEEF, Ctar::Ctar1).unwrap(), 0xBEEF);

        // Restore 8-bit MSB-first on CTAR0
        spi0.configure_ctar(
            Ctar::Ctar0,
            &SpiConfig::new(2_000_000u32.Hz()).mode(MODE_0),
            &clocks,
        );

        // 2c. Async IRQ SpiBus::transfer
        SPI0_IRQS.store(0, Ordering::SeqCst);
        let mut rx_async = [0u8; 8];
        block_on_wfe(AsyncSpiBus::transfer(&mut spi0, &mut rx_async, &tx)).unwrap();
        assert_eq!(rx_async, tx, "SPI0 async IRQ loopback mismatch");
        assert!(SPI0_IRQS.load(Ordering::SeqCst) >= 8);

        // 2d. Full-duplex async eDMA transfer (16 bytes)
        let tx_dma: [u8; 16] = [
            0x10, 0x21, 0x32, 0x43, 0x54, 0x65, 0x76, 0x87,
            0x98, 0xA9, 0xBA, 0xCB, 0xDC, 0xED, 0xFE, 0x0F,
        ];
        let mut rx_dma = [0u8; 16];
        DMA1_IRQS.store(0, Ordering::SeqCst);
        block_on_wfe(spi0.transfer_dma_async(&mut rx_dma, &tx_dma, &mut dma.ch0, &mut dma.ch1))
            .expect("SPI0 transfer_dma_async failed");
        assert_eq!(rx_dma, tx_dma, "SPI0 full-duplex DMA loopback mismatch");
        assert!(DMA1_IRQS.load(Ordering::SeqCst) >= 1);

        let _ = unsafe { spi0.release() };
        rtt_println!(
            "PASS: SPI0 physical loopback (8-bit, 12-bit LSBFE, 16-bit CTAR1, async IRQ, 16B full-duplex DMA)"
        );
    }

    // =========================================================================
    // 3. UART2 Physical Loopback (PTD3 TX -> PTD2 RX, external wire)
    // =========================================================================
    {
        // Re-mux PTD3/PTD2 from SPI0 (ALT2) to UART2 (ALT3)
        let pd3_u: mk20dx_hal::gpio::Pin<'D', 3, mk20dx_hal::gpio::Disabled> =
            unsafe { core::mem::zeroed() };
        let pd2_u: mk20dx_hal::gpio::Pin<'D', 2, mk20dx_hal::gpio::Disabled> =
            unsafe { core::mem::zeroed() };
        let tx_pin = pd3_u.into_alternate::<3>();
        let rx_pin = pd2_u.into_alternate::<3>();
        let mut uart2 = dp.uart2.serial(
            tx_pin,
            rx_pin,
            UartConfig::new(115_200u32.Hz()),
            &clocks,
            &dp.sim,
        );

        // 3a. Blocking byte-by-byte roundtrip
        let msg = b"FRDM-K20D50M-UART2!";
        let mut got = [0u8; 19];
        for (i, &b) in msg.iter().enumerate() {
            embedded_io::Write::write_all(&mut uart2, &[b]).unwrap();
            let mut one = [0u8; 1];
            embedded_io::Read::read_exact(&mut uart2, &mut one).unwrap();
            got[i] = one[0];
        }
        assert_eq!(&got, msg, "UART2 blocking physical loopback mismatch");

        // 3b. Concurrent async TX & RX over UART2_RX_TX IRQ
        let msg_a = b"ASYNC-WIRE-OK!";
        let mut got_a = [0u8; 14];
        let (mut tx, mut rx) = uart2.split();
        UART2_IRQS.store(0, Ordering::SeqCst);
        let (r_tx, r_rx) = block_on_wfe(embassy_futures::join::join(
            async {
                AsyncWrite::write_all(&mut tx, msg_a).await.unwrap();
                AsyncWrite::flush(&mut tx).await.unwrap();
            },
            async {
                AsyncRead::read_exact(&mut rx, &mut got_a).await.unwrap();
            },
        ));
        let _ = (r_tx, r_rx);
        assert_eq!(&got_a, msg_a, "UART2 async IRQ physical loopback mismatch");
        assert!(UART2_IRQS.load(Ordering::SeqCst) >= 1);
        let mut uart2 = mk20dx_hal::uart::Serial::join(tx, rx);

        // 3c. Simultaneous UART2 TX + RX eDMA (ch0 slot 7, ch1 slot 6)
        let msg_d = b"UART2-DMA-16BYTE";
        let mut got_d = [0u8; 16];
        DMA0_IRQS.store(0, Ordering::SeqCst);
        DMA1_IRQS.store(0, Ordering::SeqCst);
        // Arm RX DMA first so no byte is missed, then TX DMA
        let rx_xfer = unsafe {
            dma.ch1.configure_peripheral_read(
                mk20dx_hal::uart::Serial::<mk20dx_hal::uart::Uart2>::data_dma_addr(),
                got_d.as_mut_ptr(),
                TransferSize::Bits8,
                got_d.len() as u16,
            );
            dma.ch1.set_source(dma::DmaSource::UART2_RX);
            dma.ch1.clear_done();
            dma.ch1.enable_request();
            let u2 = &*pac::Uart2::PTR;
            u2.c5().modify(|_, w| w.rdmas().dma());
            u2.c2().modify(|_, w| w.rie().enabled());
            dma.ch1.wait_complete()
        };
        let tx_xfer = uart2.write_dma(msg_d, &mut dma.ch0);
        let (rt, rr) = block_on_wfe(embassy_futures::join::join(tx_xfer.wait_async(), rx_xfer));
        rt.expect("UART2 TX DMA failed");
        rr.expect("UART2 RX DMA failed");
        uart2.disable_dma_requests();
        uart2.wait_tx_complete();
        dma.ch1.disable_source();
        assert_eq!(&got_d, msg_d, "UART2 simultaneous TX+RX DMA loopback mismatch");

        // 3d. Physical 9-bit loopback over external wire
        let u2_pac = unsafe { uart2.release() };
        let tx_pin2: mk20dx_hal::gpio::Pin<'D', 3, mk20dx_hal::gpio::Alternate<3>> =
            unsafe { core::mem::zeroed() };
        let rx_pin2: mk20dx_hal::gpio::Pin<'D', 2, mk20dx_hal::gpio::Alternate<3>> =
            unsafe { core::mem::zeroed() };
        let mut uart2_9 = u2_pac.serial(
            tx_pin2,
            rx_pin2,
            UartConfig::new(115_200u32.Hz()).word_length(WordLength::Bits9),
            &clocks,
            &dp.sim,
        );
        for &w9 in &[0x1A5u16, 0x05A, 0x1FF, 0x000, 0x17E] {
            nb::block!(uart2_9.write_9bit(w9)).unwrap();
            let got9 = nb::block!(uart2_9.read_9bit()).unwrap();
            assert_eq!(got9, w9, "UART2 9-bit physical wire mismatch");
        }
        let _ = unsafe { uart2_9.release() };
        rtt_println!(
            "PASS: UART2 physical loopback (blocking, async IRQ, simultaneous TX+RX DMA, 9-bit)"
        );
    }

    // =========================================================================
    // 4. FTM1 Physical Input Capture + Capture DMA (slot 33) on PTA13 (FTM1_CH1)
    // =========================================================================
    if has_pa12_pa13 {
        let _pwm_pin = pa12.into_alternate::<3>();
        let _cap_pin = pa13.into_alternate::<3>();
        let mut ftm1 = dp.ftm1.split(&clocks, &dp.sim);
        ftm1.timer.set_frequency(10_000u32.Hz(), &clocks); // MOD = 4799 (4800 ticks = 100 us)
        let mod_val = ftm1.timer.modulo();
        let duty_ticks = (mod_val + 1) / 4; // 1200 ticks = 25% duty
        let mut ch0 = ftm1.ch0;
        let mut ch1 = ftm1.ch1;
        ch0.set_pwm_polarity(PwmPolarity::HighTrue);
        ch0.set_value(duty_ticks);
        ch1.set_input_capture(CaptureEdge::Both);
        ftm1.timer.start();

        let mut captures = [0u16; 8];
        DMA0_IRQS.store(0, Ordering::SeqCst);
        block_on_wfe(ch1.capture_dma(&mut captures, &mut dma.ch0).wait_async())
            .expect("FTM1_CH1 capture_dma failed");
        ch1.disable_dma();
        ftm1.timer.stop();
        assert!(DMA0_IRQS.load(Ordering::SeqCst) >= 1);

        let d0 = if captures[1] >= captures[0] {
            captures[1] - captures[0]
        } else {
            (mod_val + 1) - captures[0] + captures[1]
        };
        let d1 = if captures[2] >= captures[1] {
            captures[2] - captures[1]
        } else {
            (mod_val + 1) - captures[1] + captures[2]
        };
        let (pulse_lo, pulse_hi) = if d0 < d1 { (d0, d1) } else { (d1, d0) };
        rtt_println!(
            "PASS: FTM1 physical PWM->IC DMA (slot 33, 25% duty={}/{} ticks, hi={} lo={}, caps={:?})",
            duty_ticks,
            mod_val + 1,
            pulse_lo,
            pulse_hi,
            captures
        );
        assert!(
            (1170..=1230).contains(&pulse_lo),
            "Captured 25% pulse width {} outside 1200 +/- 30 ticks",
            pulse_lo
        );
        assert!(
            (3570..=3630).contains(&pulse_hi),
            "Captured 75% gap width {} outside 3600 +/- 30 ticks",
            pulse_hi
        );
    } else if has_pc10_pa13 {
        // Drive 8 timed edges from PTC10 into PTA13 (FTM1_CH1 ALT3) and capture via eDMA slot 33!
        let _cap_pin = pa13.into_alternate::<3>();
        let mut ftm1 = dp.ftm1.split(&clocks, &dp.sim);
        // Prescaler /16 -> 3 MHz counter (3 ticks/us), free-running MOD = 0xFFFF
        ftm1.timer.set_prescaler(mk20dx_hal::pwm::Prescaler::Div16);
        ftm1.timer.set_modulo(0xFFFF);
        let mut ch1 = ftm1.ch1;
        ch1.set_input_capture(CaptureEdge::Rising);
        ftm1.timer.start();

        let mut captures = [0u16; 4];
        let xfer = ch1.capture_dma(&mut captures, &mut dma.ch0);
        for _ in 0..4 {
            pc10.set_high().unwrap();
            delay.delay_us(50);
            pc10.set_low().unwrap();
            delay.delay_us(50);
        }
        xfer.wait().expect("FTM1_CH1 capture_dma failed");
        ch1.disable_dma();
        ftm1.timer.stop();
        let dt = captures[1].wrapping_sub(captures[0]); // ~100 us * 3 ticks/us = ~300 ticks
        rtt_println!(
            "PASS: FTM1_CH1 physical Input Capture DMA (slot 33, PTC10->PTA13, 100us period={} ticks, caps={:?})",
            dt,
            captures
        );
        assert!(
            (250..=380).contains(&dt),
            "Captured 100us period {} outside 300 +/- 60 ticks",
            dt
        );
    }

    // =========================================================================
    // 5. I2S0 / SAI Physical TXD0 (PTC1 ALT6) -> RXD0 (PTC5 ALT4) Full-Duplex DMA Loopback
    // =========================================================================
    if has_pc1_pc5 {
        let _i2s_txd = pc1.into_alternate::<6>();
        let _i2s_rxd = pc5.into_alternate::<4>();

        let mut i2s = dp.i2s0.split(&dp.sim);
        i2s.mclk.configure(MclkSource::SystemClock, 1, 7, true); // 12 MHz MCLK
        let tx_cfg = SaiConfig {
            format: I2sFormat::I2s,
            word_bits: 16,
            frame_size: 2,
            bit_clock_source: BitClockSource::Mclk1,
            bit_clock_div: 3, // 1.5 MHz BCLK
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
            0x1111, 0x2222, 0x3333, 0x4444, 0x5555, 0x6666, 0x7777, 0x8888,
            0x9999, 0xAAAA, 0xBBBB, 0xCCCC, 0xDDDD, 0xEEEE, 0xCAFE, 0xBEEF,
        ];
        let mut rx_words = [0u32; 16];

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

        // Find alignment offset (0..=2 words of initial SAI shift-register latency)
        let offset = (0..=3)
            .find(|&o| rx_words[o] == tx_words[0])
            .expect("I2S0 physical TXD0->RXD0 did not receive expected first word 0x1111");
        let check_len = tx_words.len() - offset;
        assert_eq!(
            &rx_words[offset..offset + check_len],
            &tx_words[..check_len],
            "I2S0 physical TXD0->RXD0 audio word mismatch"
        );
        rtt_println!(
            "PASS: I2S0 physical TXD0->RXD0 full-duplex DMA loopback ({}/16 exact 16-bit words matched, latency={} words)",
            check_len,
            offset
        );
    }

    // =========================================================================
    // 6. FTM0_CH0 (PTC1 ALT4) -> LPTMR0_ALT2 (PTC5 ALT3) External Hardware Pulse Counter
    // =========================================================================
    if has_pc1_pc5 {
        let pc1_f: mk20dx_hal::gpio::Pin<'C', 1, mk20dx_hal::gpio::Disabled> =
            unsafe { core::mem::zeroed() };
        let pc5_l: mk20dx_hal::gpio::Pin<'C', 5, mk20dx_hal::gpio::Disabled> =
            unsafe { core::mem::zeroed() };
        let _ftm0_pin = pc1_f.into_alternate::<4>();
        let _lptmr_pin = pc5_l.into_alternate::<3>();

        let mut ftm0 = dp.ftm0.split(&clocks, &dp.sim);
        ftm0.timer.set_frequency(10_000u32.Hz(), &clocks); // 10 kHz = 100 us/pulse
        let mut ch0 = ftm0.ch0;
        ch0.set_pwm_polarity(PwmPolarity::HighTrue);
        ch0.set_value(ftm0.timer.modulo() / 2); // 50% duty

        let mut lptmr0 = dp.lptmr0.lptmr(&dp.sim);
        LPTMR0_IRQS.store(0, Ordering::SeqCst);
        // CMR=19 -> TCF fires on 20th rising edge (20 * 100 us = ~2000 us)
        lptmr0.start_pulse_counter(
            PulsePin::Alt2,
            PulsePolarity::RisingEdge,
            PulseFilter::Bypass,
            19,
            false,
        );

        pit.ch1.start_ticks(u32::MAX);
        let t0 = pit.ch1.current();
        ftm0.timer.start();
        block_on_wfe(lptmr0.wait_compare());
        let elapsed_us = t0.wrapping_sub(pit.ch1.current()) / (bus_hz / 1_000_000);
        ftm0.timer.stop();
        pit.ch1.cancel();
        lptmr0.cancel();

        assert!(LPTMR0_IRQS.load(Ordering::SeqCst) >= 1);
        assert!(
            (1800..=2250).contains(&elapsed_us),
            "LPTMR0_ALT2 20-pulse count took {} us (expected ~2000 us)",
            elapsed_us
        );
        rtt_println!(
            "PASS: FTM0_CH0 -> LPTMR0_ALT2 external pulse counter (20 pulses @ 10 kHz = {} us)",
            elapsed_us
        );
    }

    rtt_println!("=== ALL PHASE 7 TIER-3 PHYSICAL LOOPBACK CHECKS PASSED ===");
    delay.delay_ms(250);
    loop {
        cortex_m::asm::bkpt();
    }
}
