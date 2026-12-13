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
use mk20dx_hal::{
    clocks::{ClockSpeed, OscConfig},
    cmt::{self, CmtConfig, CmtDiv, CmtMode},
    delay::Delay,
    i2s::{self, BitClockSource, I2sFormat, MclkSource, SaiConfig, SyncMode},
    interrupt, pac,
    prelude::*,
    usbdcd::{self, ChargerType},
};

static CMT_IRQS: AtomicU32 = AtomicU32::new(0);
static I2S_TX_IRQS: AtomicU32 = AtomicU32::new(0);
static I2S_RX_IRQS: AtomicU32 = AtomicU32::new(0);
static USBDCD_IRQS: AtomicU32 = AtomicU32::new(0);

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
fn CMT() {
    CMT_IRQS.fetch_add(1, Ordering::Relaxed);
    cmt::on_cmt_interrupt();
}

#[cortex_m_rt::interrupt]
fn I2S0_Tx() {
    I2S_TX_IRQS.fetch_add(1, Ordering::Relaxed);
    i2s::on_i2s0_tx_interrupt();
}

#[cortex_m_rt::interrupt]
fn I2S0_Rx() {
    I2S_RX_IRQS.fetch_add(1, Ordering::Relaxed);
    i2s::on_i2s0_rx_interrupt();
}

#[cortex_m_rt::interrupt]
fn USBDCD() {
    USBDCD_IRQS.fetch_add(1, Ordering::Relaxed);
    usbdcd::on_usbdcd_interrupt();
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
    rtt_println!("=== FRDM-K20D50M (mk20d5) Phase 4 Verification ===");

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
    let mut pit = dp.pit.split(&dp.sim, &clocks);
    let bus_hz = clocks.bus_clk().to_raw();

    unsafe {
        NVIC::unmask(interrupt::CMT);
        NVIC::unmask(interrupt::I2S0_Tx);
        NVIC::unmask(interrupt::I2S0_Rx);
        NVIC::unmask(interrupt::USBDCD);
    }

    // =========================================================================
    // 1. CMT (Carrier Modulator Transmitter): Time 38kHz, Async IRQ, Baseband, FSK
    // =========================================================================
    let mut cmt = dp.cmt.cmt(CmtConfig::ir_38khz(bus_hz), &dp.sim);
    assert!(!cmt.is_running());

    // Time a 3-cycle 38 kHz IR burst: (20+20) + (30+10) + (15+15) = 110 ticks @ 1 us/tick
    pit.ch0.start_ticks(u32::MAX);
    let t0 = pit.ch0.current();
    cmt.transmit_cycles_blocking(&[(20, 20), (30, 10), (15, 15)]);
    let elapsed_us = t0.wrapping_sub(pit.ch0.current()) / (bus_hz / 1_000_000);
    pit.ch0.cancel();
    rtt_println!("CMT 38kHz 3-cycle blocking burst took {} us", elapsed_us);
    assert!(
        (90..=160).contains(&elapsed_us),
        "CMT burst duration {} us outside expected ~110 us range",
        elapsed_us
    );
    assert!(!cmt.is_running());

    // Async CMT transmit using live CMT NVIC interrupt
    CMT_IRQS.store(0, Ordering::SeqCst);
    embassy_futures::block_on(cmt.transmit_cycles_async(&[(12, 12), (24, 12), (16, 16)]));
    let cmt_irqs = CMT_IRQS.load(Ordering::SeqCst);
    rtt_println!("CMT async burst finished with {} CMT IRQs", cmt_irqs);
    assert!(cmt_irqs >= 3, "Expected >= 3 CMT IRQs, got {}", cmt_irqs);

    // Baseband & FSK mode exercises
    cmt.reconfigure(CmtConfig::baseband(bus_hz, CmtDiv::Div8));
    cmt.transmit_cycles_blocking(&[(100, 100), (200, 50)]);

    let mut fsk_cfg = CmtConfig::ir_38khz(bus_hz);
    fsk_cfg.mode = CmtMode::Fsk;
    fsk_cfg.fsk_high = 60;
    fsk_cfg.fsk_low = 60;
    cmt.reconfigure(fsk_cfg);
    cmt.transmit_cycles_blocking(&[(10, 10), (15, 15)]);
    cmt.set_output_latch(true);
    cmt.set_output_latch(false);
    cmt.set_output_enabled(false);
    rtt_println!("PASS: CMT (38kHz Time, async IRQ, Baseband, FSK, IRO latch)");

    // =========================================================================
    // 2. I2S0 (SAI): MCLK fractional divider, TX master, RX sync-to-TX, async IRQs
    // =========================================================================
    let mut i2s = dp.i2s0.split(&dp.sim);

    // MCLK = 48 MHz * (1 + 1) / (7 + 1) = 12 MHz
    i2s.mclk.configure(MclkSource::SystemClock, 1, 7, true);
    assert!(!i2s.mclk.is_updating());

    // TX: master, I2S 16-bit stereo, BCLK = MCLK / ((3+1)*2) = 1.5 MHz (~46.875 kHz frame)
    // Watermark=3: FRF asserts whenever FIFO has <= 3 words (at least 1 free slot).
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
    // RX: synchronous to TX (per RM §46.4.3.1, BCD/FSD/BCE match master TX)
    // Watermark=0: FRF asserts whenever FIFO has >= 1 word.
    let rx_cfg = SaiConfig {
        sync_mode: SyncMode::SyncWithOther,
        watermark: 0,
        ..tx_cfg
    };

    i2s.tx.configure(tx_cfg);
    i2s.rx.configure(rx_cfg);

    // Pre-fill 4 words into TX FIFO before enabling
    let prefill = [0x1111u32, 0x2222, 0x3333, 0x4444];
    for &w in &prefill {
        assert!(i2s.tx.try_write(0, w).is_ok());
    }
    assert!(i2s.tx.try_write(0, 0x5555).is_err(), "4-word TX FIFO should be full");

    // Enable RX first (sync to TX), then TX master
    i2s.rx.enable();
    i2s.tx.enable();
    assert!(i2s.tx.is_enabled() && i2s.rx.is_enabled());

    // Blocking TX write & RX read
    let tx_words = [
        0xA001u32, 0xA002, 0xA003, 0xA004, 0xA005, 0xA006, 0xA007, 0xA008,
    ];
    i2s.tx.write_blocking(0, &tx_words);
    // RX overflowed (FEF=1) while we were busy writing TX; clear FEF so RX resumes
    i2s.rx.clear_flags();
    let mut rx_words = [0u32; 8];
    i2s.rx.read_blocking(0, &mut rx_words);
    assert!(i2s.tx.word_start(), "I2S TX Word Start Flag should be set");
    assert!(i2s.rx.word_start(), "I2S RX Word Start Flag should be set");

    // Concurrent full-duplex async TX & RX using live I2S0_Tx and I2S0_Rx interrupts!
    i2s.tx.clear_flags();
    i2s.rx.clear_flags();
    I2S_TX_IRQS.store(0, Ordering::SeqCst);
    I2S_RX_IRQS.store(0, Ordering::SeqCst);
    let async_tx = [
        0xB001u32, 0xB002, 0xB003, 0xB004, 0xB005, 0xB006, 0xB007, 0xB008, 0xB009, 0xB00A,
        0xB00B, 0xB00C,
    ];
    let mut async_rx = [0u32; 8];
    block_on_wfe(embassy_futures::join::join(
        i2s.tx.write_async(0, &async_tx),
        i2s.rx.read_async(0, &mut async_rx),
    ));

    let tx_irqs = I2S_TX_IRQS.load(Ordering::SeqCst);
    let rx_irqs = I2S_RX_IRQS.load(Ordering::SeqCst);
    rtt_println!(
        "I2S0 async complete: tx_irqs={} rx_irqs={} (WSF tx={} rx={})",
        tx_irqs,
        rx_irqs,
        i2s.tx.word_start(),
        i2s.rx.word_start()
    );
    assert!(tx_irqs > 0, "Expected I2S0_Tx IRQ(s)");
    assert!(rx_irqs > 0, "Expected I2S0_Rx IRQ(s)");

    i2s.tx.disable();
    i2s.rx.disable();
    i2s.mclk.disable();
    rtt_println!("PASS: I2S0/SAI (MCLK 12MHz, TX master + RX sync-to-TX, blocking & async IRQs)");

    // =========================================================================
    // 3. USBDCD (USB Device Charger Detection on J11 attached to host PC)
    // =========================================================================
    // Ensure USB clock gate is on and D+ pull-up is off so DCD owns D+/D- lines
    dp.sim.scgc4().modify(|_, w| w.usbotg().enabled());
    dp.usb0.control().write(|w| unsafe { w.bits(0) });

    let mut dcd = dp.usbdcd.usbdcd(&clocks, &dp.sim);
    assert_eq!(dcd.clock_config(), (true, (bus_hz / 1_000_000) as u16));

    let res_block = dcd.detect_blocking();
    rtt_println!("USBDCD blocking result: {:?}", res_block);
    assert_eq!(
        res_block,
        Ok(ChargerType::StandardHost),
        "Expected StandardHost (SDP) on FRDM J11 attached to PC"
    );

    USBDCD_IRQS.store(0, Ordering::SeqCst);
    let res_async = embassy_futures::block_on(dcd.detect_async());
    let dcd_irqs = USBDCD_IRQS.load(Ordering::SeqCst);
    rtt_println!(
        "USBDCD async result: {:?} (USBDCD IRQs={})",
        res_async,
        dcd_irqs
    );
    assert_eq!(res_async, Ok(ChargerType::StandardHost));
    assert!(dcd_irqs >= 1, "Expected USBDCD IRQ to fire");
    rtt_println!(
        "PASS: USBDCD ({}MHz bus clock, blocking & async SDP detection via J11)",
        bus_hz / 1_000_000
    );

    rtt_println!("=== ALL PHASE 4 CHECKS PASSED ===");
    delay.delay_ms(250);
    loop {
        cortex_m::asm::bkpt();
    }
}
