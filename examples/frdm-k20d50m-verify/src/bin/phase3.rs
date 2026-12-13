#![no_std]
#![no_main]

#[path = "../rtt.rs"]
mod rtt;

use core::future::Future;
use core::panic::PanicInfo;
use core::pin::pin;
use core::task::{Context, Poll, RawWaker, RawWakerVTable, Waker};
use cortex_m::peripheral::NVIC;
use mk20dx_hal::{
    adc::{self, channel, Averaging, CompareMode, Resolution},
    clocks::{ClockSpeed, OscConfig},
    cmp::{self, CmpDacVref, CmpEdge, Input as CmpInput},
    delay::Delay,
    interrupt,
    lptmr::{self, LptmrClock, PulseFilter, PulsePin, PulsePolarity},
    pac,
    pdb::{self, Multiplier, Prescaler as PdbPrescaler, TriggerSource},
    prelude::*,
    rtc,
    tsi::{self, LowPowerClock, LowPowerInterval, TsiConfig},
    vref::VrefConfig,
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

#[cortex_m_rt::interrupt]
fn ADC0() {
    adc::on_adc0_interrupt();
}

#[cortex_m_rt::interrupt]
fn TSI0() {
    tsi::on_tsi0_interrupt();
}

#[cortex_m_rt::interrupt]
fn CMP0() {
    cmp::on_cmp0_interrupt();
}

#[cortex_m_rt::interrupt]
fn PDB0() {
    pdb::on_pdb0_interrupt();
}

#[cortex_m_rt::interrupt]
fn LPTimer() {
    lptmr::on_lptmr0_interrupt();
}

#[cortex_m_rt::interrupt]
fn RTC() {
    rtc::on_rtc_alarm_interrupt();
}

#[cortex_m_rt::interrupt]
fn RTC_Seconds() {
    rtc::on_rtc_seconds_interrupt();
}

fn noop_waker() -> Waker {
    fn clone(_: *const ()) -> RawWaker {
        RawWaker::new(core::ptr::null(), &VTABLE)
    }
    fn noop(_: *const ()) {}
    static VTABLE: RawWakerVTable = RawWakerVTable::new(clone, noop, noop, noop);
    unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &VTABLE)) }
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
    rtt_println!("=== FRDM-K20D50M (mk20d5) Phase 3 Verification ===");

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

    unsafe {
        NVIC::unmask(interrupt::ADC0);
        NVIC::unmask(interrupt::TSI0);
        NVIC::unmask(interrupt::CMP0);
        NVIC::unmask(interrupt::PDB0);
        NVIC::unmask(interrupt::LPTimer);
        NVIC::unmask(interrupt::RTC);
        NVIC::unmask(interrupt::RTC_Seconds);
    }

    // =========================================================================
    // 1. VREF (1.2 V internal reference) + PMC bandgap buffer
    // =========================================================================
    let mut pmc = dp.pmc.pmc();
    pmc.set_bandgap_buffer(true);

    let mut vref = dp.vref.vref(&dp.sim);
    let factory_trim = vref.trim();
    vref.enable(VrefConfig::default());
    assert!(vref.is_enabled());
    assert!(vref.is_stable());
    assert!(vref.chop_enabled());
    assert_eq!(vref.trim(), factory_trim);
    delay.delay_ms(5);
    rtt_println!(
        "PASS: VREF enabled & stable (factory trim={}, chop={})",
        factory_trim,
        vref.chop_enabled()
    );

    // =========================================================================
    // 2. ADC0: internal channels, differential (light sensor), hw compare, async
    // =========================================================================
    let mut adc0 = dp.adc0.adc(&clocks, &dp.sim);
    adc0.calibrate().expect("ADC0 calibration failed");
    adc0.set_resolution(Resolution::Bits12);
    adc0.set_averaging(Averaging::Avg16);

    let vref_raw = adc0.read_vref_out();
    let bg_raw = adc0.read_bandgap();
    let temp_raw = adc0.read_temp_sensor();
    let vrefsh_raw = adc0.read_vrefsh();
    let vrefsl_raw = adc0.read_vrefsl();
    let light_se = adc0.read(channel::DM0);
    let light_diff = adc0.read_differential(channel::DAD0);
    let neg_vrefsh = adc0.read_differential(channel::VREFSH);

    let vref_mv = (vref_raw as u32 * 3300) / 4095;
    let bg_mv = (bg_raw as u32 * 3300) / 4095;
    rtt_println!(
        "ADC0 12b: VREF_OUT={} (~{}mV) BG={} (~{}mV) TEMP={} VREFSH={} VREFSL={}",
        vref_raw,
        vref_mv,
        bg_raw,
        bg_mv,
        temp_raw,
        vrefsh_raw,
        vrefsl_raw
    );
    rtt_println!(
        "ADC0 diff: DAD0(light)={} SE_DM0={} -VREFSH={}",
        light_diff,
        light_se,
        neg_vrefsh
    );
    assert!(
        (1250..=1750).contains(&vref_raw),
        "VREF_OUT out of expected ~1.2V range: {}",
        vref_raw
    );
    assert!(
        (1000..=1500).contains(&bg_raw),
        "Bandgap out of expected ~1.0V range: {}",
        bg_raw
    );
    assert!(vrefsh_raw > 4000, "VREFSH too low: {}", vrefsh_raw);
    assert!(vrefsl_raw < 30, "VREFSL too high: {}", vrefsl_raw);
    assert!(
        neg_vrefsh < -3500,
        "Differential -VREFSH should be strongly negative: {}",
        neg_vrefsh
    );

    // Hardware Compare test
    adc0.set_compare(CompareMode::GreaterOrEqual(3000));
    adc0.start_conversion(channel::VREFSL, false, false);
    delay.delay_ms(2);
    assert!(
        !adc0.is_complete(),
        "Compare >= 3000 should suppress COCO for VREFSL (~0)"
    );
    adc0.start_conversion(channel::VREFSH, false, false);
    delay.delay_ms(2);
    assert!(
        adc0.is_complete(),
        "Compare >= 3000 should set COCO for VREFSH (~4095)"
    );
    assert!(adc0.read_result_raw() > 4000);

    adc0.set_compare(CompareMode::InsideRange {
        low: 1100,
        high: 1900,
    });
    adc0.start_conversion(channel::VREFSL, false, false);
    delay.delay_ms(2);
    assert!(!adc0.is_complete());
    adc0.start_conversion(channel::VREF_OUT, false, false);
    delay.delay_ms(2);
    assert!(adc0.is_complete());
    let _ = adc0.read_result_raw();
    adc0.set_compare(CompareMode::Disabled);

    // Async ADC0 single-ended and differential
    let async_vref = embassy_futures::block_on(adc0.read_async(channel::VREF_OUT));
    let async_diff = embassy_futures::block_on(adc0.read_differential_async(channel::VREFSH));
    assert!(
        (async_vref as i32 - vref_raw as i32).abs() < 80,
        "Async VREF_OUT {} diverged from blocking {}",
        async_vref,
        vref_raw
    );
    assert!(async_diff < -3500);
    rtt_println!(
        "PASS: ADC0 (internal ch, diff, hw compare, async VREF_OUT={} diff={})",
        async_vref,
        async_diff
    );

    // =========================================================================
    // 3. TSI0: onboard FRDM Touch Slider (PTB18=CH11, PTB19=CH12) + async
    // =========================================================================
    // Ensure PTB18/PTB19 are in analog/disabled mode (MUX=0)
    let _portb = dp.portb.split(dp.ptb, &dp.sim);
    unsafe {
        (*pac::Portb::PTR).pcr(18).write(|w| w.bits(0));
        (*pac::Portb::PTR).pcr(19).write(|w| w.bits(0));
    }

    let mut tsi = dp.tsi0.tsi(TsiConfig::default(), &dp.sim);
    tsi.enable_channel(11);
    tsi.enable_channel(12);
    assert_eq!(tsi.channel_mask(), (1 << 11) | (1 << 12));

    tsi.scan_blocking();
    let ch11_a = tsi.read_channel(11);
    let ch12_a = tsi.read_channel(12);
    assert_eq!(tsi.error_flags(), (false, false));

    embassy_futures::block_on(tsi.scan_async());
    let ch11_b = tsi.read_channel(11);
    let ch12_b = tsi.read_channel(12);
    rtt_println!(
        "TSI0 slider: blocking=({}, {}) async=({}, {})",
        ch11_a,
        ch12_a,
        ch11_b,
        ch12_b
    );
    assert!(ch11_a > 0 && ch12_a > 0, "TSI counts should be non-zero");
    assert!(ch11_b > 0 && ch12_b > 0, "Async TSI counts should be non-zero");

    // Verify threshold & low-power wakeup register config
    tsi.configure_low_power_wakeup(
        11,
        10,
        ch11_a.saturating_add(200),
        LowPowerInterval::Ms100,
        LowPowerClock::Lpo,
    );
    assert_eq!(unsafe { (*pac::Tsi0::PTR).pen().read().lpsp().bits() }, 11);
    tsi.set_enabled(false);
    rtt_println!("PASS: TSI0 (FRDM Touch Slider CH11/CH12 blocking, async IRQ, LP config)");

    // =========================================================================
    // 4. CMP0 (filter, windowing, async edge) + LPTMR0 Pulse Counter + PDB0
    // =========================================================================
    // Compare CMP0 internal 6-bit DAC (IN7, VDD=3.3V) against VREF_OUT (IN5, 1.2V)
    let mut cmp0 = dp.cmp0.cmp(CmpInput::INTERNAL_DAC, CmpInput::IN5, &dp.sim);
    cmp0.set_filter(4, 10);
    cmp0.set_high_speed(true);
    cmp0.set_internal_dac(8, CmpDacVref::Vin2); // ~0.46V < 1.2V -> false
    delay.delay_us(200);
    assert!(!cmp0.output(), "CMP0 should be low at DAC=8 vs VREF 1.2V");

    cmp0.set_internal_dac(45, CmpDacVref::Vin2); // ~2.37V > 1.2V -> true
    delay.delay_us(200);
    assert!(cmp0.output(), "CMP0 should be high at DAC=45 vs VREF 1.2V");

    // Test async CMP0::wait_edge(Rising): arm future on first poll, then drive rising edge!
    cmp0.set_internal_dac(8, CmpDacVref::Vin2);
    delay.delay_us(200);
    let waker = noop_waker();
    let mut cx = Context::from_waker(&waker);
    {
        let mut fut = pin!(cmp0.wait_edge(CmpEdge::Rising));
        assert!(matches!(fut.as_mut().poll(&mut cx), Poll::Pending));
        // Now trigger a real rising edge via CMP0_DACCR -> fires CMP0 NVIC IRQ!
        unsafe {
            (*pac::Cmp0::PTR)
                .daccr()
                .write(|w| w.dacen()._1().vrsel()._1().vosel().bits(45));
        }
        delay.delay_us(200);
        let res = fut.as_mut().poll(&mut cx);
        assert!(
            matches!(res, Poll::Ready(true)),
            "Expected CMP0 async wait_edge Ready(true)"
        );
    }
    rtt_println!("PASS: CMP0 (filter, high-speed, DAC vs VREF_OUT, async wait_edge IRQ)");

    // LPTMR0 Pulse Counter driven by CMP0 internal output (zero external wiring!)
    // CMR=4 sets TCF when CNR==4 and increments (i.e., on the 5th rising edge).
    cmp0.set_internal_dac(8, CmpDacVref::Vin2);
    delay.delay_us(200);
    let mut lptmr = dp.lptmr0.lptmr(&dp.sim);
    lptmr.start_pulse_counter(
        PulsePin::Cmp0,
        PulsePolarity::RisingEdge,
        PulseFilter::Bypass,
        4,
        false,
    );
    assert_eq!(lptmr.count(), 0);
    for i in 1..=5u16 {
        cmp0.set_internal_dac(45, CmpDacVref::Vin2);
        delay.delay_us(200);
        cmp0.set_internal_dac(8, CmpDacVref::Vin2);
        delay.delay_us(200);
        if i < 5 {
            assert_eq!(lptmr.count(), i, "LPTMR pulse count mismatch at pulse {}", i);
        }
    }
    assert!(
        lptmr.wait().is_ok(),
        "LPTMR pulse counter should match compare=4 on the 5th CMP0 rising edge"
    );

    // LPTMR0 async wait_compare in Time Counter mode (15 ms on LPO 1 kHz)
    lptmr.start(15, LptmrClock::Lpo1kHz);
    embassy_futures::block_on(lptmr.wait_compare());
    lptmr.cancel();
    rtt_println!("PASS: LPTMR0 (Pulse Counter via CMP0 5/5 edges + async wait_compare)");

    // PDB0 Pulse-Out + Delay Interrupt (IDLY + async wait_delay)
    let mut pdb = dp.pdb0.constrain(&dp.sim);
    pdb.configure(
        TriggerSource::Software,
        PdbPrescaler::Div64,
        Multiplier::Mult10,
        1000,
    );
    pdb.set_continuous(false);
    pdb.set_pulse_out_delays(0, 100, 400);
    pdb.enable_pulse_out(0);
    pdb.set_interrupt_delay(500);
    pdb.enable();
    pdb.load_ok();

    unsafe {
        let pdb_r = &*pac::Pdb0::PTR;
        assert_eq!(pdb_r.poen().read().poen().bits() & 1, 1);
        assert_eq!(pdb_r.podly(0).read().dly1().bits(), 100);
        assert_eq!(pdb_r.podly(0).read().dly2().bits(), 400);
    }
    cmp0.set_window_mode(true);
    cmp0.set_window_mode(false);

    pdb.software_trigger();
    embassy_futures::block_on(pdb.wait_delay());
    pdb.disable();
    rtt_println!("PASS: PDB0 (Pulse-Out POEN/PODLY0 + IDLY async wait_delay IRQ)");

    // =========================================================================
    // 5. PIT dynamic load value + running state
    // =========================================================================
    let mut pit = dp.pit.split(&dp.sim, &clocks);
    assert!(!pit.ch0.is_running());
    pit.ch0.start_ticks(1000);
    assert!(pit.ch0.is_running());
    assert_eq!(pit.ch0.load_value(), 1000);
    pit.ch0.set_load_value(2000);
    assert_eq!(pit.ch0.load_value(), 2000);
    while pit.ch0.wait().is_err() {}
    pit.ch0.cancel();
    assert!(!pit.ch0.is_running());
    rtt_println!("PASS: PIT (dynamic set_load_value, is_running)");

    // =========================================================================
    // 6. RTC: compensation (TCR), CLKOUT, lock (LR), async seconds & alarm
    // =========================================================================
    let mut rtc_drv = dp.rtc.rtc(&dp.sim);
    if !rtc_drv.time_is_valid() {
        rtc_drv.set_time(1_700_000_000);
    }

    // Wait up to 1.5s for 32.768 kHz crystal Y2 to oscillate if cold-started
    let p0 = rtc_drv.prescaler();
    let mut osc_ok = false;
    for _ in 0..150 {
        delay.delay_ms(10);
        if rtc_drv.prescaler() != p0 {
            osc_ok = true;
            break;
        }
    }
    assert!(osc_ok, "RTC 32.768 kHz crystal Y2 did not advance TPR");

    // Time compensation (TCR) read/write
    rtc_drv.set_compensation(-5, 10);
    assert_eq!(rtc_drv.compensation(), (-5, 10));
    rtc_drv.set_compensation(0, 0);
    assert_eq!(rtc_drv.compensation(), (0, 0));

    // CLKOUT toggle
    rtc_drv.set_clkout_enabled(true);
    assert!(rtc_drv.clkout_enabled());
    rtc_drv.set_clkout_enabled(false);
    assert!(!rtc_drv.clkout_enabled());

    // Register lock (LR): lock TCL, verify TCR write ignored, then software_reset unlocks
    let ls0 = rtc_drv.lock_status();
    assert!(!ls0.time_compensation_locked);
    rtc_drv.lock_time_compensation();
    assert!(rtc_drv.lock_status().time_compensation_locked);
    rtc_drv.set_compensation(42, 7);
    assert_eq!(
        rtc_drv.compensation(),
        (0, 0),
        "Locked TCR should ignore writes"
    );
    rtc_drv.software_reset();
    assert!(!rtc_drv.lock_status().time_compensation_locked);
    rtc_drv.set_time(1_700_000_100);

    // Wait briefly if crystal needs a moment after SWR, then test async seconds & alarm
    let t_next = embassy_futures::block_on(rtc_drv.wait_second()).unwrap();
    rtt_println!("RTC async wait_second -> TSR={}", t_next);
    assert!(t_next >= 1_700_000_101);

    // K20 alarm fires when TSR increments past TAR (arming TAR = t_next fires at t_next + 1)
    embassy_futures::block_on(rtc_drv.wait_alarm(t_next));
    assert!(rtc_drv.alarm_fired());
    let t_alarm = rtc_drv.seconds().unwrap();
    rtc_drv.clear_alarm();
    assert!(!rtc_drv.alarm_fired());
    rtt_println!(
        "PASS: RTC (32.768kHz XTAL, TCR, CLKOUT, LR lock/SWR, async wait_second & wait_alarm TSR={})",
        t_alarm
    );

    rtt_println!("=== ALL PHASE 3 CHECKS PASSED ===");
    delay.delay_ms(250);
    loop {
        cortex_m::asm::bkpt();
    }
}
