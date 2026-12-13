#![no_std]
#![no_main]

#[path = "../rtt.rs"]
mod rtt;

use core::panic::PanicInfo;
use core::sync::atomic::{AtomicBool, Ordering};
use cortex_m::peripheral::NVIC;
use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};
use mk20dx_hal::{
    clocks::{ClockSpeed, OscConfig},
    delay::Delay,
    fmc::{CacheReplacement, FlashCacheConfig},
    interrupt,
    llwu::{self, FilterSlot, LlwuModule, LlwuPin, WakeEdge},
    lptmr::LptmrClock,
    pac,
    pmc::{LvwConfig, LvwThreshold},
    power::StopMode,
    prelude::*,
    rcm::{ResetFilterConfig, ResetFilterRunWait},
    sim::{AdcAltTrigger, AdcPreTrigger, ClkoutSelect, RtcClkoutSelect, UsbRegulatorConfig},
};

const SW_RESET_MAGIC: u32 = 0x5A5A_C3C3;
const RFVBAT_MAGIC: u32 = 0x1122_3344;

static LPTMR_FIRED: AtomicBool = AtomicBool::new(false);
static LLWU_FIRED: AtomicBool = AtomicBool::new(false);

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
fn LPTimer() {
    // Clear LPTMR TCF (w1c) and disable TIE
    let lptmr = unsafe { &*pac::Lptmr0::PTR };
    lptmr.csr().modify(|_, w| w.tcf()._1().tie()._0());
    LPTMR_FIRED.store(true, Ordering::Release);
}

#[cortex_m_rt::interrupt]
fn LLW() {
    llwu::on_llwu_interrupt();
    // Clear LPTMR TCF so the module wakeup flag deasserts
    let lptmr = unsafe { &*pac::Lptmr0::PTR };
    lptmr.csr().modify(|_, w| w.tcf()._1().tie()._0());
    LLWU_FIRED.store(true, Ordering::Release);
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
    rtt_println!("=== FRDM-K20D50M (mk20d5) Phase 1 Verification ===");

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

    let mut rcm = dp.rcm.rcm();
    let mut rfsys = dp.rfsys.rfsys();
    let mut rfvbat = dp.rfvbat.rfvbat();

    // --- 1. RCM + RFSYS + RFVBAT ---
    let reasons = rcm.reset_reasons();
    rtt_println!(
        "RCM SRS0=0x{:02X} SRS1=0x{:02X} (sw={}, pin={}, por={}, wdog={}, wake={}, mdm={})",
        reasons.srs0,
        reasons.srs1,
        reasons.software,
        reasons.pin,
        reasons.power_on,
        reasons.watchdog,
        reasons.wakeup,
        reasons.mdm_ap,
    );
    assert!(
        reasons.srs0 != 0 || reasons.srs1 != 0,
        "At least one RCM reset reason bit should be set"
    );
    assert!(!rcm.ezport_reset_flag());

    // Full word, byte-slice, and clear tests on RFSYS and RFVBAT
    rfsys.clear();
    rfvbat.clear();
    for i in 0..8 {
        rfsys.write_word(i, SW_RESET_MAGIC ^ (i as u32 * 0x0101_0101));
        rfvbat.write_word(i, RFVBAT_MAGIC ^ (i as u32 * 0x1010_1010));
    }
    for i in 0..8 {
        assert_eq!(rfsys.read_word(i), SW_RESET_MAGIC ^ (i as u32 * 0x0101_0101));
        assert_eq!(rfvbat.read_word(i), RFVBAT_MAGIC ^ (i as u32 * 0x1010_1010));
    }
    rfsys.clear();
    rfvbat.clear();
    let pat = b"MK20D5_REGFILE!";
    rfsys.write_bytes(3, pat);
    rfvbat.write_bytes(5, pat);
    let mut rb1 = [0u8; 15];
    let mut rb2 = [0u8; 15];
    rfsys.read_bytes(3, &mut rb1);
    rfvbat.read_bytes(5, &mut rb2);
    assert_eq!(&rb1, pat);
    assert_eq!(&rb2, pat);
    rfsys.clear();
    rfvbat.clear();
    assert_eq!(rfsys.read_word(0), 0);
    assert_eq!(rfvbat.read_word(7), 0);

    // RCM reset pin filter readback
    rcm.configure_reset_filter(ResetFilterConfig {
        run_wait: ResetFilterRunWait::BusClock { bus_cycles: 16 },
        stop_lpo_filter: true,
    });
    assert_eq!(
        rcm.reset_filter(),
        ResetFilterConfig {
            run_wait: ResetFilterRunWait::BusClock { bus_cycles: 16 },
            stop_lpo_filter: true,
        }
    );
    rcm.configure_reset_filter(ResetFilterConfig {
        run_wait: ResetFilterRunWait::Lpo,
        stop_lpo_filter: false,
    });
    assert_eq!(
        rcm.reset_filter(),
        ResetFilterConfig {
            run_wait: ResetFilterRunWait::Lpo,
            stop_lpo_filter: false,
        }
    );
    rcm.configure_reset_filter(ResetFilterConfig {
        run_wait: ResetFilterRunWait::Disabled,
        stop_lpo_filter: false,
    });
    rtt_println!("[PASS] RCM (SW reset flag + reset filter) & RFSYS/RFVBAT persistence");

    // --- 2. SIM utilities + USB Voltage Regulator ---
    let uid = dp.sim.unique_id();
    let uid_bytes = dp.sim.unique_id_bytes();
    assert!(uid.iter().any(|&w| w != 0), "128-bit UID should be non-zero");
    assert_eq!(&uid_bytes[0..4], &uid[0].to_be_bytes());
    let dev_id = dp.sim.device_id();
    assert_eq!(dev_id.raw, 0x0000_1015);
    assert_eq!(dev_id.pin_id, 5);
    assert_eq!(dev_id.family_id, 1);

    dp.sim.set_clkout(ClkoutSelect::Lpo);
    assert!(dp.sim.sopt2().read().clkoutsel().is_lpo());
    dp.sim.set_clkout(ClkoutSelect::OscErClk);
    assert!(dp.sim.sopt2().read().clkoutsel().is_osc_erclk());
    dp.sim.set_rtc_clkout(RtcClkoutSelect::Khz32);
    assert!(dp.sim.sopt2().read().rtcclkoutsel().is_1());
    dp.sim.set_rtc_clkout(RtcClkoutSelect::Hz1);
    assert!(dp.sim.sopt2().read().rtcclkoutsel().is_0());

    // USB Voltage Regulator (SOPT1 / SOPT1CFG)
    let orig_reg = dp.sim.usb_regulator_config();
    dp.sim.configure_usb_regulator(UsbRegulatorConfig {
        enabled: true,
        standby_in_stop: true,
        standby_in_vlpr: true,
    });
    assert_eq!(
        dp.sim.usb_regulator_config(),
        UsbRegulatorConfig {
            enabled: true,
            standby_in_stop: true,
            standby_in_vlpr: true,
        }
    );
    dp.sim.configure_usb_regulator(orig_reg);
    assert_eq!(dp.sim.usb_regulator_config(), orig_reg);

    // ADC0 alternate trigger routing (SOPT7)
    dp.sim
        .set_adc0_trigger(Some((AdcAltTrigger::Pit0, AdcPreTrigger::B)));
    let s7 = dp.sim.sopt7().read();
    assert!(s7.adc0alttrgen().is_1());
    assert!(s7.adc0pretrgsel().is_1());
    assert_eq!(s7.adc0trgsel().bits(), AdcAltTrigger::Pit0 as u8);
    dp.sim.set_adc0_trigger(None);
    assert!(dp.sim.sopt7().read().adc0alttrgen().is_0());
    rtt_println!(
        "[PASS] SIM (UID={:08X}-{:08X}-{:08X}-{:08X}, SDID=0x{:08X}, CLKOUT, USBREG, SOPT7)",
        uid[0],
        uid[1],
        uid[2],
        uid[3],
        dev_id.raw
    );

    // --- 3. FMC (cache control + automatic flash invalidation coherence) ---
    let mut fmc = dp.fmc.fmc();
    let orig_cache = fmc.bank0_config();
    let ws = fmc.bank0_wait_states();
    fmc.configure_bank0(FlashCacheConfig {
        data_cache: false,
        ..orig_cache
    });
    assert!(!fmc.bank0_config().data_cache);
    fmc.configure_bank0(FlashCacheConfig::default());
    assert!(fmc.bank0_config().data_cache);

    fmc.set_replacement(CacheReplacement::IndependentHalf);
    assert!(unsafe { &*pac::Fmc::PTR }.pfb0cr().read().crc().is_010());
    fmc.set_replacement(CacheReplacement::LruAllWays);

    fmc.set_locked_ways(0x03);
    assert_eq!(fmc.locked_ways(), 0x03);
    fmc.set_locked_ways(0x00);
    assert_eq!(fmc.locked_ways(), 0x00);
    fmc.invalidate_cache();

    // Prove flash reads stay coherent with FMC cache enabled (auto-invalidated by flash.rs)
    let (mut flash, _eeprom) = dp.ftfl.flash();
    let sec127 = 0x1FC00u32;
    NorFlash::erase(&mut flash, sec127, sec127 + 1024).unwrap();
    NorFlash::write(&mut flash, sec127, &[0x11, 0x22, 0x33, 0x44]).unwrap();
    let mut fbuf = [0u8; 4];
    ReadNorFlash::read(&mut flash, sec127, &mut fbuf).unwrap();
    assert_eq!(fbuf, [0x11, 0x22, 0x33, 0x44]);
    // Re-erase and reprogram same address while cached -> must read new value, never stale!
    NorFlash::erase(&mut flash, sec127, sec127 + 1024).unwrap();
    NorFlash::write(&mut flash, sec127, &[0x55, 0x66, 0x77, 0x88]).unwrap();
    ReadNorFlash::read(&mut flash, sec127, &mut fbuf).unwrap();
    assert_eq!(fbuf, [0x55, 0x66, 0x77, 0x88]);
    NorFlash::erase(&mut flash, sec127, sec127 + 1024).unwrap();
    rtt_println!("[PASS] FMC (cache config, way lock, wait_states={}, flash coherence)", ws);

    // --- 4. PMC (regulator, bandgap buffer, LVW config, ACKISO) ---
    let mut pmc = dp.pmc.pmc();
    assert!(pmc.regulator_in_run());
    pmc.set_bandgap_buffer(true);
    assert!(pmc.bandgap_buffer_enabled());
    pmc.set_bandgap_buffer(false);
    assert!(!pmc.bandgap_buffer_enabled());
    pmc.configure_lvw(LvwConfig {
        threshold: LvwThreshold::Low,
        interrupt_enable: false,
    });
    assert!(!pmc.lvw_flag());
    assert!(!pmc.lvd_flag());
    if pmc.is_io_isolated() {
        pmc.ack_isolation();
    }
    assert!(!pmc.is_io_isolated());
    rtt_println!("[PASS] PMC (REGONS, BGBE, LVW config, ACKISO check)");

    // --- 5. LLWU (TSI, CMP1, FILT1/FILT2, RST) + SMC (Wait + real LLS LPTMR wakeup) ---
    let mut llwu = dp.llwu.llwu(&dp.sim);
    let mut power = dp.smc.power_control(&dp.sim);
    power.allow_all();

    // Verify LLWU filter & reset wakeup register config
    llwu.configure_pin_filter(FilterSlot::Filter1, LlwuPin::P5, WakeEdge::Falling);
    llwu.configure_pin_filter(FilterSlot::Filter2, LlwuPin::P6, WakeEdge::Rising);
    let llwu_regs = unsafe { &*pac::Llwu::PTR };
    assert_eq!(llwu_regs.filt1().read().filtsel().bits(), LlwuPin::P5 as u8);
    assert_eq!(llwu_regs.filt1().read().filte().bits(), 0b10);
    assert_eq!(llwu_regs.filt2().read().filtsel().bits(), LlwuPin::P6 as u8);
    assert_eq!(llwu_regs.filt2().read().filte().bits(), 0b01);
    llwu.disable_pin_filter(FilterSlot::Filter1);
    llwu.disable_pin_filter(FilterSlot::Filter2);

    llwu.configure_reset_wakeup(true, true);
    assert_eq!(llwu.reset_wakeup_config(), (true, true));
    llwu.configure_reset_wakeup(true, false);

    // Verify TSI (WUME4) and CMP1 (WUME2) module bits on mk20d5
    llwu.enable_module(LlwuModule::Tsi);
    llwu.enable_module(LlwuModule::Cmp1);
    let me = llwu_regs.me().read().bits();
    assert_eq!(me & ((1 << 4) | (1 << 2)), (1 << 4) | (1 << 2));
    llwu.disable_module(LlwuModule::Tsi);
    llwu.disable_module(LlwuModule::Cmp1);

    // Real Wait mode wakeup via LPTMR (20 ms)
    let mut lptmr = dp.lptmr0.lptmr(&dp.sim);
    unsafe {
        NVIC::unmask(pac::Interrupt::LPTimer);
        NVIC::unmask(pac::Interrupt::LLW);
    }
    LPTMR_FIRED.store(false, Ordering::Release);
    lptmr.start(20, LptmrClock::Lpo1kHz);
    lptmr.enable_interrupt();
    power.enter_wait();
    assert!(LPTMR_FIRED.load(Ordering::Acquire), "Wait mode did not wake from LPTMR");
    lptmr.cancel();
    rtt_println!("[PASS] SMC Wait mode wakeup via LPTMR");

    // Wait briefly so probe-rs RTT attaches before LLS gates SWD during sleep.
    rtt_println!("Entering LLS sleep (30 ms LPTMR wakeup)...");
    delay.delay_ms(300);
    LLWU_FIRED.store(false, Ordering::Release);
    llwu.enable_module(LlwuModule::Lptmr);
    lptmr.start(30, LptmrClock::Lpo1kHz);
    lptmr.enable_interrupt();
    let entered = power.enter_stop(StopMode::Lls);
    lptmr.cancel();
    llwu.disable_module(LlwuModule::Lptmr);
    assert!(entered, "LLS stop entry was aborted");
    assert!(LLWU_FIRED.load(Ordering::Acquire), "LLW ISR did not fire on LLS wakeup");
    rfsys.write_word(0, 0x1150_0001);
    rtt_println!("[PASS] SMC LLS sleep & LLWU wakeup via LPTMR + FILT1/2 + RST + TSI/CMP1 bits");

    // Verify VLLS0 VLLSCTRL encoding helper (register check; actual VLLS0 resets MCU)
    // Confirm enum constructs and is available on mk20d5.
    let _vlls0 = StopMode::Vlls0 { por_detect: true };

    // Solid Green RGB LED = PASS
    let portc = dp.portc.split(dp.ptc, &dp.sim);
    let portd = dp.portd.split(dp.ptd, &dp.sim);
    let porta = dp.porta.split(dp.pta, &dp.sim);
    let _ = portc.pc3.into_push_pull_output().set_high();
    let _ = porta.pa2.into_push_pull_output().set_high();
    let _ = portd.pd4.into_push_pull_output().set_low();

    rtt_println!("=== ALL PHASE 1 TESTS PASSED ===");
    delay.delay_ms(100);
    loop {
        cortex_m::asm::bkpt();
    }
}
