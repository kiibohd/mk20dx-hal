#![no_std]
#![no_main]

mod rtt;

use core::panic::PanicInfo;
use embassy_futures::block_on;
use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};
use embedded_storage_async::nor_flash::{
    NorFlash as AsyncNorFlash, ReadNorFlash as AsyncReadNorFlash,
};
use mk20dx_hal::{
    clocks::Clocks,
    crc_module::CrcConfig,
    delay::Delay,
    flash::{self, FlashError},
    lptmr::LptmrClock,
    pac,
    power::{PowerMode, SmcExt},
    prelude::*,
};
#[cfg(all(feature = "clock-fei48", not(feature = "clock-50mhz")))]
use mk20dx_hal::clocks::FeiSpeed;
#[cfg(any(feature = "clock-50mhz", not(feature = "clock-fei48")))]
use mk20dx_hal::clocks::{ClockSpeed, OscConfig};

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

#[panic_handler]
fn panic(info: &PanicInfo<'_>) -> ! {
    rtt_println!("PANIC: {}", info);
    // Give host RTT poller time to drain panic text before halting.
    cortex_m::asm::delay(2_000_000);
    loop {
        cortex_m::asm::bkpt();
    }
}

fn check_clocks_with_pit(
    label: &str,
    clocks: &Clocks,
    delay: &mut Delay,
    pit0: &mut mk20dx_hal::timer::PitChannel<0>,
    lptmr: &mut mk20dx_hal::lptmr::Lptmr,
) {
    // 1. Measure 10 ms via SysTick Delay using PIT0 (checks core_clk:bus_clk divider ratio).
    // Delay truncates cycles_per_us = core_clk / 1_000_000, so match its exact cycle count.
    let cycles_per_us = clocks.core_clk().to_raw() / 1_000_000;
    let expected_ticks =
        (cycles_per_us as u64 * 10_000 * clocks.bus_clk().to_raw() as u64
            / clocks.core_clk().to_raw() as u64) as u32;
    pit0.start_ticks(0xFFFF_FFFF);
    let start = pit0.current();
    delay.delay_ms(10);
    let end = pit0.current();
    pit0.cancel();
    let elapsed = start.wrapping_sub(end);

    let diff = elapsed.abs_diff(expected_ticks);
    let tol = expected_ticks / 100;

    // 2. Measure 20 ms of independent 1 kHz LPO clock with PIT0 to prove real wall-clock MHz.
    let expected_lpo_ticks = clocks.bus_clk().to_raw() / 50; // 20 ms
    pit0.start_ticks(0xFFFF_FFFF);
    lptmr.start(20, LptmrClock::Lpo1kHz);
    let lpo_start = pit0.current();
    while lptmr.wait().is_err() {}
    let lpo_end = pit0.current();
    lptmr.cancel();
    pit0.cancel();
    let lpo_elapsed = lpo_start.wrapping_sub(lpo_end);
    // LPO 1 kHz has +/-10% datasheet tolerance (+1 tick quantization = +/-15%).
    let lpo_tol = expected_lpo_ticks * 15 / 100;

    rtt_println!(
        "  [{}] core={} Hz bus={} Hz flash={} Hz pll={} | SysTick/PIT={} (exp={}, diff={}) | LPO20ms/PIT={} (exp={})",
        label,
        clocks.core_clk().to_raw(),
        clocks.bus_clk().to_raw(),
        clocks.flash_clk().to_raw(),
        clocks.is_pll(),
        elapsed,
        expected_ticks,
        diff,
        lpo_elapsed,
        expected_lpo_ticks,
    );
    assert!(
        diff <= tol,
        "PIT/SysTick mismatch for {}: got {}, expected {}",
        label,
        elapsed,
        expected_ticks
    );
    assert!(
        lpo_elapsed.abs_diff(expected_lpo_ticks) <= lpo_tol,
        "LPO/PIT wall-clock mismatch for {}: got {}, expected {}",
        label,
        lpo_elapsed,
        expected_lpo_ticks
    );
}

#[cortex_m_rt::entry]
fn main() -> ! {
    rtt::init();
    rtt_println!("=== FRDM-K20D50M (mk20d5) Phase 0 Verification ===");

    let dp = pac::Peripherals::take().unwrap();
    let cp = cortex_m::Peripherals::take().unwrap();

    // Consume WDOG (already disabled in __pre_init).
    dp.wdog.disable();

    // Verify SIM_SDID
    let sdid = dp.sim.sdid().read().bits();
    rtt_println!("SIM_SDID = 0x{:08X}", sdid);

    // --- 1. Clock Configuration (8 MHz FRDM crystal or FEI) ---
    #[cfg(feature = "clock-50mhz")]
    let (mode_name, clocks) = (
        "PEE 50 MHz (8 MHz XTAL)",
        dp.mcg
            .constrain()
            .freeze_with_osc(ClockSpeed::Mhz50, OscConfig::frdm_8mhz(), dp.osc0, &dp.sim),
    );

    #[cfg(all(feature = "clock-fei48", not(feature = "clock-50mhz")))]
    let (mode_name, clocks) = (
        "FEI ~48 MHz (internal)",
        dp.mcg.constrain().freeze_fei(FeiSpeed::Mhz48, &dp.sim),
    );

    #[cfg(all(not(feature = "clock-50mhz"), not(feature = "clock-fei48")))]
    let (mode_name, clocks) = (
        "PEE 48 MHz (8 MHz XTAL)",
        dp.mcg
            .constrain()
            .freeze_with_osc(ClockSpeed::Mhz48, OscConfig::frdm_8mhz(), dp.osc0, &dp.sim),
    );

    let mut delay = Delay::new(cp.SYST, &clocks);
    let mut pit = dp.pit.split(&dp.sim, &clocks);
    let mut lptmr = dp.lptmr0.lptmr(&dp.sim);
    check_clocks_with_pit(mode_name, &clocks, &mut delay, &mut pit.ch0, &mut lptmr);
    rtt_println!("[PASS] Clock init & PIT/SysTick/LPO crosscheck ({})", mode_name);

    // --- 2. VLPR (BLPI) 2 MHz core limit on mk20d5 ---
    let mut power = dp.smc.power_control(&dp.sim);
    power.allow_vlp();

    let (blpi_clocks, saved_clocks) = clocks.enter_blpi(&dp.sim);
    assert_eq!(blpi_clocks.core_clk().to_raw(), 2_000_000);
    assert_eq!(blpi_clocks.bus_clk().to_raw(), 1_000_000);
    assert_eq!(blpi_clocks.flash_clk().to_raw(), 1_000_000);
    let clkdiv1_vlpr = dp.sim.clkdiv1().read().bits();
    let fcrdiv_vlpr = unsafe { (&*pac::Mcg::PTR).sc().read().fcrdiv().bits() };
    assert_eq!(fcrdiv_vlpr, 0, "FCRDIV should be 0 (/1 -> 4 MHz Fast IRC)");
    assert!(power.enter_vlpr(), "SMC failed to enter VLPR mode");
    assert_eq!(power.current_mode(), PowerMode::Vlpr);
    power.exit_vlpr();
    assert_eq!(power.current_mode(), PowerMode::Run);
    let clocks = Clocks::exit_blpi(blpi_clocks, saved_clocks, &dp.sim);
    check_clocks_with_pit("post-VLPR restore", &clocks, &mut delay, &mut pit.ch0, &mut lptmr);
    rtt_println!(
        "[PASS] VLPR 2 MHz core / 1 MHz bus / 1 MHz flash (CLKDIV1=0x{:08X}, FCRDIV={})",
        clkdiv1_vlpr,
        fcrdiv_vlpr
    );

    // --- 3. Flash 1 KB sector size proof on mk20d5 ---
    let (mut flash, _eeprom) = dp.ftfl.flash();
    assert_eq!(flash::SECTOR_SIZE, 1024);
    assert_eq!(flash::SAFETY_FLOOR, 0x800);
    assert_eq!(ReadNorFlash::capacity(&flash), 128 * 1024);
    assert_eq!(<flash::Flash as NorFlash>::ERASE_SIZE, 1024);
    assert_eq!(<flash::Flash as AsyncNorFlash>::ERASE_SIZE, 1024);

    // Safety floor must protect sector 0 (0x000) and sector 1 (0x400 flash config).
    assert_eq!(flash.erase_sector(0x000), Err(FlashError::Protected));
    assert_eq!(flash.erase_sector(0x400), Err(FlashError::Protected));

    // Prove 1 KB granularity using last two sectors of 128 KB flash:
    // Sector 126: 0x1F800..0x1FBFF, Sector 127: 0x1FC00..0x1FFFF
    let sec126 = 0x1F800u32;
    let sec127 = 0x1FC00u32;
    NorFlash::erase(&mut flash, sec126, sec126 + 2048).expect("erase 2x 1KB sectors");
    NorFlash::write(&mut flash, sec126, &[0xDE, 0xAD, 0xBE, 0xEF]).expect("write sec126");
    NorFlash::write(&mut flash, sec127, &[0xCA, 0xFE, 0xBA, 0xBE]).expect("write sec127");

    let mut buf126 = [0u8; 4];
    let mut buf127 = [0u8; 4];
    ReadNorFlash::read(&mut flash, sec126, &mut buf126).unwrap();
    ReadNorFlash::read(&mut flash, sec127, &mut buf127).unwrap();
    assert_eq!(buf126, [0xDE, 0xAD, 0xBE, 0xEF]);
    assert_eq!(buf127, [0xCA, 0xFE, 0xBA, 0xBE]);

    // Erase ONLY sector 127 (1 KB) and prove sector 126 is untouched!
    NorFlash::erase(&mut flash, sec127, sec127 + 1024).expect("erase sec127 (1KB)");
    ReadNorFlash::read(&mut flash, sec126, &mut buf126).unwrap();
    ReadNorFlash::read(&mut flash, sec127, &mut buf127).unwrap();
    assert_eq!(
        buf126,
        [0xDE, 0xAD, 0xBE, 0xEF],
        "sector 126 must survive erasing sector 127"
    );
    assert_eq!(buf127, [0xFF, 0xFF, 0xFF, 0xFF], "sector 127 must be erased");

    // Verify embassy-flash async NorFlash traits on sector 127
    block_on(async {
        AsyncNorFlash::write(&mut flash, sec127, &[0x12, 0x34, 0x56, 0x78])
            .await
            .expect("async flash write");
        let mut abuf = [0u8; 4];
        AsyncReadNorFlash::read(&mut flash, sec127, &mut abuf)
            .await
            .expect("async flash read");
        assert_eq!(abuf, [0x12, 0x34, 0x56, 0x78]);
        AsyncNorFlash::erase(&mut flash, sec126, sec126 + 2048)
            .await
            .expect("async cleanup erase");
    });
    rtt_println!("[PASS] Flash 1 KB sector erase/program/verify + embassy-flash async traits");

    // --- 4. Baseline DMA (4-channel mk20d5 eDMA memcpy) ---
    let mut dma = dp.dma.split(dp.dmamux, &dp.sim);
    let src: [u8; 16] = [
        0x10, 0x21, 0x32, 0x43, 0x54, 0x65, 0x76, 0x87, 0x98, 0xA9, 0xBA, 0xCB, 0xDC, 0xED, 0xFE,
        0x0F,
    ];
    let mut dst = [0u8; 16];
    unsafe {
        dma.ch0.configure_memcpy(src.as_ptr(), dst.as_mut_ptr(), 16);
    }
    dma.ch0.start();
    while !dma.ch0.is_complete() {}
    dma.ch0.clear_done();
    assert_eq!(src, dst);
    rtt_println!("[PASS] eDMA ch0 memcpy (16 bytes)");

    // --- 5. Baseline Hardware CRC-32 ---
    let mut crc = dp.crc.crc_engine(&dp.sim);
    crc.configure(CrcConfig::crc32());
    crc.feed(b"123456789");
    let c32 = crc.result();
    assert_eq!(c32, 0xCBF4_3926);
    rtt_println!("[PASS] CRC-32 = 0x{:08X}", c32);

    // --- 6. Baseline GPIO: FRDM-K20D50M RGB LED (active-low: PTC3=R, PTD4=G, PTA2=B) ---
    let porta = dp.porta.split(dp.pta, &dp.sim);
    let portc = dp.portc.split(dp.ptc, &dp.sim);
    let portd = dp.portd.split(dp.ptd, &dp.sim);
    let mut led_r = portc.pc3.into_push_pull_output();
    let mut led_g = portd.pd4.into_push_pull_output();
    let mut led_b = porta.pa2.into_push_pull_output();
    // All off (active-low)
    let _ = led_r.set_high();
    let _ = led_g.set_high();
    let _ = led_b.set_high();
    // Quick R -> G -> B flash, then solid Green for PASS
    let _ = led_r.set_low();
    delay.delay_ms(50);
    let _ = led_r.set_high();
    let _ = led_b.set_low();
    delay.delay_ms(50);
    let _ = led_b.set_high();
    let _ = led_g.set_low();
    rtt_println!("[PASS] GPIO FRDM RGB LED sequence (Green = PASS)");

    rtt_println!("=== ALL PHASE 0 TESTS PASSED ({}) ===", mode_name);
    // Allow RTT buffer to drain cleanly to probe-rs before halting.
    delay.delay_ms(100);
    loop {
        cortex_m::asm::bkpt();
    }
}
