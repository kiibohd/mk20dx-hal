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
    ewm::{self, EwmConfig},
    flash::{FlashError, ReadMargin},
    interrupt, pac,
    prelude::*,
    watchdog::{self, WdogConfig},
};

static EWM_IRQ_SEEN: AtomicBool = AtomicBool::new(false);

// Disable the watchdog before RAM init (K20 RM §23.3.2: 256 bus-cycle window).
// Leaves ALLOWUPDATE=1 so main() can reconfigure WDOG into active mode.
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
fn Watchdog() {
    watchdog::on_wdog_interrupt();
    ewm::on_ewm_interrupt();
    EWM_IRQ_SEEN.store(true, Ordering::Release);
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
    rtt_println!("=== FRDM-K20D50M (mk20d5) Phase 2 Verification ===");

    let dp = pac::Peripherals::take().unwrap();
    let cp = cortex_m::Peripherals::take().unwrap();

    // Freeze at 48 MHz from 8 MHz FRDM crystal
    let clocks = dp.mcg.constrain().freeze_with_osc(
        ClockSpeed::Mhz48,
        OscConfig::frdm_8mhz(),
        dp.osc0,
        &dp.sim,
    );
    let mut delay = Delay::new(cp.SYST, &clocks);

    // =========================================================================
    // 1. FTFL: Flash::verify_erased_sector + Read Once IFR + FlexNVM DataFlash
    // =========================================================================
    let mut parts = dp.ftfl.split();

    // 1a. Read Once IFR (0..=15, strictly read-only)
    let mut non_ff = 0u32;
    for idx in 0..=15u8 {
        let rec = parts.flash.read_once(idx).expect("read_once failed");
        if rec != [0xFF; 4] {
            non_ff += 1;
        }
        if idx == 0 || idx == 15 {
            rtt_println!(
                "IFR ReadOnce[{:2}] = {:02X} {:02X} {:02X} {:02X}",
                idx,
                rec[0],
                rec[1],
                rec[2],
                rec[3]
            );
        }
    }
    assert_eq!(parts.flash.read_once(16), Err(FlashError::OutOfBounds));
    rtt_println!("PASS: Flash::read_once(0..=15) (non-0xFF records={})", non_ff);

    // 1b. Program Flash verify_erased_sector (upper 1 KB sector at 0x1F800 = 126 KB)
    let pflash_addr = 0x1F800u32;
    parts.flash.erase_sector(pflash_addr).unwrap();
    assert_eq!(
        parts
            .flash
            .verify_erased_sector(pflash_addr, ReadMargin::Normal),
        Ok(true)
    );
    assert_eq!(
        parts
            .flash
            .verify_erased_sector(pflash_addr, ReadMargin::User),
        Ok(true)
    );
    let pflash_pat = [0x12u8, 0x34, 0x56, 0x78];
    parts.flash.program_longword(pflash_addr, &pflash_pat).unwrap();
    assert_eq!(
        parts
            .flash
            .verify_erased_sector(pflash_addr, ReadMargin::Normal),
        Ok(false)
    );
    let mut pflash_rb = [0u8; 4];
    parts.flash.read(pflash_addr, &mut pflash_rb).unwrap();
    assert_eq!(pflash_rb, pflash_pat);
    parts.flash.erase_sector(pflash_addr).unwrap();
    assert_eq!(
        parts
            .flash
            .verify_erased_sector(pflash_addr, ReadMargin::Normal),
        Ok(true)
    );
    rtt_println!("PASS: Flash::verify_erased_sector (Normal & User margin)");

    // 1c. FlexNVM DataFlash (0x1000_0000, 1 KB sectors)
    let df_size = parts.data_flash.size_bytes();
    rtt_println!(
        "DataFlash capacity: {} bytes (trait capacity={})",
        df_size,
        ReadNorFlash::capacity(&parts.data_flash)
    );
    assert_eq!(df_size as usize, ReadNorFlash::capacity(&parts.data_flash));
    assert!(df_size >= 8192, "Expected at least 8 KB DataFlash on FRDM");
    assert!(!parts.data_flash.is_protected(df_size - 2048));
    assert!(parts.data_flash.is_protected(df_size));

    let s0 = df_size - 2048; // e.g. 0x7800 (30 KB)
    let s1 = df_size - 1024; // e.g. 0x7C00 (31 KB)

    // Erase both sectors and verify with Read 1s Section
    parts.data_flash.erase(s0, s0 + 2048).unwrap();
    assert_eq!(
        parts.data_flash.verify_erased_sector(s0, ReadMargin::Normal),
        Ok(true)
    );
    assert_eq!(
        parts.data_flash.verify_erased_sector(s0, ReadMargin::User),
        Ok(true)
    );
    assert_eq!(
        parts.data_flash.verify_erased_sector(s1, ReadMargin::Normal),
        Ok(true)
    );

    // Program distinct 16-byte patterns into s0 and s1
    let pat0: [u8; 16] = [
        0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF, 0xCA, 0xFE, 0xBA,
        0xBE,
    ];
    let pat1: [u8; 16] = [
        0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xF0,
        0x0F,
    ];
    parts.data_flash.write(s0, &pat0).unwrap();
    parts.data_flash.write(s1, &pat1).unwrap();

    assert_eq!(
        parts.data_flash.verify_erased_sector(s0, ReadMargin::Normal),
        Ok(false)
    );

    let mut rb0 = [0u8; 16];
    let mut rb1 = [0u8; 16];
    parts.data_flash.read(s0, &mut rb0).unwrap();
    parts.data_flash.read(s1, &mut rb1).unwrap();
    assert_eq!(rb0, pat0, "DataFlash s0 readback mismatch");
    assert_eq!(rb1, pat1, "DataFlash s1 readback mismatch");

    // Erase ONLY s0; verify s0 erased and s1 completely intact (1 KB sector isolation)
    parts.data_flash.erase_sector(s0).unwrap();
    assert_eq!(
        parts.data_flash.verify_erased_sector(s0, ReadMargin::Normal),
        Ok(true)
    );
    parts.data_flash.read(s1, &mut rb1).unwrap();
    assert_eq!(rb1, pat1, "DataFlash s1 corrupted by s0 erase!");

    // Test embassy-flash async NorFlash / ReadNorFlash on DataFlash
    embassy_futures::block_on(async {
        use embedded_storage_async::nor_flash::{NorFlash as AsyncNor, ReadNorFlash as AsyncRead};
        let async_pat = [0xA5u8, 0x5A, 0xC3, 0x3C, 0x77, 0x88, 0x99, 0xAA];
        AsyncNor::erase(&mut parts.data_flash, s0, s0 + 1024)
            .await
            .unwrap();
        AsyncNor::write(&mut parts.data_flash, s0, &async_pat)
            .await
            .unwrap();
        let mut async_rb = [0u8; 8];
        AsyncRead::read(&mut parts.data_flash, s0, &mut async_rb)
            .await
            .unwrap();
        assert_eq!(async_rb, async_pat);
        AsyncNor::erase(&mut parts.data_flash, s0, s0 + 2048)
            .await
            .unwrap();
    });
    rtt_println!(
        "PASS: DataFlash (32 KB, 1 KB sector isolation, verify_erased_sector, embassy-flash async)"
    );

    // =========================================================================
    // 2. Active Watchdog (WDOG): configure, count, feed, window mode, disable
    // =========================================================================
    let mut wdog = dp.wdog.configure(WdogConfig {
        debug_enable: true,
        ..WdogConfig::lpo_ms(500)
    });
    assert!(wdog.is_enabled());
    assert!(!wdog.interrupt_pending());

    // Wait 30 ms and verify LPO (~1 kHz) timer advances
    delay.delay_ms(30);
    let t1 = wdog.timer_value();
    delay.delay_ms(30);
    let t2 = wdog.timer_value();
    rtt_println!(
        "WDOG active: t1={} t2={} rstcnt={}",
        t1,
        t2,
        wdog.reset_count()
    );
    assert!(t1 >= 15 && t1 < 120, "WDOG t1 out of range: {}", t1);
    assert!(t2 > t1 + 10, "WDOG did not advance: t1={} t2={}", t1, t2);

    // Feed and wait ~3 ms for LPO domain sync; verify timer restarted
    wdog.feed();
    delay.delay_ms(3);
    let t3 = wdog.timer_value();
    rtt_println!("WDOG after feed: t3={}", t3);
    assert!(t3 < t1, "WDOG feed did not reset timer: t3={} t1={}", t3, t1);

    // Reconfigure into windowed mode [10..600) LPO ticks
    wdog.reconfigure(WdogConfig {
        window_ticks: Some(10),
        debug_enable: true,
        ..WdogConfig::lpo_ms(600)
    });
    delay.delay_ms(25);
    let tw1 = wdog.timer_value();
    assert!(tw1 >= 10, "WDOG windowed timer too low: {}", tw1);
    wdog.feed();
    delay.delay_ms(3);
    let tw2 = wdog.timer_value();
    rtt_println!("WDOG windowed feed: before={} after={}", tw1, tw2);
    assert!(tw2 < tw1);

    // Cleanly disable WDOG
    wdog.disable();
    let wdog_still_en = unsafe { (*pac::Wdog::PTR).stctrlh().read().wdogen().is_enabled() };
    assert!(!wdog_still_en, "WDOG failed to disable");
    rtt_println!("PASS: Active Watchdog (configure, count, feed, windowed reconfigure, disable)");

    // =========================================================================
    // 3. External Watchdog Monitor (EWM): configure, window feed, timeout IRQ
    // =========================================================================
    unsafe {
        NVIC::unmask(interrupt::Watchdog);
    }

    // Configure write-once EWM with window [5, 50) LPO ticks (~5..50 ms)
    let mut ewm = dp
        .ewm
        .configure(EwmConfig::window_ms(5, 50), &dp.sim);
    assert!(ewm.is_enabled());
    assert_eq!(ewm.window(), (5, 50));
    assert!(!ewm.interrupt_enabled());

    // Service EWM twice inside the valid [5, 50) ms window
    delay.delay_ms(20);
    ewm.feed();
    delay.delay_ms(20);
    ewm.feed();
    assert!(!EWM_IRQ_SEEN.load(Ordering::Acquire));

    // Toggle interrupt_enabled check
    ewm.set_interrupt_enabled(true);
    assert!(ewm.interrupt_enabled());
    ewm.set_interrupt_enabled(false);
    assert!(!ewm.interrupt_enabled());

    // Now intentionally let EWM expire (~50 ms) and verify async wait_interrupt()
    // wakes via the shared Watchdog NVIC vector + ewm::on_ewm_interrupt()!
    rtt_println!("EWM waiting for ~50 ms timeout interrupt (async wait_interrupt)...");
    embassy_futures::block_on(ewm.wait_interrupt());
    assert!(EWM_IRQ_SEEN.load(Ordering::Acquire));
    assert!(
        !ewm.interrupt_enabled(),
        "on_ewm_interrupt should clear INTEN"
    );
    rtt_println!("PASS: EWM (configure, windowed feed, timeout Watchdog IRQ & async wait_interrupt)");

    rtt_println!("=== ALL PHASE 2 CHECKS PASSED ===");
    delay.delay_ms(250);
    loop {
        cortex_m::asm::bkpt();
    }
}
