//! Embassy global time driver using PIT0 as the clock and PIT1 as the alarm.
//!
//! Bind the PIT0 and PIT1 vectors to [`on_pit0_interrupt`] and
//! [`on_pit1_interrupt`] in this module. Initialize the driver before starting
//! executor tasks. PIT2 and PIT3 remain available for application timers.

use super::{regs, PitChannel};
use crate::pac::Interrupt;
use core::{cell::RefCell, task::Waker};
use cortex_m::{interrupt, peripheral::NVIC};
use embassy_time_driver::Driver;
use embassy_time_queue_utils::Queue;

struct State {
    cycles_per_tick: u32,
    wraps: u32,
    queue: Queue,
}

impl State {
    const fn new() -> Self {
        Self {
            cycles_per_tick: 0,
            wraps: 0,
            queue: Queue::new(),
        }
    }

    fn now(&self) -> u64 {
        if self.cycles_per_tick == 0 {
            return 0;
        }

        let pit = regs();
        loop {
            let before = pit.tflg(0).read().tif().is_1();
            let low = !pit.cval(0).read().bits();
            let after = pit.tflg(0).read().tif().is_1();
            if before == after {
                let high = u64::from(self.wraps) + u64::from(after);
                return ((high << 32) | u64::from(low)) / u64::from(self.cycles_per_tick);
            }
        }
    }

    fn update_alarm(&mut self) {
        let pit = regs();
        loop {
            pit.tctrl(1).write(|w| w);
            pit.tflg(1).write(|w| w.tif()._1());
            let now = self.now();
            let next = self.queue.next_expiration(now);
            if next == u64::MAX {
                return;
            }
            let cycles = (next - now).saturating_mul(u64::from(self.cycles_per_tick));
            let load = (cycles - 1).min(u64::from(u32::MAX)) as u32;
            // SAFETY: LDVAL accepts all 32-bit values.
            pit.ldval(1).write(|w| unsafe { w.tsv().bits(load) });
            pit.tctrl(1).write(|w| w.ten()._1().tie()._1());
            if self.now() < next {
                return;
            }
        }
    }
}

struct TimeDriver(interrupt::Mutex<RefCell<State>>);

embassy_time_driver::time_driver_impl!(static DRIVER: TimeDriver =
    TimeDriver(interrupt::Mutex::new(RefCell::new(State::new()))));

impl Driver for TimeDriver {
    fn now(&self) -> u64 {
        interrupt::free(|cs| self.0.borrow(cs).borrow().now())
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        interrupt::free(|cs| {
            let mut state = self.0.borrow(cs).borrow_mut();
            if state.queue.schedule_wake(at, waker) && state.cycles_per_tick != 0 {
                state.update_alarm();
            }
        });
    }
}

/// Start the 1 MHz Embassy clock and unmask the PIT0 and PIT1 vectors.
///
/// # Safety
///
/// Install the two handlers from this module before calling this function.
/// Keep PIT clocked while Embassy timers are in use.
pub unsafe fn init(mut clock: PitChannel<0>, mut alarm: PitChannel<1>) {
    interrupt::free(|cs| {
        let mut state = DRIVER.0.borrow(cs).borrow_mut();
        clock.disable_interrupt();
        alarm.cancel();
        alarm.disable_interrupt();
        alarm.clear_interrupt();
        clock.start_ticks(u32::MAX);
        // CVAL is loaded on a bus cycle after TEN is set.
        while clock.current() == 0 {}
        clock.enable_interrupt();

        state.cycles_per_tick = clock.bus_clk / 1_000_000;
        state.update_alarm();
        NVIC::unpend(Interrupt::PIT0);
        NVIC::unpend(Interrupt::PIT1);
        // SAFETY: The caller installed the vectors and these channels are ours.
        unsafe {
            NVIC::unmask(Interrupt::PIT0);
            NVIC::unmask(Interrupt::PIT1);
        }
    });
}

/// Service the PIT0 counter rollover.
pub fn on_pit0_interrupt() {
    interrupt::free(|cs| {
        let mut state = DRIVER.0.borrow(cs).borrow_mut();
        let pit = regs();
        if state.cycles_per_tick != 0 && pit.tflg(0).read().tif().is_1() {
            pit.tflg(0).write(|w| w.tif()._1());
            state.wraps = state.wraps.wrapping_add(1);
        }
    });
}

/// Service the PIT1 alarm and wake all expired timers.
pub fn on_pit1_interrupt() {
    interrupt::free(|cs| {
        let mut state = DRIVER.0.borrow(cs).borrow_mut();
        if state.cycles_per_tick != 0 && regs().tflg(1).read().tif().is_1() {
            state.update_alarm();
        }
    });
}
