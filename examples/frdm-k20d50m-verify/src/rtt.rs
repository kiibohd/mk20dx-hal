//! Minimal zero-dependency SEGGER RTT channel-0 text logger.
//!
//! Compatible with any `probe-rs` version (avoids defmt wire-version mismatches)
//! while using only 1 KB of static RAM on the 16 KB MK20DX128.

use core::cell::UnsafeCell;
use core::fmt;
use core::ptr;
use core::sync::atomic::{compiler_fence, Ordering};

const BUF_SIZE: usize = 1024;

#[repr(C)]
struct RttChannel {
    name: *const u8,
    buf: *mut u8,
    size: u32,
    write_off: u32,
    read_off: u32,
    flags: u32,
}

#[repr(C)]
struct RttControlBlock {
    id: [u8; 16],
    max_up: i32,
    max_down: i32,
    up: [RttChannel; 1],
}

struct SyncBlock(UnsafeCell<RttControlBlock>);
unsafe impl Sync for SyncBlock {}

struct SyncBuf(UnsafeCell<[u8; BUF_SIZE]>);
unsafe impl Sync for SyncBuf {}

static NAME: &[u8] = b"Terminal\0";
static UP_BUF: SyncBuf = SyncBuf(UnsafeCell::new([0u8; BUF_SIZE]));

#[no_mangle]
static _SEGGER_RTT: SyncBlock = SyncBlock(UnsafeCell::new(RttControlBlock {
    // Written at init so uninitialized RAM cannot false-match before startup.
    id: *b"SEGGER RTT\0\0\0\0\0\0",
    max_up: 1,
    max_down: 0,
    up: [RttChannel {
        name: ptr::null(),
        buf: ptr::null_mut(),
        size: BUF_SIZE as u32,
        write_off: 0,
        read_off: 0,
        flags: 0, // NO_BLOCK_SKIP
    }],
}));

/// Initialize the RTT channel pointers. Call once at startup.
pub fn init() {
    cortex_m::interrupt::free(|_| unsafe {
        let cb = &mut *_SEGGER_RTT.0.get();
        cb.up[0].name = NAME.as_ptr();
        cb.up[0].buf = (*UP_BUF.0.get()).as_mut_ptr();
        cb.up[0].size = BUF_SIZE as u32;
        ptr::write_volatile(&mut cb.up[0].write_off, 0);
        ptr::write_volatile(&mut cb.up[0].read_off, 0);
        ptr::write_volatile(&mut cb.up[0].flags, 0);
        compiler_fence(Ordering::SeqCst);
    });
}

/// Write raw bytes to RTT up-channel 0 (blocking briefly if buffer fills while host drains).
pub fn write_bytes(bytes: &[u8]) {
    cortex_m::interrupt::free(|_| unsafe {
        let cb = &mut *_SEGGER_RTT.0.get();
        let ch = &mut cb.up[0];
        let buf = ch.buf;
        if buf.is_null() {
            return;
        }
        let mut wr = ptr::read_volatile(&ch.write_off) as usize;
        for &b in bytes {
            let next = (wr + 1) % BUF_SIZE;
            // Wait up to a short spin budget for host to drain; avoid hanging if no host attached.
            let mut spins = 0u32;
            while next == ptr::read_volatile(&ch.read_off) as usize && spins < 50_000 {
                spins += 1;
                core::hint::spin_loop();
            }
            if next == ptr::read_volatile(&ch.read_off) as usize {
                // Drop remaining bytes if host isn't draining
                break;
            }
            ptr::write_volatile(buf.add(wr), b);
            wr = next;
        }
        compiler_fence(Ordering::Release);
        ptr::write_volatile(&mut ch.write_off, wr as u32);
    });
}

pub struct RttWriter;

impl fmt::Write for RttWriter {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        write_bytes(s.as_bytes());
        Ok(())
    }
}

#[macro_export]
macro_rules! rtt_println {
    ($($arg:tt)*) => {{
        use core::fmt::Write;
        let _ = writeln!($crate::rtt::RttWriter, $($arg)*);
    }};
}
