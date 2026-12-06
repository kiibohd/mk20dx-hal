//! Full-duplex async serial with continuous receive DMA and staged transmit DMA.

use super::{regs, sealed, Error, Serial};
use crate::dma::{AsyncDmaTx, DmaChannel, DmaError, TransferConfig, TransferSize};
use core::{marker::PhantomData, ptr::NonNull};
use embassy_time::Timer;
use embedded_io_async::{ErrorKind, ErrorType, Read, Write};

const RX_CAPACITY: usize = 1024;

/// Aligned, DMA-accessible receive ring. Allocate in static RAM.
#[repr(C, align(1024))]
pub struct RxDmaBuffer([u8; RX_CAPACITY]);

impl RxDmaBuffer {
    /// Construct an empty receive ring.
    pub const fn new() -> Self {
        Self([0; RX_CAPACITY])
    }
}

impl Default for RxDmaBuffer {
    fn default() -> Self {
        Self::new()
    }
}

/// Error from a DMA UART stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DmaSerialError {
    /// UART line error or receive overflow.
    Uart(Error),
    /// DMA transfer failure.
    Dma(DmaError),
}

impl core::fmt::Display for DmaSerialError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Uart(error) => error.fmt(f),
            Self::Dma(error) => write!(f, "UART DMA error: {error:?}"),
        }
    }
}

impl core::error::Error for DmaSerialError {}

impl embedded_io::Error for DmaSerialError {
    fn kind(&self) -> ErrorKind {
        ErrorKind::Other
    }
}

/// Full-duplex DMA UART implementing Embassy's async byte-stream traits.
///
/// The receiver runs continuously, including between read calls. Reads check
/// for partial frames every 100 microseconds using the firmware's Embassy
/// clock. Service the DMA RX interrupt at least once per ring revolution so
/// the driver can detect unread bytes overwritten by the hardware.
pub struct DmaSerial<UART: sealed::UartInstance, const RX: u8, const TX: u8> {
    serial: Serial<UART>,
    rx: DmaChannel<RX>,
    tx: AsyncDmaTx<TX>,
    ring: NonNull<u8>,
    consumed: u32,
    _ring: PhantomData<&'static mut RxDmaBuffer>,
}

// SAFETY: The ring is exclusive static RAM. Access to UART and DMA is via
// the owned peripheral tokens and the HAL's shared interrupt handlers.
unsafe impl<UART: sealed::UartInstance + Send, const RX: u8, const TX: u8> Send
    for DmaSerial<UART, RX, TX>
{
}

impl<UART: sealed::UartInstance> Serial<UART> {
    /// Start continuous DMA reception and attach a DMA transmit channel.
    ///
    /// Use separate channels for RX and TX. Allocate both buffers in static
    /// RAM. Bind and unmask the two DMA completion vectors, `DMA_Error`,
    /// and the UART RX/TX vector through the corresponding HAL handlers.
    /// The application must also initialize an Embassy time driver.
    pub fn with_dma<const RX: u8, const TX: u8>(
        mut self,
        rx: DmaChannel<RX>,
        tx: DmaChannel<TX>,
        rx_buffer: &'static mut RxDmaBuffer,
        tx_buffer: &'static mut [u8],
    ) -> DmaSerial<UART, RX, TX> {
        self.disable_dma_requests();
        let mut dma = DmaSerial {
            serial: self,
            rx,
            tx: AsyncDmaTx::new(tx, tx_buffer),
            ring: NonNull::from(rx_buffer).cast(),
            consumed: 0,
            _ring: PhantomData,
        };
        dma.start_rx();
        dma
    }
}

impl<UART: sealed::UartInstance, const RX: u8, const TX: u8> DmaSerial<UART, RX, TX> {
    fn start_rx(&mut self) {
        let uart = regs::<UART>();
        uart.c2().modify(|_, w| w.rie().disabled());
        self.rx.quiesce();
        let _ = uart.s1().read();
        if uart.s1().read().rdrf().is_full() {
            let _ = uart.d().read();
        }
        uart.cfifo().write(|w| w.rxflush().flush());
        self.rx.reset_completion_count();
        self.consumed = 0;
        // SAFETY: The dedicated static ring stays valid and aligned. The
        // modulo destination confines writes to the ring. Position is read
        // from the DMA descriptor before copying completed bytes.
        unsafe {
            self.rx.configure(&TransferConfig {
                source_addr: Serial::<UART>::data_dma_addr(),
                dest_addr: self.ring.as_ptr() as u32,
                source_size: TransferSize::Bits8,
                dest_size: TransferSize::Bits8,
                source_offset: 0,
                dest_offset: 1,
                minor_loop_bytes: 1,
                major_loop_count: RX_CAPACITY as u16,
                source_last_adjust: 0,
                dest_last_adjust: 0,
                dest_modulo: RX_CAPACITY.trailing_zeros() as u8,
                auto_disable: false,
            });
        }
        self.rx.set_source(UART::dma_source_rx());
        self.rx.enable_interrupt();
        self.rx.enable_error_interrupt();
        self.rx.enable_request();
        uart.c5().modify(|_, w| w.rdmas().dma());
        uart.c2().modify(|_, w| w.rie().enabled());
    }

    fn produced(&self) -> u32 {
        self.rx
            .circular_write_count(self.ring.as_ptr() as u32, RX_CAPACITY as u32)
    }

    fn stop_tx(&mut self) {
        let uart = regs::<UART>();
        uart.c2().modify(|_, w| w.tie().disabled());
        uart.c5().modify(|_, w| w.tdmas().interrupt());
        self.tx.channel.quiesce();
    }
}

impl<UART: sealed::UartInstance, const RX: u8, const TX: u8> Drop for DmaSerial<UART, RX, TX> {
    fn drop(&mut self) {
        self.stop_tx();
        self.serial.disable_dma_requests();
        self.rx.quiesce();
    }
}

impl<UART: sealed::UartInstance, const RX: u8, const TX: u8> ErrorType for DmaSerial<UART, RX, TX> {
    type Error = DmaSerialError;
}

impl<UART: sealed::UartInstance, const RX: u8, const TX: u8> Read for DmaSerial<UART, RX, TX> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        loop {
            if self.rx.has_error() {
                let err = self.rx.error_status().unwrap_or(DmaError::Cancelled);
                self.start_rx();
                return Err(DmaSerialError::Dma(err));
            }
            if let Some(err) = super::rx_error::<UART>() {
                self.start_rx();
                return Err(DmaSerialError::Uart(err));
            }
            let head = self.produced();
            let available = head.wrapping_sub(self.consumed) as usize;
            if available > RX_CAPACITY {
                self.consumed = head;
                return Err(DmaSerialError::Uart(Error::Overrun));
            }
            let count = available.min(buf.len());
            if count == 0 {
                Timer::after_micros(100).await;
                continue;
            }

            core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::Acquire);
            for (i, out) in buf[..count].iter_mut().enumerate() {
                let index = (self.consumed as usize).wrapping_add(i) & (RX_CAPACITY - 1);
                // SAFETY: index is in the static ring. Volatile reads
                // observe DMA writes without creating a shared reference.
                *out = unsafe { self.ring.as_ptr().add(index).read_volatile() };
            }
            let new_head = self.produced();
            if new_head.wrapping_sub(self.consumed) > RX_CAPACITY as u32 {
                self.consumed = new_head;
                return Err(DmaSerialError::Uart(Error::Overrun));
            }
            self.consumed = self.consumed.wrapping_add(count as u32);
            return Ok(count);
        }
    }
}

struct TxGuard<'a, UART: sealed::UartInstance, const RX: u8, const TX: u8>(
    &'a mut DmaSerial<UART, RX, TX>,
);

impl<UART: sealed::UartInstance, const RX: u8, const TX: u8> Drop for TxGuard<'_, UART, RX, TX> {
    fn drop(&mut self) {
        self.0.stop_tx();
    }
}

impl<UART: sealed::UartInstance, const RX: u8, const TX: u8> Write for DmaSerial<UART, RX, TX> {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        self.stop_tx();
        let transfer = TxGuard(self);
        let count =
            transfer
                .0
                .tx
                .stage(buf, Serial::<UART>::data_dma_addr(), UART::dma_source_tx());
        let uart = regs::<UART>();
        transfer.0.tx.channel.enable_error_interrupt();
        uart.c5().modify(|_, w| w.tdmas().dma());
        uart.c2().modify(|_, w| w.tie().enabled());
        transfer
            .0
            .tx
            .channel
            .wait_complete()
            .await
            .map_err(DmaSerialError::Dma)?;
        Ok(count)
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        Write::flush(&mut self.serial)
            .await
            .map_err(DmaSerialError::Uart)
    }
}
