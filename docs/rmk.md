# MK20DX peripherals for Kiibohd RMK

Use the `embassy/rmk` branch to build with all of the peripheral changes.

```toml
[dependencies]
mk20dx-hal = { git = "https://github.com/kiibohd/mk20dx-hal", branch = "embassy/rmk", features = ["rt", "critical-section", "async", "embassy-time", "embassy-usb", "embassy-flash", "embassy-uart-dma"] }
cortex-m = { version = "0.7", features = ["critical-section-single-core"] }
```

When using an RMK checkout that patches Embassy, apply its Embassy patches in
the firmware's root manifest so RMK and the HAL share the same driver traits
and time-driver symbols. Initialize the 1 MHz global clock with
`timer::embassy::init(pit.ch0, pit.ch1)` before starting Embassy tasks. PIT2
and PIT3 remain available for board use.

| Peripheral | Branch | Integration |
| --- | --- | --- |
| USB0 | `embassy/usb` | Pass `usb::embassy::Driver` to RMK's USB transport. Use a 64-byte control endpoint and keep the default endpoint count for composite USB. |
| PIT | `embassy/time` | Bind `PIT0` and `PIT1` to the handlers in `timer::embassy`. |
| GPIO | `embassy/gpio` | Configure the matrix pins, then call `.erase()` to put pins from different ports in one array. Bind and unmask every input port vector used by `async_matrix`. |
| FTFL | `embassy/flash` | Pass `Flash` to RMK storage. Reserve the sectors in the board linker script and set the RMK storage address to the reserved region. |
| I2C | `embassy/i2c` | Bind and unmask `I2C0` and `I2C1` for async I2C. Attach a TX DMA channel to each bus that needs DMA. |
| UART | `embassy/uart` | Pass `uart::DmaSerial` to RMK's wired split driver. Bind and unmask the UART RX/TX vector and both channel vectors. |
| eDMA | `embassy/dma` | Dispatch each reserved channel vector to `dma::on_dma_interrupt(channel)`. Bind and unmask `DMA_Error` with `dma::on_dma_error_interrupt()`. |

Bind `USB0` to `usb::embassy::on_interrupt()` before constructing the USB
driver. The driver handles attach, reset, suspend, host-initiated resume,
and device-initiated remote wakeup. RMK advertises remote wakeup and can use
it after the host has armed it. Keep the configured USB and core clocks
running during suspend. The HAL USB driver serves full-speed bulk and
interrupt endpoints, with a dedicated endpoint number for each direction.

Use the keyboard's application linker layout when building for a factory
bootloader. The HAL's bundled linker layout starts at flash address zero.
The board firmware owns the bootloader entry mechanism and the boundaries
between the bootloader, application, and persistent storage.

## K-Type LED buses

The production K-Type uses an IS31FL3733 on each bus. Both devices use the
same seven-bit address on separate buses.

| Bus | SCL | SDA |
| --- | --- | --- |
| I2C0 | PTB0 ALT2 | PTB1 ALT2 |
| I2C1 | PTC10 ALT2 | PTC11 ALT2 |

Create each bus with `I2cExt::i2c` using the board's external pull-ups.
Start at 400 kHz for fast-mode operation. Use the async embedded-hal I2C
traits for page selection, short writes, and repeated-start register reads.
`with_tx_dma` keeps those traits available and adds `write_dma` for
contiguous page writes. Pass the initial register index followed by its
data, use a static staging buffer large enough for the full write, and
assign separate channels if the two buses should transfer concurrently.
The DMA write checks address NACK and the final ACK of each DMA chunk.
The ordinary async write checks ACK after every byte.

## Infinity ErgoDox interconnect

| Link | TX | RX |
| --- | --- | --- |
| UART0 | PTA2 ALT2 | PTA1 ALT2 |
| UART1 | PTE0 ALT3 | PTE1 ALT3 |

Use a matching baud rate and framing on both RMK halves. The legacy
controller configures a nominal 4.5 Mbaud at 72 MHz with eight data bits
and even parity. RMK supplies its own split message protocol.

Use `Serial::with_dma` with distinct RX and TX channels, a static
`RxDmaBuffer` in DMA-accessible RAM, and a static TX staging buffer. The
receive ring stays active between reads and the Embassy clock wakes reads
for partial frames. DMA channel interrupts need to run at least once per
receive-ring revolution to keep the overrun count accurate.

The existing async SPI bus can serve the display. The existing PWM driver
can drive the display backlight. Their board-specific display initialization
and pin assignments belong in the keyboard firmware.
