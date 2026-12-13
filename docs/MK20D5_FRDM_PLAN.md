# MK20DX128 (`mk20d5`) Full-Feature, DMA & Embassy Plan (FRDM-K20D50M)

This document tracks the full peripheral, DMA, and Embassy implementation plan for the MK20DX128VLH5 (`mk20d5`) based on all 49 chapters of the NXP K20P64M50SF0 Reference Manual (`K20P64M50SF0RM`), verified on an **NXP FRDM-K20D50M** development board (DAPLink CMSIS-DAP + Total Phase Beagle USB 12).

All new and updated drivers maintain clean compilation and compatibility across **both `mk20d5` and `mk20d7`** (all 11 missing PAC peripherals exist in both `mk20d5-pac` and `mk20d7-pac`).

---

## Hardware & Workflow Setup

- **Board:** FRDM-K20D50M (`MK20DX128VLH5`, 8 MHz XTAL `Y1`, 32.768 kHz XTAL `Y2`, 128 KB P-Flash with 1 KB sectors, 32 KB FlexNVM with 1 KB sectors, 2 KB FlexRAM, 16 KB RAM, 4 DMA channels).
- **Debugger:** OpenSDA reflashed to ARMmbed DAPLink v0257 CMSIS-DAP (`0d28:0204`), verified via `probe-rs` over SWD (`SIM_SDID = 0x00001015`).
- **USB Analyzer:** Target USB (`J11`) routed through Total Phase Beagle USB 12.
- **Branch & Commit Policy:** Developed on `kiibohd-dev` with atomic, self-contained commits per peripheral/feature (keeping core drivers, Embassy support, and `examples/frdm-k20d50m-verify/` separated so individual features can be cherry-picked into standalone PRs).
- **Embassy Feature Separation:** Keep Embassy integrations behind cleanly separated feature flags matching `Cargo.toml` (`async`, `embassy-time`, `embassy-usb`, `embassy-uart-dma`, `embassy-flash`, and dedicated async DMA features where `embassy-time` or Embassy crates are needed).

### FRDM-K20D50M Onboard Hardware Map
| Onboard Feature | MCU Pins / Peripheral | Enables Verification Of |
|---|---|---|
| 8 MHz Crystal (`Y1`) | `EXTAL0` / `XTAL0` (`OSC0`) | Flexible crystal PLL config (8 MHz → 48 MHz / 50 MHz) |
| 32.768 kHz Crystal (`Y2`) | `EXTAL32` / `XTAL32` (`RTC`) | RTC, `TCR` compensation, LPTMR `ERCLK32K`, RTC LLWU wake |
| MMA8451Q Accelerometer | `I2C0`: `PTB0` (SCL), `PTB1` (SDA); `INT1`/`INT2`: `PTC11`/`PTC6` | Real I2C0 device + **I2C0 TX & RX DMA** + PORT/LLWU interrupts |
| Capacitive Touch Slider | `TSI0_CH11` (`PTB18`), `TSI0_CH12` (`PTB19`) | **`TSI0` driver** + TSI IRQ + TSI LLWU wakeup (`WUME4`) |
| Ambient Light Sensor (`Q1`) | `ADC0_DM0` (isolatable via `J12`) | **ADC0 differential (`DAD0`)** & single-ended reads, HW compare, DMA |
| RGB LED (`D3`, active-low) | Red `PTC3` (`FTM0_CH2`), Green `PTD4` (`FTM0_CH4`), Blue `PTA2` (`FTM0_CH7`) | GPIO, FTM PWM, **FTM DMA duty streaming**, sleep/wake indicator |
| OpenSDA Virtual COM Port | `UART0` | UART0 blocking/async/DMA serial I/O |
| Target USB Connector (`J11`) | `USB0` (`DP`/`DM`, VBUS) | `usb-device`, `embassy-usb`, remote wakeup, 8-byte EP0 fix, **`USBDCD`**, USB Reg |
| Arduino R3 Headers | `PTE`/`PTA`/`PTB`/`PTC`/`PTD` | Jumper-wire loopbacks (SPI0, I2S0, UART, FTM, PORT DMA, CMT, EWM) |

---

## Reference Manual Audit (`K20P64M50SF0RM`, Ch. 1–49)

| RM Ch. | Module / Peripheral | PAC (`mk20d5`) | Status Before Plan | Planned Work |
|---|---|---|---|---|
| 1–10 | System Overview, Chip Config, MemMap, Clocks, Boot, Power, Security, Debug, Pin Mux | — | Reference | Cross-check pin mux, DMAMUX, LLWU, Flash sizes |
| 4 | **`RFSYS`** (32 B) & **`RFVBAT`** (32 B) | `rfsys`, `rfvbat` | Missing | New `src/regfile.rs` |
| 11, 47 | **`PORT` & `GPIO`** (`PORTA–E`, `PTA–E`) | `porta`–`e`, `pta`–`e` | Partial (`src/gpio.rs`) | Add `DSE`, `SRE`, `PFE`, digital filter (`DFER`/`DFCR`/`DFWR`), **PORT DMA** (`PCR[IRQC]`) |
| 12 | **`SIM`** (System Integration Module) | `sim` | Internal only | New `src/sim.rs` (`UID` 128-bit, `SDID`, `CLKOUT`, `SOPT7` ADC alt trigger, USB reg) |
| 13 | **`RCM`** (Reset Control Module) | `rcm` | Missing | New `src/rcm.rs` (`SRS0`/`SRS1`, `RPFC`/`RPFW`, `MR`) |
| 14 | **`SMC`** (System Mode Controller) | `smc` | Partial (`src/power.rs`) | Add `VLLS0` + `PORPO`, fix VLPR on `mk20d5` |
| 15 | **`PMC`** (Power Management Controller) | `pmc` | Missing | New `src/pmc.rs` (`LVDSC1`/`LVDSC2`, bandgap buffer, `REGSC[ACKISO]`) |
| 16 | **`LLWU`** (Low-Leakage Wakeup Unit) | `llwu` | Partial (`src/llwu.rs`) | Add `FILT1`/`FILT2`, `LLWU_RST`, `Tsi` (`WUME4`), fix `Cmp1` for `mk20d5` |
| 17–19 | `MCM`, `AXBS-Lite`, `AIPS-Lite` | *Not in PAC* | Omitted in PAC | Documented as PAC-omitted (out of scope unless PAC updated) |
| 20 | **`DMAMUX`** | `dmamux` | Partial (`src/dma.rs`) | Add **PIT periodic trigger (`CHCFG[TRIG]=1`)** on Ch 0–3 |
| 21 | **`eDMA`** (4 ch on `mk20d5`) | `dma` | Good (`src/dma.rs`) | Add `CSR[BWC]`, `SMOD`, `MLOFF` + full peripheral DMA |
| 22 | **`EWM`** (External Watchdog Monitor) | `ewm` | Missing | New `src/ewm.rs` (`CMPL`/`CMPH`, `SERV`, `EWM_IN`/`OUT`, IRQ) |
| 23 | **`WDOG`** (Watchdog Timer) | `wdog` | Disable-only (`src/watchdog.rs`) | Add active watchdog mode (timeout, window, prescaler, clock, `feed()`, `RSTCNT`, IRQ) |
| 24, 25 | **`MCG` & `OSC0`** | `mcg`, `osc0` | Hardcoded 16 MHz + VLPR bug | Generalize crystal freq (**8 MHz**, 16 MHz, custom), 48/50 MHz `mk20d5`, FEI internal mode, **fix 2 MHz VLPR limit** |
| 26, 39 | **`RTC` & RTC OSC** | `rtc` | Partial (`src/rtc.rs`) | Add `TCR` time compensation, `CLKOUT`, register lock (`LR`), async alarm/seconds |
| 27 | **`FMC`** (Flash Memory Controller) | `fmc` | Missing | New `src/fmc.rs` (cache/prefetch/speculation + cache invalidation wired into `src/flash.rs`) |
| 28 | **`FTFL`** (Flash + FlexMemory) | `ftfl` | **Bug: 2 KB vs 1 KB sector** | **Fix `SECTOR_SIZE = 1024` on `mk20d5`**, add **FlexNVM Data Flash** `NorFlash` (+ async `embassy-flash`), `ReadOnce`/`ProgramOnce` IFR, FMC invalidation |
| 29, 49 | `EzPort`, `JTAGC` | — | Hardware-only | N/A (`EzPort` reset status via `RCM_MR`) |
| 30 | **`CRC`** | `crc` | Complete (`src/crc_module.rs`) | Verify on `mk20d5` |
| 31 | **`ADC0`** (16-bit SAR) | `adc0` | Partial (`src/adc.rs`) | Add differential (`DAD0–3`), HW compare (`CV1`/`CV2` + IRQ), temp/bandgap/`VREF` helpers, async single-shot & async DMA |
| 32 | **`CMP0`, `CMP1`** | `cmp0`, `cmp1` | Partial (`src/cmp.rs`) | Add **CMP DMA (`SCR[DMAEN]`)**, filter/windowing (`CR0`/`FPR`, `WE`/`SE`/`OPE`), async edge wait |
| 33 | **`VREFV1`** (1.2 V Voltage Ref) | `vref` | Missing | New `src/vref.rs` (trim, chop osc, buffer modes, ready poll) |
| 34 | **`PDB0`** (Programmable Delay Block) | `pdb0` | Partial (`src/pdb.rs`) | Add **PDB DMA (`SC[DMAEN]`)**, Pulse-Out (`POEN`/`PODLY`), delay IRQ (`IDLY`) |
| 35 | **`FTM0`, `FTM1`** | `ftm0`, `ftm1` | Good (`src/pwm.rs`) | Add safe **FTM DMA transfer APIs** (PWM duty streaming, IC burst, OC), center-aligned PWM, `SWOCTRL`, fault control |
| 36 | **`PIT`** (4 channels) | `pit` | Good (`src/timer.rs`) | Add **timer chaining (`TCTRL[CHN]`)** and **PIT→DMAMUX periodic DMA trigger** |
| 37 | **`LPTMR0`** | `lptmr0` | Partial (`src/lptmr.rs`) | Add **Pulse Counter mode** (`TMS=1`, `TPS`=`CMP0`/`ALT1`/`ALT2`, glitch filter, polarity) |
| 38 | **`CMT`** (Carrier Modulator Tx) | `cmt` | Missing | New `src/cmt.rs` (Time/Baseband/FSK, `CGH`/`CGL`, `CMD1–4`, `IRO`, `CMT` IRQ, **CMT DMA**) |
| 40 | **`USB0`** (USB-FS OTG) | `usb0` | Device complete (`src/usb.rs`, `src/usb/embassy.rs`) | Verify on `mk20d5` (8 MHz → 48 MHz PLL + `usb-endpoints-4`), fix 8-byte EP0 bug (with Beagle 12), add Isochronous endpoints; *Host/OTG deferred* |
| 41 | **`USBDCD`** (Charger Detect) | `usbdcd` | Missing | New `src/usbdcd.rs` (clock div, start/poll/IRQ/async, SDP/CDP/DCP status) |
| 42 | **USB Voltage Regulator** | `sim` (`SOPT1`) | Missing | Add to `src/sim.rs` (`USBREGEN`, `USBSSTBY`, `USBVSTBY` via `SOPT1CFG`) |
| 43 | **`SPI0`** (DSPI) | `spi0` | Good (`src/spi.rs`) | Add **async & full-duplex DMA**, 4–16 bit frames (`FMSZ`), LSB-first (`LSBFE`), `CTAR1`, slave mode |
| 44 | **`I2C0`** | `i2c0` | Partial (`src/i2c.rs`) | Add **I2C RX DMA** (blocking + async) & blocking TX DMA, `FLT` glitch filter, SMBus timeout, 10-bit addr, slave mode |
| 45 | **`UART0`–`2`** | `uart0`–`2` | Good (`src/uart.rs`, `src/uart/dma_async.rs`) | Add RTS/CTS (`MODEM`), RS-485 DE, break/idle detect, 9-bit, IrDA/LIN/ISO-7816/LON, `UARTx_ERR` IRQ |
| 46 | **`I2S0` (SAI)** | `i2s0` | Missing | New `src/i2s.rs` (MCLK divider, TX/RX sync & async, FIFO, IRQs, **TX & RX DMA** blocking + async) |
| 48 | **`TSI0`** (Touch Sense Input) | `tsi0` | Missing | New `src/tsi.rs` (16-ch scan, periodic scan, threshold/EOS IRQ, low-power wakeup, async touch) |

---

## DMAMUX & Peripheral DMA Coverage (RM §3.3.8.1 Table 3-18)

| DMAMUX Slot | Peripheral | Planned HAL DMA Support |
|---|---|---|
| 2–7 | `UART0`–`2` RX/TX | Existing blocking + Embassy `DmaSerial`; verify on `mk20d5` |
| 14, 15 | `I2S0` (SAI) RX/TX | `I2sTx::write_dma` / `write_dma_async`, `I2sRx::read_dma` / `read_dma_async`, circular audio buffers |
| 16, 17 | `SPI0` RX/TX | Existing blocking + new async `write_dma_async`, `read_dma_async`, full-duplex `transfer_dma` / `transfer_dma_async` |
| 22 | `I2C0` | Existing async TX + new blocking TX DMA and **blocking & async RX DMA** (RM §44.5.1.1 penultimate-byte NACK/STOP sequence) |
| 24–33 | `FTM0` Ch 0–7, `FTM1` Ch 0–1 | `value_dma_addr()`, `dma_source()`, safe `write_duty_dma()` (PWM streaming) & `capture_dma()` (IC burst), blocking + async |
| 40 | `ADC0` | Existing `read_dma`, `start_continuous_scan`, `start_multi_channel_scan` + async DMA burst helper |
| 42, 43 | `CMP0`, `CMP1` | `Cmp::enable_dma()`/`disable_dma()` (`SCR[DMAEN]`), `dma_source()`, safe trigger helper |
| 47 | `CMT` | `Cmt::enable_dma()`/`disable_dma()` (`DMA[DMA]`), safe mark/space DMA streaming |
| 48 | `PDB0` | `Pdb::enable_dma()`/`disable_dma()` (`SC[DMAEN]`), `dma_source()`, safe paced DMA trigger helper |
| 49–53 | `PORTA`–`PORTE` | `Pin::set_dma_trigger(DmaEdge)` (`PCR[IRQC]` DMA rising/falling/either) + port `DmaSource` |
| 54–63 + PIT0–3 | DMAMUX Always-On + PIT Periodic | `DmaChannel::set_periodic_source(source)` (`CHCFG[TRIG]=1` on Ch 0–3 paired with PIT0–3) |

---

## Implementation Phases — ALL COMPLETE (2026-12-13)

- [x] **Phase 0 — Bring-Up & Critical `mk20d5` Fixes:** Reflashed OpenSDA to DAPLink CMSIS-DAP, fixed `mk20d5` 1 KB flash sectors + big-endian `FCCOB7..4` byte-swap bug (`src/flash.rs`), generalized `src/clocks.rs` (8/16 MHz/custom crystal, 48 & 50 MHz `mk20d5`, FEI internal mode, 2 MHz VLPR fix), created `examples/frdm-k20d50m-verify/`, verified baseline & `embassy-usb-cdc` through Beagle 12.
- [x] **Phase 1 — System, Reset, Power, Cache & Register Files:** `src/sim.rs` (incl. USB Voltage Regulator Ch. 42), `src/rcm.rs`, `src/pmc.rs` (`ACKISO`, LVD/LVW, bandgap, async), `src/fmc.rs` (cache control & flash invalidation), `src/regfile.rs` (`RFVBAT`/`RFSYS`), plus `SMC` `VLLS0`/`PORPO` and `LLWU` filters/TSI/CMP1/async. Verified via `phase1.rs` (incl. live `LLS` sleep + `LLWU` LPTMR wake).
- [x] **Phase 2 — Flash/FlexNVM & Watchdogs:** FlexNVM 32 KB `DataFlash` (`NorFlash` + `embassy-flash`), `verify_erased_sector`, IFR `read_once`/`program_once`, active `WDOG` driver (`src/watchdog.rs`), and `EWM` (`src/ewm.rs` + async IRQ). Verified via `phase2.rs`.
- [x] **Phase 3 — Analog & Timing Modules:** `src/vref.rs`, `src/tsi.rs` (onboard touch slider blocking + async + LLWU), `ADC0` differential/HW compare/internal channels/async, `CMP` filter/windowing/async, `PDB` pulse-out/IDLY async, `LPTMR` pulse counter + async, `PIT` dynamic load/freeze *(note: confirmed from RM §36.3.4 that MK20DX128/256 PIT has no hardware `TCTRL[CHN]` bit)*, `RTC` 32.768 kHz XTAL + `TCR`/`CLKOUT`/lock/SWR/async. Verified via `phase3.rs`.
- [x] **Phase 4 — Missing Communication & Modulation Modules:** `src/cmt.rs`, `src/i2s.rs` (SAI), `src/usbdcd.rs` (live SDP detect on `J11` blocking + async). Verified via `phase4.rs`.
- [x] **Phase 5 — Complete Peripheral & Engine DMA:** `eDMA`/`DMAMUX` PIT periodic trigger + `BWC`/`SMOD`/`MLOFF` + async `DmaTransfer::wait_async`/`DmaReadTransfer::wait_async`, `I2C` RX/TX DMA (blocking + async, RM §44.4.9 `IICIE+DMAEN` fix), `SPI` async/full-duplex DMA, `FTM` duty/capture DMA, `CMP` DMA, `PDB` DMA, `PORT` pin-triggered DMA, `CMT` DMA (`MLOFF -4`), `I2S0` TX/RX DMA, `ADC0` async DMA. Verified via `phase5.rs` (13/13 checks).
- [x] **Phase 6 — Enhancements to Existing Drivers:** `PORT` drive/slew/passive-filter/lock/digital-filter (`PORTD` on `mk20d5`, `PORTA–E` on `mk20d7`), `SPI` 4–16 bit/LSB-first/`CTAR1`/slave, `I2C` `FLT`/SMBus/10-bit/slave, `UART` RTS/CTS/RS-485/break/idle/9-bit/IrDA/LIN/ISO-7816/LON/`UARTx_ERR`, `FTM` center-aligned/`SWOCTRL`/faults, `USB0` **8-byte EP0 bug fixed** + **Isochronous endpoints** (`usb-device` & `embassy-usb`). Verified via `phase6.rs` + host `lsusb -v`.
- [x] **Phase 7 — Full FRDM-K20D50M Verification & Documentation:** Verified Tier 1 (self-tests), Tier 2 (MMA8451Q, Touch Slider, Ambient Light Sensor, RGB LED, `Y2` 32.768 kHz RTC, Target USB `J11` 8-byte EP0 + Isochronous + `embassy-usb-cdc` echo through Beagle 12), and all 6 Tier 3 physical jumper-wire loopbacks (`phase7_loopback.rs`: external GPIO `PORTD` digital filter/DMA/async `Wait`, SPI0 8/12/16-bit/`CTAR1`/async/DMA, UART2 blocking/async/simultaneous TX+RX DMA/9-bit, FTM1 PWM→Input Capture DMA exact 1200/3600 ticks, I2S0 `TXD0`→`RXD0` full-duplex DMA 16/16 exact words, and `FTM0_CH0`→`LPTMR0_ALT2` external pulse counter). Caught & fixed `src/uart.rs` `on_uart_rx_tx_interrupt()` missing `RIE` disable on `RDRF`.

---

## Key Silicon Findings & Bugs Caught on FRDM-K20D50M

1. **`FTFL` big-endian `FCCOB7..4` byte order (`src/flash.rs`):** `program_longword()` previously wrote bytes in reversed order on both `mk20d5` and `mk20d7`; fixed and verified across P-Flash and FlexNVM DataFlash.
2. **`MCG` VLPR clock limits (`src/clocks.rs`):** Reset default `FCRDIV=/2` produced a 2 MHz Fast IRC; explicitly set `FCRDIV=/1` and `OUTDIV1=/2` on `mk20d5` for compliant 2 MHz core / 1 MHz bus / 1 MHz flash VLPR.
3. **`RTC` software reset (`src/rtc.rs`):** `SWR=0` requires a separate write before `OSCE=1`, and `SWR` resets `IER=0x07` which triggers an immediate `TIF` IRQ storm unless cleared.
4. **`I2S0` / SAI (`src/i2s.rs`):** `MCR[DUF]` clears only after `MCR[MOE]=1`; synchronous RX requires `BCD/FSD/BCE` matching master TX; arming TX DMA before `TE=1` avoids an initial `TCSR[FEF]` FIFO underrun lockup.
5. **DMA silicon rules (`src/dma.rs`, `src/i2c.rs`, `src/pwm.rs`):** I2C DMA requires both `IICIE=1` and `DMAEN=1` (RM §44.4.9); DMAMUX `TRIG=1` resets its trigger latch when the peripheral negates its request (`UART2_TX` paces every byte, while `ALWAYS_ON0` holds off for the first PIT trigger); writing `FTM_CnSC` while `FTMEN=0` resets the `CnV` write-buffer coherency latch (RM §35.3.7).
6. **`USB0` 8-byte EP0 enumeration (`src/usb.rs`):** Fixed `tx_odd` desync after cancelled multi-packet IN BDs (`tx_odd = tx_hardware_odd`), dual-bank `DATA1`/`DATA0` RX sync on `SETUP`, and unfreezing `CTL[TXSUSPENDTOKENBUSY]` only inside `read()` after cancelling stale TX BDs.
7. **`UART` async RX interrupt storm (`src/uart.rs`):** `on_uart_rx_tx_interrupt()` previously left `C2[RIE]` enabled when `RDRF=1`, starving the main task before `nb_read()` could drain `D`; fixed to disable `RIE` in the ISR (when not in RX DMA mode) and re-enable inside `poll_fn` on `WouldBlock`.
