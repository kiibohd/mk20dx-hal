use core::marker::PhantomData;

use crate::pac;

// ----- Mode type-states -----

pub struct Input<PULL = Floating> {
    _pull: PhantomData<PULL>,
}
pub struct Output<TYPE = PushPull> {
    _type: PhantomData<TYPE>,
}
pub struct Alternate<const MUX: u8>;
pub struct Disabled;

pub struct Floating;
pub struct PullUp;
pub struct PullDown;
pub struct PushPull;
pub struct OpenDrain;

// ----- Pin type -----

/// A GPIO pin with compile-time port and pin number.
///
/// The `MODE` type parameter tracks the pin's current configuration
/// (input, output, alternate function, etc.) at compile time.
pub struct Pin<const PORT: char, const N: u8, MODE = Disabled> {
    _mode: PhantomData<MODE>,
}

impl<const PORT: char, const N: u8, MODE> Pin<PORT, N, MODE> {
    /// Get a reference to the PORT register block for this pin.
    fn port(&self) -> &pac::porta::RegisterBlock {
        // SAFETY: PORT is a const generic constrained to 'A'-'E' by the
        // gpio_port_impl! macro. port_ptr() returns a valid register block
        // pointer for these values.
        unsafe { &*port_ptr(PORT) }
    }

    /// Get a reference to the GPIO register block for this pin.
    fn gpio(&self) -> &pac::pta::RegisterBlock {
        // SAFETY: Same constraint as port() — PORT is 'A'-'E'.
        unsafe { &*gpio_ptr(PORT) }
    }

    /// Configure as floating input.
    pub fn into_floating_input(self) -> Pin<PORT, N, Input<Floating>> {
        let port = self.port();
        let gpio = self.gpio();
        // SAFETY: Read-modify-write on PDDR. N is a const generic 0-31
        // (bounded by GPIO hardware), so the bit mask is valid. This same
        // rationale applies to all PDDR/PSOR/PCOR/PTOR bit manipulations.
        gpio.pddr().modify(|r, w| unsafe { w.bits(r.bits() & !(1 << N)) });
        // Set MUX to GPIO, disable pull
        port.pcr(N as usize).write(|w| {
            w.mux().gpio()
             .pe().disabled() // Pull disabled
        });
        Pin { _mode: PhantomData }
    }

    /// Configure as input with pull-up.
    pub fn into_pull_up_input(self) -> Pin<PORT, N, Input<PullUp>> {
        let port = self.port();
        let gpio = self.gpio();
        gpio.pddr().modify(|r, w| unsafe { w.bits(r.bits() & !(1 << N)) });
        port.pcr(N as usize).write(|w| {
            w.mux().gpio()
             .pe().enabled() // Pull enabled
             .ps().pull_up() // Pull-up
        });
        Pin { _mode: PhantomData }
    }

    /// Configure as input with pull-down.
    pub fn into_pull_down_input(self) -> Pin<PORT, N, Input<PullDown>> {
        let port = self.port();
        let gpio = self.gpio();
        gpio.pddr().modify(|r, w| unsafe { w.bits(r.bits() & !(1 << N)) });
        port.pcr(N as usize).write(|w| {
            w.mux().gpio()
             .pe().enabled() // Pull enabled
             .ps().pull_down() // Pull-down
        });
        Pin { _mode: PhantomData }
    }

    /// Configure as push-pull output.
    pub fn into_push_pull_output(self) -> Pin<PORT, N, Output<PushPull>> {
        let port = self.port();
        let gpio = self.gpio();
        // SAFETY: Setting bit N in PDDR to configure as output.
        gpio.pddr().modify(|r, w| unsafe { w.bits(r.bits() | (1 << N)) });
        // Set MUX to GPIO, disable open drain
        port.pcr(N as usize).write(|w| {
            w.mux().gpio()
             .ode().disabled() // Open drain disabled
        });
        Pin { _mode: PhantomData }
    }

    /// Configure as open-drain output.
    pub fn into_open_drain_output(self) -> Pin<PORT, N, Output<OpenDrain>> {
        let port = self.port();
        let gpio = self.gpio();
        gpio.pddr().modify(|r, w| unsafe { w.bits(r.bits() | (1 << N)) });
        port.pcr(N as usize).write(|w| {
            w.mux().gpio()
             .ode().enabled() // Open drain enabled
        });
        Pin { _mode: PhantomData }
    }

    /// Configure for an alternate function (peripheral mux).
    pub fn into_alternate<const MUX: u8>(self) -> Pin<PORT, N, Alternate<MUX>> {
        let port = self.port();
        // SAFETY: MUX is a 3-bit field (0-7); the const generic is constrained
        // by the caller to valid alternate function values.
        port.pcr(N as usize).modify(|_, w| unsafe {
            w.mux().bits(MUX)
        });
        Pin { _mode: PhantomData }
    }

    /// Clear this pin's interrupt/DMA status flag (`PCR[ISF] = 1`, w1c).
    pub fn clear_interrupt_flag(&mut self) {
        self.port().pcr(N as usize).modify(|_, w| w.isf()._1());
    }

    /// Configure this pin to trigger a PORT eDMA request (`PCR[IRQC]`, DMAMUX slots 49–53).
    pub fn set_dma_trigger(&mut self, edge: DmaEdge) {
        self.port()
            .pcr(N as usize)
            .modify(|_, w| unsafe { w.irqc().bits(edge as u8).isf()._1() });
    }

    /// Return the DMAMUX request source for this pin's port (`PORT_A`..`PORT_E`, slots 49–53).
    pub const fn dma_source(&self) -> crate::dma::DmaSource {
        match PORT {
            'A' => crate::dma::DmaSource::PORT_A,
            'B' => crate::dma::DmaSource::PORT_B,
            'C' => crate::dma::DmaSource::PORT_C,
            'D' => crate::dma::DmaSource::PORT_D,
            'E' => crate::dma::DmaSource::PORT_E,
            _ => panic!("Invalid GPIO port"),
        }
    }

    /// Set output pad drive strength (`PCR[DSE]`, RM §11.4.1).
    pub fn set_drive_strength(&mut self, strength: DriveStrength) {
        self.port()
            .pcr(N as usize)
            .modify(|_, w| w.dse().bit(matches!(strength, DriveStrength::High)));
    }

    /// Read current output pad drive strength (`PCR[DSE]`).
    pub fn drive_strength(&self) -> DriveStrength {
        if self.port().pcr(N as usize).read().dse().bit_is_set() {
            DriveStrength::High
        } else {
            DriveStrength::Low
        }
    }

    /// Set output pad slew rate (`PCR[SRE]`, RM §11.4.1).
    pub fn set_slew_rate(&mut self, rate: SlewRate) {
        self.port()
            .pcr(N as usize)
            .modify(|_, w| w.sre().bit(matches!(rate, SlewRate::Slow)));
    }

    /// Read current output pad slew rate (`PCR[SRE]`).
    pub fn slew_rate(&self) -> SlewRate {
        if self.port().pcr(N as usize).read().sre().bit_is_set() {
            SlewRate::Slow
        } else {
            SlewRate::Fast
        }
    }

    /// Enable or disable the analog passive input filter (`PCR[PFE]`, RM §11.4.1).
    pub fn set_passive_filter(&mut self, enabled: bool) {
        self.port()
            .pcr(N as usize)
            .modify(|_, w| w.pfe().bit(enabled));
    }

    /// Returns `true` if the passive input filter (`PCR[PFE]`) is enabled.
    pub fn passive_filter(&self) -> bool {
        self.port().pcr(N as usize).read().pfe().bit_is_set()
    }

    /// Lock `PCR[15:0]` for this pin until the next system reset (`PCR[LK] = 1`).
    pub fn lock_config(&mut self) {
        self.port().pcr(N as usize).modify(|_, w| w.lk().set_bit());
    }

    /// Returns `true` if `PCR[15:0]` is locked (`PCR[LK]`).
    pub fn is_config_locked(&self) -> bool {
        self.port().pcr(N as usize).read().lk().bit_is_set()
    }
}

/// Output pad drive strength (`PORTx_PCRn[DSE]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DriveStrength {
    /// Low drive strength (`DSE = 0`, reset default).
    Low,
    /// High drive strength (`DSE = 1`, on high-drive-capable pins).
    High,
}

/// Output pad slew rate (`PORTx_PCRn[SRE]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SlewRate {
    /// Fast slew rate (`SRE = 0`, reset default).
    Fast,
    /// Slow slew rate (`SRE = 1`, reduces EMI).
    Slow,
}

/// Clock source for the PORT digital glitch filter (`PORTx_DFCR[CS]`, RM §11.4.7).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DigitalFilterClock {
    /// Bus clock (`CS = 0`).
    BusClock,
    /// 1 kHz LPO clock (`CS = 1`).
    Lpo1kHz,
}

/// PORT instances that implement the hardware digital glitch filter (`DFER`/`DFCR`/`DFWR`).
///
/// On `mk20d5` (MK20DX128), only `PORTD` implements the digital filter (RM §11.4).
/// On `mk20d7` (MK20DX256), all five ports (`PORTA`–`PORTE`) implement it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DigitalFilterPort {
    #[cfg(feature = "mk20d7")]
    A,
    #[cfg(feature = "mk20d7")]
    B,
    #[cfg(feature = "mk20d7")]
    C,
    D,
    #[cfg(feature = "mk20d7")]
    E,
}

fn df_port_regs(port: DigitalFilterPort) -> &'static pac::portd::RegisterBlock {
    let ptr = match port {
        #[cfg(feature = "mk20d7")]
        DigitalFilterPort::A => pac::Porta::PTR as *const pac::portd::RegisterBlock,
        #[cfg(feature = "mk20d7")]
        DigitalFilterPort::B => pac::Portb::PTR as *const pac::portd::RegisterBlock,
        #[cfg(feature = "mk20d7")]
        DigitalFilterPort::C => pac::Portc::PTR as *const pac::portd::RegisterBlock,
        DigitalFilterPort::D => pac::Portd::PTR,
        #[cfg(feature = "mk20d7")]
        DigitalFilterPort::E => pac::Porte::PTR as *const pac::portd::RegisterBlock,
    };
    // SAFETY: Every variant corresponds to a valid PORT with DFER/DFCR/DFWR registers.
    unsafe { &*ptr }
}

/// Configure the digital glitch filter clock source (`DFCR`) and width (`DFWR`, `0..=31` cycles)
/// for a digital-filter-capable PORT.
///
/// Per RM §11.4.7, `DFER` should be zero (or pins disabled) while changing `DFCR`/`DFWR`
/// to avoid glitching active filters; the port's clock gate must already be enabled (via `split()`).
pub fn configure_digital_filter(port: DigitalFilterPort, clock: DigitalFilterClock, width: u8) {
    let p = df_port_regs(port);
    p.dfcr()
        .write(|w| w.cs().bit(matches!(clock, DigitalFilterClock::Lpo1kHz)));
    p.dfwr().write(|w| unsafe { w.filt().bits(width & 0x1F) });
}

/// Read the current `(clock, width)` configuration of a PORT's digital glitch filter.
pub fn digital_filter_config(port: DigitalFilterPort) -> (DigitalFilterClock, u8) {
    let p = df_port_regs(port);
    let clk = if p.dfcr().read().cs().bit_is_set() {
        DigitalFilterClock::Lpo1kHz
    } else {
        DigitalFilterClock::BusClock
    };
    let width = p.dfwr().read().filt().bits();
    (clk, width)
}

/// Set the bitmask of pins with the digital glitch filter enabled (`PORTx_DFER`).
pub fn set_digital_filter_mask(port: DigitalFilterPort, mask: u32) {
    df_port_regs(port)
        .dfer()
        .write(|w| unsafe { w.dfe().bits(mask) });
}

/// Read the bitmask of pins with the digital glitch filter enabled (`PORTx_DFER`).
pub fn digital_filter_mask(port: DigitalFilterPort) -> u32 {
    df_port_regs(port).dfer().read().dfe().bits()
}

macro_rules! impl_pin_digital_filter {
    ($port_char:literal, $df_variant:ident) => {
        impl<const N: u8, MODE> Pin<$port_char, N, MODE> {
            /// Enable or disable the PORT hardware digital glitch filter for this pin (`DFER[N]`).
            pub fn set_digital_filter(&mut self, enabled: bool) {
                let p = df_port_regs(DigitalFilterPort::$df_variant);
                p.dfer().modify(|r, w| unsafe {
                    let bits = r.dfe().bits();
                    w.dfe().bits(if enabled { bits | (1 << N) } else { bits & !(1 << N) })
                });
            }

            /// Returns `true` if the PORT digital glitch filter is enabled for this pin (`DFER[N]`).
            pub fn digital_filter(&self) -> bool {
                df_port_regs(DigitalFilterPort::$df_variant)
                    .dfer()
                    .read()
                    .dfe()
                    .bits()
                    & (1 << N)
                    != 0
            }
        }
    };
}

impl_pin_digital_filter!('D', D);
#[cfg(feature = "mk20d7")]
impl_pin_digital_filter!('A', A);
#[cfg(feature = "mk20d7")]
impl_pin_digital_filter!('B', B);
#[cfg(feature = "mk20d7")]
impl_pin_digital_filter!('C', C);
#[cfg(feature = "mk20d7")]
impl_pin_digital_filter!('E', E);

/// Pin edge trigger mode for PORT eDMA requests (`PORTx_PCRn[IRQC]`, RM §11.4.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum DmaEdge {
    /// DMA request disabled (`IRQC = 0b0000`).
    Disabled = 0b0000,
    /// DMA request on rising edge (`IRQC = 0b0001`).
    Rising = 0b0001,
    /// DMA request on falling edge (`IRQC = 0b0010`).
    Falling = 0b0010,
    /// DMA request on either rising or falling edge (`IRQC = 0b0011`).
    Either = 0b0011,
}

// ----- embedded-hal trait implementations -----

impl<const PORT: char, const N: u8, PULL> embedded_hal::digital::ErrorType
    for Pin<PORT, N, Input<PULL>>
{
    type Error = core::convert::Infallible;
}

impl<const PORT: char, const N: u8, TYPE> embedded_hal::digital::ErrorType
    for Pin<PORT, N, Output<TYPE>>
{
    type Error = core::convert::Infallible;
}

impl<const PORT: char, const N: u8, PULL> embedded_hal::digital::InputPin
    for Pin<PORT, N, Input<PULL>>
{
    fn is_high(&mut self) -> Result<bool, Self::Error> {
        Ok(self.gpio().pdir().read().bits() & (1 << N) != 0)
    }

    fn is_low(&mut self) -> Result<bool, Self::Error> {
        Ok(self.gpio().pdir().read().bits() & (1 << N) == 0)
    }
}

impl<const PORT: char, const N: u8, TYPE> embedded_hal::digital::OutputPin
    for Pin<PORT, N, Output<TYPE>>
{
    fn set_high(&mut self) -> Result<(), Self::Error> {
        // SAFETY: PSOR is a write-only set register; writing bit N sets that output.
        self.gpio().psor().write(|w| unsafe { w.bits(1 << N) });
        Ok(())
    }

    fn set_low(&mut self) -> Result<(), Self::Error> {
        // SAFETY: PCOR is a write-only clear register; writing bit N clears that output.
        self.gpio().pcor().write(|w| unsafe { w.bits(1 << N) });
        Ok(())
    }
}

impl<const PORT: char, const N: u8, TYPE> embedded_hal::digital::StatefulOutputPin
    for Pin<PORT, N, Output<TYPE>>
{
    fn is_set_high(&mut self) -> Result<bool, Self::Error> {
        Ok(self.gpio().pdor().read().bits() & (1 << N) != 0)
    }

    fn is_set_low(&mut self) -> Result<bool, Self::Error> {
        Ok(self.gpio().pdor().read().bits() & (1 << N) == 0)
    }

    fn toggle(&mut self) -> Result<(), Self::Error> {
        // SAFETY: PTOR is a write-only toggle register; writing bit N toggles that output.
        self.gpio().ptor().write(|w| unsafe { w.bits(1 << N) });
        Ok(())
    }
}

/// A GPIO pin with a runtime port and pin number and a compile-time mode.
/// Use this to put pins from different ports in the same matrix array.
pub struct AnyPin<MODE> {
    port: char,
    number: u8,
    _mode: PhantomData<MODE>,
}

impl<const PORT: char, const N: u8, MODE> Pin<PORT, N, MODE> {
    /// Preserve the pin mode while erasing the compile-time pin identity.
    pub fn erase(self) -> AnyPin<MODE> {
        AnyPin { port: PORT, number: N, _mode: PhantomData }
    }
}

impl<MODE> AnyPin<MODE> {
    fn gpio(&self) -> &pac::pta::RegisterBlock {
        // SAFETY: Only a configured HAL pin can supply this port.
        unsafe { &*gpio_ptr(self.port) }
    }

    fn mask(&self) -> u32 {
        1 << self.number
    }
}

impl<PULL> embedded_hal::digital::ErrorType for AnyPin<Input<PULL>> {
    type Error = core::convert::Infallible;
}

impl<TYPE> embedded_hal::digital::ErrorType for AnyPin<Output<TYPE>> {
    type Error = core::convert::Infallible;
}

impl<PULL> embedded_hal::digital::InputPin for AnyPin<Input<PULL>> {
    fn is_high(&mut self) -> Result<bool, Self::Error> {
        Ok(self.gpio().pdir().read().bits() & self.mask() != 0)
    }

    fn is_low(&mut self) -> Result<bool, Self::Error> {
        Ok(self.gpio().pdir().read().bits() & self.mask() == 0)
    }
}

impl<TYPE> embedded_hal::digital::OutputPin for AnyPin<Output<TYPE>> {
    fn set_high(&mut self) -> Result<(), Self::Error> {
        self.gpio().psor().write(|w| unsafe { w.bits(self.mask()) });
        Ok(())
    }

    fn set_low(&mut self) -> Result<(), Self::Error> {
        self.gpio().pcor().write(|w| unsafe { w.bits(self.mask()) });
        Ok(())
    }
}

impl<TYPE> embedded_hal::digital::StatefulOutputPin for AnyPin<Output<TYPE>> {
    fn is_set_high(&mut self) -> Result<bool, Self::Error> {
        Ok(self.gpio().pdor().read().bits() & self.mask() != 0)
    }

    fn is_set_low(&mut self) -> Result<bool, Self::Error> {
        Ok(self.gpio().pdor().read().bits() & self.mask() == 0)
    }

    fn toggle(&mut self) -> Result<(), Self::Error> {
        self.gpio().ptor().write(|w| unsafe { w.bits(self.mask()) });
        Ok(())
    }
}

// ----- Pin validation traits -----
//
// Sealed marker traits that constrain which pins can be used with each
// peripheral function. Implementations are derived from the K20 signal
// multiplexing table (reference manual chapter 10).

mod sealed_pins {
    pub trait Sealed {}
    pub trait I2cPin: Sealed {
        fn configure(&self);
    }
}

// UART pin traits

/// Valid TX pin for UART0 (ALT2: PA2, ALT3: PB17, PD7).
pub trait Uart0TxPin: sealed_pins::Sealed {}
/// Valid RX pin for UART0 (ALT2: PA1, ALT3: PB16, PD6).
pub trait Uart0RxPin: sealed_pins::Sealed {}
/// Valid TX pin for UART1 (ALT3: PC4, PE0).
pub trait Uart1TxPin: sealed_pins::Sealed {}
/// Valid RX pin for UART1 (ALT3: PC3, PE1).
pub trait Uart1RxPin: sealed_pins::Sealed {}
/// Valid TX pin for UART2 (ALT3: PD3).
pub trait Uart2TxPin: sealed_pins::Sealed {}
/// Valid RX pin for UART2 (ALT3: PD2).
pub trait Uart2RxPin: sealed_pins::Sealed {}

impl sealed_pins::Sealed for Pin<'A', 2, Alternate<3>> {}
impl sealed_pins::Sealed for Pin<'A', 2, Alternate<2>> {}
impl Uart0TxPin for Pin<'A', 2, Alternate<2>> {}
impl sealed_pins::Sealed for Pin<'B', 17, Alternate<3>> {}
impl Uart0TxPin for Pin<'B', 17, Alternate<3>> {}
impl sealed_pins::Sealed for Pin<'D', 7, Alternate<3>> {}
impl Uart0TxPin for Pin<'D', 7, Alternate<3>> {}

impl sealed_pins::Sealed for Pin<'A', 1, Alternate<3>> {}
impl sealed_pins::Sealed for Pin<'A', 1, Alternate<2>> {}
impl Uart0RxPin for Pin<'A', 1, Alternate<2>> {}
impl sealed_pins::Sealed for Pin<'B', 16, Alternate<3>> {}
impl Uart0RxPin for Pin<'B', 16, Alternate<3>> {}
impl sealed_pins::Sealed for Pin<'D', 6, Alternate<3>> {}
impl Uart0RxPin for Pin<'D', 6, Alternate<3>> {}

impl sealed_pins::Sealed for Pin<'C', 4, Alternate<3>> {}
impl Uart1TxPin for Pin<'C', 4, Alternate<3>> {}
impl sealed_pins::Sealed for Pin<'E', 0, Alternate<3>> {}
impl Uart1TxPin for Pin<'E', 0, Alternate<3>> {}

impl sealed_pins::Sealed for Pin<'C', 3, Alternate<3>> {}
impl Uart1RxPin for Pin<'C', 3, Alternate<3>> {}
impl sealed_pins::Sealed for Pin<'E', 1, Alternate<3>> {}
impl Uart1RxPin for Pin<'E', 1, Alternate<3>> {}

impl sealed_pins::Sealed for Pin<'D', 3, Alternate<3>> {}
impl Uart2TxPin for Pin<'D', 3, Alternate<3>> {}

impl sealed_pins::Sealed for Pin<'D', 2, Alternate<3>> {}
impl Uart2RxPin for Pin<'D', 2, Alternate<3>> {}

// SPI pin traits

/// Valid SCK pin for SPI0 (ALT2: PC5, PD1).
pub trait Spi0SckPin: sealed_pins::Sealed {}
/// Valid MOSI (SOUT) pin for SPI0 (ALT2: PC6, PD2).
pub trait Spi0MosiPin: sealed_pins::Sealed {}
/// Valid MISO (SIN) pin for SPI0 (ALT2: PC7, PD3).
pub trait Spi0MisoPin: sealed_pins::Sealed {}

impl sealed_pins::Sealed for Pin<'C', 5, Alternate<2>> {}
impl Spi0SckPin for Pin<'C', 5, Alternate<2>> {}
impl sealed_pins::Sealed for Pin<'D', 1, Alternate<2>> {}
impl Spi0SckPin for Pin<'D', 1, Alternate<2>> {}

impl sealed_pins::Sealed for Pin<'C', 6, Alternate<2>> {}
impl Spi0MosiPin for Pin<'C', 6, Alternate<2>> {}
impl sealed_pins::Sealed for Pin<'D', 2, Alternate<2>> {}
impl Spi0MosiPin for Pin<'D', 2, Alternate<2>> {}

impl sealed_pins::Sealed for Pin<'C', 7, Alternate<2>> {}
impl Spi0MisoPin for Pin<'C', 7, Alternate<2>> {}
impl sealed_pins::Sealed for Pin<'D', 3, Alternate<2>> {}
impl Spi0MisoPin for Pin<'D', 3, Alternate<2>> {}

/// Valid SCK pin for SPI1 (ALT2: PE2, mk20d7 only).
#[cfg(feature = "mk20d7")]
pub trait Spi1SckPin: sealed_pins::Sealed {}
/// Valid MOSI (SOUT) pin for SPI1 (ALT2: PE1, mk20d7 only).
#[cfg(feature = "mk20d7")]
pub trait Spi1MosiPin: sealed_pins::Sealed {}
/// Valid MISO (SIN) pin for SPI1 (ALT2: PE3, mk20d7 only).
#[cfg(feature = "mk20d7")]
pub trait Spi1MisoPin: sealed_pins::Sealed {}

#[cfg(feature = "mk20d7")]
impl sealed_pins::Sealed for Pin<'E', 2, Alternate<2>> {}
#[cfg(feature = "mk20d7")]
impl Spi1SckPin for Pin<'E', 2, Alternate<2>> {}

#[cfg(feature = "mk20d7")]
impl sealed_pins::Sealed for Pin<'E', 1, Alternate<2>> {}
#[cfg(feature = "mk20d7")]
impl Spi1MosiPin for Pin<'E', 1, Alternate<2>> {}

#[cfg(feature = "mk20d7")]
impl sealed_pins::Sealed for Pin<'E', 3, Alternate<2>> {}
#[cfg(feature = "mk20d7")]
impl Spi1MisoPin for Pin<'E', 3, Alternate<2>> {}

impl<const PORT: char, const N: u8> Pin<PORT, N, Alternate<2>> {
    fn configure_i2c(&self) {
        self.port().pcr(N as usize).modify(|_, w| {
            w.ode().enabled().pe().disabled().dse().high().sre().slow().isf()._0()
        });
    }
}

// I2C pin traits

/// Valid SCL pin for I2C0 (ALT2: PB0, PB2).
pub trait I2c0SclPin: sealed_pins::I2cPin {}
/// Valid SDA pin for I2C0 (ALT2: PB1, PB3).
pub trait I2c0SdaPin: sealed_pins::I2cPin {}

impl sealed_pins::Sealed for Pin<'B', 0, Alternate<2>> {}
impl I2c0SclPin for Pin<'B', 0, Alternate<2>> {}
impl sealed_pins::I2cPin for Pin<'B', 0, Alternate<2>> {
    fn configure(&self) { self.configure_i2c(); }
}
impl sealed_pins::Sealed for Pin<'B', 2, Alternate<2>> {}
impl I2c0SclPin for Pin<'B', 2, Alternate<2>> {}
impl sealed_pins::I2cPin for Pin<'B', 2, Alternate<2>> {
    fn configure(&self) { self.configure_i2c(); }
}

impl sealed_pins::Sealed for Pin<'B', 1, Alternate<2>> {}
impl I2c0SdaPin for Pin<'B', 1, Alternate<2>> {}
impl sealed_pins::I2cPin for Pin<'B', 1, Alternate<2>> {
    fn configure(&self) { self.configure_i2c(); }
}
impl sealed_pins::Sealed for Pin<'B', 3, Alternate<2>> {}
impl I2c0SdaPin for Pin<'B', 3, Alternate<2>> {}
impl sealed_pins::I2cPin for Pin<'B', 3, Alternate<2>> {
    fn configure(&self) { self.configure_i2c(); }
}

/// Valid SCL pin for I2C1 (ALT2: PC10, mk20d7 only).
#[cfg(feature = "mk20d7")]
pub trait I2c1SclPin: sealed_pins::I2cPin {}
/// Valid SDA pin for I2C1 (ALT2: PC11, mk20d7 only).
#[cfg(feature = "mk20d7")]
pub trait I2c1SdaPin: sealed_pins::I2cPin {}

#[cfg(feature = "mk20d7")]
impl sealed_pins::Sealed for Pin<'C', 10, Alternate<2>> {}
#[cfg(feature = "mk20d7")]
impl I2c1SclPin for Pin<'C', 10, Alternate<2>> {}
#[cfg(feature = "mk20d7")]
impl sealed_pins::I2cPin for Pin<'C', 10, Alternate<2>> {
    fn configure(&self) { self.configure_i2c(); }
}

#[cfg(feature = "mk20d7")]
impl sealed_pins::Sealed for Pin<'C', 11, Alternate<2>> {}
#[cfg(feature = "mk20d7")]
impl I2c1SdaPin for Pin<'C', 11, Alternate<2>> {}
#[cfg(feature = "mk20d7")]
impl sealed_pins::I2cPin for Pin<'C', 11, Alternate<2>> {
    fn configure(&self) { self.configure_i2c(); }
}

// FTM channel pin traits

/// Valid pin for FTM0 channel 0 (ALT3: PA3, ALT4: PC1).
pub trait Ftm0Ch0Pin: sealed_pins::Sealed {}
/// Valid pin for FTM0 channel 1 (ALT3: PA4, ALT4: PC2).
pub trait Ftm0Ch1Pin: sealed_pins::Sealed {}
/// Valid pin for FTM0 channel 2 (ALT3: PA5, ALT4: PC3).
pub trait Ftm0Ch2Pin: sealed_pins::Sealed {}
/// Valid pin for FTM0 channel 3 (ALT4: PC4).
pub trait Ftm0Ch3Pin: sealed_pins::Sealed {}
/// Valid pin for FTM0 channel 4 (ALT4: PD4).
pub trait Ftm0Ch4Pin: sealed_pins::Sealed {}
/// Valid pin for FTM0 channel 5 (ALT3: PA0, ALT4: PD5).
pub trait Ftm0Ch5Pin: sealed_pins::Sealed {}
/// Valid pin for FTM0 channel 6 (ALT3: PA1, ALT4: PD6).
pub trait Ftm0Ch6Pin: sealed_pins::Sealed {}
/// Valid pin for FTM0 channel 7 (ALT3: PA2, ALT4: PD7).
pub trait Ftm0Ch7Pin: sealed_pins::Sealed {}

impl sealed_pins::Sealed for Pin<'A', 3, Alternate<3>> {}
impl Ftm0Ch0Pin for Pin<'A', 3, Alternate<3>> {}
impl sealed_pins::Sealed for Pin<'C', 1, Alternate<4>> {}
impl Ftm0Ch0Pin for Pin<'C', 1, Alternate<4>> {}

impl sealed_pins::Sealed for Pin<'A', 4, Alternate<3>> {}
impl Ftm0Ch1Pin for Pin<'A', 4, Alternate<3>> {}
impl sealed_pins::Sealed for Pin<'C', 2, Alternate<4>> {}
impl Ftm0Ch1Pin for Pin<'C', 2, Alternate<4>> {}

impl sealed_pins::Sealed for Pin<'A', 5, Alternate<3>> {}
impl Ftm0Ch2Pin for Pin<'A', 5, Alternate<3>> {}
impl sealed_pins::Sealed for Pin<'C', 3, Alternate<4>> {}
impl Ftm0Ch2Pin for Pin<'C', 3, Alternate<4>> {}

impl sealed_pins::Sealed for Pin<'C', 4, Alternate<4>> {}
impl Ftm0Ch3Pin for Pin<'C', 4, Alternate<4>> {}

impl sealed_pins::Sealed for Pin<'D', 4, Alternate<4>> {}
impl Ftm0Ch4Pin for Pin<'D', 4, Alternate<4>> {}

impl sealed_pins::Sealed for Pin<'A', 0, Alternate<3>> {}
impl Ftm0Ch5Pin for Pin<'A', 0, Alternate<3>> {}
impl sealed_pins::Sealed for Pin<'D', 5, Alternate<4>> {}
impl Ftm0Ch5Pin for Pin<'D', 5, Alternate<4>> {}

impl Ftm0Ch6Pin for Pin<'A', 1, Alternate<3>> {}
impl sealed_pins::Sealed for Pin<'D', 6, Alternate<4>> {}
impl Ftm0Ch6Pin for Pin<'D', 6, Alternate<4>> {}

impl Ftm0Ch7Pin for Pin<'A', 2, Alternate<3>> {}
impl sealed_pins::Sealed for Pin<'D', 7, Alternate<4>> {}
impl Ftm0Ch7Pin for Pin<'D', 7, Alternate<4>> {}

/// Valid pin for FTM1 channel 0 (ALT3: PA12, PB0).
pub trait Ftm1Ch0Pin: sealed_pins::Sealed {}
/// Valid pin for FTM1 channel 1 (ALT3: PA13, PB1).
pub trait Ftm1Ch1Pin: sealed_pins::Sealed {}

impl sealed_pins::Sealed for Pin<'A', 12, Alternate<3>> {}
impl Ftm1Ch0Pin for Pin<'A', 12, Alternate<3>> {}
impl Ftm1Ch0Pin for Pin<'B', 0, Alternate<3>> {} // B0 ALT2 sealed above, but ALT3 is different

// PB0 ALT3 needs its own sealed impl since PB0 ALT2 was already sealed
impl sealed_pins::Sealed for Pin<'B', 0, Alternate<3>> {}

impl sealed_pins::Sealed for Pin<'A', 13, Alternate<3>> {}
impl Ftm1Ch1Pin for Pin<'A', 13, Alternate<3>> {}
impl sealed_pins::Sealed for Pin<'B', 1, Alternate<3>> {}
impl Ftm1Ch1Pin for Pin<'B', 1, Alternate<3>> {}

/// Valid pin for FTM2 channel 0 (ALT3: PB18, mk20d7 only).
#[cfg(feature = "mk20d7")]
pub trait Ftm2Ch0Pin: sealed_pins::Sealed {}
/// Valid pin for FTM2 channel 1 (ALT3: PB19, mk20d7 only).
#[cfg(feature = "mk20d7")]
pub trait Ftm2Ch1Pin: sealed_pins::Sealed {}

#[cfg(feature = "mk20d7")]
impl sealed_pins::Sealed for Pin<'B', 18, Alternate<3>> {}
#[cfg(feature = "mk20d7")]
impl Ftm2Ch0Pin for Pin<'B', 18, Alternate<3>> {}

#[cfg(feature = "mk20d7")]
impl sealed_pins::Sealed for Pin<'B', 19, Alternate<3>> {}
#[cfg(feature = "mk20d7")]
impl Ftm2Ch1Pin for Pin<'B', 19, Alternate<3>> {}

// ----- Port pointer lookup -----

/// Convert a port letter to its PORT register block pointer.
///
/// The panic branch is unreachable in practice — `PORT` is a const generic
/// constrained by the `gpio_port_impl!` macro to 'A'-'E'.
const fn port_ptr(port: char) -> *const pac::porta::RegisterBlock {
    match port {
        'A' => pac::Porta::PTR,
        'B' => pac::Portb::PTR as *const pac::porta::RegisterBlock,
        'C' => pac::Portc::PTR as *const pac::porta::RegisterBlock,
        'D' => pac::Portd::PTR as *const pac::porta::RegisterBlock,
        'E' => pac::Porte::PTR as *const pac::porta::RegisterBlock,
        _ => panic!("Invalid GPIO port"),
    }
}

/// Convert a port letter to its GPIO register block pointer.
///
/// The panic branch is unreachable — see [`port_ptr`].
const fn gpio_ptr(port: char) -> *const pac::pta::RegisterBlock {
    match port {
        'A' => pac::Pta::PTR,
        'B' => pac::Ptb::PTR as *const pac::pta::RegisterBlock,
        'C' => pac::Ptc::PTR as *const pac::pta::RegisterBlock,
        'D' => pac::Ptd::PTR as *const pac::pta::RegisterBlock,
        'E' => pac::Pte::PTR as *const pac::pta::RegisterBlock,
        _ => panic!("Invalid GPIO port"),
    }
}

// ----- Extension trait for port splitting -----

/// Extension trait for splitting PAC PORT peripherals into individual pins.
///
/// This trait is implemented on each PAC PORT type (Porta, Portb, etc.)
/// and provides a `split()` method that consumes the PORT and GPIO
/// peripherals, enables the SIM clock gate, and returns a struct of
/// individually-owned pins.
pub trait GpioExt {
    /// The struct of individual pins returned by `split()`.
    type Pins;
    /// The GPIO peripheral type paired with this PORT.
    type Gpio;

    /// Split the port into individual pin types.
    ///
    /// Consumes both the PORT and GPIO peripherals. Borrows SIM to
    /// enable the port's clock gate in SCGC5.
    fn split(self, gpio: Self::Gpio, sim: &pac::Sim) -> Self::Pins;
}

// ----- Port splitting macro -----

macro_rules! gpio_port_impl {
    (
        $PORT:ty, $GPIO:ty, $PortPins:ident,
        $port_char:literal, $scgc_field:ident,
        [$(($field:ident, $pin_n:literal)),*]
    ) => {
        pub struct $PortPins {
            $(
                pub $field: Pin<$port_char, $pin_n, Disabled>,
            )*
        }

        impl GpioExt for $PORT {
            type Pins = $PortPins;
            type Gpio = $GPIO;

            fn split(self, _gpio: $GPIO, sim: &pac::Sim) -> $PortPins {
                sim.scgc5().modify(|_, w| w.$scgc_field().enabled());

                $PortPins {
                    $(
                        $field: Pin { _mode: PhantomData },
                    )*
                }
            }
        }
    };
}

gpio_port_impl!(
    pac::Porta, pac::Pta, PortAPins, 'A', porta,
    [
        (pa0, 0), (pa1, 1), (pa2, 2), (pa3, 3), (pa4, 4), (pa5, 5),
        (pa6, 6), (pa7, 7), (pa8, 8), (pa9, 9), (pa10, 10), (pa11, 11),
        (pa12, 12), (pa13, 13), (pa14, 14), (pa15, 15), (pa16, 16),
        (pa17, 17), (pa18, 18), (pa19, 19), (pa20, 20), (pa21, 21),
        (pa22, 22), (pa23, 23), (pa24, 24), (pa25, 25), (pa26, 26),
        (pa27, 27), (pa28, 28), (pa29, 29), (pa30, 30), (pa31, 31)
    ]
);

gpio_port_impl!(
    pac::Portb, pac::Ptb, PortBPins, 'B', portb,
    [
        (pb0, 0), (pb1, 1), (pb2, 2), (pb3, 3), (pb4, 4), (pb5, 5),
        (pb6, 6), (pb7, 7), (pb8, 8), (pb9, 9), (pb10, 10), (pb11, 11),
        (pb12, 12), (pb13, 13), (pb14, 14), (pb15, 15), (pb16, 16),
        (pb17, 17), (pb18, 18), (pb19, 19), (pb20, 20), (pb21, 21),
        (pb22, 22), (pb23, 23), (pb24, 24), (pb25, 25), (pb26, 26),
        (pb27, 27), (pb28, 28), (pb29, 29), (pb30, 30), (pb31, 31)
    ]
);

gpio_port_impl!(
    pac::Portc, pac::Ptc, PortCPins, 'C', portc,
    [
        (pc0, 0), (pc1, 1), (pc2, 2), (pc3, 3), (pc4, 4), (pc5, 5),
        (pc6, 6), (pc7, 7), (pc8, 8), (pc9, 9), (pc10, 10), (pc11, 11),
        (pc12, 12), (pc13, 13), (pc14, 14), (pc15, 15), (pc16, 16),
        (pc17, 17), (pc18, 18), (pc19, 19), (pc20, 20), (pc21, 21),
        (pc22, 22), (pc23, 23), (pc24, 24), (pc25, 25), (pc26, 26),
        (pc27, 27), (pc28, 28), (pc29, 29), (pc30, 30), (pc31, 31)
    ]
);

gpio_port_impl!(
    pac::Portd, pac::Ptd, PortDPins, 'D', portd,
    [
        (pd0, 0), (pd1, 1), (pd2, 2), (pd3, 3), (pd4, 4), (pd5, 5),
        (pd6, 6), (pd7, 7), (pd8, 8), (pd9, 9), (pd10, 10), (pd11, 11),
        (pd12, 12), (pd13, 13), (pd14, 14), (pd15, 15), (pd16, 16),
        (pd17, 17), (pd18, 18), (pd19, 19), (pd20, 20), (pd21, 21),
        (pd22, 22), (pd23, 23), (pd24, 24), (pd25, 25), (pd26, 26),
        (pd27, 27), (pd28, 28), (pd29, 29), (pd30, 30), (pd31, 31)
    ]
);

gpio_port_impl!(
    pac::Porte, pac::Pte, PortEPins, 'E', porte,
    [
        (pe0, 0), (pe1, 1), (pe2, 2), (pe3, 3), (pe4, 4), (pe5, 5),
        (pe6, 6), (pe7, 7), (pe8, 8), (pe9, 9), (pe10, 10), (pe11, 11),
        (pe12, 12), (pe13, 13), (pe14, 14), (pe15, 15), (pe16, 16),
        (pe17, 17), (pe18, 18), (pe19, 19), (pe20, 20), (pe21, 21),
        (pe22, 22), (pe23, 23), (pe24, 24), (pe25, 25), (pe26, 26),
        (pe27, 27), (pe28, 28), (pe29, 29), (pe30, 30), (pe31, 31)
    ]
);

// ----- Async support -----

#[cfg(feature = "async")]
mod async_impl {
    use super::*;
    use core::{cell::RefCell, task::{Poll, Waker}};
    use cortex_m::interrupt::{self, Mutex};
    use pac::porta::pcr::Irqc;

    type Waiters = Mutex<RefCell<[Option<Waker>; 32]>>;
    static WAITERS: [Waiters; 5] =
        [const { Mutex::new(RefCell::new([const { None }; 32])) }; 5];

    fn port_waiters(port: char) -> &'static Waiters {
        &WAITERS[match port {
            'A' => 0,
            'B' => 1,
            'C' => 2,
            'D' => 3,
            'E' => 4,
            _ => unreachable!(),
        }]
    }

    fn configure(port: &pac::porta::RegisterBlock, pin: usize, trigger: Irqc) {
        port.pcr(pin).modify(|_, w| w.irqc().variant(trigger).isf()._1());
    }

    fn on_port_interrupt(port: char) {
        let registers = unsafe { &*port_ptr(port) };
        let mut pending = registers.isfr().read().bits();
        while pending != 0 {
            let pin = pending.trailing_zeros() as usize;
            pending &= pending - 1;
            let waker = interrupt::free(|cs| {
                let mut waiters = port_waiters(port).borrow(cs).borrow_mut();
                let waker = waiters[pin].take();
                if waker.is_some() {
                    configure(registers, pin, Irqc::_0000);
                }
                waker
            });
            if let Some(waker) = waker {
                waker.wake();
            }
        }
    }

    struct WaitGuard {
        port: char,
        pin: usize,
    }

    impl Drop for WaitGuard {
        fn drop(&mut self) {
            let waker = interrupt::free(|cs| {
                let mut waiters = port_waiters(self.port).borrow(cs).borrow_mut();
                let waker = waiters[self.pin].take();
                if waker.is_some() {
                    configure(unsafe { &*port_ptr(self.port) }, self.pin, Irqc::_0000);
                }
                waker
            });
            drop(waker);
        }
    }

    async fn wait(port: char, pin: u8, trigger: Irqc) -> Result<(), core::convert::Infallible> {
        let registers = unsafe { &*port_ptr(port) };
        let pin = usize::from(pin);
        let _guard = WaitGuard { port, pin };
        let mut started = false;
        core::future::poll_fn(|cx| {
            interrupt::free(|cs| {
                let mut waiters = port_waiters(port).borrow(cs).borrow_mut();
                let waker = &mut waiters[pin];
                if started && waker.is_none() {
                    return Poll::Ready(Ok(()));
                }
                if waker.as_ref().is_none_or(|w| !w.will_wake(cx.waker())) {
                    *waker = Some(cx.waker().clone());
                }
                if !started {
                    started = true;
                    configure(registers, pin, trigger);
                    let high = unsafe { &*gpio_ptr(port) }.pdir().read().bits() & (1 << pin) != 0;
                    if (trigger == Irqc::_1100 && high) || (trigger == Irqc::_1000 && !high) {
                        return Poll::Ready(Ok(()));
                    }
                }
                Poll::Pending
            })
        }).await
    }

    /// Call from the `PORTA` interrupt handler.
    pub fn on_porta_interrupt() {
        on_port_interrupt('A');
    }

    /// Call from the `PORTB` interrupt handler.
    pub fn on_portb_interrupt() {
        on_port_interrupt('B');
    }

    /// Call from the `PORTC` interrupt handler.
    pub fn on_portc_interrupt() {
        on_port_interrupt('C');
    }

    /// Call from the `PORTD` interrupt handler.
    pub fn on_portd_interrupt() {
        on_port_interrupt('D');
    }

    /// Call from the `PORTE` interrupt handler.
    pub fn on_porte_interrupt() {
        on_port_interrupt('E');
    }

    macro_rules! wait_methods {
        ($pin:ident, $port:expr, $number:expr) => {
            async fn wait_for_high(&mut $pin) -> Result<(), Self::Error> {
                wait($port, $number, Irqc::_1100).await
            }

            async fn wait_for_low(&mut $pin) -> Result<(), Self::Error> {
                wait($port, $number, Irqc::_1000).await
            }

            async fn wait_for_rising_edge(&mut $pin) -> Result<(), Self::Error> {
                wait($port, $number, Irqc::_1001).await
            }

            async fn wait_for_falling_edge(&mut $pin) -> Result<(), Self::Error> {
                wait($port, $number, Irqc::_1010).await
            }

            async fn wait_for_any_edge(&mut $pin) -> Result<(), Self::Error> {
                wait($port, $number, Irqc::_1011).await
            }
        };
    }

    impl<const PORT: char, const N: u8, PULL> embedded_hal_async::digital::Wait
        for Pin<PORT, N, Input<PULL>>
    {
        wait_methods!(self, PORT, N);
    }

    impl<PULL> embedded_hal_async::digital::Wait for AnyPin<Input<PULL>> {
        wait_methods!(self, self.port, self.number);
    }
}

#[cfg(feature = "async")]
pub use async_impl::{
    on_porta_interrupt, on_portb_interrupt, on_portc_interrupt, on_portd_interrupt,
    on_porte_interrupt,
};
