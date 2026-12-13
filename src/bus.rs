//! Command/data bus of an SPI e-paper controller with DC, RESET and BUSY lines.

use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal::spi::SpiBus;

/// How long BUSY may take to assert after a command, in milliseconds.
const ASSERT_TIMEOUT_MS: u32 = 1000;
/// How long an operation may keep BUSY asserted, in milliseconds.
const COMPLETE_TIMEOUT_MS: u32 = 30_000;

/// Operations a controller driver needs. "Asserted" BUSY means the controller is busy: the line
/// is low on UC8xxx controllers and high on SSD1677 ([`SpiPanelBus::with_busy_high`]).
pub trait Bus {
    /// Pulses RESET, then waits `extra_settle_ms` more.
    fn reset(&mut self, extra_settle_ms: u16);
    /// Sends a command byte.
    fn command(&mut self, command: u8);
    /// Sends data bytes for the previous command.
    fn data(&mut self, values: &[u8]);
    /// Sends a command and its data in one chip-select window.
    fn command_data(&mut self, command: u8, values: &[u8]);
    /// Sends a command and opens a data stream; follow with [`Bus::write`] and [`Bus::end_data`].
    fn begin_data(&mut self, command: u8);
    /// Writes into the stream opened by [`Bus::begin_data`].
    fn write(&mut self, values: &[u8]);
    /// Closes the data stream.
    fn end_data(&mut self);
    /// Waits for BUSY to assert and then release. If BUSY never asserts, the result is
    /// `!require_assertion`.
    fn wait_busy(&mut self, operation: &str, require_assertion: bool) -> bool;
    /// Waits for BUSY to release.
    fn wait_ready(&mut self, operation: &str) -> bool;
    /// Sends a command and opens a data stream in the same chip-select window; follow with
    /// [`Bus::write`] and [`Bus::end_data`].
    fn begin_command_data(&mut self, command: u8) {
        self.begin_data(command);
    }
    /// Waits, as a driver does between steps.
    fn delay_ms(&mut self, _ms: u32) {}
}

/// [`Bus`] over an exclusive SPI bus and four GPIO lines.
///
/// The timing follows `Uc8279SpiBus` of the C++ firmware. A failed SPI or GPIO operation latches
/// [`SpiPanelBus::faulted`] and makes the wait functions fail, so the driver stops and
/// invalidates its state.
pub struct SpiPanelBus<SPI, CS, DC, RST, BUSY, DELAY> {
    spi: SPI,
    cs: CS,
    dc: DC,
    rst: RST,
    busy: BUSY,
    delay: DELAY,
    reset_low_ms: u16,
    /// RESET high before the pulse and the settle after it, in milliseconds.
    reset_edges_ms: (u16, u16),
    /// SSD1677 holds BUSY high while it works; UC8xxx controllers hold it low.
    busy_high: bool,
    complete_timeout_ms: u32,
    faulted: bool,
}

impl<SPI, CS, DC, RST, BUSY, DELAY> SpiPanelBus<SPI, CS, DC, RST, BUSY, DELAY>
where
    SPI: SpiBus,
    CS: OutputPin,
    DC: OutputPin,
    RST: OutputPin,
    BUSY: InputPin,
    DELAY: DelayNs,
{
    /// `reset_low_ms` is the RESET pulse width; the C++ firmware uses 10 ms for UC8279 panels.
    pub fn new(spi: SPI, cs: CS, dc: DC, rst: RST, busy: BUSY, delay: DELAY, reset_low_ms: u16) -> Self {
        let mut bus = Self {
            spi,
            cs,
            dc,
            rst,
            busy,
            delay,
            reset_low_ms,
            reset_edges_ms: (10, 10),
            busy_high: false,
            complete_timeout_ms: COMPLETE_TIMEOUT_MS,
            faulted: false,
        };
        bus.check(|bus| bus.cs.set_high().is_ok() && bus.dc.set_high().is_ok());
        bus
    }

    /// The RESET timing of `Display::resetDisplay` in the C++ firmware: 20 ms high, the pulse,
    /// 20 ms to settle.
    pub fn with_display_reset(mut self) -> Self {
        self.reset_edges_ms = (20, 20);
        self
    }

    /// BUSY high while the controller works, as on SSD1677, and the longest wait for it to
    /// release, in milliseconds.
    pub fn with_busy_high(mut self, complete_timeout_ms: u32) -> Self {
        self.busy_high = true;
        self.complete_timeout_ms = complete_timeout_ms;
        self
    }

    /// True after any SPI or GPIO operation failed.
    pub fn faulted(&self) -> bool {
        self.faulted
    }

    fn check(&mut self, operation: impl FnOnce(&mut Self) -> bool) {
        if !operation(self) {
            self.faulted = true;
        }
    }

    fn busy_asserted(&mut self) -> bool {
        let level = if self.busy_high { self.busy.is_high() } else { self.busy.is_low() };
        match level {
            Ok(asserted) => asserted,
            Err(_) => {
                self.faulted = true;
                false
            }
        }
    }
}

impl<SPI, CS, DC, RST, BUSY, DELAY> Bus for SpiPanelBus<SPI, CS, DC, RST, BUSY, DELAY>
where
    SPI: SpiBus,
    CS: OutputPin,
    DC: OutputPin,
    RST: OutputPin,
    BUSY: InputPin,
    DELAY: DelayNs,
{
    fn reset(&mut self, extra_settle_ms: u16) {
        let (before, after) = self.reset_edges_ms;
        self.check(|bus| bus.rst.set_high().is_ok());
        self.delay.delay_ms(u32::from(before));
        self.check(|bus| bus.rst.set_low().is_ok());
        self.delay.delay_ms(u32::from(self.reset_low_ms));
        self.check(|bus| bus.rst.set_high().is_ok());
        self.delay.delay_ms(u32::from(after) + u32::from(extra_settle_ms));
    }

    fn command(&mut self, command: u8) {
        self.check(|bus| {
            bus.dc.set_low().is_ok()
                && bus.cs.set_low().is_ok()
                && bus.spi.write(&[command]).is_ok()
                && bus.spi.flush().is_ok()
                && bus.cs.set_high().is_ok()
        });
    }

    fn data(&mut self, values: &[u8]) {
        self.check(|bus| {
            bus.dc.set_high().is_ok()
                && bus.cs.set_low().is_ok()
                && bus.spi.write(values).is_ok()
                && bus.spi.flush().is_ok()
                && bus.cs.set_high().is_ok()
        });
    }

    fn command_data(&mut self, command: u8, values: &[u8]) {
        self.check(|bus| {
            bus.cs.set_low().is_ok()
                && bus.dc.set_low().is_ok()
                && bus.spi.write(&[command]).is_ok()
                && bus.spi.flush().is_ok()
                && bus.dc.set_high().is_ok()
                && bus.spi.write(values).is_ok()
                && bus.spi.flush().is_ok()
                && bus.cs.set_high().is_ok()
        });
    }

    fn begin_data(&mut self, command: u8) {
        self.command(command);
        self.check(|bus| bus.dc.set_high().is_ok() && bus.cs.set_low().is_ok());
    }

    fn begin_command_data(&mut self, command: u8) {
        self.check(|bus| {
            bus.cs.set_low().is_ok()
                && bus.dc.set_low().is_ok()
                && bus.spi.write(&[command]).is_ok()
                && bus.spi.flush().is_ok()
                && bus.dc.set_high().is_ok()
        });
    }

    fn delay_ms(&mut self, ms: u32) {
        self.delay.delay_ms(ms);
    }

    fn write(&mut self, values: &[u8]) {
        self.check(|bus| bus.spi.write(values).is_ok());
    }

    fn end_data(&mut self) {
        self.check(|bus| bus.spi.flush().is_ok() && bus.cs.set_high().is_ok());
    }

    fn wait_busy(&mut self, operation: &str, require_assertion: bool) -> bool {
        let mut waited = 0;
        while !self.busy_asserted() && waited <= ASSERT_TIMEOUT_MS {
            self.delay.delay_ms(1);
            waited += 1;
        }
        if self.faulted {
            return false;
        }
        if !self.busy_asserted() {
            if require_assertion {
                log::error!("BUSY did not assert for {operation}");
            } else {
                log::debug!("BUSY did not assert for {operation}");
            }
            return !require_assertion;
        }
        self.wait_ready(operation)
    }

    fn wait_ready(&mut self, operation: &str) -> bool {
        let mut waited = 0;
        while self.busy_asserted() && waited <= self.complete_timeout_ms {
            self.delay.delay_ms(1);
            waited += 1;
        }
        if self.faulted || self.busy_asserted() {
            log::error!("BUSY did not complete for {operation}");
            return false;
        }
        true
    }
}
