//! Any of the drivers of this crate, chosen for the controller found on the board.

use crate::probe::{Report, X4ProPanel};
use crate::ssd1677::Ssd1677Driver;
use crate::uc8179_x4pro::Uc8179X4Pro;
use crate::uc8253_x3::Uc8253Driver;
use crate::uc8279_x3::Uc8279X3;
use crate::uc8279_x4pro::Uc8279X4Pro;
use crate::x3_controller::Controller;
use crate::{Bus, FrameRef, Panel, PanelError, RefreshMode};

/// The driver of the panel on the board. [`AnyPanel::for_x4pro`] picks it from the probe report;
/// on X3 the caller decides between the two controllers ([`crate::x3_controller`]) and
/// [`AnyPanel::for_x3`] makes the driver.
pub enum AnyPanel {
    /// X4 Pro with a UC8279.
    Uc8279X4Pro(Uc8279X4Pro),
    /// X4 Pro with a UC8179.
    Uc8179X4Pro(Uc8179X4Pro),
    /// X3 with a UC8279.
    Uc8279X3(Uc8279X3),
    /// X3 with a UC8253.
    Uc8253X3(Uc8253Driver),
    /// X4 with an SSD1677.
    Ssd1677(Ssd1677Driver),
}

/// SPI clock, RESET pulse and BUSY polarity of a controller (`DisplayConfig::spiHz` of the C++
/// profiles, `resetDisplay` of `Display.cpp`), for [`crate::SpiPanelBus`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BusTiming {
    pub spi_hz: u32,
    /// The `reset_low_ms` of [`crate::SpiPanelBus::new`].
    pub reset_low_ms: u16,
    /// [`crate::SpiPanelBus::with_display_reset`]: 20 ms edges around the RESET pulse.
    pub display_reset: bool,
    /// [`crate::SpiPanelBus::with_busy_high`]: BUSY high while working and the longest wait
    /// for it, in milliseconds.
    pub busy_high_ms: Option<u32>,
}

impl AnyPanel {
    /// The driver of the X4 Pro controller the probe found, with the LUT version it read. Not
    /// started yet: see [`AnyPanel::begin`]. An SSD1677 on an X4 Pro has no driver.
    pub fn for_x4pro(report: &Report) -> Result<Self, PanelError> {
        match report.x4pro_panel() {
            X4ProPanel::Uc8279 => Ok(Self::Uc8279X4Pro(Uc8279X4Pro::with_config(report.lut_version(), true))),
            X4ProPanel::Uc8179 => Ok(Self::Uc8179X4Pro(Uc8179X4Pro::new())),
            X4ProPanel::Ssd1677 => Err(PanelError::Unsupported),
        }
    }

    /// The driver of an X3 panel with `controller`.
    pub fn for_x3(controller: Controller) -> Self {
        match controller {
            Controller::Uc8279X3 => Self::Uc8279X3(Uc8279X3::new()),
            Controller::Uc8253 => Self::Uc8253X3(Uc8253Driver::new()),
        }
    }

    /// The driver of the X4 panel: SSD1677, 800x480.
    pub fn for_x4() -> Self {
        Self::Ssd1677(Ssd1677Driver::new(800, 480))
    }

    /// The bus timing the controller needs.
    pub fn timing(&self) -> BusTiming {
        match self {
            Self::Uc8279X4Pro(_) | Self::Uc8179X4Pro(_) => {
                BusTiming { spi_hz: 20_000_000, reset_low_ms: 10, display_reset: false, busy_high_ms: None }
            }
            Self::Uc8279X3(_) => {
                BusTiming { spi_hz: 20_000_000, reset_low_ms: 10, display_reset: false, busy_high_ms: None }
            }
            Self::Uc8253X3(_) => {
                BusTiming { spi_hz: 10_000_000, reset_low_ms: 10, display_reset: true, busy_high_ms: None }
            }
            Self::Ssd1677(_) => {
                BusTiming { spi_hz: 10_000_000, reset_low_ms: 2, display_reset: true, busy_high_ms: Some(10_000) }
            }
        }
    }

    /// Resets and configures the controller.
    pub fn begin(&mut self, bus: &mut impl Bus) -> Result<(), PanelError> {
        let started = match self {
            Self::Uc8279X4Pro(driver) => driver.begin_configured(bus),
            Self::Uc8179X4Pro(driver) => driver.begin(bus),
            Self::Uc8279X3(driver) => {
                driver.begin(bus);
                true
            }
            Self::Uc8253X3(driver) => driver.begin(bus),
            Self::Ssd1677(driver) => driver.begin(bus),
        };
        match (started, self) {
            (true, _) => Ok(()),
            // The X4 Pro drivers fail only to allocate their copy of the frame.
            (false, Self::Uc8279X4Pro(_) | Self::Uc8179X4Pro(_)) => Err(PanelError::OutOfMemory),
            (false, _) => Err(PanelError::Busy),
        }
    }

    /// Whether [`AnyPanel::restore_baseline`] can take the picture on the panel back: UC8279 on
    /// X4 Pro and UC8253. Draw that picture only then.
    pub fn can_restore_baseline(&self) -> bool {
        matches!(self, Self::Uc8279X4Pro(_) | Self::Uc8253X3(_))
    }

    /// After a reset, takes `frame`, the picture the panel still shows, back as the base of a
    /// differential refresh, without a refresh (`restoreMonochromeBaseline`). True if the next
    /// refresh may be fast. Only UC8279 on X4 Pro and UC8253 can; the others need a full refresh,
    /// as in C++.
    pub fn restore_baseline(&mut self, bus: &mut impl Bus, frame: &[u8]) -> bool {
        match self {
            Self::Uc8279X4Pro(driver) => driver.cleanup_grayscale(bus, frame),
            Self::Uc8253X3(driver) => driver.restore_monochrome_baseline(bus, frame),
            Self::Uc8179X4Pro(_) | Self::Uc8279X3(_) | Self::Ssd1677(_) => false,
        }
    }

    /// The controller's name, for the log.
    pub fn name(&self) -> &'static str {
        match self {
            Self::Uc8279X4Pro(_) => "UC8279",
            Self::Uc8179X4Pro(_) => "UC8179",
            Self::Uc8279X3(_) => "UC8279 (X3)",
            Self::Uc8253X3(_) => "UC8253",
            Self::Ssd1677(_) => "SSD1677",
        }
    }
}

macro_rules! delegate {
    ($self:ident, $driver:ident => $call:expr) => {
        match $self {
            AnyPanel::Uc8279X4Pro($driver) => $call,
            AnyPanel::Uc8179X4Pro($driver) => $call,
            AnyPanel::Uc8279X3($driver) => $call,
            AnyPanel::Uc8253X3($driver) => $call,
            AnyPanel::Ssd1677($driver) => $call,
        }
    };
}

impl Panel for AnyPanel {
    fn supports_grayscale(&self) -> bool {
        delegate!(self, driver => Panel::supports_grayscale(driver))
    }

    fn show(
        &mut self,
        bus: &mut impl Bus,
        frame: FrameRef<'_>,
        mode: RefreshMode,
        turn_off: bool,
    ) -> Result<(), PanelError> {
        delegate!(self, driver => driver.show(bus, frame, mode, turn_off))
    }

    fn request_resync(&mut self) {
        delegate!(self, driver => Panel::request_resync(driver));
    }

    fn deep_sleep(&mut self, bus: &mut impl Bus) -> Result<(), PanelError> {
        delegate!(self, driver => Panel::deep_sleep(driver, bus))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::probe::{MTP_SIZE, Sample, Verdict};

    /// Records the bus operations; every wait succeeds.
    #[derive(Default)]
    struct Log(Vec<String>);

    impl Bus for Log {
        fn reset(&mut self, extra_settle_ms: u16) {
            self.0.push(format!("reset {extra_settle_ms}"));
        }
        fn command(&mut self, command: u8) {
            self.0.push(format!("cmd {command:02x}"));
        }
        fn data(&mut self, values: &[u8]) {
            self.0.push(format!("data {values:02x?}"));
        }
        fn command_data(&mut self, command: u8, values: &[u8]) {
            self.0.push(format!("cmddata {command:02x} {values:02x?}"));
        }
        fn begin_data(&mut self, command: u8) {
            self.0.push(format!("begin {command:02x}"));
        }
        fn begin_command_data(&mut self, command: u8) {
            self.0.push(format!("begin cmddata {command:02x}"));
        }
        fn write(&mut self, values: &[u8]) {
            self.0.push(format!("write {}", values.len()));
        }
        fn end_data(&mut self) {
            self.0.push("end".into());
        }
        fn wait_busy(&mut self, operation: &str, _require_assertion: bool) -> bool {
            self.0.push(format!("wait {operation}"));
            true
        }
        fn wait_ready(&mut self, operation: &str) -> bool {
            self.0.push(format!("ready {operation}"));
            true
        }
        fn delay_ms(&mut self, ms: u32) {
            self.0.push(format!("delay {ms}"));
        }
    }

    fn report(verdict: Verdict, lut_version: u8) -> Report {
        let pass = Sample { ver: [0, 0, lut_version, 0, 0], flg: 0 };
        Report { pass1: pass, pass2: pass, mtp_valid: false, mtp: [0; MTP_SIZE], mtp_repeatable: false, verdict }
    }

    #[test]
    fn x4pro_driver_follows_the_probe() {
        let panel = AnyPanel::for_x4pro(&report(Verdict::Uc8279Confirmed, 0x68)).map(|panel| panel.name());
        assert_eq!(panel, Ok("UC8279"));
        let panel = AnyPanel::for_x4pro(&report(Verdict::Uc8279Confirmed, 0x01)).map(|panel| panel.name());
        assert_eq!(panel, Ok("UC8179"));
        let panel = AnyPanel::for_x4pro(&report(Verdict::Uc8253StableDefault, 0x68)).map(|panel| panel.name());
        assert_eq!(panel, Err(PanelError::Unsupported));
    }

    #[test]
    fn sends_what_the_driver_sends() {
        // UC8279 with the LUT version of the probe: no grayscale waveform without the PLL.
        let mut panel = AnyPanel::Uc8279X4Pro(Uc8279X4Pro::with_config(0x01, false));
        let mut driver = Uc8279X4Pro::new();
        let (mut through_any, mut direct) = (Log::default(), Log::default());
        assert_eq!(panel.begin(&mut through_any), Ok(()));
        assert!(driver.begin(&mut direct, 0x01, false));
        assert!(!panel.supports_grayscale());

        let frame = vec![0x55; crate::FRAME_SIZE_800X480];
        let shown = panel.show(&mut through_any, FrameRef::Mono(&frame), RefreshMode::Full, true);
        assert_eq!(shown, Ok(()));
        assert!(driver.display(&mut direct, &frame, RefreshMode::Full, true));
        assert_eq!(panel.deep_sleep(&mut through_any), Ok(()));
        assert!(driver.deep_sleep(&mut direct));
        assert_eq!(through_any.0, direct.0);
    }

    #[test]
    fn a_frame_of_the_wrong_size_sends_nothing() {
        let mut panel = AnyPanel::for_x3(Controller::Uc8253);
        let mut bus = Log::default();
        assert_eq!(panel.begin(&mut bus), Ok(()));
        let before = bus.0.len();
        assert_eq!(panel.show(&mut bus, FrameRef::Mono(&[0; 10]), RefreshMode::Fast, true), Err(PanelError::FrameSize));
        assert_eq!(bus.0.len(), before);
    }
}
