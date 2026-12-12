//! Panel driver of Xteink X4 Pro, selected by the panel probe.

use crate::probe::{Report, X4ProPanel};
use crate::uc8179_x4pro::Uc8179X4Pro;
use crate::uc8279_x4pro::Uc8279X4Pro;
use crate::{Bus, Panel, RefreshMode};

/// One of the two X4 Pro controller drivers.
pub enum X4ProDriver {
    Uc8279(Uc8279X4Pro),
    Uc8179(Uc8179X4Pro),
}

impl X4ProDriver {
    /// Resets and configures the controller the probe found. Returns `None` for a panel without
    /// a driver (SSD1677), or when the grayscale buffer cannot be allocated.
    pub fn begin(bus: &mut impl Bus, report: &Report) -> Option<Self> {
        match report.x4pro_panel() {
            X4ProPanel::Uc8279 => {
                let mut driver = Uc8279X4Pro::new();
                driver.begin(bus, report.lut_version(), true).then_some(Self::Uc8279(driver))
            }
            X4ProPanel::Uc8179 => {
                let mut driver = Uc8179X4Pro::new();
                driver.begin(bus).then_some(Self::Uc8179(driver))
            }
            X4ProPanel::Ssd1677 => None,
        }
    }

    pub fn name(&self) -> &'static str {
        match self {
            Self::Uc8279(_) => "UC8279",
            Self::Uc8179(_) => "UC8179",
        }
    }
}

macro_rules! delegate {
    ($self:ident, $driver:ident => $call:expr) => {
        match $self {
            X4ProDriver::Uc8279($driver) => $call,
            X4ProDriver::Uc8179($driver) => $call,
        }
    };
}

impl Panel for X4ProDriver {
    fn supports_grayscale(&self) -> bool {
        delegate!(self, driver => driver.supports_grayscale())
    }

    fn display(&mut self, bus: &mut impl Bus, frame: &[u8], mode: RefreshMode, turn_off: bool) -> bool {
        delegate!(self, driver => driver.display(bus, frame, mode, turn_off))
    }

    fn request_resync(&mut self) {
        delegate!(self, driver => driver.request_resync());
    }

    fn copy_grayscale_lsb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> bool {
        delegate!(self, driver => driver.copy_grayscale_lsb(bus, plane))
    }

    fn copy_grayscale_msb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> bool {
        delegate!(self, driver => driver.copy_grayscale_msb(bus, plane))
    }

    fn display_gray(&mut self, bus: &mut impl Bus, turn_off: bool) -> bool {
        delegate!(self, driver => driver.display_gray(bus, turn_off))
    }

    fn cleanup_grayscale(&mut self, bus: &mut impl Bus, bw_frame: &[u8]) -> bool {
        delegate!(self, driver => driver.cleanup_grayscale(bus, bw_frame))
    }

    fn deep_sleep(&mut self, bus: &mut impl Bus) -> bool {
        delegate!(self, driver => driver.deep_sleep(bus))
    }
}
