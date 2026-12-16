//! E-paper panel controller drivers.
//!
//! Drivers talk to the panel through the [`Bus`] trait, so their command sequences can be
//! recorded and compared with snapshots on a PC. [`SpiPanelBus`] implements the trait on top of
//! `embedded-hal`. [`probe`] identifies the controller before a driver touches it, and
//! [`AnyPanel`] holds the driver chosen for it.

mod any;
mod bus;
pub mod gray;
mod lut;
pub mod probe;
pub mod ssd1677;
pub mod uc8179_x4pro;
pub mod uc8253_x3;
pub mod uc8279_x3;
pub mod uc8279_x4pro;
pub mod x3_controller;

use std::fmt;

pub use any::{AnyPanel, BusTiming};
pub use bus::{Bus, SpiPanelBus};

use gray::PlaneSource;

/// Size of one frame or grayscale plane of an 800x480 panel in bytes.
pub const FRAME_SIZE_800X480: usize = 800 / 8 * 480;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RefreshMode {
    /// Full waveform from a white previous plane.
    Full,
    /// Full waveform from the inverted frame as the previous plane.
    Half,
    /// Differential update; falls back to a full one when the previous plane is not valid.
    Fast,
}

/// Why a panel operation failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum PanelError {
    /// A frame or plane is not the size the controller takes; nothing of it was sent.
    FrameSize,
    /// The controller did not finish an operation: BUSY did not assert or did not release in
    /// time, or the bus failed while it was awaited ([`SpiPanelBus::faulted`]). The driver no
    /// longer trusts the previous frame in the controller, so its next refresh does not compare
    /// with it: a full refresh, or a half one on SSD1677. After a failed step of a grayscale
    /// frame, the steps that depend on it fail too and report this.
    Busy,
    /// The driver may not have been started with `begin`, or its start failed. Only the UC8179
    /// driver checks this; the others send the commands anyway.
    NotStarted,
    /// The driver could not allocate its copy of the frame.
    OutOfMemory,
    /// The probe found a controller that has no driver on this board.
    Unsupported,
}

impl fmt::Display for PanelError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            PanelError::FrameSize => "frame of the wrong size",
            PanelError::Busy => "the panel did not answer in time",
            PanelError::NotStarted => "the panel driver is not started",
            PanelError::OutOfMemory => "no memory for the panel driver",
            PanelError::Unsupported => "no driver for this panel controller",
        })
    }
}

impl std::error::Error for PanelError {}

/// A frame to show.
pub enum FrameRef<'a> {
    /// One bit per pixel in the controller's layout, a cleared bit black.
    Mono(&'a [u8]),
    /// Four gray levels: anti-aliased text, drawn plane by plane into one frame buffer when the
    /// panel needs each plane ([`gray::Plane`]). The panel shows the black-and-white frame,
    /// then the two grayscale planes on top of it, then keeps the black-and-white frame as the
    /// base of the next differential refresh. A panel without grayscale waveforms shows the
    /// black-and-white plane alone, in the refresh mode given to [`Panel::show`].
    Gray4 {
        planes: &'a mut dyn PlaneSource,
        /// The page has pictures: its black-and-white frame goes up in two fast refreshes, the
        /// first with the pictures blanked, and the refresh mode is not used, except by a panel
        /// without grayscale waveforms, which shows the black-and-white plane in it. A half
        /// refresh would set the particles too firmly for the grayscale waveform to adjust.
        pictures: bool,
    },
}

/// A panel driver. Every driver of this crate implements it, and [`AnyPanel`] holds any of them.
pub trait Panel {
    /// Whether the panel has grayscale waveforms for [`FrameRef::Gray4`].
    fn supports_grayscale(&self) -> bool;
    /// Shows `frame`. `mode` is the waveform of the black-and-white frame; `turn_off` powers
    /// the panel drivers down after the refresh. A grayscale frame runs all its steps even when
    /// one fails, as the reader of the C++ firmware did, and reports the first failure.
    fn show(
        &mut self,
        bus: &mut impl Bus,
        frame: FrameRef<'_>,
        mode: RefreshMode,
        turn_off: bool,
    ) -> Result<(), PanelError>;
    /// Makes the next refresh a full one.
    fn request_resync(&mut self);
    /// Powers the panel down and puts the controller into deep sleep; only a reset wakes it.
    fn deep_sleep(&mut self, bus: &mut impl Bus) -> Result<(), PanelError>;
}
