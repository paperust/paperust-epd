//! E-paper panel controller drivers.
//!
//! Drivers talk to the panel through the [`Bus`] trait, so their command sequences can be
//! recorded and compared with the C++ firmware on a PC. [`SpiPanelBus`] implements the trait on
//! top of `embedded-hal`. [`probe`] identifies the controller before a driver touches it.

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
mod x4pro;

pub use bus::{Bus, SpiPanelBus};
pub use x4pro::X4ProDriver;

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

/// Operations of a panel driver. Every method returns `false` when the panel did not respond or
/// the call is not valid in the current state; the driver then forces a full refresh on the next
/// frame.
///
/// A grayscale frame takes four calls: [`Panel::display`] with the black-and-white frame, then
/// [`Panel::copy_grayscale_lsb`], [`Panel::copy_grayscale_msb`] and [`Panel::display_gray`].
/// [`Panel::cleanup_grayscale`] restores the black-and-white baseline afterwards;
/// [`gray::show_gray_frame`] makes these calls in the reader's order.
pub trait Panel {
    fn supports_grayscale(&self) -> bool;
    /// Shows a black-and-white frame. `turn_off` powers the panel drivers down after the refresh.
    fn display(&mut self, bus: &mut impl Bus, frame: &[u8], mode: RefreshMode, turn_off: bool) -> bool;
    /// Makes the next refresh a full one.
    fn request_resync(&mut self);
    fn copy_grayscale_lsb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> bool;
    fn copy_grayscale_msb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> bool;
    fn display_gray(&mut self, bus: &mut impl Bus, turn_off: bool) -> bool;
    fn cleanup_grayscale(&mut self, bus: &mut impl Bus, bw_frame: &[u8]) -> bool;
    /// Powers the panel down and puts the controller into deep sleep; only a reset wakes it.
    fn deep_sleep(&mut self, bus: &mut impl Bus) -> bool;
}
