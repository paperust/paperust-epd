//! The order in which a page with anti-aliased text goes up, as `ReaderState` of the C++
//! firmware showed it: the black-and-white frame first, then the two grayscale planes on top of
//! it, then the black-and-white frame again as the base for the next differential refresh.
//! [`Panel::show`](crate::Panel::show) with [`FrameRef::Gray4`] follows it.
//!
//! One framebuffer is enough: the planes are drawn into it one after another, each when the
//! panel needs it.

use crate::{Bus, FrameRef, Panel, PanelError, RefreshMode};

/// A picture of the page that the panel needs during a grayscale frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Plane {
    /// The black-and-white frame.
    Bw,
    /// The black-and-white frame with the area of the pictures left white.
    BwWithoutImages,
    /// The least significant grayscale plane.
    GrayLsb,
    /// The most significant grayscale plane.
    GrayMsb,
}

/// Draws the planes of the page. Each call may reuse the buffer of the call before.
pub trait PlaneSource {
    fn plane(&mut self, plane: Plane) -> &[u8];
}

/// The steps of a frame that [`show`] makes in order; each driver implements them on its own
/// methods.
pub(crate) trait Steps: Panel {
    /// Shows a black-and-white frame.
    fn bw(&mut self, bus: &mut impl Bus, frame: &[u8], mode: RefreshMode, turn_off: bool) -> Result<(), PanelError>;
    /// Sends the least significant grayscale plane.
    fn gray_lsb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> Result<(), PanelError>;
    /// Sends the most significant grayscale plane.
    fn gray_msb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> Result<(), PanelError>;
    /// Drives the grayscale planes sent before.
    fn refresh_gray(&mut self, bus: &mut impl Bus, turn_off: bool) -> Result<(), PanelError>;
    /// Restores the black-and-white frame as the base of the next differential refresh.
    fn restore_bw(&mut self, bus: &mut impl Bus, bw_frame: &[u8]) -> Result<(), PanelError>;
}

/// The result of a driver step that answers with a flag: a step that failed with a buffer of
/// the right size failed on the controller.
pub(crate) fn outcome(ok: bool, size_ok: bool) -> Result<(), PanelError> {
    match (ok, size_ok) {
        (true, _) => Ok(()),
        (false, false) => Err(PanelError::FrameSize),
        (false, true) => Err(PanelError::Busy),
    }
}

/// [`Panel::show`] on the steps of a driver.
pub(crate) fn show(
    panel: &mut impl Steps,
    bus: &mut impl Bus,
    frame: FrameRef<'_>,
    mode: RefreshMode,
    turn_off: bool,
) -> Result<(), PanelError> {
    let (source, pictures) = match frame {
        FrameRef::Mono(frame) => return panel.bw(bus, frame, mode, turn_off),
        FrameRef::Gray4 { planes, .. } if !panel.supports_grayscale() => {
            return panel.bw(bus, planes.plane(Plane::Bw), mode, turn_off);
        }
        FrameRef::Gray4 { planes, pictures } => (planes, pictures),
    };
    // Every step runs even when one before it failed, as in the C++ firmware, whose renderer
    // ignored the results; the driver checks its own state.
    let mut result = if pictures {
        let blanked = panel.bw(bus, source.plane(Plane::BwWithoutImages), RefreshMode::Fast, turn_off);
        let whole = panel.bw(bus, source.plane(Plane::Bw), RefreshMode::Fast, turn_off);
        blanked.and(whole)
    } else {
        panel.bw(bus, source.plane(Plane::Bw), mode, turn_off)
    };
    let lsb = panel.gray_lsb(bus, source.plane(Plane::GrayLsb));
    result = result.and(lsb);
    let msb = panel.gray_msb(bus, source.plane(Plane::GrayMsb));
    result = result.and(msb);
    let refreshed = panel.refresh_gray(bus, turn_off);
    result = result.and(refreshed);
    let restored = panel.restore_bw(bus, source.plane(Plane::Bw));
    result.and(restored)
}
