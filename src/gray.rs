//! The order in which the reader shows a page with anti-aliased text, as `ReaderState` of the
//! C++ firmware does: the black-and-white frame first, then the two grayscale planes on top of
//! it, then the black-and-white frame again as the base for the next differential refresh.
//!
//! One framebuffer is enough: the planes are drawn into it one after another, each when the
//! panel needs it.

use crate::{Bus, Panel, RefreshMode};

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

/// How the black-and-white frame goes up before the gray planes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GrayStart {
    /// One refresh of the frame, in the reader's usual mode.
    Refresh(RefreshMode),
    /// A page with pictures: a fast refresh with the pictures blanked, then a fast refresh of
    /// the whole frame. A half refresh would set the particles too firmly for the grayscale
    /// waveform to adjust.
    PicturesInTwoSteps,
}

/// Shows a page with anti-aliased text. Every step runs even when one before it failed, as in
/// the C++ firmware, whose renderer ignores the results; the driver checks its own state.
/// Returns whether every step succeeded.
pub fn show_gray_frame(
    panel: &mut impl Panel,
    bus: &mut impl Bus,
    source: &mut impl PlaneSource,
    start: GrayStart,
    turn_off: bool,
) -> bool {
    let mut ok = match start {
        GrayStart::Refresh(mode) => panel.display(bus, source.plane(Plane::Bw), mode, turn_off),
        GrayStart::PicturesInTwoSteps => {
            let blanked = panel.display(bus, source.plane(Plane::BwWithoutImages), RefreshMode::Fast, turn_off);
            panel.display(bus, source.plane(Plane::Bw), RefreshMode::Fast, turn_off) && blanked
        }
    };
    ok &= panel.copy_grayscale_lsb(bus, source.plane(Plane::GrayLsb));
    ok &= panel.copy_grayscale_msb(bus, source.plane(Plane::GrayMsb));
    ok &= panel.display_gray(bus, turn_off);
    ok &= panel.cleanup_grayscale(bus, source.plane(Plane::Bw));
    ok
}
