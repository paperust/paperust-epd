//! UC8179 controller of the Xteink X4 Pro panel (800x480 visible, 600 addressed gate lines).
//!
//! Port of `Uc8179X4ProDriver` from the C++ firmware, which selectively ports the UC8179 X4 Pro
//! path of the FreeInk SDK (revision 6fabbec80c4d0d7cb6654046caef367a3c750c36, MIT).
//! `tests/trace.rs` checks that both drivers send identical bus traffic.
//!
//! Unlike the UC8279 variant, this panel takes the rows bottom-up, followed by white rows for
//! the unused gate lines.

use crate::gray::{self, Steps, outcome};
use crate::lut::{Lut, lut};
use crate::{Bus, FrameRef, Panel, PanelError, RefreshMode};

pub const WIDTH: usize = 800;
pub const HEIGHT: usize = 480;
pub const ADDRESSED_HEIGHT: usize = 600;
pub const WIDTH_BYTES: usize = WIDTH / 8;
/// Size of one frame or grayscale plane in bytes.
pub const BUFFER_SIZE: usize = WIDTH_BYTES * HEIGHT;

const CMD_PANEL_SETTING: u8 = 0x00;
const CMD_POWER_OFF: u8 = 0x02;
const CMD_POWER_OFF_SEQUENCE: u8 = 0x03;
const CMD_POWER_ON: u8 = 0x04;
const CMD_BOOSTER_SOFT_START: u8 = 0x06;
const CMD_DEEP_SLEEP: u8 = 0x07;
const CMD_DTM1: u8 = 0x10;
const CMD_DISPLAY_REFRESH: u8 = 0x12;
const CMD_DTM2: u8 = 0x13;
const CMD_VCOM_DATA_INTERVAL: u8 = 0x50;
const CMD_RESOLUTION: u8 = 0x61;
const CMD_GATE_SOURCE_START: u8 = 0x65;
const CMD_PARTIAL_WINDOW: u8 = 0x90;
const CMD_PARTIAL_IN: u8 = 0x91;
const CMD_PARTIAL_OUT: u8 = 0x92;
const CMD_CCSET: u8 = 0xE0;
const CMD_GATE_SCAN: u8 = 0xE1;
const CMD_POWER_SAVE: u8 = 0xE3;
const CMD_TSSET: u8 = 0xE5;

const PANEL_SETTING_LUT_FROM_REGISTER: [u8; 2] = [0x3F, 0x0A];
const PANEL_SETTING_LUT_FROM_OTP: [u8; 2] = [0x1F, 0x0A];
/// VCOM and data interval while a refresh runs and while the panel idles.
const CDI_ACTIVE: [u8; 2] = [0x29, 0x07];
const CDI_IDLE: [u8; 2] = [0xA9, 0x07];
const PARTIAL_WINDOW_FULL_SCREEN: [u8; 9] = [0x00, 0x00, 0x03, 0x1F, 0x00, 0x00, 0x01, 0xDF, 0x01];

const LUT_SIZE: usize = 42;

#[rustfmt::skip]
const GRAY_LUTS: [Lut<LUT_SIZE>; 5] = [
    lut(0x20, [0x00, 0x02, 0x02, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01]),
    lut(0x21, [0x08, 0x02, 0x02, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01]),
    lut(0x22, [0x20, 0x02, 0x02, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01]),
    lut(0x23, [0x20, 0x02, 0x02, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01]),
    lut(0x24, [0x00, 0x02, 0x02, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01]),
];

#[rustfmt::skip]
const GRAY_PRE_BW: [Lut<LUT_SIZE>; 5] = [
    lut(0x20, [0x00, 0x06, 0x01, 0x06, 0x06, 0x01, 0x00, 0x02, 0x04, 0x00, 0x00, 0x01]),
    lut(0x21, [0x20, 0x06, 0x01, 0x06, 0x06, 0x01, 0x00, 0x02, 0x04, 0x00, 0x00, 0x01]),
    lut(0x22, [0xAA, 0x06, 0x01, 0x06, 0x06, 0x01, 0xA0, 0x02, 0x04, 0x00, 0x00, 0x01]),
    lut(0x23, [0x55, 0x06, 0x01, 0x06, 0x06, 0x01, 0x50, 0x02, 0x04, 0x00, 0x00, 0x01]),
    lut(0x24, [0x00, 0x06, 0x01, 0x06, 0x06, 0x01, 0x10, 0x02, 0x04, 0x00, 0x00, 0x01]),
];

/// Driver state. The methods are the steps of the C++ driver: each returns `false` when the
/// panel did not respond or the call is not valid in the current state, and the driver then
/// forces a full refresh on the next frame. [`Panel::show`] makes them in the right order.
pub struct Uc8179X4Pro {
    /// Copy of the last black-and-white frame, the base for grayscale planes.
    gray_base: Option<Box<[u8]>>,
    gray_base_valid: bool,
    absolute_gray_planes: bool,
    screen_on: bool,
    need_full_clear: bool,
    old_plane_valid: bool,
    redrive_after_gray: bool,
    lsb_valid: bool,
    msb_valid: bool,
}

impl Default for Uc8179X4Pro {
    fn default() -> Self {
        Self::new()
    }
}

impl Uc8179X4Pro {
    pub const fn new() -> Self {
        Self {
            gray_base: None,
            gray_base_valid: false,
            absolute_gray_planes: false,
            screen_on: false,
            need_full_clear: true,
            old_plane_valid: false,
            redrive_after_gray: false,
            lsb_valid: false,
            msb_valid: false,
        }
    }

    /// Resets and configures the controller. Returns `false` if the grayscale base buffer cannot
    /// be allocated.
    pub fn begin(&mut self, bus: &mut impl Bus) -> bool {
        if self.gray_base.is_none() {
            let mut base = Vec::new();
            if base.try_reserve_exact(BUFFER_SIZE).is_err() {
                return false;
            }
            base.resize(BUFFER_SIZE, 0);
            self.gray_base = Some(base.into_boxed_slice());
        }
        bus.reset(50);
        bus.command_data(CMD_PANEL_SETTING, &PANEL_SETTING_LUT_FROM_REGISTER);
        bus.command_data(CMD_RESOLUTION, &[0x03, 0x20, 0x02, 0x58]);
        bus.command_data(CMD_GATE_SOURCE_START, &[0x00, 0x00, 0x00, 0x00]);
        bus.command_data(CMD_POWER_OFF_SEQUENCE, &[0x20]);
        bus.command_data(CMD_BOOSTER_SOFT_START, &[0x25, 0x25, 0x3C, 0x25]);
        bus.command_data(CMD_GATE_SCAN, &[0x02]);
        bus.command_data(CMD_POWER_SAVE, &[0x22]);
        *self = Self { gray_base: self.gray_base.take(), ..Self::new() };
        true
    }

    /// First black-and-white frame after a grayscale refresh: a precondition waveform moves the
    /// gray pixels to the new frame.
    fn transition_grayscale_base(&mut self, bus: &mut impl Bus, frame: &[u8], turn_off: bool) -> bool {
        if !bus.wait_ready("8179_gray_pre_ready") {
            self.invalidate();
            return false;
        }

        stream_plane(bus, CMD_DTM2, frame, false);
        bus.command(CMD_PARTIAL_IN);
        bus.command_data(CMD_PARTIAL_WINDOW, &PARTIAL_WINDOW_FULL_SCREEN);
        bus.command_data(CMD_PANEL_SETTING, &PANEL_SETTING_LUT_FROM_REGISTER);
        bus.command(CMD_POWER_OFF_SEQUENCE);
        bus.data(&[0x20]);
        bus.command(CMD_GATE_SCAN);
        bus.data(&[0x02]);
        bus.command_data(CMD_VCOM_DATA_INTERVAL, &CDI_ACTIVE);
        bus.command(CMD_CCSET);
        bus.data(&[0x02]);
        bus.command(CMD_TSSET);
        bus.data(&[0x5A]);
        for lut in &GRAY_PRE_BW {
            bus.command_data(lut.command, &lut.payload);
        }

        if !self.power_on(bus, "8179_gray_pre_PON") {
            return false;
        }
        bus.command(CMD_DISPLAY_REFRESH);
        if !bus.wait_busy("8179_gray_pre_DRF", true) {
            self.invalidate();
            return false;
        }
        bus.command(CMD_PARTIAL_OUT);
        bus.command_data(CMD_VCOM_DATA_INTERVAL, &CDI_IDLE);
        stream_plane(bus, CMD_DTM1, frame, false);
        self.old_plane_valid = true;
        self.need_full_clear = false;
        self.redrive_after_gray = false;

        self.finish(bus, turn_off)
    }

    fn power_on(&mut self, bus: &mut impl Bus, operation: &str) -> bool {
        if self.screen_on {
            return true;
        }
        bus.command(CMD_POWER_ON);
        if !bus.wait_busy(operation, true) {
            self.screen_on = false;
            self.invalidate();
            return false;
        }
        self.screen_on = true;
        true
    }

    fn finish(&mut self, bus: &mut impl Bus, turn_off: bool) -> bool {
        if turn_off {
            bus.command(CMD_POWER_OFF);
            if !bus.wait_busy("8179_POF", true) {
                self.invalidate();
                return false;
            }
            self.screen_on = false;
        }
        true
    }

    fn invalidate(&mut self) {
        self.old_plane_valid = false;
        self.need_full_clear = true;
        self.gray_base_valid = false;
        self.absolute_gray_planes = false;
        self.lsb_valid = false;
        self.msb_valid = false;
    }
}

impl Uc8179X4Pro {
    /// Shows a black-and-white frame of [`BUFFER_SIZE`] bytes. `turn_off` powers the panel
    /// drivers down after the refresh.
    pub fn display(&mut self, bus: &mut impl Bus, frame: &[u8], mode: RefreshMode, turn_off: bool) -> bool {
        let Some(base) = self.gray_base.as_deref_mut() else { return false };
        if frame.len() != BUFFER_SIZE {
            return false;
        }
        base.copy_from_slice(frame);
        self.gray_base_valid = true;
        self.absolute_gray_planes = false;
        self.lsb_valid = false;
        self.msb_valid = false;

        if mode == RefreshMode::Fast && self.redrive_after_gray && self.old_plane_valid && !self.need_full_clear {
            return self.transition_grayscale_base(bus, frame, turn_off);
        }

        let fast = mode == RefreshMode::Fast && self.old_plane_valid && !self.need_full_clear;
        stream_plane(bus, CMD_DTM2, frame, false);
        if !fast {
            if mode == RefreshMode::Half {
                stream_plane(bus, CMD_DTM1, frame, true);
            } else {
                fill_plane(bus, CMD_DTM1, 0xFF);
            }
        }

        bus.command_data(CMD_VCOM_DATA_INTERVAL, &CDI_ACTIVE);
        bus.command(CMD_CCSET);
        bus.data(&[0x02]);
        bus.command(CMD_TSSET);
        bus.data(&[if fast { 0x5A } else { 0x1E }]);
        bus.command_data(CMD_PANEL_SETTING, &PANEL_SETTING_LUT_FROM_OTP);
        if fast {
            bus.command(CMD_POWER_OFF_SEQUENCE);
            bus.data(&[0x20]);
            bus.command(CMD_GATE_SCAN);
            bus.data(&[0x02]);
        }

        if !self.power_on(bus, "8179_PON") {
            return false;
        }
        if fast {
            bus.command(CMD_PARTIAL_IN);
        }
        bus.command(CMD_DISPLAY_REFRESH);
        if !bus.wait_busy("8179_DRF", true) {
            self.invalidate();
            return false;
        }
        if fast {
            bus.command(CMD_PARTIAL_OUT);
        }
        bus.command_data(CMD_VCOM_DATA_INTERVAL, &CDI_IDLE);
        stream_plane(bus, CMD_DTM1, frame, false);
        self.old_plane_valid = true;
        self.need_full_clear = false;
        self.redrive_after_gray = false;

        self.finish(bus, turn_off)
    }

    /// Makes the next refresh a full one.
    pub fn request_resync(&mut self) {
        self.need_full_clear = true;
    }

    /// Sends the least significant grayscale plane. Call after [`Uc8179X4Pro::display`].
    pub fn copy_grayscale_lsb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> bool {
        if plane.len() != BUFFER_SIZE || !self.gray_base_valid {
            return false;
        }
        let Some(base) = self.gray_base.as_deref_mut() else { return false };
        if !bus.wait_ready("8179_gray_lsb") {
            self.invalidate();
            return false;
        }
        for (base, plane) in base.iter_mut().zip(plane) {
            *base |= plane;
        }
        stream_plane(bus, CMD_DTM1, base, false);
        // LSB overwrites DTM1, so the resident black-and-white old plane is gone.
        self.old_plane_valid = false;
        self.gray_base_valid = false;
        self.absolute_gray_planes = true;
        self.lsb_valid = true;
        self.msb_valid = false;
        true
    }

    /// Sends the most significant grayscale plane. Call after
    /// [`Uc8179X4Pro::copy_grayscale_lsb`].
    pub fn copy_grayscale_msb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> bool {
        if plane.len() != BUFFER_SIZE || !self.absolute_gray_planes || !self.lsb_valid {
            return false;
        }
        let Some(base) = self.gray_base.as_deref_mut() else { return false };
        if !bus.wait_ready("8179_gray_msb") {
            self.invalidate();
            return false;
        }
        stream_rows(bus, CMD_DTM2, |row, buffer| {
            let range = row * WIDTH_BYTES..(row + 1) * WIDTH_BYTES;
            for ((out, a), b) in buffer.iter_mut().zip(&base[range.clone()]).zip(&plane[range]) {
                *out = a ^ b;
            }
        });
        for (base, plane) in base.iter_mut().zip(plane) {
            *base &= *base ^ plane;
        }
        self.gray_base_valid = true;
        self.msb_valid = true;
        true
    }

    /// Drives the grayscale planes sent before.
    pub fn display_gray(&mut self, bus: &mut impl Bus, turn_off: bool) -> bool {
        if !self.lsb_valid || !self.msb_valid || !self.gray_base_valid {
            return false;
        }
        if !bus.wait_ready("8179_gray_ready") {
            self.invalidate();
            return false;
        }

        bus.command_data(CMD_PANEL_SETTING, &PANEL_SETTING_LUT_FROM_REGISTER);
        for lut in &GRAY_LUTS {
            bus.command_data(lut.command, &lut.payload);
        }
        bus.command_data(CMD_VCOM_DATA_INTERVAL, &CDI_ACTIVE);

        if !self.power_on(bus, "8179_gray_PON") {
            return false;
        }
        bus.command(CMD_DISPLAY_REFRESH);
        if !bus.wait_busy("8179_gray_DRF", true) {
            self.invalidate();
            return false;
        }
        if let Some(base) = self.gray_base.as_deref() {
            stream_plane(bus, CMD_DTM1, base, false);
            stream_plane(bus, CMD_DTM2, base, false);
        }
        self.old_plane_valid = true;
        self.need_full_clear = false;
        self.redrive_after_gray = true;
        self.lsb_valid = false;
        self.msb_valid = false;
        self.absolute_gray_planes = false;

        self.finish(bus, turn_off)
    }

    /// Restores the black-and-white previous plane after grayscale planes replaced it.
    pub fn cleanup_grayscale(&mut self, bus: &mut impl Bus, bw_frame: &[u8]) -> bool {
        if bw_frame.len() != BUFFER_SIZE {
            self.invalidate();
            return false;
        }
        if self.old_plane_valid {
            return true;
        }
        if !bus.wait_ready("8179_gray_cleanup") {
            self.invalidate();
            return false;
        }
        stream_plane(bus, CMD_DTM1, bw_frame, false);
        stream_plane(bus, CMD_DTM2, bw_frame, false);
        self.old_plane_valid = true;
        self.need_full_clear = false;
        true
    }

    /// Powers the panel down and puts the controller into deep sleep. Only a reset
    /// ([`Uc8179X4Pro::begin`]) wakes it.
    pub fn deep_sleep(&mut self, bus: &mut impl Bus) -> bool {
        if self.screen_on {
            bus.command(CMD_POWER_OFF);
            if !bus.wait_busy("8179_power_down", true) {
                self.invalidate();
                return false;
            }
        }
        bus.command(CMD_DEEP_SLEEP);
        bus.data(&[0xA5]);
        self.screen_on = false;
        self.invalidate();
        self.redrive_after_gray = false;
        true
    }
}

impl Panel for Uc8179X4Pro {
    fn supports_grayscale(&self) -> bool {
        true
    }

    fn show(
        &mut self,
        bus: &mut impl Bus,
        frame: FrameRef<'_>,
        mode: RefreshMode,
        turn_off: bool,
    ) -> Result<(), PanelError> {
        gray::show(self, bus, frame, mode, turn_off)
    }

    fn request_resync(&mut self) {
        Uc8179X4Pro::request_resync(self);
    }

    fn deep_sleep(&mut self, bus: &mut impl Bus) -> Result<(), PanelError> {
        outcome(Uc8179X4Pro::deep_sleep(self, bus), true)
    }
}

impl Steps for Uc8179X4Pro {
    fn bw(&mut self, bus: &mut impl Bus, frame: &[u8], mode: RefreshMode, turn_off: bool) -> Result<(), PanelError> {
        if self.gray_base.is_none() {
            return Err(PanelError::NotStarted);
        }
        outcome(self.display(bus, frame, mode, turn_off), frame.len() == BUFFER_SIZE)
    }

    fn gray_lsb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> Result<(), PanelError> {
        outcome(self.copy_grayscale_lsb(bus, plane), plane.len() == BUFFER_SIZE)
    }

    fn gray_msb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> Result<(), PanelError> {
        outcome(self.copy_grayscale_msb(bus, plane), plane.len() == BUFFER_SIZE)
    }

    fn refresh_gray(&mut self, bus: &mut impl Bus, turn_off: bool) -> Result<(), PanelError> {
        outcome(self.display_gray(bus, turn_off), true)
    }

    fn restore_bw(&mut self, bus: &mut impl Bus, bw_frame: &[u8]) -> Result<(), PanelError> {
        outcome(self.cleanup_grayscale(bus, bw_frame), bw_frame.len() == BUFFER_SIZE)
    }
}

/// Sends the visible rows bottom-up, then white rows for the remaining gate lines.
fn stream_rows(bus: &mut impl Bus, command: u8, mut row: impl FnMut(usize, &mut [u8; WIDTH_BYTES])) {
    let mut buffer = [0u8; WIDTH_BYTES];
    bus.begin_data(command);
    for index in (0..HEIGHT).rev() {
        row(index, &mut buffer);
        bus.write(&buffer);
    }
    for _ in HEIGHT..ADDRESSED_HEIGHT {
        bus.write(&[0xFF; WIDTH_BYTES]);
    }
    bus.end_data();
}

fn stream_plane(bus: &mut impl Bus, command: u8, plane: &[u8], invert: bool) {
    stream_rows(bus, command, |index, buffer| {
        let source = &plane[index * WIDTH_BYTES..(index + 1) * WIDTH_BYTES];
        for (out, value) in buffer.iter_mut().zip(source) {
            *out = if invert { !value } else { *value };
        }
    });
}

fn fill_plane(bus: &mut impl Bus, command: u8, value: u8) {
    let row = [value; WIDTH_BYTES];
    bus.begin_data(command);
    for _ in 0..ADDRESSED_HEIGHT {
        bus.write(&row);
    }
    bus.end_data();
}
