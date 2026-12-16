//! UC8279 controller of the Xteink X3 panel (792x528).
//!
//! Port of `Uc8279X3Driver` from the C++ firmware, which holds synchronous code of the FreeInk
//! SDK (commit df4a1b7, MIT). `tests/trace.rs` checks that both drivers send identical bus
//! traffic.
//!
//! The panel is mounted upside down: planes go to the controller from the last row up. DTM2
//! (0x13) holds the new frame, DTM1 (0x10) the previous one; a fast (DU) refresh drives only the
//! difference, so the driver tracks whether the previous plane in the controller is valid.

use crate::gray::{self, Steps, outcome};
use crate::lut::{Lut, lut};
use crate::{Bus, FrameRef, Panel, PanelError, RefreshMode};

pub const WIDTH: usize = 792;
pub const HEIGHT: usize = 528;
pub const WIDTH_BYTES: usize = 99;
/// Size of one frame or grayscale plane in bytes.
pub const BUFFER_SIZE: usize = WIDTH_BYTES * HEIGHT;
const _: () = assert!(WIDTH_BYTES * 8 == WIDTH);

const CMD_POWER_OFF: u8 = 0x02;
const CMD_POWER_ON: u8 = 0x04;
const CMD_DEEP_SLEEP: u8 = 0x07;
const CMD_DTM1: u8 = 0x10;
const CMD_DATA_STOP: u8 = 0x11;
const CMD_DISPLAY_REFRESH: u8 = 0x12;
const CMD_DTM2: u8 = 0x13;
const CMD_LUT_VCOM: u8 = 0x20;
const CMD_VCOM_DATA_INTERVAL: u8 = 0x50;
const CMD_PARTIAL_WINDOW: u8 = 0x90;
const CMD_PARTIAL_IN: u8 = 0x91;
const CMD_PARTIAL_OUT: u8 = 0x92;
const STREAM_CHUNK_SIZE: usize = 128;

const FULL_WINDOW: [u8; 9] = [0x00, 0x00, 0x03, 0x17, 0x00, 0x00, 0x02, 0x0F, 0x01];

const BANK_SIZE: usize = 42;
const GRAY_LUT_SIZE: usize = 49;

// Waveforms of the FreeInk SDK, as `Uc8279X3Luts.h`; the license is in the C++ tree,
// lib/EInkDisplay/FREEINK_LICENSE.
#[rustfmt::skip]
const BW_GC: [Lut<BANK_SIZE>; 5] = [
    lut(0x20, [0x01, 0x1A, 0x1A, 0x01, 0x00, 0x01, 0x01]),
    lut(0x21, [0x01, 0x5A, 0x9A, 0x01, 0x00, 0x01, 0x01]),
    lut(0x22, [0x01, 0x1A, 0x9A, 0x01, 0x00, 0x01, 0x01]),
    lut(0x23, [0x01, 0x1A, 0x5A, 0x01, 0x00, 0x01, 0x01]),
    lut(0x24, [0x01, 0x9A, 0x5A, 0x01, 0x00, 0x01, 0x01]),
];

#[rustfmt::skip]
const BW_DU: [Lut<BANK_SIZE>; 5] = [
    lut(0x20, [0x01, 0x07, 0x01, 0x06, 0x06, 0x01, 0x01, 0x01, 0x06, 0x01, 0x00, 0x00, 0x01]),
    lut(0x21, [0x01, 0x07, 0x81, 0x06, 0x06, 0x01, 0x01, 0x01, 0x06, 0x01, 0x00, 0x00, 0x01]),
    lut(0x22, [0x01, 0x87, 0x81, 0x86, 0x86, 0x01, 0x01, 0x01, 0x86, 0x01, 0x00, 0x00, 0x01]),
    lut(0x23, [0x01, 0x47, 0x41, 0x46, 0x46, 0x01, 0x01, 0x01, 0x46, 0x01, 0x00, 0x00, 0x01]),
    lut(0x24, [0x01, 0x07, 0x01, 0x06, 0x06, 0x01, 0x01, 0x01, 0x06, 0x01, 0x00, 0x00, 0x01]),
];

/// The grayscale tables, sent to 0x20..0x24 whole, 49 bytes each.
#[rustfmt::skip]
const XTF_AA: [[u8; GRAY_LUT_SIZE]; 5] = [
    gray_lut([0x01, 0x03, 0x02, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01]),
    gray_lut([0x01, 0x03, 0x02, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01]),
    gray_lut([0x01, 0x83, 0x82, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01]),
    gray_lut([0x01, 0x03, 0x82, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01]),
    gray_lut([0x01, 0x03, 0x02, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01]),
];

const fn gray_lut<const H: usize>(head: [u8; H]) -> [u8; GRAY_LUT_SIZE] {
    lut::<GRAY_LUT_SIZE, H>(0, head).payload
}

/// Commands and their data, as `kUc8279X3_Init`: command, length, bytes.
#[rustfmt::skip]
const INIT: [u8; 41] = [
    0x00, 2,    0x3F, 0x4A, 0x91, 0,    0x90, 9,    0x00, 0x00, 0x03, 0x17, 0x00, 0x00,
    0x02, 0x0F, 0x01, 0x03, 1,    0x20, 0x01, 5,    0x43, 0x00, 0x78, 0x78, 0x17, 0x82,
    1,    0x24, 0x06, 3,    0x25, 0x25, 0x3C, 0x30, 1,    0x0F, 0xE1, 1,    0x02,
];

const CDI_FIRST: u8 = 0x97;
const CDI_LATER: u8 = 0xD7;

/// Driver state, as the C++ driver keeps it.
#[derive(Debug)]
pub struct Uc8279X3 {
    screen_on: bool,
    dark_background: bool,
    first_refresh: bool,
    old_plane_valid: bool,
    force_full_sync: bool,
    initial_fulls_remaining: u8,
    grayscale_mode: bool,
    lsb_valid: bool,
    msb_valid: bool,
}

/// Sends `command, length, bytes…` records; a record cut short ends the script.
fn send_script(bus: &mut impl Bus, script: &[u8]) {
    let mut rest = script;
    while let [command, size, tail @ ..] = rest {
        let size = usize::from(*size);
        let Some((data, next)) = tail.split_at_checked(size) else { return };
        bus.command(*command);
        for value in data {
            bus.data(&[*value]);
        }
        rest = next;
    }
}

fn load_bank(bus: &mut impl Bus, bank: &[Lut<BANK_SIZE>; 5]) {
    for table in bank {
        bus.command(table.command);
        bus.data(&table.payload);
    }
}

/// Rows from the last to the first, inverted if `invert`.
fn send_plane_flipped(bus: &mut impl Bus, command: u8, plane: &[u8], invert: bool) {
    bus.begin_data(command);
    for row in plane.as_chunks::<WIDTH_BYTES>().0.iter().rev() {
        if invert {
            // The C++ driver streams an inverted row in chunks of 128 bytes; a row is shorter.
            bus.write(&row.map(|byte| !byte));
        } else {
            bus.write(row);
        }
    }
    bus.end_data();
}

fn fill_plane(bus: &mut impl Bus, command: u8, value: u8) {
    let chunk = [value; STREAM_CHUNK_SIZE];
    bus.begin_data(command);
    for _ in 0..HEIGHT {
        let mut remaining = WIDTH_BYTES;
        while remaining > 0 {
            let count = remaining.min(STREAM_CHUNK_SIZE);
            bus.write(&chunk[..count]);
            remaining -= count;
        }
    }
    bus.end_data();
}

fn full_window_in(bus: &mut impl Bus) {
    bus.command(CMD_PARTIAL_IN);
    bus.command_data(CMD_PARTIAL_WINDOW, &FULL_WINDOW);
}

impl Default for Uc8279X3 {
    fn default() -> Self {
        Self::new()
    }
}

impl Uc8279X3 {
    pub const fn new() -> Self {
        Self {
            screen_on: false,
            dark_background: false,
            first_refresh: true,
            old_plane_valid: false,
            force_full_sync: false,
            initial_fulls_remaining: 0,
            grayscale_mode: false,
            lsb_valid: false,
            msb_valid: false,
        }
    }

    /// Resets and configures the controller; the first two frames get a full waveform.
    pub fn begin(&mut self, bus: &mut impl Bus) {
        bus.reset(50);
        send_script(bus, &INIT);
        self.screen_on = false;
        self.first_refresh = true;
        self.old_plane_valid = false;
        self.force_full_sync = false;
        self.initial_fulls_remaining = 2;
        self.grayscale_mode = false;
        self.lsb_valid = false;
        self.msb_valid = false;
    }

    /// A dark page: a fast refresh then starts from the inverted frame.
    pub fn set_background_hint(&mut self, dark: bool) {
        self.dark_background = dark;
    }

    fn invalidate_after_timeout(&mut self) {
        self.old_plane_valid = false;
        self.force_full_sync = true;
    }

    fn recover_after_power_off_timeout(&mut self) {
        self.screen_on = false;
        self.force_full_sync = true;
    }

    fn load_grayscale_bank(bus: &mut impl Bus) {
        for (index, table) in XTF_AA.iter().enumerate() {
            bus.command(CMD_LUT_VCOM + index as u8);
            bus.data(table);
        }
    }

    fn trigger_grayscale_refresh(&mut self, bus: &mut impl Bus, turn_off: bool) -> bool {
        if !self.screen_on {
            bus.command(CMD_POWER_ON);
            if !bus.wait_busy("8279_gray_PON", false) {
                self.invalidate_after_timeout();
                return false;
            }
            self.screen_on = true;
        }
        bus.command(CMD_DISPLAY_REFRESH);
        if !bus.wait_busy("8279_gray_DRF", false) {
            self.invalidate_after_timeout();
            return false;
        }
        if turn_off {
            bus.command(CMD_POWER_OFF);
            if bus.wait_busy("8279_gray_POF", false) {
                self.screen_on = false;
            } else {
                self.recover_after_power_off_timeout();
            }
        }
        true
    }

    /// Shows a black-and-white frame of [`BUFFER_SIZE`] bytes.
    pub fn display(&mut self, bus: &mut impl Bus, frame: &[u8], mode: RefreshMode, turn_off: bool) -> bool {
        if frame.len() != BUFFER_SIZE {
            return false;
        }
        let use_gc = mode != RefreshMode::Fast
            || !self.old_plane_valid
            || self.force_full_sync
            || self.initial_fulls_remaining > 0;

        bus.command(CMD_PARTIAL_IN);
        if !self.old_plane_valid {
            fill_plane(bus, CMD_DTM1, 0xFF);
            bus.command(CMD_DATA_STOP);
        } else if self.dark_background && !use_gc {
            send_plane_flipped(bus, CMD_DTM1, frame, true);
            bus.command(CMD_DATA_STOP);
        }
        send_plane_flipped(bus, CMD_DTM2, frame, false);
        bus.command(CMD_DATA_STOP);

        bus.command(CMD_VCOM_DATA_INTERVAL);
        bus.data(&[if self.first_refresh { CDI_FIRST } else { CDI_LATER }]);
        load_bank(bus, if use_gc { &BW_GC } else { &BW_DU });

        if !self.screen_on {
            bus.command(CMD_POWER_ON);
            if !bus.wait_busy("8279_PON", true) {
                self.invalidate_after_timeout();
                return false;
            }
            self.screen_on = true;
        }
        bus.command(CMD_DISPLAY_REFRESH);
        if !bus.wait_busy("8279_DRF", true) {
            self.invalidate_after_timeout();
            return false;
        }

        bus.command(CMD_VCOM_DATA_INTERVAL);
        bus.data(&[CDI_LATER]);
        send_plane_flipped(bus, CMD_DTM1, frame, false);
        bus.command(CMD_DATA_STOP);
        bus.command(CMD_PARTIAL_OUT);

        self.old_plane_valid = true;
        self.first_refresh = false;
        self.force_full_sync = false;
        if use_gc && self.initial_fulls_remaining > 0 {
            self.initial_fulls_remaining -= 1;
        }

        if turn_off {
            bus.command(CMD_POWER_OFF);
            if !bus.wait_busy("8279_POF", true) {
                self.recover_after_power_off_timeout();
                return false;
            }
            self.screen_on = false;
        }
        true
    }

    pub fn request_resync(&mut self) {
        self.force_full_sync = true;
    }

    /// Sends the low bit plane of a grayscale frame; a plane of the wrong size drops both.
    pub fn copy_grayscale_lsb(&mut self, bus: &mut impl Bus, plane: &[u8]) {
        if plane.len() != BUFFER_SIZE {
            self.lsb_valid = false;
            self.msb_valid = false;
            return;
        }
        full_window_in(bus);
        send_plane_flipped(bus, CMD_DTM1, plane, false);
        bus.command(CMD_DATA_STOP);
        bus.command(CMD_PARTIAL_OUT);
        self.old_plane_valid = false;
        self.lsb_valid = true;
        self.msb_valid = false;
    }

    /// Sends the high bit plane; ignored before the low one.
    pub fn copy_grayscale_msb(&mut self, bus: &mut impl Bus, plane: &[u8]) {
        if plane.len() != BUFFER_SIZE || !self.lsb_valid {
            return;
        }
        full_window_in(bus);
        send_plane_flipped(bus, CMD_DTM2, plane, false);
        bus.command(CMD_DATA_STOP);
        bus.command(CMD_PARTIAL_OUT);
        self.msb_valid = true;
    }

    /// Refreshes with the grayscale waveform once both planes are in. Returns whether it did.
    pub fn display_gray(&mut self, bus: &mut impl Bus, turn_off: bool) -> bool {
        if !self.lsb_valid || !self.msb_valid {
            return false;
        }
        full_window_in(bus);
        Self::load_grayscale_bank(bus);
        bus.command(CMD_VCOM_DATA_INTERVAL);
        bus.data(&[if self.first_refresh { CDI_FIRST } else { CDI_LATER }]);
        let refreshed = self.trigger_grayscale_refresh(bus, turn_off);
        bus.command(CMD_PARTIAL_OUT);
        self.lsb_valid = false;
        self.msb_valid = false;
        if !refreshed {
            return false;
        }
        self.grayscale_mode = true;
        self.first_refresh = false;
        self.old_plane_valid = false;
        self.force_full_sync = false;
        true
    }

    /// Puts the black-and-white frame back in both planes, the base of the next fast refresh.
    pub fn cleanup_grayscale(&mut self, bus: &mut impl Bus, bw_frame: &[u8]) {
        if bw_frame.len() != BUFFER_SIZE {
            return;
        }
        full_window_in(bus);
        send_plane_flipped(bus, CMD_DTM2, bw_frame, false);
        bus.command(CMD_DATA_STOP);
        send_plane_flipped(bus, CMD_DTM1, bw_frame, false);
        bus.command(CMD_DATA_STOP);
        bus.command(CMD_PARTIAL_OUT);
        self.grayscale_mode = false;
        self.lsb_valid = false;
        self.msb_valid = false;
        self.old_plane_valid = true;
        self.force_full_sync = false;
    }

    /// Clears a grayscale picture to white with a full waveform.
    pub fn grayscale_revert(&mut self, bus: &mut impl Bus) {
        if !self.grayscale_mode {
            return;
        }
        self.grayscale_mode = false;
        self.lsb_valid = false;
        self.msb_valid = false;
        full_window_in(bus);
        fill_plane(bus, CMD_DTM1, 0xFF);
        bus.command(CMD_DATA_STOP);
        fill_plane(bus, CMD_DTM2, 0xFF);
        bus.command(CMD_DATA_STOP);
        bus.command(CMD_VCOM_DATA_INTERVAL);
        bus.data(&[CDI_LATER]);
        load_bank(bus, &BW_GC);
        let refreshed = self.trigger_grayscale_refresh(bus, false);
        bus.command(CMD_PARTIAL_OUT);
        if refreshed {
            self.old_plane_valid = true;
            self.force_full_sync = false;
        }
    }

    pub fn deep_sleep(&mut self, bus: &mut impl Bus) -> bool {
        if self.screen_on {
            bus.command(CMD_POWER_OFF);
            if !bus.wait_busy("8279_power_down", true) {
                self.invalidate_after_timeout();
                return false;
            }
        }
        bus.command(CMD_DEEP_SLEEP);
        bus.data(&[0xA5]);
        self.screen_on = false;
        self.old_plane_valid = false;
        self.force_full_sync = false;
        self.grayscale_mode = false;
        self.lsb_valid = false;
        self.msb_valid = false;
        true
    }
}

impl Panel for Uc8279X3 {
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
        Uc8279X3::request_resync(self);
    }

    fn deep_sleep(&mut self, bus: &mut impl Bus) -> Result<(), PanelError> {
        outcome(Uc8279X3::deep_sleep(self, bus), true)
    }
}

/// The C++ driver's grayscale calls return nothing; here a plane that was not taken, or a
/// grayscale refresh that did not happen, is an error.
///
/// Unlike the X4 Pro driver, and as in C++, a power-off timeout after a grayscale refresh
/// still reports success, and [`Uc8279X3::cleanup_grayscale`] marks the planes valid again
/// even after a failed grayscale refresh, so the next fast frame is not forced to a full one.
impl Steps for Uc8279X3 {
    fn bw(&mut self, bus: &mut impl Bus, frame: &[u8], mode: RefreshMode, turn_off: bool) -> Result<(), PanelError> {
        outcome(self.display(bus, frame, mode, turn_off), frame.len() == BUFFER_SIZE)
    }

    fn gray_lsb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> Result<(), PanelError> {
        self.copy_grayscale_lsb(bus, plane);
        outcome(self.lsb_valid, plane.len() == BUFFER_SIZE)
    }

    fn gray_msb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> Result<(), PanelError> {
        let taken = plane.len() == BUFFER_SIZE && self.lsb_valid;
        self.copy_grayscale_msb(bus, plane);
        outcome(taken, plane.len() == BUFFER_SIZE)
    }

    fn refresh_gray(&mut self, bus: &mut impl Bus, turn_off: bool) -> Result<(), PanelError> {
        outcome(self.display_gray(bus, turn_off), true)
    }

    fn restore_bw(&mut self, bus: &mut impl Bus, bw_frame: &[u8]) -> Result<(), PanelError> {
        self.cleanup_grayscale(bus, bw_frame);
        outcome(bw_frame.len() == BUFFER_SIZE, bw_frame.len() == BUFFER_SIZE)
    }
}
