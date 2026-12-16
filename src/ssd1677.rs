//! SSD1677 controller of the Xteink X4 (800x480, ESP32-C3). Port of the SSD1677 branch of
//! `Display` in the C++ firmware (`lib/EInkDisplay/src/Display.cpp`, built for
//! `PAPYRIX_TARGET_XTEINK_C3` with a single frame buffer): the controller keeps the previous frame
//! in its RED RAM, and a fast refresh compares the two planes. `tests/display_trace.rs` compares
//! the bus traffic with the C++ code.
//!
//! BUSY is high while the controller works: the bus needs [`crate::SpiPanelBus::with_busy_high`]
//! with [`BUSY_TIMEOUT_MS`] and [`crate::SpiPanelBus::with_display_reset`] with a 2 ms pulse.

use crate::gray::{self, Steps, outcome};
use crate::{Bus, FrameRef, Panel, PanelError, RefreshMode};

/// Longest wait for the controller, in milliseconds.
pub const BUSY_TIMEOUT_MS: u32 = 10_000;
/// Width of the RESET pulse, in milliseconds.
pub const RESET_LOW_MS: u16 = 2;

const CMD_SOFT_RESET: u8 = 0x12;
const CMD_BOOSTER_SOFT_START: u8 = 0x0C;
const CMD_DRIVER_OUTPUT_CONTROL: u8 = 0x01;
const CMD_BORDER_WAVEFORM: u8 = 0x3C;
const CMD_TEMP_SENSOR_CONTROL: u8 = 0x18;
const CMD_DATA_ENTRY_MODE: u8 = 0x11;
const CMD_SET_RAM_X_RANGE: u8 = 0x44;
const CMD_SET_RAM_Y_RANGE: u8 = 0x45;
const CMD_SET_RAM_X_COUNTER: u8 = 0x4E;
const CMD_SET_RAM_Y_COUNTER: u8 = 0x4F;
const CMD_WRITE_RAM_BW: u8 = 0x24;
const CMD_WRITE_RAM_RED: u8 = 0x26;
const CMD_AUTO_WRITE_BW_RAM: u8 = 0x46;
const CMD_AUTO_WRITE_RED_RAM: u8 = 0x47;
const CMD_DISPLAY_UPDATE_CTRL1: u8 = 0x21;
const CMD_DISPLAY_UPDATE_CTRL2: u8 = 0x22;
const CMD_MASTER_ACTIVATION: u8 = 0x20;
const CTRL1_NORMAL: u8 = 0x00;
const CTRL1_BYPASS_RED: u8 = 0x40;
const CMD_WRITE_LUT: u8 = 0x32;
const CMD_GATE_VOLTAGE: u8 = 0x03;
const CMD_SOURCE_VOLTAGE: u8 = 0x04;
const CMD_WRITE_VCOM: u8 = 0x2C;
const CMD_WRITE_TEMP: u8 = 0x1A;
const CMD_DEEP_SLEEP: u8 = 0x10;

// Waveforms of the grayscale refresh and of its revert: 105 bytes of LUT, then VGH, VSH1, VSH2,
// VSL, VCOM and two reserved bytes.
const LUT_GRAYSCALE: [u8; 112] = [
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x54, 0x54, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0xAA, 0xA0, 0xA8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xA2, 0x22, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x01, 0x01, 0x00, 0x01, 0x01,
    0x01, 0x01, 0x00, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x8F, 0x8F, 0x8F, 0x8F, 0x8F, 0x17, 0x41, 0xA8, 0x32, 0x30, 0x00, 0x00,
];

const LUT_GRAYSCALE_REVERT: [u8; 112] = [
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x54, 0x54, 0x54, 0x54, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0xA8, 0xA8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFC, 0xFC, 0xFC, 0xFC, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x8F, 0x8F, 0x8F, 0x8F, 0x8F, 0x17, 0x41, 0xA8, 0x32, 0x30, 0x00, 0x00,
];
/// Result of [`Ssd1677Driver::restore_monochrome_baseline`], as `BaselineRestoreResult`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Baseline {
    Ready,
    Error,
}

#[derive(Debug, Clone)]
pub struct Ssd1677Driver {
    width: u16,
    height: u16,
    initialized: bool,
    screen_on: bool,
    custom_lut_active: bool,
    in_grayscale_mode: bool,
    /// The controller's RAM holds the frame on the panel: a fast refresh can compare with it.
    baseline_valid: bool,
    refresh_succeeded: bool,
}

impl Ssd1677Driver {
    /// A panel of `width` x `height` pixels; the X4 is 800x480. The width is a multiple of 8.
    pub const fn new(width: u16, height: u16) -> Self {
        Self {
            width: if width < 8 { 8 } else { width - width % 8 },
            height: if height == 0 { 1 } else { height },
            initialized: false,
            screen_on: false,
            custom_lut_active: false,
            in_grayscale_mode: false,
            baseline_valid: false,
            refresh_succeeded: false,
        }
    }

    /// Bytes of one frame.
    pub fn frame_size(&self) -> usize {
        usize::from(self.width / 8) * usize::from(self.height)
    }

    /// Resets and initializes the controller; `false` if it does not respond.
    pub fn begin(&mut self, bus: &mut impl Bus) -> bool {
        self.initialized = false;
        self.screen_on = false;
        self.in_grayscale_mode = false;
        self.custom_lut_active = false;
        self.baseline_valid = false;
        self.refresh_succeeded = false;
        bus.reset(0);
        self.initialized = self.init_controller(bus);
        self.initialized
    }

    fn init_controller(&mut self, bus: &mut impl Bus) -> bool {
        const TEMP_SENSOR_INTERNAL: u8 = 0x80;
        bus.command(CMD_SOFT_RESET);
        if !bus.wait_ready("CMD_SOFT_RESET") {
            return false;
        }
        bus.command(CMD_TEMP_SENSOR_CONTROL);
        send_bytes(bus, &[TEMP_SENSOR_INTERNAL]);
        // Booster soft-start (GDEQ0426T82).
        bus.command(CMD_BOOSTER_SOFT_START);
        send_bytes(bus, &[0xAE, 0xC7, 0xC3, 0xC0, 0x40]);
        // Display height and scan direction: SM=1 (interlaced), TB=0.
        let last_gate = self.height - 1;
        bus.command(CMD_DRIVER_OUTPUT_CONTROL);
        send_bytes(bus, &[(last_gate % 256) as u8, (last_gate / 256) as u8, 0x02]);
        bus.command(CMD_BORDER_WAVEFORM);
        send_bytes(bus, &[0x01]);
        self.set_ram_area(bus, 0, 0, self.width, self.height);
        bus.command(CMD_AUTO_WRITE_BW_RAM);
        send_bytes(bus, &[0xF7]);
        if !bus.wait_ready("CMD_AUTO_WRITE_BW_RAM") {
            return false;
        }
        bus.command(CMD_AUTO_WRITE_RED_RAM);
        send_bytes(bus, &[0xF7]);
        bus.wait_ready("CMD_AUTO_WRITE_RED_RAM")
    }

    /// The RAM window for the next writes, in pixels; the gates run bottom to top.
    fn set_ram_area(&self, bus: &mut impl Bus, x: u16, y: u16, w: u16, h: u16) {
        const DATA_ENTRY_X_INC_Y_DEC: u8 = 0x01;
        let y = self.height - y - h;
        let (x_end, y_end) = (x + w - 1, y + h - 1);
        let split = |value: u16| [(value % 256) as u8, (value / 256) as u8];
        bus.command(CMD_DATA_ENTRY_MODE);
        send_bytes(bus, &[DATA_ENTRY_X_INC_Y_DEC]);
        bus.command(CMD_SET_RAM_X_RANGE);
        send_bytes(bus, &[split(x), split(x_end)].concat());
        bus.command(CMD_SET_RAM_Y_RANGE);
        send_bytes(bus, &[split(y_end), split(y)].concat());
        bus.command(CMD_SET_RAM_X_COUNTER);
        send_bytes(bus, &split(x));
        bus.command(CMD_SET_RAM_Y_COUNTER);
        send_bytes(bus, &split(y_end));
    }

    /// `writeRamBuffer`: the command, then the bytes in one window.
    fn write_ram(bus: &mut impl Bus, command: u8, data: &[u8]) {
        bus.command(command);
        bus.data(data);
    }

    /// `writeRamBufferInverted`: the command and the inverted bytes in one window.
    fn write_ram_inverted(bus: &mut impl Bus, command: u8, data: &[u8]) {
        bus.begin_command_data(command);
        let mut chunk = [0u8; 256];
        for part in data.chunks(chunk.len()) {
            for (inverted, byte) in chunk.iter_mut().zip(part) {
                *inverted = !byte;
            }
            bus.write(&chunk[..part.len()]);
        }
        bus.end_data();
    }

    fn write_both(&self, bus: &mut impl Bus, frame: &[u8]) {
        self.set_ram_area(bus, 0, 0, self.width, self.height);
        Self::write_ram(bus, CMD_WRITE_RAM_BW, frame);
        Self::write_ram(bus, CMD_WRITE_RAM_RED, frame);
    }

    /// `refreshDisplay`: runs the waveform for the planes in RAM.
    fn refresh(&mut self, bus: &mut impl Bus, mode: RefreshMode, turn_off: bool) {
        self.refresh_succeeded = false;
        self.baseline_valid = false;
        bus.command(CMD_DISPLAY_UPDATE_CTRL1);
        send_bytes(bus, &[if mode == RefreshMode::Fast { CTRL1_NORMAL } else { CTRL1_BYPASS_RED }]);
        // Bits: 0x80 clock on, 0x40 analog on, 0x20 load temperature, 0x10 load LUT, 0x08 mode 2,
        // 0x04 run, 0x02 and 0x01 power and clock off.
        let mut display_mode = 0x00;
        if !self.screen_on {
            self.screen_on = true;
            display_mode |= 0xC0;
        }
        if turn_off {
            self.screen_on = false;
            display_mode |= 0x03;
        }
        match mode {
            RefreshMode::Full => display_mode |= 0x34,
            RefreshMode::Half => {
                // A high temperature in the register makes the refresh faster.
                bus.command(CMD_WRITE_TEMP);
                send_bytes(bus, &[0x5A]);
                display_mode |= 0xD4;
            }
            RefreshMode::Fast => display_mode |= if self.custom_lut_active { 0x0C } else { 0x1C },
        }
        bus.command(CMD_DISPLAY_UPDATE_CTRL2);
        send_bytes(bus, &[display_mode]);
        bus.command(CMD_MASTER_ACTIVATION);
        self.refresh_succeeded = bus.wait_ready(match mode {
            RefreshMode::Full => "full",
            RefreshMode::Half => "half",
            RefreshMode::Fast => "fast",
        });
        if !self.refresh_succeeded {
            self.screen_on = false;
        }
    }

    fn set_custom_lut(&mut self, bus: &mut impl Bus, lut: Option<&[u8; 112]>) {
        let Some(lut) = lut else {
            self.custom_lut_active = false;
            return;
        };
        bus.command(CMD_WRITE_LUT);
        bus.data(&lut[..105]);
        bus.command(CMD_GATE_VOLTAGE);
        send_bytes(bus, &[lut[105]]);
        bus.command(CMD_SOURCE_VOLTAGE);
        send_bytes(bus, &lut[106..109]);
        bus.command(CMD_WRITE_VCOM);
        send_bytes(bus, &[lut[109]]);
        self.custom_lut_active = true;
    }

    /// `displayBuffer`: shows a frame; a fast refresh without a valid baseline is a half one.
    pub fn display(&mut self, bus: &mut impl Bus, frame: &[u8], mode: RefreshMode, turn_off: bool) -> bool {
        self.refresh_succeeded = false;
        let Some(frame) = frame.get(..self.frame_size()) else { return false };
        self.grayscale_revert(bus);
        let mode = if mode == RefreshMode::Fast && !self.baseline_valid { RefreshMode::Half } else { mode };
        self.set_ram_area(bus, 0, 0, self.width, self.height);
        Self::write_ram(bus, CMD_WRITE_RAM_BW, frame);
        if mode != RefreshMode::Fast {
            Self::write_ram(bus, CMD_WRITE_RAM_RED, frame);
        }
        self.refresh(bus, mode, turn_off);
        if !self.refresh_succeeded {
            return false;
        }
        // The refresh can change BW RAM: both planes again, for the next comparison.
        self.write_both(bus, frame);
        self.baseline_valid = true;
        true
    }

    /// `displayBufferDriveAll`: a fast refresh that drives every pixel, from the inverted frame
    /// as the previous one.
    pub fn display_drive_all(&mut self, bus: &mut impl Bus, frame: &[u8], turn_off: bool) -> bool {
        self.refresh_succeeded = false;
        if frame.len() < self.frame_size() {
            return false;
        }
        if !self.screen_on {
            return self.display(bus, frame, RefreshMode::Half, turn_off);
        }
        let frame = &frame[..self.frame_size()];
        self.grayscale_revert(bus);
        self.set_ram_area(bus, 0, 0, self.width, self.height);
        Self::write_ram(bus, CMD_WRITE_RAM_BW, frame);
        Self::write_ram_inverted(bus, CMD_WRITE_RAM_RED, frame);
        self.refresh(bus, RefreshMode::Fast, turn_off);
        if !self.refresh_succeeded {
            return false;
        }
        self.write_both(bus, frame);
        self.baseline_valid = true;
        true
    }

    /// `displayWindow`: a fast refresh of a rectangle of the frame; `x` and `w` are multiples
    /// of 8. Without a valid baseline the whole frame is shown.
    pub fn display_window(
        &mut self,
        bus: &mut impl Bus,
        frame: &[u8],
        (x, y, w, h): (u16, u16, u16, u16),
        turn_off: bool,
    ) -> bool {
        self.refresh_succeeded = false;
        if w == 0
            || h == 0
            || u32::from(x) + u32::from(w) > u32::from(self.width)
            || u32::from(y) + u32::from(h) > u32::from(self.height)
            || x % 8 != 0
            || w % 8 != 0
            || frame.len() < self.frame_size()
        {
            return false;
        }
        self.grayscale_revert(bus);
        if !self.baseline_valid {
            return self.display(bus, frame, RefreshMode::Half, turn_off);
        }
        let width_bytes = usize::from(self.width / 8);
        let (window_bytes, rows) = (usize::from(w / 8), usize::from(h));
        let full_width = w == self.width;
        let write_window = |bus: &mut _, command| {
            let start = usize::from(y) * width_bytes;
            if full_width {
                Self::write_ram(bus, command, &frame[start..start + window_bytes * rows]);
                return;
            }
            Bus::begin_data(bus, command);
            for row in 0..rows {
                let at = start + row * width_bytes + usize::from(x / 8);
                Bus::write(bus, &frame[at..at + window_bytes]);
            }
            Bus::end_data(bus);
        };
        self.set_ram_area(bus, x, y, w, h);
        write_window(bus, CMD_WRITE_RAM_BW);
        self.refresh(bus, RefreshMode::Fast, turn_off);
        if !self.refresh_succeeded {
            return false;
        }
        self.set_ram_area(bus, x, y, w, h);
        write_window(bus, CMD_WRITE_RAM_BW);
        write_window(bus, CMD_WRITE_RAM_RED);
        self.baseline_valid = true;
        true
    }

    /// The black-and-white frame back as the baseline of fast refreshes, without a refresh:
    /// `restoreMonochromeBaseline`, after the controller woke from a light sleep.
    pub fn restore_monochrome_baseline(&mut self, bus: &mut impl Bus, frame: &[u8]) -> Baseline {
        self.refresh_succeeded = false;
        if !self.initialized || frame.len() < self.frame_size() {
            return Baseline::Error;
        }
        self.baseline_valid = false;
        if !bus.wait_ready("Clock baseline") {
            return Baseline::Error;
        }
        // A reset clears the temperature; load it before the first differential waveform.
        bus.command(CMD_DISPLAY_UPDATE_CTRL2);
        send_bytes(bus, &[0xB1]);
        bus.command(CMD_MASTER_ACTIVATION);
        if !bus.wait_ready("Clock temperature") {
            return Baseline::Error;
        }
        self.write_both(bus, &frame[..self.frame_size()]);
        self.baseline_valid = true;
        Baseline::Ready
    }

    /// Undoes a grayscale frame with its revert waveform, if one is on the panel.
    pub fn grayscale_revert(&mut self, bus: &mut impl Bus) {
        if !self.in_grayscale_mode {
            return;
        }
        self.in_grayscale_mode = false;
        self.set_custom_lut(bus, Some(&LUT_GRAYSCALE_REVERT));
        self.refresh(bus, RefreshMode::Fast, false);
        self.set_custom_lut(bus, None);
    }

    pub fn copy_grayscale_lsb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> bool {
        let Some(plane) = plane.get(..self.frame_size()) else { return false };
        self.set_ram_area(bus, 0, 0, self.width, self.height);
        Self::write_ram(bus, CMD_WRITE_RAM_BW, plane);
        true
    }

    pub fn copy_grayscale_msb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> bool {
        let Some(plane) = plane.get(..self.frame_size()) else { return false };
        self.baseline_valid = false;
        self.set_ram_area(bus, 0, 0, self.width, self.height);
        Self::write_ram(bus, CMD_WRITE_RAM_RED, plane);
        true
    }

    pub fn display_gray(&mut self, bus: &mut impl Bus, turn_off: bool) -> bool {
        self.refresh_succeeded = false;
        self.in_grayscale_mode = true;
        self.set_custom_lut(bus, Some(&LUT_GRAYSCALE));
        self.refresh(bus, RefreshMode::Fast, turn_off);
        self.set_custom_lut(bus, None);
        self.refresh_succeeded
    }

    /// Writes the black-and-white frame into both planes after a grayscale refresh, so that the
    /// next fast refresh compares with what the panel shows. Nothing after a failed refresh.
    pub fn cleanup_grayscale(&mut self, bus: &mut impl Bus, bw_frame: &[u8]) -> bool {
        if bw_frame.len() < self.frame_size() {
            return false;
        }
        if !self.refresh_succeeded {
            self.in_grayscale_mode = false;
            return false;
        }
        self.write_both(bus, &bw_frame[..self.frame_size()]);
        self.in_grayscale_mode = false;
        self.baseline_valid = true;
        true
    }

    pub fn deep_sleep(&mut self, bus: &mut impl Bus) -> bool {
        self.baseline_valid = false;
        if self.screen_on {
            bus.command(CMD_DISPLAY_UPDATE_CTRL1);
            send_bytes(bus, &[CTRL1_BYPASS_RED]);
            bus.command(CMD_DISPLAY_UPDATE_CTRL2);
            send_bytes(bus, &[0x03]);
            bus.command(CMD_MASTER_ACTIVATION);
            if !bus.wait_ready("display power-down") {
                return false;
            }
            self.screen_on = false;
        }
        bus.command(CMD_DEEP_SLEEP);
        send_bytes(bus, &[0x01]);
        true
    }
}

/// Data bytes one window each, as `sendData(uint8_t)` sends them.
fn send_bytes(bus: &mut impl Bus, bytes: &[u8]) {
    for byte in bytes {
        bus.data(&[*byte]);
    }
}

impl Panel for Ssd1677Driver {
    fn supports_grayscale(&self) -> bool {
        self.initialized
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

    /// Nothing, as in C++: the baseline in RAM already decides between a fast and a half
    /// refresh.
    fn request_resync(&mut self) {}

    fn deep_sleep(&mut self, bus: &mut impl Bus) -> Result<(), PanelError> {
        outcome(Ssd1677Driver::deep_sleep(self, bus), true)
    }
}

impl Steps for Ssd1677Driver {
    fn bw(&mut self, bus: &mut impl Bus, frame: &[u8], mode: RefreshMode, turn_off: bool) -> Result<(), PanelError> {
        outcome(self.display(bus, frame, mode, turn_off), frame.len() >= self.frame_size())
    }

    fn gray_lsb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> Result<(), PanelError> {
        outcome(self.copy_grayscale_lsb(bus, plane), plane.len() >= self.frame_size())
    }

    fn gray_msb(&mut self, bus: &mut impl Bus, plane: &[u8]) -> Result<(), PanelError> {
        outcome(self.copy_grayscale_msb(bus, plane), plane.len() >= self.frame_size())
    }

    fn refresh_gray(&mut self, bus: &mut impl Bus, turn_off: bool) -> Result<(), PanelError> {
        outcome(self.display_gray(bus, turn_off), true)
    }

    fn restore_bw(&mut self, bus: &mut impl Bus, bw_frame: &[u8]) -> Result<(), PanelError> {
        outcome(self.cleanup_grayscale(bus, bw_frame), bw_frame.len() >= self.frame_size())
    }
}
