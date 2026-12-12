//! Panel controller probe for Xteink X3 and X4 Pro.
//!
//! UC8279 and UC8179 controllers answer read commands on the SPI data line; SSD1677 and UC8253
//! do not. The probe resets the controller, reads its status and version twice and, when needed,
//! the MTP area, then classifies the answers. Port of `X3DisplayProbe` from the C++ firmware
//! (FreeInk stock X3 protocol, MIT). `tests/probe.rs` compares the logic with the C++ code.

/// Size of the MTP area the probe reads.
pub const MTP_SIZE: usize = 48;

const CMD_VER: u8 = 0x70;
const CMD_FLG: u8 = 0x71;
const CMD_RMTP: u8 = 0xA2;
const MTP_REFRESH_KEY: u8 = 0xA5;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// Nothing drives the data line: UC8253 (X3) or SSD1677.
    Uc8253StableDefault,
    /// A UC8279-family controller answered consistently.
    Uc8279Confirmed,
    /// Answers are unstable; the caller must not guess.
    Inconclusive,
}

/// Panel of an X4 Pro, derived from the probe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum X4ProPanel {
    Ssd1677,
    Uc8179,
    Uc8279,
}

/// One read of the status flag (0x71) and the version bytes (0x70).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Sample {
    pub ver: [u8; 5],
    pub flg: u8,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Report {
    pub pass1: Sample,
    pub pass2: Sample,
    pub mtp_valid: bool,
    pub mtp: [u8; MTP_SIZE],
    pub mtp_repeatable: bool,
    pub verdict: Verdict,
}

impl Report {
    /// LUT version byte of the panel, meaningful when the verdict is
    /// [`Verdict::Uc8279Confirmed`].
    pub fn lut_version(&self) -> u8 {
        self.pass2.ver[2]
    }

    pub fn x4pro_panel(&self) -> X4ProPanel {
        if self.verdict != Verdict::Uc8279Confirmed {
            return X4ProPanel::Ssd1677;
        }
        match self.lut_version() {
            0x02 | 0x68 | 0x69 => X4ProPanel::Uc8279,
            0x01 => X4ProPanel::Uc8179,
            _ => X4ProPanel::Ssd1677,
        }
    }
}

/// What the probe needs from the hardware.
pub trait Transport {
    /// Resets the controller with a RESET pulse of `reset_low_ms` and reads one sample.
    fn read_pass(&mut self, reset_low_ms: u8) -> Sample;
    /// Reads the MTP area; `None` if the read is not possible.
    fn read_mtp(&mut self) -> Option<[u8; MTP_SIZE]>;
    fn pause(&mut self, milliseconds: u16);
    /// Returns the display pins to inputs, so the SPI driver can take them.
    fn release_pins(&mut self);
}

fn uniform(bytes: &[u8]) -> bool {
    bytes.iter().all(|byte| *byte == bytes[0])
}

/// The flag looks like a real status byte, not a floating or stuck line.
fn driven_idle(flg: u8) -> bool {
    flg != 0x00 && flg != 0xFF && flg & 0x01 != 0
}

fn structured(sample: &Sample) -> bool {
    driven_idle(sample.flg) && !uniform(&sample.ver)
}

/// Shape seen on some units in the field: a valid flag but an all-0xFF version.
fn field_shape(report: &Report) -> bool {
    report.pass1.ver == report.pass2.ver
        && driven_idle(report.pass1.flg)
        && uniform(&report.pass1.ver)
        && report.pass1.ver[0] == 0xFF
}

fn mtp_confirms_uc8279(report: &Report) -> bool {
    report.mtp_valid && (report.mtp[0] == MTP_REFRESH_KEY || (!uniform(&report.mtp) && report.mtp_repeatable))
}

fn classify(report: &Report) -> Verdict {
    let same = report.pass1.ver == report.pass2.ver;
    if same && structured(&report.pass1) && structured(&report.pass2) {
        return Verdict::Uc8279Confirmed;
    }
    if field_shape(report) && mtp_confirms_uc8279(report) {
        return Verdict::Uc8279Confirmed;
    }

    let floating_mtp =
        same && driven_idle(report.pass1.flg) && uniform(&report.pass1.ver) && report.mtp_valid && uniform(&report.mtp);
    if floating_mtp {
        return Verdict::Uc8253StableDefault;
    }

    let floating_flg = report.pass1.flg == 0x00 || report.pass1.flg == 0xFF;
    let stable_default = same && report.pass1.flg == report.pass2.flg && floating_flg && uniform(&report.pass1.ver);
    if stable_default { Verdict::Uc8253StableDefault } else { Verdict::Inconclusive }
}

/// Runs the probe sequence and classifies the answers.
pub fn run(transport: &mut impl Transport) -> Report {
    let mut report = Report {
        pass1: transport.read_pass(1),
        pass2: Sample::default(),
        mtp_valid: false,
        mtp: [0; MTP_SIZE],
        mtp_repeatable: false,
        verdict: Verdict::Inconclusive,
    };

    if !structured(&report.pass1) {
        transport.pause(2);
        report.pass1 = transport.read_pass(50);
    }

    transport.pause(2);
    report.pass2 = transport.read_pass(if structured(&report.pass1) { 50 } else { 1 });

    if driven_idle(report.pass1.flg) {
        if let Some(mtp) = transport.read_mtp() {
            report.mtp_valid = true;
            report.mtp = mtp;
        }
        if field_shape(&report) && report.mtp_valid && report.mtp[0] != MTP_REFRESH_KEY && !uniform(&report.mtp) {
            report.mtp_repeatable = transport.read_mtp() == Some(report.mtp);
        }
    }

    transport.release_pins();
    report.verdict = classify(&report);
    report
}

/// GPIO access for the bit-banged probe. The data line changes direction, which `embedded-hal`
/// pins cannot express, so the firmware implements this trait with raw GPIO calls.
pub trait ProbeIo {
    /// Configures CS (high), SCLK (low) and DC (low) as outputs, SDA as output, BUSY as input.
    fn configure(&mut self);
    fn set_cs(&mut self, high: bool);
    fn set_sclk(&mut self, high: bool);
    fn set_dc(&mut self, high: bool);
    /// Releases a deep-sleep hold on RESET, makes it an output and sets its level.
    fn set_reset(&mut self, high: bool);
    fn sda_output(&mut self);
    fn sda_input_pullup(&mut self);
    fn set_sda(&mut self, high: bool);
    fn read_sda(&mut self) -> bool;
    fn delay_us(&mut self, microseconds: u32);
    fn delay_ms(&mut self, milliseconds: u32);
    /// Makes SCLK, SDA, DC, RESET and BUSY inputs and CS an input with pull-up.
    fn release(&mut self);
}

/// [`Transport`] that bit-bangs the three-wire read protocol.
pub struct BitBang<IO>(pub IO);

impl<IO: ProbeIo> BitBang<IO> {
    fn write_byte(&mut self, mut value: u8) {
        for _ in 0..8 {
            self.0.set_sda(value & 0x80 != 0);
            self.0.delay_us(1);
            self.0.set_sclk(true);
            self.0.delay_us(1);
            self.0.set_sclk(false);
            value <<= 1;
        }
    }

    fn read_byte(&mut self) -> u8 {
        let mut value = 0;
        for _ in 0..8 {
            self.0.delay_us(1);
            value = (value << 1) | u8::from(self.0.read_sda());
            self.0.set_sclk(true);
            self.0.delay_us(1);
            self.0.set_sclk(false);
        }
        value
    }

    fn command_read(&mut self, command: u8, output: &mut [u8]) {
        self.0.sda_output();
        self.0.set_dc(false);
        self.0.set_cs(false);
        self.0.delay_us(1);
        self.write_byte(command);
        self.0.set_dc(true);
        self.0.sda_input_pullup();
        self.0.delay_us(1);
        for byte in output {
            *byte = self.read_byte();
        }
        self.0.set_cs(true);
        self.0.sda_output();
    }
}

impl<IO: ProbeIo> Transport for BitBang<IO> {
    fn read_pass(&mut self, reset_low_ms: u8) -> Sample {
        self.0.configure();
        self.0.set_reset(true);
        self.0.delay_ms(2);
        self.0.set_reset(false);
        self.0.delay_ms(u32::from(reset_low_ms));
        self.0.set_reset(true);
        self.0.delay_ms(30);

        let mut sample = Sample::default();
        let mut flg = [0];
        self.command_read(CMD_FLG, &mut flg);
        sample.flg = flg[0];
        self.command_read(CMD_VER, &mut sample.ver);
        sample
    }

    fn read_mtp(&mut self) -> Option<[u8; MTP_SIZE]> {
        // The first byte read back is a dummy.
        let mut raw = [0; MTP_SIZE + 1];
        self.command_read(CMD_RMTP, &mut raw);
        let mut mtp = [0; MTP_SIZE];
        mtp.copy_from_slice(&raw[1..]);
        Some(mtp)
    }

    fn pause(&mut self, milliseconds: u16) {
        self.0.delay_ms(u32::from(milliseconds));
    }

    fn release_pins(&mut self) {
        self.0.release();
    }
}
