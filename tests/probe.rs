//! Probe tests: a differential test against the C++ classifier and a bit-level test of the
//! three-wire read protocol.

use std::fmt::Write as _;

use paperust_epd::probe::{self, BitBang, MTP_SIZE, ProbeIo, Sample, Transport, Verdict, X4ProPanel};

struct Lcg(u32);

impl Lcg {
    fn next(&mut self) -> u32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        self.0 >> 8
    }
}

const FLAGS: [u8; 6] = [0x00, 0xFF, 0x13, 0x12, 0x01, 0x80];
const VERSIONS: [[u8; 5]; 9] = [
    [0xFF, 0xFF, 0xFF, 0xFF, 0xFF],
    [0x00, 0x00, 0x00, 0x00, 0x00],
    [0x00, 0x0F, 0x68, 0x00, 0x00],
    [0x00, 0x0F, 0x02, 0x00, 0x00],
    [0x00, 0x0F, 0x01, 0x00, 0x00],
    [0x00, 0x0F, 0x69, 0x00, 0x00],
    [0x00, 0x0F, 0x66, 0x00, 0x00],
    [0xFF, 0xFF, 0x68, 0xFF, 0xFF],
    [0x12, 0x34, 0x56, 0x78, 0x9A],
];

fn mtp_of(kind: u32) -> [u8; MTP_SIZE] {
    let mut mtp = [0; MTP_SIZE];
    match kind % 5 {
        0 => mtp.fill(0xFF),
        1 => mtp.fill(0x00),
        2 => {
            mtp.fill(0x11);
            mtp[0] = 0xA5;
        }
        3 => mtp.iter_mut().enumerate().for_each(|(i, byte)| *byte = (i * 7 + 3) as u8),
        _ => mtp.iter_mut().enumerate().for_each(|(i, byte)| *byte = (i * 5 + 1) as u8),
    }
    mtp
}

struct Scripted<'a> {
    out: &'a mut String,
    passes: [Sample; 3],
    mtps: [[u8; MTP_SIZE]; 2],
    mtp_ok: bool,
    pass: usize,
    mtp: usize,
}

impl Transport for Scripted<'_> {
    fn read_pass(&mut self, reset_low_ms: u8) -> Sample {
        write!(self.out, " pass({reset_low_ms})").unwrap();
        let sample = self.passes[self.pass.min(2)];
        self.pass += 1;
        sample
    }

    fn read_mtp(&mut self) -> Option<[u8; MTP_SIZE]> {
        self.out.push_str(" mtp");
        if !self.mtp_ok {
            return None;
        }
        let mtp = self.mtps[self.mtp.min(1)];
        self.mtp += 1;
        Some(mtp)
    }

    fn pause(&mut self, milliseconds: u16) {
        write!(self.out, " pause({milliseconds})").unwrap();
    }

    fn release_pins(&mut self) {
        self.out.push_str(" release");
    }
}

#[test]
fn classification_matches_cpp_probe() {
    let mut rng = Lcg(12345);
    let mut actual = String::new();
    for index in 0..4000 {
        let mut passes = [Sample::default(); 3];
        for sample in &mut passes {
            sample.flg = FLAGS[(rng.next() % 6) as usize];
            sample.ver = VERSIONS[(rng.next() % 9) as usize];
        }
        if !rng.next().is_multiple_of(3) {
            passes[1] = passes[0];
            passes[2] = passes[0];
        }
        let kind = rng.next();
        let first = mtp_of(kind);
        let second = mtp_of(if rng.next().is_multiple_of(4) { rng.next() } else { kind });
        let mtp_ok = !rng.next().is_multiple_of(16);

        write!(actual, "{index}:").unwrap();
        let mut transport = Scripted { out: &mut actual, passes, mtps: [first, second], mtp_ok, pass: 0, mtp: 0 };
        let report = probe::run(&mut transport);
        let verdict = match report.verdict {
            Verdict::Uc8253StableDefault => 0,
            Verdict::Uc8279Confirmed => 1,
            Verdict::Inconclusive => 2,
        };
        let panel = match report.x4pro_panel() {
            X4ProPanel::Ssd1677 => 0,
            X4ProPanel::Uc8179 => 1,
            X4ProPanel::Uc8279 => 2,
        };
        writeln!(
            actual,
            " -> verdict={verdict} x4pro={panel} lut={:02x} mtp_valid={} repeat={}",
            report.lut_version(),
            u8::from(report.mtp_valid),
            u8::from(report.mtp_repeatable)
        )
        .unwrap();
    }

    let golden_path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../testdata/golden/epd/probe.trace");
    let golden = std::fs::read_to_string(golden_path).expect("golden trace exists");
    let mismatch = actual.lines().zip(golden.lines()).find(|(a, g)| a != g);
    assert_eq!(mismatch, None, "first differing line (rust, c++)");
    assert_eq!(actual.lines().count(), golden.lines().count());
}

/// Simulated controller on the three-wire bus: latches a command while DC is low, then shifts
/// out the answer on SDA, most significant bit first, one bit per clock.
struct FakePanel {
    cs: bool,
    dc: bool,
    sclk: bool,
    sda_out: bool,
    host_drives_sda: bool,
    shift_in: u8,
    bits_in: u8,
    answer: Vec<u8>,
    bit_out: usize,
    resets: Vec<u32>,
    reset_low_since: Option<u32>,
    clock_ms: u32,
    released: bool,
}

impl FakePanel {
    fn new() -> Self {
        Self {
            cs: true,
            dc: false,
            sclk: false,
            sda_out: false,
            host_drives_sda: true,
            shift_in: 0,
            bits_in: 0,
            answer: Vec::new(),
            bit_out: 0,
            resets: Vec::new(),
            reset_low_since: None,
            clock_ms: 0,
            released: false,
        }
    }

    fn answer_for(command: u8) -> Vec<u8> {
        match command {
            0x71 => vec![0x13],
            0x70 => vec![0x00, 0x0F, 0x68, 0x00, 0x00],
            // One dummy byte, then the MTP area as dumped from the development unit.
            0xA2 => {
                let mut answer = vec![0x00, 0xA5, 0xA5, 0x1F, 0x20];
                answer.resize(MTP_SIZE + 1, 0x3C);
                answer
            }
            _ => Vec::new(),
        }
    }
}

impl ProbeIo for FakePanel {
    fn configure(&mut self) {
        self.cs = true;
        self.sclk = false;
        self.dc = false;
        self.host_drives_sda = true;
    }

    fn set_cs(&mut self, high: bool) {
        if !high {
            self.bits_in = 0;
            self.bit_out = 0;
            self.answer.clear();
        }
        self.cs = high;
    }

    fn set_sclk(&mut self, high: bool) {
        let rising = high && !self.sclk;
        let falling = !high && self.sclk;
        self.sclk = high;
        if self.cs {
            return;
        }
        if rising && !self.dc {
            assert!(self.host_drives_sda, "command bits need the host to drive SDA");
            self.shift_in = (self.shift_in << 1) | u8::from(self.sda_out);
            self.bits_in += 1;
            if self.bits_in == 8 {
                self.answer = Self::answer_for(self.shift_in);
            }
        }
        // The controller presents the next bit after each falling edge in the data phase.
        if falling && self.dc {
            self.bit_out += 1;
        }
    }

    fn set_dc(&mut self, high: bool) {
        self.dc = high;
    }

    fn set_reset(&mut self, high: bool) {
        match (high, self.reset_low_since) {
            (false, None) => self.reset_low_since = Some(self.clock_ms),
            (true, Some(since)) => {
                self.resets.push(self.clock_ms - since);
                self.reset_low_since = None;
            }
            _ => {}
        }
    }

    fn sda_output(&mut self) {
        self.host_drives_sda = true;
    }

    fn sda_input_pullup(&mut self) {
        self.host_drives_sda = false;
    }

    fn set_sda(&mut self, high: bool) {
        self.sda_out = high;
    }

    fn read_sda(&mut self) -> bool {
        assert!(!self.host_drives_sda, "reading needs SDA as an input");
        let byte = self.answer.get(self.bit_out / 8).copied().unwrap_or(0xFF);
        byte & (0x80 >> (self.bit_out % 8)) != 0
    }

    fn delay_us(&mut self, _microseconds: u32) {}

    fn delay_ms(&mut self, milliseconds: u32) {
        self.clock_ms += milliseconds;
    }

    fn release(&mut self) {
        self.released = true;
    }
}

#[test]
fn bit_banged_read_decodes_the_development_unit() {
    let mut transport = BitBang(FakePanel::new());
    let report = probe::run(&mut transport);
    assert_eq!(report.pass1, Sample { ver: [0x00, 0x0F, 0x68, 0x00, 0x00], flg: 0x13 });
    assert_eq!(report.pass2, report.pass1);
    assert_eq!(report.verdict, Verdict::Uc8279Confirmed);
    assert_eq!(report.x4pro_panel(), X4ProPanel::Uc8279);
    assert_eq!(report.lut_version(), 0x68);
    assert!(report.mtp_valid);
    assert_eq!(&report.mtp[..4], &[0xA5, 0xA5, 0x1F, 0x20]);
    // A structured first answer needs no retry: reset pulses of 1 ms and 50 ms.
    assert_eq!(transport.0.resets, [1, 50]);
    assert!(transport.0.released);
}
