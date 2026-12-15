//! The bus traffic of the ESP32-C3 panel drivers against `Display` of the C++ firmware: the
//! scenarios of the C++ trace program, printed in its format. The golden traces were recorded
//! once from it and are frozen snapshots.

use std::fmt::Write as _;
use std::path::Path;

use paperust_epd::ssd1677::{Baseline, Ssd1677Driver};
use paperust_epd::uc8253_x3::Uc8253Driver;
use paperust_epd::{Bus, RefreshMode};

/// Prints one line per chip-select window, as the C++ harness does.
struct WireBus {
    out: String,
    fail_at: usize,
    waits: usize,
    /// The command sent in the window of the open stream, if any, and the bytes so far.
    stream: Option<(Option<u8>, Vec<u8>)>,
}

impl WireBus {
    fn new(out: String, fail_at: usize) -> Self {
        Self { out, fail_at, waits: 0, stream: None }
    }

    fn line(&mut self, text: &str) {
        self.out.push_str(text);
        self.out.push('\n');
    }

    fn wait(&mut self) -> bool {
        self.waits += 1;
        let ok = self.waits != self.fail_at;
        self.line(&format!("wait -> {}", u8::from(ok)));
        ok
    }
}

fn bytes_text(bytes: &[u8]) -> String {
    if bytes.len() > 64 {
        let hash = bytes.iter().fold(2_166_136_261u32, |hash, byte| (hash ^ u32::from(*byte)).wrapping_mul(16_777_619));
        return format!(" len={} fnv={hash:08x}", bytes.len());
    }
    bytes.iter().fold(String::new(), |mut text, byte| {
        let _ = write!(text, " {byte:02x}");
        text
    })
}

impl Bus for WireBus {
    fn reset(&mut self, _extra_settle_ms: u16) {
        self.line("reset");
    }

    fn command(&mut self, command: u8) {
        self.line(&format!("cmd {command:02x}"));
    }

    fn data(&mut self, values: &[u8]) {
        self.line(&format!("data{}", bytes_text(values)));
    }

    fn command_data(&mut self, command: u8, values: &[u8]) {
        self.line(&format!("cmddata {command:02x}:{}", bytes_text(values)));
    }

    fn begin_data(&mut self, command: u8) {
        self.command(command);
        self.stream = Some((None, Vec::new()));
    }

    fn begin_command_data(&mut self, command: u8) {
        self.stream = Some((Some(command), Vec::new()));
    }

    fn write(&mut self, values: &[u8]) {
        if let Some((_, bytes)) = &mut self.stream {
            bytes.extend_from_slice(values);
        }
    }

    fn end_data(&mut self) {
        match self.stream.take() {
            Some((None, bytes)) => self.data(&bytes),
            Some((Some(command), bytes)) => self.command_data(command, &bytes),
            None => self.line("end without stream"),
        }
    }

    fn wait_busy(&mut self, _operation: &str, _require_assertion: bool) -> bool {
        self.wait()
    }

    fn wait_ready(&mut self, _operation: &str) -> bool {
        self.wait()
    }

    fn delay_ms(&mut self, ms: u32) {
        self.line(&format!("delay {ms}"));
    }
}

/// `frame` of the C++ harness.
fn frame(seed: u32, size: usize) -> Vec<u8> {
    let mut state = seed.wrapping_mul(2_654_435_761).wrapping_add(1);
    (0..size)
        .map(|_| {
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (state >> 24) as u8
        })
        .collect()
}

fn step(bus: &mut WireBus, name: &str) {
    bus.line(&format!("# {name}"));
}

fn result(bus: &mut WireBus, name: &str, value: bool) {
    bus.line(&format!("# {name} -> {}", u8::from(value)));
}

fn scenario_x4(bus: &mut WireBus, fail_at: usize) {
    bus.line(&format!("## x4 fail_at={fail_at}"));
    let mut driver = Ssd1677Driver::new(800, 480);
    let begun = driver.begin(bus);
    result(bus, "begin", begun);
    let size = driver.frame_size();
    let (a, b, c, lsb, msb) = (frame(21, size), frame(22, size), frame(23, size), frame(24, size), frame(25, size));
    driver.display(bus, &a, RefreshMode::Fast, false);
    step(bus, "fast a (first)");
    driver.display(bus, &b, RefreshMode::Fast, false);
    step(bus, "fast b");
    driver.display(bus, &c, RefreshMode::Half, true);
    step(bus, "half c off");
    driver.display(bus, &a, RefreshMode::Full, false);
    step(bus, "full a");
    driver.copy_grayscale_lsb(bus, &lsb);
    driver.copy_grayscale_msb(bus, &msb);
    driver.display_gray(bus, false);
    step(bus, "gray");
    driver.cleanup_grayscale(bus, &a);
    step(bus, "gray cleanup");
    driver.display(bus, &b, RefreshMode::Fast, true);
    step(bus, "fast b off");
    driver.copy_grayscale_lsb(bus, &lsb);
    driver.copy_grayscale_msb(bus, &msb);
    driver.display_gray(bus, true);
    step(bus, "gray off");
    driver.display(bus, &c, RefreshMode::Fast, false);
    step(bus, "fast c after gray, no cleanup");
    driver.display_window(bus, &c, (80, 40, 160, 100), false);
    step(bus, "window");
    driver.display_window(bus, &c, (0, 200, 800, 48), true);
    step(bus, "window full width off");
    driver.display_drive_all(bus, &c, false);
    step(bus, "drive all");
    driver.display_drive_all(bus, &c, true);
    step(bus, "drive all off");
    driver.display_drive_all(bus, &c, false);
    step(bus, "drive all after off");
    let restored = driver.restore_monochrome_baseline(bus, &c) == Baseline::Ready;
    result(bus, "restore baseline", restored);
    driver.display_window(bus, &c, (8, 8, 16, 8), false);
    step(bus, "window after restore");
    let slept = driver.deep_sleep(bus);
    result(bus, "deep sleep", slept);
    let slept = driver.deep_sleep(bus);
    result(bus, "deep sleep again", slept);
    driver.display(bus, &a, RefreshMode::Fast, false);
    step(bus, "fast a after sleep");
}

fn scenario_x3(bus: &mut WireBus, fail_at: usize) {
    bus.line(&format!("## x3 fail_at={fail_at}"));
    let mut driver = Uc8253Driver::new();
    let begun = driver.begin(bus);
    result(bus, "begin", begun);
    let size = Uc8253Driver::FRAME_SIZE;
    let (a, b, c, lsb, msb) = (frame(31, size), frame(32, size), frame(33, size), frame(34, size), frame(35, size));
    driver.display(bus, &a, RefreshMode::Fast, false);
    step(bus, "fast a (first)");
    driver.display(bus, &b, RefreshMode::Fast, false);
    step(bus, "fast b");
    driver.display(bus, &c, RefreshMode::Fast, true);
    step(bus, "fast c off");
    driver.display(bus, &a, RefreshMode::Fast, false);
    step(bus, "fast a after off");
    driver.display(bus, &b, RefreshMode::Half, true);
    step(bus, "half b off");
    driver.display(bus, &c, RefreshMode::Full, false);
    step(bus, "full c");
    driver.request_resync_with(2);
    driver.display(bus, &a, RefreshMode::Fast, false);
    step(bus, "fast a after resync 2");
    driver.copy_grayscale_msb(bus, &msb);
    driver.display_gray(bus, false);
    step(bus, "gray without lsb");
    driver.copy_grayscale_lsb(bus, &lsb);
    driver.copy_grayscale_msb(bus, &msb);
    driver.display_gray(bus, true);
    step(bus, "gray off");
    driver.cleanup_grayscale(bus, &a);
    step(bus, "gray cleanup");
    driver.display(bus, &b, RefreshMode::Fast, false);
    step(bus, "fast b after gray");
    driver.display_window(bus, &b, (80, 40, 160, 100), false);
    step(bus, "window");
    driver.display_drive_all(bus, &b, true);
    step(bus, "drive all off");
    let restored = driver.restore_monochrome_baseline(bus, &b);
    result(bus, "restore baseline", restored);
    driver.display(bus, &c, RefreshMode::Fast, false);
    step(bus, "fast c after restore");
    let slept = driver.deep_sleep(bus);
    result(bus, "deep sleep", slept);
    let slept = driver.deep_sleep(bus);
    result(bus, "deep sleep again", slept);
    driver.display(bus, &a, RefreshMode::Fast, false);
    step(bus, "fast a after sleep");
}

fn compare(golden: &str, scenario: fn(&mut WireBus, usize)) {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/golden/epd").join(golden);
    let expected = std::fs::read_to_string(&path).unwrap();
    let mut out = String::new();
    for fail_at in 0..=40 {
        let mut bus = WireBus::new(out, fail_at);
        scenario(&mut bus, fail_at);
        out = bus.out;
    }
    if out != expected {
        let line = out.lines().zip(expected.lines()).position(|(a, b)| a != b).unwrap_or(0);
        let show = |text: &str| text.lines().skip(line.saturating_sub(8)).take(16).collect::<Vec<_>>().join("\n");
        panic!("{golden} differs at line {}:\n--- rust\n{}\n--- c++\n{}", line + 1, show(&out), show(&expected));
    }
}

#[test]
fn ssd1677_traffic_matches_cpp_display() {
    compare("ssd1677_x4.trace", scenario_x4);
}

#[test]
fn uc8253_traffic_matches_cpp_display() {
    compare("uc8253_x3.trace", scenario_x3);
}
