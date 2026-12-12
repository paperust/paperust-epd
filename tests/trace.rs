//! Differential test against the C++ driver.
//!
//! `tools/oracle/epd_trace.cpp` runs the same scenarios through `Uc8279X4ProDriver` and writes
//! the bus traffic to `testdata/golden/epd/uc8279_x4pro.trace` (`just oracle epd-trace`).

use std::fmt::Write as _;

use paperust_epd::gray::{GrayStart, Plane, PlaneSource, show_gray_frame};
use paperust_epd::uc8179_x4pro::Uc8179X4Pro;
use paperust_epd::uc8279_x3::{self, Uc8279X3};
use paperust_epd::uc8279_x4pro::{BUFFER_SIZE, Uc8279X4Pro};
use paperust_epd::{Bus, Panel, RefreshMode};

struct TraceBus {
    out: String,
    fail_at: u32,
    waits: u32,
    stream_command: u8,
    stream_length: usize,
    stream_hash: u32,
}

impl TraceBus {
    fn new(fail_at: u32) -> Self {
        Self { out: String::new(), fail_at, waits: 0, stream_command: 0, stream_length: 0, stream_hash: 0 }
    }

    fn next(&mut self) -> bool {
        self.waits += 1;
        self.waits != self.fail_at
    }

    fn hex(&mut self, values: &[u8]) {
        for value in values {
            write!(self.out, " {value:02x}").unwrap();
        }
        self.out.push('\n');
    }
}

impl Bus for TraceBus {
    fn reset(&mut self, extra_settle_ms: u16) {
        writeln!(self.out, "reset {extra_settle_ms}").unwrap();
    }

    fn command(&mut self, command: u8) {
        writeln!(self.out, "cmd {command:02x}").unwrap();
    }

    fn data(&mut self, values: &[u8]) {
        self.out.push_str("data");
        self.hex(values);
    }

    fn command_data(&mut self, command: u8, values: &[u8]) {
        write!(self.out, "cmddata {command:02x}:").unwrap();
        self.hex(values);
    }

    fn begin_data(&mut self, command: u8) {
        self.stream_command = command;
        self.stream_length = 0;
        self.stream_hash = 2_166_136_261;
    }

    fn write(&mut self, values: &[u8]) {
        for value in values {
            self.stream_hash = (self.stream_hash ^ u32::from(*value)).wrapping_mul(16_777_619);
        }
        self.stream_length += values.len();
    }

    fn end_data(&mut self) {
        writeln!(
            self.out,
            "stream {:02x} len={} fnv={:08x}",
            self.stream_command, self.stream_length, self.stream_hash
        )
        .unwrap();
    }

    fn wait_busy(&mut self, operation: &str, require_assertion: bool) -> bool {
        let ok = self.next();
        writeln!(self.out, "waitbusy {operation} req={} -> {}", u8::from(require_assertion), u8::from(ok)).unwrap();
        ok
    }

    fn wait_ready(&mut self, operation: &str) -> bool {
        let ok = self.next();
        writeln!(self.out, "waitready {operation} -> {}", u8::from(ok)).unwrap();
        ok
    }
}

fn frame(seed: u32) -> Vec<u8> {
    let mut state = seed.wrapping_mul(2_654_435_761).wrapping_add(1);
    (0..BUFFER_SIZE)
        .map(|_| {
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (state >> 24) as u8
        })
        .collect()
}

fn step(bus: &mut TraceBus, name: &str, result: bool) {
    writeln!(bus.out, "# {name} -> {}", u8::from(result)).unwrap();
}

/// The steps shared by both drivers; mirrors `steps` in `tools/oracle/epd_trace.cpp`.
fn steps(driver: &mut impl Panel, bus: &mut TraceBus) {
    let (a, b, c, lsb, msb) = (frame(1), frame(2), frame(3), frame(4), frame(5));
    let result = driver.display(bus, &a, RefreshMode::Fast, false);
    step(bus, "display a fast (first)", result);
    let result = driver.display(bus, &b, RefreshMode::Fast, false);
    step(bus, "display b fast", result);
    let result = driver.display(bus, &c, RefreshMode::Half, true);
    step(bus, "display c half off", result);
    let result = driver.display(bus, &a, RefreshMode::Full, false);
    step(bus, "display a full", result);
    let result = driver.copy_grayscale_msb(bus, &msb);
    step(bus, "gray msb before lsb", result);
    let result = driver.copy_grayscale_lsb(bus, &lsb);
    step(bus, "gray lsb", result);
    let result = driver.copy_grayscale_msb(bus, &msb);
    step(bus, "gray msb", result);
    let result = driver.display_gray(bus, false);
    step(bus, "gray display", result);
    let result = driver.cleanup_grayscale(bus, &a);
    step(bus, "gray cleanup", result);
    let result = driver.display(bus, &b, RefreshMode::Fast, true);
    step(bus, "display b fast after gray", result);
    driver.request_resync();
    let result = driver.display(bus, &c, RefreshMode::Fast, false);
    step(bus, "display c fast after resync", result);
    let result = driver.copy_grayscale_lsb(bus, &lsb);
    step(bus, "gray lsb 2", result);
    let result = driver.cleanup_grayscale(bus, &c);
    step(bus, "gray cleanup without display", result);
    let result = driver.display(bus, &a, RefreshMode::Fast, false);
    step(bus, "display a fast", result);
    let result = driver.deep_sleep(bus);
    step(bus, "deep sleep", result);
    let result = driver.display(bus, &b, RefreshMode::Fast, false);
    step(bus, "display b fast after sleep", result);
}

fn scenario(out: &mut String, title: &str, lut_version: u8, program_pll: bool, fail_at: u32) {
    writeln!(out, "## {title} lut={lut_version:02x} pll={} fail_at={fail_at}", u8::from(program_pll)).unwrap();
    let mut driver = Uc8279X4Pro::new();
    let mut bus = TraceBus::new(fail_at);
    let result = driver.begin(&mut bus, lut_version, program_pll);
    step(&mut bus, "begin", result);
    writeln!(bus.out, "# grayscale {}", u8::from(driver.supports_grayscale())).unwrap();
    steps(&mut driver, &mut bus);
    out.push_str(&bus.out);
}

fn scenario_uc8179(out: &mut String, fail_at: u32) {
    writeln!(out, "## uc8179 fail_at={fail_at}").unwrap();
    let mut driver = Uc8179X4Pro::new();
    let mut bus = TraceBus::new(fail_at);
    let result = driver.begin(&mut bus);
    step(&mut bus, "begin", result);
    steps(&mut driver, &mut bus);
    out.push_str(&bus.out);
}

/// The pictures of one page, as the reader draws them.
struct Page<'a> {
    bw: &'a [u8],
    blanked: &'a [u8],
    lsb: &'a [u8],
    msb: &'a [u8],
}

impl PlaneSource for Page<'_> {
    fn plane(&mut self, plane: Plane) -> &[u8] {
        match plane {
            Plane::Bw => self.bw,
            Plane::BwWithoutImages => self.blanked,
            Plane::GrayLsb => self.lsb,
            Plane::GrayMsb => self.msb,
        }
    }
}

/// Mirrors `readerGrayScenario` in `tools/oracle/epd_trace.cpp`.
fn scenario_reader_gray(out: &mut String, fail_at: u32) {
    writeln!(out, "## reader-gray fail_at={fail_at}").unwrap();
    let mut driver = Uc8279X4Pro::new();
    let mut bus = TraceBus::new(fail_at);
    let result = driver.begin(&mut bus, 0x68, true);
    step(&mut bus, "begin", result);
    let (page1, page2, blanked, lsb, msb) = (frame(6), frame(7), frame(8), frame(9), frame(10));
    let mut first = Page { bw: &page1, blanked: &blanked, lsb: &lsb, msb: &msb };
    let mut second = Page { bw: &page2, blanked: &blanked, lsb: &msb, msb: &lsb };
    let result = show_gray_frame(&mut driver, &mut bus, &mut first, GrayStart::Refresh(RefreshMode::Half), true);
    step(&mut bus, "text page half", result);
    let result = show_gray_frame(&mut driver, &mut bus, &mut second, GrayStart::Refresh(RefreshMode::Fast), true);
    step(&mut bus, "text page fast", result);
    let result = show_gray_frame(&mut driver, &mut bus, &mut first, GrayStart::PicturesInTwoSteps, true);
    step(&mut bus, "picture page", result);
    let mut second = Page { bw: &page2, blanked: &blanked, lsb: &lsb, msb: &msb };
    let result = show_gray_frame(&mut driver, &mut bus, &mut second, GrayStart::Refresh(RefreshMode::Fast), false);
    step(&mut bus, "text page fast, panel on", result);
    let result = driver.display(&mut bus, &page1, RefreshMode::Fast, true);
    step(&mut bus, "plain page fast", result);
    out.push_str(&bus.out);
}

fn assert_matches_golden(actual: &str, file: &str) {
    let golden_path = format!("{}/../../testdata/golden/epd/{file}", env!("CARGO_MANIFEST_DIR"));
    let golden = std::fs::read_to_string(golden_path).expect("golden trace exists");
    if actual != golden {
        let line = actual.lines().zip(golden.lines()).position(|(a, g)| a != g);
        let (ours, theirs) = match line {
            Some(index) => (actual.lines().nth(index), golden.lines().nth(index)),
            None => (None, None),
        };
        panic!(
            "{file} differs from the C++ driver at line {:?}\n  rust: {ours:?}\n  c++:  {theirs:?}\n  lines: rust {} / c++ {}",
            line.map(|index| index + 1),
            actual.lines().count(),
            golden.lines().count()
        );
    }
}

#[test]
fn uc8279_traffic_matches_cpp_driver() {
    let mut actual = String::new();
    scenario(&mut actual, "pro-68", 0x68, true, 0);
    scenario(&mut actual, "pro-02", 0x02, true, 0);
    scenario(&mut actual, "no-gray", 0x01, false, 0);
    for fail_at in 1..=24 {
        scenario(&mut actual, "fault", 0x68, true, fail_at);
    }
    // Every wait of the scenario fails once.
    for fail_at in 0..=43 {
        scenario_reader_gray(&mut actual, fail_at);
    }
    assert_matches_golden(&actual, "uc8279_x4pro.trace");
}

#[test]
fn uc8179_traffic_matches_cpp_driver() {
    let mut actual = String::new();
    for fail_at in 0..=24 {
        scenario_uc8179(&mut actual, fail_at);
    }
    assert_matches_golden(&actual, "uc8179_x4pro.trace");
}

/// A frame of the X3 size: the X4 frame of the seed repeated, mixed with the offset.
fn x3_frame(seed: u32) -> Vec<u8> {
    let source = frame(seed);
    (0..uc8279_x3::BUFFER_SIZE).map(|i| source[i % source.len()] ^ (i >> 8) as u8).collect()
}

/// Mirrors `scenarioX3` in `tools/oracle/epd_trace.cpp`.
fn scenario_x3(out: &mut String, fail_at: u32) {
    writeln!(out, "## x3 fail_at={fail_at}").unwrap();
    let mut driver = Uc8279X3::new();
    let mut bus = TraceBus::new(fail_at);
    let (a, b, c, lsb, msb) = (x3_frame(11), x3_frame(12), x3_frame(13), x3_frame(14), x3_frame(15));
    let call = |bus: &mut TraceBus, name: &str| writeln!(bus.out, "# {name}").unwrap();
    let fast = RefreshMode::Fast;
    driver.begin(&mut bus);
    call(&mut bus, "begin");
    let result = driver.display(&mut bus, &a, fast, false);
    step(&mut bus, "display a fast (first)", result);
    let result = driver.display(&mut bus, &b, fast, false);
    step(&mut bus, "display b fast (second)", result);
    let result = driver.display(&mut bus, &c, fast, false);
    step(&mut bus, "display c fast", result);
    driver.set_background_hint(true);
    let result = driver.display(&mut bus, &a, fast, true);
    step(&mut bus, "display a fast dark", result);
    let result = driver.display(&mut bus, &b, RefreshMode::Half, false);
    step(&mut bus, "display b half dark", result);
    driver.set_background_hint(false);
    driver.copy_grayscale_msb(&mut bus, &msb);
    call(&mut bus, "gray msb before lsb");
    driver.display_gray(&mut bus, false);
    call(&mut bus, "gray display without planes");
    driver.copy_grayscale_lsb(&mut bus, &lsb);
    call(&mut bus, "gray lsb");
    driver.copy_grayscale_msb(&mut bus, &msb);
    call(&mut bus, "gray msb");
    driver.display_gray(&mut bus, false);
    call(&mut bus, "gray display");
    driver.grayscale_revert(&mut bus);
    call(&mut bus, "gray revert");
    driver.grayscale_revert(&mut bus);
    call(&mut bus, "gray revert again");
    driver.copy_grayscale_lsb(&mut bus, &lsb);
    driver.copy_grayscale_msb(&mut bus, &msb);
    driver.display_gray(&mut bus, true);
    call(&mut bus, "gray display off");
    driver.cleanup_grayscale(&mut bus, &c);
    call(&mut bus, "gray cleanup");
    let result = driver.display(&mut bus, &a, fast, false);
    step(&mut bus, "display a fast after gray", result);
    driver.request_resync();
    let result = driver.display(&mut bus, &b, fast, true);
    step(&mut bus, "display b fast after resync", result);
    let result = driver.display(&mut bus, &c, RefreshMode::Full, false);
    step(&mut bus, "display c full", result);
    let result = driver.deep_sleep(&mut bus);
    step(&mut bus, "deep sleep", result);
    let result = driver.deep_sleep(&mut bus);
    step(&mut bus, "deep sleep again", result);
    let result = driver.display(&mut bus, &a, fast, false);
    step(&mut bus, "display a fast after sleep", result);
    out.push_str(&bus.out);
}

#[test]
fn x3_traffic_matches_cpp_driver() {
    let mut actual = String::new();
    for fail_at in 0..=24 {
        scenario_x3(&mut actual, fail_at);
    }
    assert_matches_golden(&actual, "uc8279_x3.trace");
}

#[test]
fn rejects_frames_of_wrong_size() {
    let mut driver = Uc8279X4Pro::new();
    let mut bus = TraceBus::new(0);
    assert!(driver.begin(&mut bus, 0x68, true));
    let before = bus.out.len();
    assert!(!driver.display(&mut bus, &[0xFF; 100], RefreshMode::Full, false));
    assert_eq!(bus.out.len(), before, "nothing is sent for a rejected frame");
}

#[test]
fn x3_rejects_planes_of_wrong_size() {
    let mut driver = Uc8279X3::new();
    let mut bus = TraceBus::new(0);
    driver.begin(&mut bus);
    let before = bus.out.len();
    let short = [0xFF; 100];
    assert!(!Panel::display(&mut driver, &mut bus, &short, RefreshMode::Full, false));
    assert!(!Panel::copy_grayscale_lsb(&mut driver, &mut bus, &short));
    assert!(!Panel::copy_grayscale_msb(&mut driver, &mut bus, &short));
    assert!(!Panel::display_gray(&mut driver, &mut bus, false));
    assert!(!Panel::cleanup_grayscale(&mut driver, &mut bus, &short));
    assert_eq!(bus.out.len(), before, "nothing is sent for a rejected plane");
    // A good low plane, then a bad high one: not taken, although an earlier one was.
    let plane = x3_frame(1);
    assert!(Panel::copy_grayscale_lsb(&mut driver, &mut bus, &plane));
    assert!(Panel::copy_grayscale_msb(&mut driver, &mut bus, &plane));
    assert!(!Panel::copy_grayscale_msb(&mut driver, &mut bus, &short));
}
