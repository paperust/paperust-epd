//! Bus traffic of the drivers against frozen traces.
//!
//! The traces in `testdata/golden/epd` were recorded once from the C++ drivers
//! (`Uc8279X4ProDriver` and the others) running the same scenarios; they are snapshots now.

use std::fmt::Write as _;

use paperust_epd::gray::{Plane, PlaneSource};
use paperust_epd::uc8179_x4pro::Uc8179X4Pro;
use paperust_epd::uc8279_x3::{self, Uc8279X3};
use paperust_epd::uc8279_x4pro::{BUFFER_SIZE, Uc8279X4Pro};
use paperust_epd::{Bus, FrameRef, Panel, PanelError, RefreshMode};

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

/// The step methods of the X4 Pro drivers, which the C++ trace program calls one by one, out of
/// order too.
trait Steps {
    fn display(&mut self, bus: &mut TraceBus, frame: &[u8], mode: RefreshMode, turn_off: bool) -> bool;
    fn request_resync(&mut self);
    fn copy_grayscale_lsb(&mut self, bus: &mut TraceBus, plane: &[u8]) -> bool;
    fn copy_grayscale_msb(&mut self, bus: &mut TraceBus, plane: &[u8]) -> bool;
    fn display_gray(&mut self, bus: &mut TraceBus, turn_off: bool) -> bool;
    fn cleanup_grayscale(&mut self, bus: &mut TraceBus, bw_frame: &[u8]) -> bool;
    fn deep_sleep(&mut self, bus: &mut TraceBus) -> bool;
}

macro_rules! steps {
    ($driver:ty) => {
        impl Steps for $driver {
            fn display(&mut self, bus: &mut TraceBus, frame: &[u8], mode: RefreshMode, turn_off: bool) -> bool {
                <$driver>::display(self, bus, frame, mode, turn_off)
            }
            fn request_resync(&mut self) {
                <$driver>::request_resync(self)
            }
            fn copy_grayscale_lsb(&mut self, bus: &mut TraceBus, plane: &[u8]) -> bool {
                <$driver>::copy_grayscale_lsb(self, bus, plane)
            }
            fn copy_grayscale_msb(&mut self, bus: &mut TraceBus, plane: &[u8]) -> bool {
                <$driver>::copy_grayscale_msb(self, bus, plane)
            }
            fn display_gray(&mut self, bus: &mut TraceBus, turn_off: bool) -> bool {
                <$driver>::display_gray(self, bus, turn_off)
            }
            fn cleanup_grayscale(&mut self, bus: &mut TraceBus, bw_frame: &[u8]) -> bool {
                <$driver>::cleanup_grayscale(self, bus, bw_frame)
            }
            fn deep_sleep(&mut self, bus: &mut TraceBus) -> bool {
                <$driver>::deep_sleep(self, bus)
            }
        }
    };
}

steps!(Uc8279X4Pro);
steps!(Uc8179X4Pro);

/// The steps shared by both drivers; follows `steps` of the C++ trace program.
fn steps(driver: &mut impl Steps, bus: &mut TraceBus) {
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

/// Follows `readerGrayScenario` of the C++ trace program.
fn scenario_reader_gray(out: &mut String, fail_at: u32) {
    writeln!(out, "## reader-gray fail_at={fail_at}").unwrap();
    let mut driver = Uc8279X4Pro::new();
    let mut bus = TraceBus::new(fail_at);
    let result = driver.begin(&mut bus, 0x68, true);
    step(&mut bus, "begin", result);
    let (page1, page2, blanked, lsb, msb) = (frame(6), frame(7), frame(8), frame(9), frame(10));
    let mut first = Page { bw: &page1, blanked: &blanked, lsb: &lsb, msb: &msb };
    let mut second = Page { bw: &page2, blanked: &blanked, lsb: &msb, msb: &lsb };
    fn gray<'a>(planes: &'a mut Page<'_>, pictures: bool) -> FrameRef<'a> {
        FrameRef::Gray4 { planes, pictures }
    }
    let result = driver.show(&mut bus, gray(&mut first, false), RefreshMode::Half, true).is_ok();
    step(&mut bus, "text page half", result);
    let result = driver.show(&mut bus, gray(&mut second, false), RefreshMode::Fast, true).is_ok();
    step(&mut bus, "text page fast", result);
    // The mode is not used for a page with pictures.
    let result = driver.show(&mut bus, gray(&mut first, true), RefreshMode::Full, true).is_ok();
    step(&mut bus, "picture page", result);
    let mut second = Page { bw: &page2, blanked: &blanked, lsb: &lsb, msb: &msb };
    let result = driver.show(&mut bus, gray(&mut second, false), RefreshMode::Fast, false).is_ok();
    step(&mut bus, "text page fast, panel on", result);
    let result = driver.show(&mut bus, FrameRef::Mono(&page1), RefreshMode::Fast, true).is_ok();
    step(&mut bus, "plain page fast", result);
    out.push_str(&bus.out);
}

fn assert_matches_golden(actual: &str, file: &str) {
    let golden_path = format!("{}/testdata/golden/epd/{file}", env!("CARGO_MANIFEST_DIR"));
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

/// Follows `scenarioX3` of the C++ trace program.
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
    let shown = driver.show(&mut bus, FrameRef::Mono(&short), RefreshMode::Full, false);
    assert_eq!(shown, Err(PanelError::FrameSize));
    let mut page = Page { bw: &short, blanked: &short, lsb: &short, msb: &short };
    let shown = driver.show(&mut bus, FrameRef::Gray4 { planes: &mut page, pictures: false }, RefreshMode::Fast, false);
    assert_eq!(shown, Err(PanelError::FrameSize));
    assert_eq!(bus.out.len(), before, "nothing is sent for a rejected plane");
    // Good planes but a bad high one: the frame fails for it.
    let plane = x3_frame(1);
    let mut page = Page { bw: &plane, blanked: &plane, lsb: &plane, msb: &short };
    let shown = driver.show(&mut bus, FrameRef::Gray4 { planes: &mut page, pictures: false }, RefreshMode::Fast, false);
    assert_eq!(shown, Err(PanelError::FrameSize));
}

/// A page that records which planes the panel asked for.
struct Recorded<'a> {
    page: Page<'a>,
    asked: Vec<Plane>,
}

impl PlaneSource for Recorded<'_> {
    fn plane(&mut self, plane: Plane) -> &[u8] {
        self.asked.push(plane);
        self.page.plane(plane)
    }
}

#[test]
fn a_gray_frame_runs_every_step_and_reports_the_first_failure() {
    let (bw, lsb, msb) = (frame(1), frame(2), frame(3));
    let every_step = [Plane::Bw, Plane::GrayLsb, Plane::GrayMsb, Plane::Bw];

    // The waits of the black-and-white refresh, so that the next one, of the low plane, fails.
    let mut driver = Uc8279X4Pro::new();
    let mut bus = TraceBus::new(0);
    assert!(driver.begin(&mut bus, 0x68, true));
    assert_eq!(driver.show(&mut bus, FrameRef::Mono(&bw), RefreshMode::Half, true), Ok(()));
    let bw_waits = bus.waits;

    let mut driver = Uc8279X4Pro::new();
    let mut bus = TraceBus::new(bw_waits + 1);
    assert!(driver.begin(&mut bus, 0x68, true));
    let mut page = Recorded { page: Page { bw: &bw, blanked: &bw, lsb: &lsb, msb: &msb }, asked: Vec::new() };
    let shown = driver.show(&mut bus, FrameRef::Gray4 { planes: &mut page, pictures: false }, RefreshMode::Half, true);
    assert_eq!(shown, Err(PanelError::Busy));
    assert_eq!(page.asked, every_step, "the steps after the failed one still run");
    assert!(bus.waits > bw_waits + 1, "the restore of the frame still waits for the controller");

    // A high plane of the wrong size, then a grayscale refresh that cannot run: the first error.
    let mut driver = Uc8279X4Pro::new();
    let mut bus = TraceBus::new(0);
    assert!(driver.begin(&mut bus, 0x68, true));
    let short = [0xFF; 100];
    let mut page = Recorded { page: Page { bw: &bw, blanked: &bw, lsb: &lsb, msb: &short }, asked: Vec::new() };
    let shown = driver.show(&mut bus, FrameRef::Gray4 { planes: &mut page, pictures: false }, RefreshMode::Half, true);
    assert_eq!(shown, Err(PanelError::FrameSize));
    assert_eq!(page.asked, every_step);
}
