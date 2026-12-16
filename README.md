# paperust-epd

E-paper panel bus, panel probe and drivers: UC8279 and UC8179 (X4 Pro), UC8279 and UC8253 (X3), SSD1677 (X4).

The panel layer of [Paperust](https://github.com/paperust/paperust), the firmware for Xteink
e-paper readers. It identifies the panel controller of the X3 and X4 Pro, sends frames and
grayscale planes to the panel, and puts it to sleep. The drivers talk to the hardware through
[`embedded-hal`](https://crates.io/crates/embedded-hal) 1.0, so the same command sequences run on
the device and against a recording bus on a PC. The ESP-IDF firmware (`firmware/paperust-fw` in
the paperust repository) drives the panels with it; `paperust-hal` there re-exports its
`RefreshMode` for the application and the simulator, which has no panel.

## Features

- The `Panel` trait that every driver implements: `show` of a `FrameRef` with a `RefreshMode`
  (`Full`, `Half`, `Fast`), `request_resync`, `deep_sleep` and `supports_grayscale`. A frame is
  `FrameRef::Mono` (one bit per pixel) or `FrameRef::Gray4` (anti-aliased text): the panel shows
  the black-and-white frame, the two grayscale planes and then keeps the black-and-white frame as
  the base of the next fast refresh, in that order, with the planes drawn on demand by a
  `gray::PlaneSource` into one frame buffer. A page with pictures (`pictures: true`) goes up in
  two fast refreshes, the first with the pictures blanked. A panel without grayscale waveforms
  shows the black-and-white plane alone, in the refresh mode given.
- `PanelError`: `FrameSize` (nothing was sent), `Busy` (BUSY did not assert or release in time,
  or the bus failed), `NotStarted` (checked only by the UC8179 driver), `OutOfMemory` and
  `Unsupported` (no driver for the controller). After `Busy` the driver no longer trusts the
  previous frame in the controller, and its next refresh is a full one (a half one on SSD1677).
  A grayscale frame runs all its steps and reports the first failure.
- `AnyPanel`: any of the drivers below. `AnyPanel::for_x4pro` picks the UC8279 or UC8179 driver
  of an X4 Pro from the probe report (an SSD1677 there is `Unsupported`), `for_x3` takes the X3
  controller the caller chose, and `for_x4` is the SSD1677 of the X4. `begin` starts it, `timing`
  gives its SPI clock, RESET pulse and BUSY polarity (`BusTiming`), and `restore_baseline` takes
  the picture the panel still shows back as the base of a fast refresh after a reset (UC8279 on
  X4 Pro and UC8253; `can_restore_baseline` tells in advance).
- Drivers, each with the steps of its C++ counterpart as methods (`display`,
  `copy_grayscale_lsb`, `copy_grayscale_msb`, `display_gray`, `cleanup_grayscale`, `deep_sleep`;
  `false` on failure), which the snapshot tests call one by one:
  - `uc8279_x4pro::Uc8279X4Pro`: X4 Pro, 800x480 visible of 600 addressed gate lines, with the
    grayscale waveforms chosen by the LUT version that the probe reads.
  - `uc8179_x4pro::Uc8179X4Pro`: the X4 Pro panels with a UC8179.
  - `uc8279_x3::Uc8279X3`: X3 (792x528) with a UC8279, with a dark-page hint
    (`set_background_hint`).
  - `uc8253_x3::Uc8253Driver`: X3 with a UC8253; the controller keeps the previous frame in its
    own RAM.
  - `ssd1677::Ssd1677Driver`: X4 (800x480); the previous frame stays in the controller's RED RAM,
    and `display_window` refreshes a rectangle.
- `probe`: resets the controller, reads its status and version twice and, when needed, the MTP
  area over the three-wire SPI read protocol, and classifies the answers (`Verdict`:
  `Uc8279Confirmed`, `Uc8253StableDefault`, `Inconclusive`). `BitBang` implements the reads on top
  of a `ProbeIo` of GPIO operations.
- `x3_controller`: which controller drives an X3 panel, from the override and probe cache stored
  in settings or from the probe (`resolve_stored`, `resolve_probed`, `CACHE_VERSION`).
- The `Bus` trait (command, data, streamed writes, RESET, BUSY waits). `SpiPanelBus` implements it
  with an `embedded-hal` `SpiBus`, `OutputPin`s for CS, DC and RESET, an `InputPin` for BUSY and
  `DelayNs`; `with_busy_high` and `with_display_reset` adapt it to SSD1677 and the C3 boards.

## Limits and security

- The caller owns the frame buffer and passes it in. Frames and planes of the wrong size are
  rejected before anything is sent (`BUFFER_SIZE` of each driver, `FRAME_SIZE_800X480` = 48 000
  bytes for the X4 Pro).
- The only allocation is the copy of the black-and-white frame that the X4 Pro drivers keep as the
  base of grayscale planes: 48 000 bytes, reserved in `begin` with `try_reserve_exact`, which
  fails with `PanelError::OutOfMemory` instead of aborting when memory is short.
- Every BUSY wait is bounded: 1 s for BUSY to assert (`ASSERT_TIMEOUT_MS`), 30 s for it to release
  (`COMPLETE_TIMEOUT_MS`), 10 s on SSD1677 (`ssd1677::BUSY_TIMEOUT_MS`). A timeout makes the driver
  forget what the controller RAM holds, so the next frame is a full one.
- A failed SPI or GPIO operation latches `SpiPanelBus::faulted` and makes every later wait fail.
- No `unsafe` code (`unsafe_code = "forbid"` in `[workspace.lints.rust]`). The crate builds on
  `std` (ESP-IDF and the PC); there is no `no_std` build.

## Usage

```rust,ignore
use paperust_epd::gray::{Plane, PlaneSource};
use paperust_epd::probe::{self, BitBang};
use paperust_epd::{AnyPanel, FRAME_SIZE_800X480, FrameRef, Panel, RefreshMode, SpiPanelBus};

// Identify the controller before any driver sends it commands. `io` implements
// `probe::ProbeIo` on the panel pins.
let report = probe::run(&mut BitBang(io));
let mut panel = AnyPanel::for_x4pro(&report)?; // PanelError::Unsupported for an SSD1677

// embedded-hal 1.0 SPI bus (clocked at `timing.spi_hz`), CS, DC, RESET and BUSY pins, a delay.
let timing = panel.timing();
let mut bus = SpiPanelBus::new(spi, cs, dc, rst, busy, delay, timing.reset_low_ms);
panel.begin(&mut bus)?; // PanelError::OutOfMemory without room for the grayscale base

let frame = vec![0xFF; FRAME_SIZE_800X480]; // white
panel.show(&mut bus, FrameRef::Mono(&frame), RefreshMode::Full, true)?;

// A page with anti-aliased text: the planes are drawn into one buffer when the panel asks.
struct Page { buffer: Vec<u8> }
impl PlaneSource for Page {
    fn plane(&mut self, plane: Plane) -> &[u8] {
        // Draw `plane` into `self.buffer`.
        &self.buffer
    }
}
let mut page = Page { buffer: frame };
let gray = FrameRef::Gray4 { planes: &mut page, pictures: false };
if let Err(error) = panel.show(&mut bus, gray, RefreshMode::Fast, true) {
    log::warn!("refresh failed: {error}"); // after Busy, the next frame is a full refresh
}
panel.deep_sleep(&mut bus)?;
```

## Building and testing

All tools come from the Nix dev shell (`flake.nix`).

```sh
nix develop -c just check   # cargo fmt --check, clippy -D warnings, tests
nix develop -c just test    # tests only
```

The crate depends on no other Paperust repository and builds on its own, without the sibling
checkouts. If the shared Cargo configuration is installed as `.cargo/config.toml` in the parent
directory, Cargo loads its patches, so the other library checkouts must then be present; see
[Development setup](https://github.com/paperust/paperust#development-setup) and
[Library repositories](https://paperust-site.paperust.workers.dev/developers/building/#library-repositories).
The tests read no data from other repositories.

CI (`.github/workflows/check.yaml`) runs `nix develop -c just check` on a checkout of this
repository alone, without sibling checkouts.

## Test data

The goldens in `testdata/golden/epd` are bus traces of the C++ drivers of
[PapyriX](https://github.com/bigbag/papyrix-reader), built on a PC. The tests run the same
scenarios through these drivers on a recording `Bus` and compare the traffic line by line:
commands, data, RESET, BUSY waits and their results, with a failure injected at each wait in turn.

| Golden | C++ source | Test |
|---|---|---|
| `uc8279_x4pro.trace`, `uc8179_x4pro.trace`, `uc8279_x3.trace` | `Uc8279X4ProDriver`, `Uc8179X4ProDriver`, `Uc8279X3Driver` | `tests/trace.rs` |
| `ssd1677_x4.trace`, `uc8253_x3.trace` | `Display.cpp` of the ESP32-C3 build on the mocks of the C++ tests | `tests/display_trace.rs` |
| `probe.trace` | `X3DisplayProbeClassifier`, 4000 generated panel replies | `tests/probe.rs` |

`tests/probe.rs` also decodes the bit-banged reads of `BitBang` against a simulated three-wire
controller, and `tests/trace.rs` checks that frames and planes of the wrong size send nothing.

The traces are frozen: they were made once by a C++ oracle on the code of
[PapyriX](https://github.com/bigbag/papyrix-reader) (its program is in the history of this
repository) and are now the project's own snapshots, with no generator in the tree (architecture
review, D2). A change that alters the output updates them on purpose.

## Paperust dependencies

None: the crate depends only on `embedded-hal` and `log`.

Used by the firmware of [paperust](https://github.com/paperust/paperust)
(`firmware/paperust-fw`), by its `paperust-runtime` and `paperust-sim`, which show its frames, and
by its `paperust-hal`, which re-exports `RefreshMode`.

## Documentation

- [Architecture: repositories](https://paperust-site.paperust.workers.dev/developers/architecture/#repositories)
- [Architecture: the reading pipeline](https://paperust-site.paperust.workers.dev/developers/architecture/#the-reading-pipeline)
- [Verification: snapshots](https://paperust-site.paperust.workers.dev/developers/verification/#snapshots)
- [Supported devices](https://paperust-site.paperust.workers.dev/#supported-devices)

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option. It contains code derived from PapyriX
(https://github.com/bigbag/papyrix-reader, MIT, Copyright (c) 2026 Pavel Liashkov); see
[NOTICE](NOTICE).
