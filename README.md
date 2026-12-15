# paperust-epd

E-paper panel controller drivers on top of [`embedded-hal`] 1.0 for the panels of the Xteink X3,
X4 and X4 Pro readers, part of the [Paperust] firmware. The command sequences follow the C++
drivers of the [PapyriX] firmware and are checked against them.

## Features

- **UC8279** for the X4 Pro (800x480 visible, 600 gate lines) and the X3 (792x528).
- **UC8179** for the X4 Pro panels that carry it.
- **UC8253** for the X3 and **SSD1677** for the X4 (ESP32-C3 boards, one frame buffer: the
  controller keeps the previous frame in its own RAM).
- Full, half and fast black-and-white refreshes, the two grayscale planes for anti-aliased text
  (`gray`), deep sleep.
- A controller **probe** for the X3 and X4 Pro (status and version reads over the three-wire SPI
  read protocol, MTP area) and the policy that picks the X3 controller from settings, the probe
  cache or the probe (`x3_controller`).
- Every driver talks through the `Bus` trait. `SpiPanelBus` implements it with `SpiDevice`,
  `OutputPin` (DC, RESET), `InputPin` (BUSY) and `DelayNs`; tests implement it with a recorder.

## `std` and memory

The crate builds on `std` (it is used on ESP-IDF and on the PC); there is no `no_std` build yet.
The caller owns the frame buffer and passes it in. The only allocation of the drivers is the copy
of the base frame that the X4 Pro drivers keep for grayscale refreshes: one frame of
48 000 bytes, reserved with `try_reserve_exact` in `begin`, which reports a failure instead of
aborting. The crate has no `unsafe` code (`unsafe_code = "forbid"`).

## Checked against the PapyriX drivers

The tests run the same scenarios through the C++ drivers and through these drivers and compare the
bus traffic line by line: commands, data, DC/RESET levels, BUSY waits and timeouts.

| Golden trace | C++ source | Test |
|---|---|---|
| `uc8279_x4pro.trace`, `uc8179_x4pro.trace`, `uc8279_x3.trace` | `Uc8279X4ProDriver`, `Uc8179X4ProDriver`, `Uc8279X3Driver` | `tests/trace.rs` |
| `ssd1677_x4.trace`, `uc8253_x3.trace` | `Display.cpp` of the ESP32-C3 build on the mocks of the C++ tests | `tests/display_trace.rs` |
| `probe.trace` | `X3DisplayProbeClassifier` | `tests/probe.rs` |

The goldens in `testdata/golden/epd` are generated, never edited by hand: `just oracle` builds
the C++ sources of [papyrix-reader][PapyriX] (next to this repository, or `PAPYRIX_CPP`) with the
programs in `tools/oracle` in a Linux container and rewrites them.

## Development

```sh
nix develop -c just check    # fmt, clippy -D warnings, tests
just oracle                  # regenerate the goldens (Docker)
```

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT)
at your option. It contains code derived from the PapyriX firmware (MIT, Copyright (c) 2026 Pavel
Liashkov); see [NOTICE](NOTICE).

[`embedded-hal`]: https://crates.io/crates/embedded-hal
[PapyriX]: https://github.com/bigbag/papyrix-reader
[Paperust]: https://github.com/paperust/paperust
