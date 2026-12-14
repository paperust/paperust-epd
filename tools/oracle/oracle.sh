#!/usr/bin/env bash
# Builds and runs the C++ oracles of paperust-epd from papyrix-reader. Runs in the oracle
# container: `just oracle <command>`.
#
#   oracle.sh epd-trace        regenerate testdata/golden/epd/*.trace from the C++ panel drivers
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
CPP="${PAPYRIX_CPP:-$ROOT/../papyrix-reader}"
BUILD="$ROOT/target/oracle"

[ -f "$CPP/platformio.ini" ] || { echo "papyrix-reader not found at $CPP (set PAPYRIX_CPP)" >&2; exit 1; }

case "${1:-}" in
  epd-trace)
    mkdir -p "$BUILD/epd" "$ROOT/testdata/golden/epd"
    g++ -std=c++20 -O1 -DTEST_BUILD -I"$CPP/lib/EInkDisplay/src" \
      "$ROOT/tools/oracle/epd_trace.cpp" "$CPP/lib/EInkDisplay/src/Uc8279X4ProDriver.cpp" \
      "$CPP/lib/EInkDisplay/src/Uc8179X4ProDriver.cpp" "$CPP/lib/EInkDisplay/src/Uc8279X3Driver.cpp" \
      -o "$BUILD/epd/epd_trace"
    "$BUILD/epd/epd_trace" > "$ROOT/testdata/golden/epd/uc8279_x4pro.trace"
    "$BUILD/epd/epd_trace" uc8179 > "$ROOT/testdata/golden/epd/uc8179_x4pro.trace"
    "$BUILD/epd/epd_trace" x3 > "$ROOT/testdata/golden/epd/uc8279_x3.trace"
    echo "uc8279_x3.trace: $(wc -l < "$ROOT/testdata/golden/epd/uc8279_x3.trace") lines"
    echo "uc8179_x4pro.trace: $(wc -l < "$ROOT/testdata/golden/epd/uc8179_x4pro.trace") lines"
    echo "uc8279_x4pro.trace: $(wc -l < "$ROOT/testdata/golden/epd/uc8279_x4pro.trace") lines"
    g++ -std=c++20 -O1 -DTEST_BUILD -I"$CPP/lib/EInkDisplay/include" \
      "$ROOT/tools/oracle/probe_trace.cpp" "$CPP/lib/EInkDisplay/src/X3DisplayProbeClassifier.cpp" -o "$BUILD/epd/probe_trace"
    "$BUILD/epd/probe_trace" > "$ROOT/testdata/golden/epd/probe.trace"
    # Display.cpp of the ESP32-C3 image (SSD1677 on X4, UC8253 on X3) on the mocks of the C++ tests.
    g++ -std=c++20 -O1 -DTEST_BUILD -DPAPYRIX_TARGET_XTEINK_C3=1 -DEINK_DISPLAY_SINGLE_BUFFER_MODE=1 \
      -I"$CPP/lib/EInkDisplay/include" -I"$CPP/lib/EInkDisplay/src" -I"$CPP/test/mocks" -I"$CPP/test/common" \
      -I"$CPP/lib/BoardSupport/include" -I"$CPP/lib/Logging/src" \
      "$ROOT/tools/oracle/display_trace.cpp" "$CPP/lib/EInkDisplay/src/Display.cpp" \
      "$CPP/lib/EInkDisplay/src/Uc8279X3Driver.cpp" "$CPP/lib/EInkDisplay/src/Uc8279SpiBus.cpp" \
      "$CPP/lib/BoardSupport/src/HardwareIdentity.cpp" "$CPP/lib/BoardSupport/src/BoardProfiles.cpp" \
      "$CPP/test/mocks/platform_stubs.cpp" -o "$BUILD/epd/display_trace"
    # The log of the C++ code goes to the same output.
    "$BUILD/epd/display_trace" | grep -v "^\[" > "$ROOT/testdata/golden/epd/ssd1677_x4.trace"
    "$BUILD/epd/display_trace" x3 | grep -v "^\[" > "$ROOT/testdata/golden/epd/uc8253_x3.trace"
    echo "ssd1677_x4.trace: $(wc -l < "$ROOT/testdata/golden/epd/ssd1677_x4.trace") lines"
    echo "uc8253_x3.trace: $(wc -l < "$ROOT/testdata/golden/epd/uc8253_x3.trace") lines"
    echo "probe.trace: $(wc -l < "$ROOT/testdata/golden/epd/probe.trace") lines"
    ;;
  *)
    sed -n '2,5p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    exit 2
    ;;
esac
