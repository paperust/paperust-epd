// Runs fixed scenarios through the C++ `Display` of the ESP32-C3 image (X4 with SSD1677, X3 with
// UC8253) on the test mocks and prints what reaches the panel: one line per chip-select window,
// RESET pulses, BUSY waits and delays. The Rust drivers must print the same
// (crates/paperust-epd/tests/display_trace.rs).
#include <Display.h>
#include <HardwareIdentity.h>
#include <SPI.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace {

using papyrix::hal::Display;

// Pins of both C3 profiles.
constexpr int kCs = 21, kDc = 4, kRst = 5, kBusy = 6;

struct Segment {
  bool data;
  std::vector<uint8_t> bytes;
};

bool dcHigh = true;
bool selected = false;
std::vector<Segment> window;
uint32_t delaysSeen = 0;
bool absorbDelays = false;
bool inWait = false;
int waitIndex = 0;
int waitReads = 0;
int failAt = 0;
bool failing = false;
// The next wait is `Uc8279SpiBus::waitReady`, which only a LOW line keeps waiting.
bool readyWait = false;
bool x3 = false;

std::string bytesText(const std::vector<uint8_t>& bytes) {
  char buffer[32];
  std::string text;
  if (bytes.size() > 64) {
    uint32_t hash = 2166136261u;
    for (const auto byte : bytes) hash = (hash ^ byte) * 16777619u;
    std::snprintf(buffer, sizeof buffer, " len=%zu fnv=%08x", bytes.size(), hash);
    return buffer;
  }
  for (const auto byte : bytes) {
    std::snprintf(buffer, sizeof buffer, " %02x", byte);
    text += buffer;
  }
  return text;
}

void endWait() {
  if (!inWait) return;
  inWait = false;
  // A timed-out wait sleeps once more after its last read.
  if (failing) delaysSeen = testDelayTotalMs();
  std::printf("wait -> %d\n", failing ? 0 : 1);
  absorbDelays = false;
}

// Delays since the last event, except those inside a wait or a reset.
void flushDelays() {
  const uint32_t total = testDelayTotalMs();
  if (total != delaysSeen && !absorbDelays && !inWait) std::printf("delay %u\n", total - delaysSeen);
  delaysSeen = total;
}

void event() {
  endWait();
  flushDelays();
}

void printWindow() {
  if (window.empty()) {
    std::printf("empty window\n");
    return;
  }
  if (window.size() == 1) {
    std::printf("%s%s\n", window[0].data ? "data" : "cmd", bytesText(window[0].bytes).c_str());
  } else if (window.size() == 2 && !window[0].data && window[0].bytes.size() == 1 && window[1].data) {
    std::printf("cmddata %02x:%s\n", window[0].bytes[0], bytesText(window[1].bytes).c_str());
  } else {
    std::printf("window");
    for (const auto& segment : window) std::printf(" %s%s", segment.data ? "D" : "C", bytesText(segment.bytes).c_str());
    std::printf("\n");
  }
}

void output(int pin, int value) {
  if (pin == kDc) {
    dcHigh = value == HIGH;
  } else if (pin == kCs) {
    if (value == LOW && !selected) {
      event();
      absorbDelays = false;
      selected = true;
      window.clear();
    } else if (value == HIGH && selected) {
      selected = false;
      printWindow();
      delaysSeen = testDelayTotalMs();
    }
  } else if (pin == kRst) {
    event();
    if (value == LOW) std::printf("reset\n");
    absorbDelays = true;
  }
}

void transfer(const uint8_t* bytes, size_t size) {
  if (!window.empty() && window.back().data == dcHigh) {
    window.back().bytes.insert(window.back().bytes.end(), bytes, bytes + size);
  } else {
    window.push_back({dcHigh, std::vector<uint8_t>(bytes, bytes + size)});
  }
}

int input(int pin) {
  if (pin != kBusy) return LOW;
  if (!inWait) {
    event();
    inWait = true;
    waitReads = 0;
    failing = ++waitIndex == failAt;
  }
  ++waitReads;
  // The delays between the reads belong to the wait.
  delaysSeen = testDelayTotalMs();
  if (readyWait) {
    // `Uc8279SpiBus::waitReady`: LOW is busy.
    return failing || waitReads <= 2 ? LOW : HIGH;
  }
  if (x3) {
    // UC8253: BUSY goes LOW for the operation, then HIGH again.
    if (failing) return HIGH;
    return waitReads <= 2 ? LOW : HIGH;
  }
  // SSD1677: HIGH is busy.
  return failing ? HIGH : LOW;
}

std::vector<uint8_t> frame(uint32_t seed, size_t size) {
  std::vector<uint8_t> data(size);
  uint32_t state = seed * 2654435761u + 1;
  for (auto& byte : data) {
    state = state * 1664525u + 1013904223u;
    byte = static_cast<uint8_t>(state >> 24);
  }
  return data;
}

void step(const char* name) {
  event();
  std::printf("# %s\n", name);
}

void result(const char* name, bool value) {
  event();
  std::printf("# %s -> %d\n", name, value ? 1 : 0);
}

void begin(Display& display, papyrix::board::BoardId board, papyrix::eink::DisplayController panel) {
  auto& identity = papyrix::board::HardwareIdentity::instance();
  identity.applyBoardSelection({board, papyrix::board::BoardSelectionSource::Override}, {});
  identity.setPanel(panel, papyrix::board::PanelSelectionSource::Probe);
  result("begin", display.begin() == Display::InitResult::Ok);
}

void reset(int fail, bool isX3) {
  waitIndex = 0;
  failAt = fail;
  failing = false;
  inWait = false;
  readyWait = false;
  absorbDelays = false;
  x3 = isX3;
  delaysSeen = testDelayTotalMs();
}

void scenarioX4(int fail) {
  std::printf("## x4 fail_at=%d\n", fail);
  reset(fail, false);
  static Display display;
  begin(display, papyrix::board::BoardId::X4, papyrix::eink::DisplayController::SSD1677);
  const size_t size = display.getBufferSize();
  const auto a = frame(21, size), b = frame(22, size), c = frame(23, size), lsb = frame(24, size),
             msb = frame(25, size);
  display.setFramebuffer(a.data());
  display.displayBuffer(Display::FAST_REFRESH, false);
  step("fast a (first)");
  display.setFramebuffer(b.data());
  display.displayBuffer(Display::FAST_REFRESH, false);
  step("fast b");
  display.setFramebuffer(c.data());
  display.displayBuffer(Display::HALF_REFRESH, true);
  step("half c off");
  display.setFramebuffer(a.data());
  display.displayBuffer(Display::FULL_REFRESH, false);
  step("full a");
  display.copyGrayscaleLsbBuffers(lsb.data());
  display.copyGrayscaleMsbBuffers(msb.data());
  display.displayGrayBuffer(false);
  step("gray");
  display.cleanupGrayscaleBuffers(a.data());
  step("gray cleanup");
  display.setFramebuffer(b.data());
  display.displayBuffer(Display::FAST_REFRESH, true);
  step("fast b off");
  display.copyGrayscaleLsbBuffers(lsb.data());
  display.copyGrayscaleMsbBuffers(msb.data());
  display.displayGrayBuffer(true);
  step("gray off");
  display.setFramebuffer(c.data());
  display.displayBuffer(Display::FAST_REFRESH, false);
  step("fast c after gray, no cleanup");
  display.displayWindow(80, 40, 160, 100, false);
  step("window");
  display.displayWindow(0, 200, 800, 48, true);
  step("window full width off");
  display.displayBufferDriveAll(false);
  step("drive all");
  display.displayBufferDriveAll(true);
  step("drive all off");
  display.displayBufferDriveAll(false);
  step("drive all after off");
  result("restore baseline", display.restoreMonochromeBaseline() == Display::BaselineRestoreResult::Ready);
  display.displayWindow(8, 8, 16, 8, false);
  step("window after restore");
  result("deep sleep", display.deepSleep());
  result("deep sleep again", display.deepSleep());
  display.setFramebuffer(a.data());
  display.displayBuffer(Display::FAST_REFRESH, false);
  step("fast a after sleep");
}

void scenarioX3(int fail) {
  std::printf("## x3 fail_at=%d\n", fail);
  reset(fail, true);
  static Display display;
  begin(display, papyrix::board::BoardId::X3, papyrix::eink::DisplayController::UC8253);
  const size_t size = display.getBufferSize();
  const auto a = frame(31, size), b = frame(32, size), c = frame(33, size), lsb = frame(34, size),
             msb = frame(35, size);
  display.setFramebuffer(a.data());
  display.displayBuffer(Display::FAST_REFRESH, false);
  step("fast a (first)");
  display.setFramebuffer(b.data());
  display.displayBuffer(Display::FAST_REFRESH, false);
  step("fast b");
  display.setFramebuffer(c.data());
  display.displayBuffer(Display::FAST_REFRESH, true);
  step("fast c off");
  display.setFramebuffer(a.data());
  display.displayBuffer(Display::FAST_REFRESH, false);
  step("fast a after off");
  display.setFramebuffer(b.data());
  display.displayBuffer(Display::HALF_REFRESH, true);
  step("half b off");
  display.setFramebuffer(c.data());
  display.displayBuffer(Display::FULL_REFRESH, false);
  step("full c");
  display.requestResync(2);
  display.setFramebuffer(a.data());
  display.displayBuffer(Display::FAST_REFRESH, false);
  step("fast a after resync 2");
  display.copyGrayscaleMsbBuffers(msb.data());
  display.displayGrayBuffer(false);
  step("gray without lsb");
  display.copyGrayscaleLsbBuffers(lsb.data());
  display.copyGrayscaleMsbBuffers(msb.data());
  display.displayGrayBuffer(true);
  step("gray off");
  display.cleanupGrayscaleBuffers(a.data());
  step("gray cleanup");
  display.setFramebuffer(b.data());
  display.displayBuffer(Display::FAST_REFRESH, false);
  step("fast b after gray");
  display.displayWindow(80, 40, 160, 100, false);
  step("window");
  display.displayBufferDriveAll(true);
  step("drive all off");
  readyWait = true;
  result("restore baseline", display.restoreMonochromeBaseline() == Display::BaselineRestoreResult::Ready);
  readyWait = false;
  display.setFramebuffer(c.data());
  display.displayBuffer(Display::FAST_REFRESH, false);
  step("fast c after restore");
  result("deep sleep", display.deepSleep());
  result("deep sleep again", display.deepSleep());
  display.setFramebuffer(a.data());
  display.displayBuffer(Display::FAST_REFRESH, false);
  step("fast a after sleep");
}

}  // namespace

int main(int argc, char** argv) {
  testSetManualMillis(0);
  testSetDigitalReadHook(input);
  testSetDigitalWriteHook(output);
  testSetSpiWriteHook(transfer);
  const bool isX3 = argc == 2 && std::strcmp(argv[1], "x3") == 0;
  for (int fail = 0; fail <= 40; ++fail) {
    if (isX3) {
      scenarioX3(fail);
    } else {
      scenarioX4(fail);
    }
  }
  return 0;
}
