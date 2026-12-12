// Runs fixed scenarios through the C++ panel drivers (UC8279 X4 Pro, UC8179 X4 Pro, UC8279 X3)
// with a recording bus and prints the bus traffic. The Rust drivers must produce the same traces
// (crates/paperust-epd/tests/trace.rs).
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <string>
#include <vector>

#include "Uc8179X4ProDriver.h"
#include "Uc8279X3Driver.h"
#include "Uc8279X4ProDriver.h"

using namespace papyrix::eink;

namespace {

class TraceBus : public Uc8279Bus {
 public:
  explicit TraceBus(int failAt) : failAt_(failAt) {}
  void reset(uint16_t extraSettleMs) override { std::printf("reset %u\n", extraSettleMs); }
  void command(uint8_t command) override { std::printf("cmd %02x\n", command); }
  void data(uint8_t value) override { std::printf("data %02x\n", value); }
  void data(const uint8_t* values, size_t size) override {
    std::printf("data");
    for (size_t i = 0; i < size; ++i) std::printf(" %02x", values[i]);
    std::printf("\n");
  }
  void commandData(uint8_t command, const uint8_t* values, size_t size) override {
    std::printf("cmddata %02x:", command);
    for (size_t i = 0; i < size; ++i) std::printf(" %02x", values[i]);
    std::printf("\n");
  }
  void beginData(uint8_t command) override {
    streamCommand_ = command;
    streamLength_ = 0;
    streamHash_ = 2166136261u;
  }
  void write(const uint8_t* values, size_t size) override {
    for (size_t i = 0; i < size; ++i) streamHash_ = (streamHash_ ^ values[i]) * 16777619u;
    streamLength_ += size;
  }
  void endData() override {
    std::printf("stream %02x len=%zu fnv=%08x\n", streamCommand_, streamLength_, streamHash_);
  }
  bool waitBusy(const char* operation, bool requireAssertion) override {
    const bool ok = next();
    std::printf("waitbusy %s req=%d -> %d\n", operation, requireAssertion ? 1 : 0, ok ? 1 : 0);
    return ok;
  }
  bool waitReady(const char* operation) override {
    const bool ok = next();
    std::printf("waitready %s -> %d\n", operation, ok ? 1 : 0);
    return ok;
  }

 private:
  bool next() { return ++waits_ != failAt_; }
  int failAt_;
  int waits_ = 0;
  uint8_t streamCommand_ = 0;
  size_t streamLength_ = 0;
  uint32_t streamHash_ = 0;
};

std::vector<uint8_t> frame(uint32_t seed) {
  std::vector<uint8_t> data(Uc8279X4ProDriver::BUFFER_SIZE);
  uint32_t state = seed * 2654435761u + 1;
  for (auto& byte : data) {
    state = state * 1664525u + 1013904223u;
    byte = static_cast<uint8_t>(state >> 24);
  }
  return data;
}

void step(const char* name, bool result) { std::printf("# %s -> %d\n", name, result ? 1 : 0); }

template <typename Driver, typename Mode>
void steps(Driver& driver, TraceBus& bus) {
  const auto a = frame(1), b = frame(2), c = frame(3), lsb = frame(4), msb = frame(5);
  step("display a fast (first)", driver.display(bus, a.data(), Mode::Fast, false));
  step("display b fast", driver.display(bus, b.data(), Mode::Fast, false));
  step("display c half off", driver.display(bus, c.data(), Mode::Half, true));
  step("display a full", driver.display(bus, a.data(), Mode::Full, false));
  step("gray msb before lsb", driver.copyGrayscaleMsb(bus, msb.data()));
  step("gray lsb", driver.copyGrayscaleLsb(bus, lsb.data()));
  step("gray msb", driver.copyGrayscaleMsb(bus, msb.data()));
  step("gray display", driver.displayGray(bus, false));
  step("gray cleanup", driver.cleanupGrayscale(bus, a.data()));
  step("display b fast after gray", driver.display(bus, b.data(), Mode::Fast, true));
  driver.requestResync();
  step("display c fast after resync", driver.display(bus, c.data(), Mode::Fast, false));
  step("gray lsb 2", driver.copyGrayscaleLsb(bus, lsb.data()));
  step("gray cleanup without display", driver.cleanupGrayscale(bus, c.data()));
  step("display a fast", driver.display(bus, a.data(), Mode::Fast, false));
  step("deep sleep", driver.deepSleep(bus));
  step("display b fast after sleep", driver.display(bus, b.data(), Mode::Fast, false));
}

void scenario(const char* title, uint8_t lutVersion, bool programPll, int failAt) {
  std::printf("## %s lut=%02x pll=%d fail_at=%d\n", title, lutVersion, programPll ? 1 : 0, failAt);
  Uc8279X4ProDriver driver;
  TraceBus bus(failAt);
  step("begin", driver.begin(bus, lutVersion, programPll));
  std::printf("# grayscale %d\n", driver.supportsGrayscale() ? 1 : 0);
  steps<Uc8279X4ProDriver, Uc8279X4RefreshMode>(driver, bus);
}

// The order of ReaderState::renderPage with text anti-aliasing: the black-and-white frame (a page
// with pictures in two fast steps, the pictures blanked first), the two grayscale planes, the
// grayscale refresh, and the black-and-white frame again as the new baseline. The renderer
// ignores the results, so every step runs. Mirrors paperust_epd::gray::show_gray_frame.
template <typename Driver, typename Mode>
bool grayFrame(Driver& driver, TraceBus& bus, const std::vector<uint8_t>& bw, const std::vector<uint8_t>* blanked,
               const std::vector<uint8_t>& lsb, const std::vector<uint8_t>& msb, Mode mode, bool turnOff) {
  bool ok;
  if (blanked) {
    const bool first = driver.display(bus, blanked->data(), Mode::Fast, turnOff);
    ok = driver.display(bus, bw.data(), Mode::Fast, turnOff) && first;
  } else {
    ok = driver.display(bus, bw.data(), mode, turnOff);
  }
  ok &= driver.copyGrayscaleLsb(bus, lsb.data());
  ok &= driver.copyGrayscaleMsb(bus, msb.data());
  ok &= driver.displayGray(bus, turnOff);
  ok &= driver.cleanupGrayscale(bus, bw.data());
  return ok;
}

void readerGrayScenario(int failAt) {
  std::printf("## reader-gray fail_at=%d\n", failAt);
  Uc8279X4ProDriver driver;
  TraceBus bus(failAt);
  step("begin", driver.begin(bus, 0x68, true));
  const auto page1 = frame(6), page2 = frame(7), blanked = frame(8), lsb = frame(9), msb = frame(10);
  using Mode = Uc8279X4RefreshMode;
  step("text page half", grayFrame(driver, bus, page1, nullptr, lsb, msb, Mode::Half, true));
  step("text page fast", grayFrame(driver, bus, page2, nullptr, msb, lsb, Mode::Fast, true));
  step("picture page", grayFrame(driver, bus, page1, &blanked, lsb, msb, Mode::Fast, true));
  step("text page fast, panel on", grayFrame(driver, bus, page2, nullptr, lsb, msb, Mode::Fast, false));
  step("plain page fast", driver.display(bus, page1.data(), Mode::Fast, true));
}

void scenario8179(int failAt) {
  std::printf("## uc8179 fail_at=%d\n", failAt);
  Uc8179X4ProDriver driver;
  TraceBus bus(failAt);
  step("begin", driver.begin(bus));
  steps<Uc8179X4ProDriver, Uc8179RefreshMode>(driver, bus);
}

// The X3 driver: its grayscale calls return nothing, so those steps print no result. Mirrors
// scenario_x3 in crates/paperust-epd/tests/trace.rs.
void scenarioX3(int failAt) {
  std::printf("## x3 fail_at=%d\n", failAt);
  Uc8279X3Driver driver;
  TraceBus bus(failAt);
  using Mode = Uc8279RefreshMode;
  // A frame of the X3 size: the X4 frame of the seed repeated, mixed with the offset.
  const auto x3Frame = [](uint32_t seed) {
    const auto source = frame(seed);
    std::vector<uint8_t> plane(Uc8279X3Driver::BUFFER_SIZE);
    for (size_t i = 0; i < plane.size(); ++i) plane[i] = source[i % source.size()] ^ static_cast<uint8_t>(i >> 8);
    return plane;
  };
  const auto a = x3Frame(11), b = x3Frame(12), c = x3Frame(13), lsb = x3Frame(14), msb = x3Frame(15);
  const auto call = [](const char* name) { std::printf("# %s\n", name); };
  driver.begin(bus);
  call("begin");
  step("display a fast (first)", driver.display(bus, a.data(), Mode::Fast, false));
  step("display b fast (second)", driver.display(bus, b.data(), Mode::Fast, false));
  step("display c fast", driver.display(bus, c.data(), Mode::Fast, false));
  driver.setBackgroundHint(true);
  step("display a fast dark", driver.display(bus, a.data(), Mode::Fast, true));
  step("display b half dark", driver.display(bus, b.data(), Mode::Half, false));
  driver.setBackgroundHint(false);
  driver.copyGrayscaleMsb(bus, msb.data());
  call("gray msb before lsb");
  driver.displayGray(bus, false);
  call("gray display without planes");
  driver.copyGrayscaleLsb(bus, lsb.data());
  call("gray lsb");
  driver.copyGrayscaleMsb(bus, msb.data());
  call("gray msb");
  driver.displayGray(bus, false);
  call("gray display");
  driver.grayscaleRevert(bus);
  call("gray revert");
  driver.grayscaleRevert(bus);
  call("gray revert again");
  driver.copyGrayscaleLsb(bus, lsb.data());
  driver.copyGrayscaleMsb(bus, msb.data());
  driver.displayGray(bus, true);
  call("gray display off");
  driver.cleanupGrayscale(bus, c.data());
  call("gray cleanup");
  step("display a fast after gray", driver.display(bus, a.data(), Mode::Fast, false));
  driver.requestResync();
  step("display b fast after resync", driver.display(bus, b.data(), Mode::Fast, true));
  step("display c full", driver.display(bus, c.data(), Mode::Full, false));
  step("deep sleep", driver.deepSleep(bus));
  step("deep sleep again", driver.deepSleep(bus));
  step("display a fast after sleep", driver.display(bus, a.data(), Mode::Fast, false));
}

}  // namespace

int main(int argc, char** argv) {
  if (argc == 2 && std::strcmp(argv[1], "x3") == 0) {
    for (int failAt = 0; failAt <= 24; ++failAt) scenarioX3(failAt);
    return 0;
  }
  if (argc == 2 && std::strcmp(argv[1], "uc8179") == 0) {
    for (int failAt = 0; failAt <= 24; ++failAt) scenario8179(failAt);
    return 0;
  }
  scenario("pro-68", 0x68, true, 0);
  scenario("pro-02", 0x02, true, 0);
  scenario("no-gray", 0x01, false, 0);
  for (int failAt = 1; failAt <= 24; ++failAt) scenario("fault", 0x68, true, failAt);
  for (int failAt = 0; failAt <= 43; ++failAt) readerGrayScenario(failAt);
  return 0;
}
