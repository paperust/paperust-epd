// Runs generated panel responses through the C++ display probe and prints the transport calls,
// the verdict and the X4 Pro panel variant. The Rust probe must print the same
// (crates/paperust-epd/tests/probe.rs).
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "X3DisplayProbe.h"

using namespace papyrix::eink;

namespace {

uint32_t state = 12345;
uint32_t next() {
  state = state * 1664525u + 1013904223u;
  return state >> 8;
}

const uint8_t FLAGS[] = {0x00, 0xFF, 0x13, 0x12, 0x01, 0x80};
const uint8_t VERSIONS[][5] = {
    {0xFF, 0xFF, 0xFF, 0xFF, 0xFF}, {0x00, 0x00, 0x00, 0x00, 0x00}, {0x00, 0x0F, 0x68, 0x00, 0x00},
    {0x00, 0x0F, 0x02, 0x00, 0x00}, {0x00, 0x0F, 0x01, 0x00, 0x00}, {0x00, 0x0F, 0x69, 0x00, 0x00},
    {0x00, 0x0F, 0x66, 0x00, 0x00}, {0xFF, 0xFF, 0x68, 0xFF, 0xFF}, {0x12, 0x34, 0x56, 0x78, 0x9A},
};

void fillMtp(uint8_t* mtp, uint32_t kind) {
  switch (kind % 5) {
    case 0: memset(mtp, 0xFF, X3_DISPLAY_MTP_SIZE); break;
    case 1: memset(mtp, 0x00, X3_DISPLAY_MTP_SIZE); break;
    case 2: memset(mtp, 0x11, X3_DISPLAY_MTP_SIZE); mtp[0] = 0xA5; break;
    case 3: for (size_t i = 0; i < X3_DISPLAY_MTP_SIZE; i++) mtp[i] = static_cast<uint8_t>(i * 7 + 3); break;
    default: for (size_t i = 0; i < X3_DISPLAY_MTP_SIZE; i++) mtp[i] = static_cast<uint8_t>(i * 5 + 1); break;
  }
}

class ScriptedTransport : public X3DisplayProbeTransport {
 public:
  X3DisplayProbeSample passes[3];
  uint8_t mtps[2][X3_DISPLAY_MTP_SIZE];
  bool mtpOk = true;
  int pass = 0;
  int mtp = 0;

  void readPass(uint8_t resetLowMs, X3DisplayProbeSample& sample) override {
    std::printf(" pass(%u)", resetLowMs);
    sample = passes[pass < 2 ? pass : 2];
    ++pass;
  }
  bool readMtp(uint8_t* output, size_t size) override {
    std::printf(" mtp");
    if (!mtpOk) return false;
    memcpy(output, mtps[mtp < 1 ? mtp : 1], size);
    ++mtp;
    return true;
  }
  void pause(uint16_t milliseconds) override { std::printf(" pause(%u)", milliseconds); }
  void releasePins() override { std::printf(" release"); }
};

}  // namespace

int main() {
  for (int index = 0; index < 4000; ++index) {
    ScriptedTransport transport;
    for (auto& sample : transport.passes) {
      sample.flg = FLAGS[next() % 6];
      memcpy(sample.ver, VERSIONS[next() % 9], 5);
    }
    // Most real panels answer every pass the same way.
    if (next() % 3 != 0) transport.passes[1] = transport.passes[2] = transport.passes[0];
    const uint32_t kind = next();
    fillMtp(transport.mtps[0], kind);
    fillMtp(transport.mtps[1], next() % 4 == 0 ? next() : kind);
    transport.mtpOk = next() % 16 != 0;

    std::printf("%d:", index);
    const X3DisplayProbeReport report = runX3DisplayProbe(transport);
    std::printf(" -> verdict=%d x4pro=%d lut=%02x mtp_valid=%d repeat=%d\n", static_cast<int>(report.verdict),
                static_cast<int>(classifyX4ProPanel(report)), report.pass2.ver[2], report.mtpValid ? 1 : 0,
                report.mtpRepeatable ? 1 : 0);
  }
  return 0;
}
