"""Run the production BMI323 SPI driver against a register-level fake (requires g++)."""
from pathlib import Path
import subprocess
import tempfile

source = (Path(__file__).resolve().parents[1] / "src/firmware_main.cpp").read_text(encoding="utf-8")
driver = source.split("/* BMI323 primary 4-wire SPI;", 1)[1].split("\n#else", 1)[0]
driver = "/* BMI323 primary 4-wire SPI;" + driver
stub = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstddef>
using std::size_t;
#define M_PI 3.14159265358979323846
#define VSPI 0
#define MSBFIRST 1
#define SPI_MODE0 0
#define IMU_SPI_CS 33
#define IMU_SPI_HZ 1000000UL
#define LOW 0
#define HIGH 1
static uint16_t regs[128];
static uint32_t clock_ms;
static bool selected;
static int phase, address, transactions;
static bool reading;
uint32_t millis() { return clock_ms; }
void delay(unsigned ms) { clock_ms += ms; }
void digitalWrite(int pin, int value) {
  assert(pin == 33);
  selected = value == LOW;
  if (selected) phase = 0;
}
struct SPISettings {
  SPISettings(int hz, int order, int mode) { assert(hz == 1000000 && order == MSBFIRST && mode == SPI_MODE0); }
};
struct SPIClass {
  SPIClass(int) {}
  void beginTransaction(const SPISettings&) { assert(!selected); ++transactions; }
  void endTransaction() { assert(!selected); }
  uint8_t transfer(uint8_t value) {
    assert(selected);
    if (phase++ == 0) { address = value & 0x7f; reading = value & 0x80; return 0; }
    if (reading) {
      if (phase == 2) return 0; // BMI323 read dummy byte
      const uint16_t word = regs[address];
      return phase == 3 ? (uint8_t)word : (uint8_t)(word >> 8);
    }
    if (phase == 2) { regs[address] = value; return 0; }
    regs[address] |= (uint16_t)value << 8;
    return 0;
  }
};
'''
tests = r'''
int main() {
  regs[0] = 0; assert(!gyroInit());
  regs[0] = 0xffff; assert(!gyroInit());
  regs[0] = 0x0043; assert(gyroInit());
  assert(clock_ms == 22 && gyroConfigOK() && regs[0x21] == 0x7098);
  assert(std::isnan(readGyroZ_safe())); assert(g_gyro_fail_count == 1);
  regs[2] = 0x40; regs[8] = 4660;
  const float expected = 4660 / 131.072f * M_PI / 180.0f;
  assert(std::fabs(readGyroZ_safe() - expected) < 1e-6f);
  for (int i = 0; i < 30; ++i) assert(std::fabs(readGyroZ_safe() - expected) < 1e-6f);
  assert(g_gyro_fail_count == 0);
  regs[8] = 0x8000; assert(std::isnan(readGyroZ_safe()));
  for (int i = 0; i < 300; ++i) assert(std::isnan(readGyroZ_safe()));
  assert(g_gyro_fail_count == 255);
  regs[8] = 100; regs[1] = 0x40; assert(std::isnan(readGyroZ_safe())); // config fault
  assert(!selected && transactions > 0);
}
'''
with tempfile.TemporaryDirectory(prefix="ultra-bmi323-") as tmp:
    root = Path(tmp)
    (root / "SPI.h").write_text("// fake SPI is defined by the harness\n")
    (root / "test.cpp").write_text(stub + driver + tests)
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-I", str(root), str(root / "test.cpp"), "-o", str(root / "test.exe")], check=True)
    subprocess.run([str(root / "test.exe")], check=True)
print("BMI323 SPI checks passed: ID, reset/dummy-read sequence, config, readiness, invalid samples, scale, repeated samples, and failure saturation.")
