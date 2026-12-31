/* firmware_main.cpp — ESP32 firmware entry (PlatformIO `esp32dev` env).
 *
 * Drives the portable Ultrasonic-SLAM core through the C API (ultra_api.h):
 *   ultra_config_default() -> tweak -> ultra_begin(cfg, hal) -> ultra_update() @ 50 ms.
 *
 * HAL is implemented for the real car (wiring per updated_esp_32_car_tester_final_pinmap.md):
 *   - 5 HC-SR04 ranged round-robin (one ping/tick, non-blocking budget; docs/09 §8)
 *   - Selectable MPU6050/I2C or BMI323/SPI gyro-Z integrated yaw with boot bias calibration (REP-103 CCW+)
 *   - 2 LM393 single-channel encoders -> SIGNED odom (direction from last drive command)
 *   - 2× L298N differential-drive mixer (ENA+ENB merged per side)
 *
 * >>> CALIBRATE the constants marked `CAL:` below on the real car (docs/16). <<<
 * Target: 38-pin classic ESP32. See docs/09 §4-5 (HAL contract) and docs/16 (calibration).
 *
 * ── Compile-time feature switches ──────────────────────────────────────────────────
 * Big/optional features are wrapped in macros so they can be removed to save flash/RAM.
 * Override any of these from platformio.ini, e.g.  build_flags = -D ULTRA_ENABLE_WIFI=0.
 *   ULTRA_ENABLE_WIFI : WiFi SoftAP + web console for WIRELESS calibration (this file §WEB).
 * (The mapper sub-features — corner-align, wall-snap, slip FF, explore — are RUNTIME flags in
 *  ultra_config_t, so they switch without a recompile and need no macro; see ultra_config.h.)
 */
#ifndef ULTRA_ENABLE_WIFI
#define ULTRA_ENABLE_WIFI 1
#endif

#include "ultra_api.h"
#include "ultra_types.h"
#include <Arduino.h>
#include <Wire.h>
#include <esp_system.h>
#include "driver/gpio.h"
#include <Adafruit_PWMServoDriver.h> /* PCA9685 16-ch I2C PWM expander (docs/20) */
#include "driver/rtc_io.h"          /* rtc_gpio_deinit() — releases GPIO32 (SPEED_RIGHT / XTAL_32K_P)
                                     * from RTC oscillator control so it works as encoder ISR input. */
#include <Preferences.h>            /* ESP32 NVS: persist motor curves across reboots (docs/20 Phase 3) */
#if ULTRA_ENABLE_WIFI
#include <ArduinoJson.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Update.h>
#include <LittleFS.h>
#include <WiFi.h>

// ============================================================================
// SERIAL DEBUGGING MACROS
// ============================================================================
#define ENABLE_SERIAL_DEBUG 0

#if ENABLE_SERIAL_DEBUG
  #define DEBUG_PRINT(...)    Serial.print(__VA_ARGS__)
  #define DEBUG_PRINTLN(...)  Serial.println(__VA_ARGS__)
  #define DEBUG_PRINTF(...)   Serial.printf(__VA_ARGS__)
#else
  #define DEBUG_PRINT(...)
  #define DEBUG_PRINTLN(...)
  #define DEBUG_PRINTF(...)
#endif
#endif

/* ───────────────────────────── pin map (tester wiring) ───────────────────────────── */
/* Ultrasonic sensor pins indexed by ultra_sensor_id_t:
 * FRONT(0), FRONT_LEFT+45°(1), FRONT_RIGHT-45°(2), LEFT+90°(3), RIGHT-90°(4).
 * All TRIG pins are direct ESP32 GPIO — they generate a 10 µs one-shot pulse via
 * delayMicroseconds() which cannot be replicated through the PCA9685 I2C path
 * (~200 µs minimum per I2C transaction vs. 10 µs required).
 * FRONT_RIGHT TRIG is now on GPIO16 (freed from L1_IN3 which moved to PCA9685 CH2). */
static const int US_TRIG[US_COUNT] = {4, 5, 16, 17, 18}; /* [2]=GPIO16: FR sensor RESTORED */
static const int US_ECHO[US_COUNT] = {36, 39, 34, 35, 27}; /* [4] changed from 2 to 27 to avoid strapping pin conflict */

/* 0: MPU6050 software I2C (default); 1: BMI323 hardware SPI.
 * Override with -D USE_SPI_GYRO=1. Pins are reserved in BOTH builds.
 * GPIO25 remains the left encoder; the old SPI CS=25 was a conflict. */
#ifndef USE_SPI_GYRO
#define USE_SPI_GYRO 0
#endif
#if USE_SPI_GYRO != 0 && USE_SPI_GYRO != 1
#error "USE_SPI_GYRO must be 0 (MPU6050 I2C) or 1 (BMI323 SPI)"
#endif
/* 0: legacy Z-axis only (gz); 1: 3-axis tilt-compensated yaw (dot(gyro, up_unit)).
 * Override with -D USE_TILT_COMP_GYRO=0 at build time (or toggle g_tilt_comp_enabled)
 * to revert to the legacy Z-axis-only implementation. */
#ifndef USE_TILT_COMP_GYRO
#define USE_TILT_COMP_GYRO 1
#endif
#if USE_TILT_COMP_GYRO != 0 && USE_TILT_COMP_GYRO != 1
#error "USE_TILT_COMP_GYRO must be 0 (legacy Z-only) or 1 (3-axis tilt-compensated)"
#endif
#define IMU_SPI_SCLK 21
#define IMU_SPI_MOSI 22
#define IMU_SPI_MISO 26
#define IMU_SPI_CS   33
#ifndef IMU_SPI_HZ
#define IMU_SPI_HZ   1000000UL /* Override with -D IMU_SPI_HZ=500000 for long/noisy wiring. */
#endif
#define MPU_SDA 22
#define MPU_SCL 21

/* Secondary I2C bus - exclusively for the noisy PCA9685 motor expander. */
#define PCA_SDA 19
#define PCA_SCL 23

/* ── PCA9685 I2C PWM expander (docs/20) ─────────────────────────────────────────────
 * Controls dual 7Semi Vikram DRV8871 motor drivers (replaces legacy L298N).
 * DRV8871 uses 2 pins per motor (IN1 and IN2) for both direction and PWM speed control:
 *   - Stopped / Coast: IN1 = 0,   IN2 = 0
 *   - Forward:         IN1 = PWM, IN2 = 0
 *   - Reverse:         IN1 = 0,   IN2 = PWM
 *   - Brake:           IN1 = 4095, IN2 = 4095
 * No separate ENA/ENB enable pins are used by DRV8871 (legacy ENA pins kept at 0). */
#define PCA_ADDR   0x40   /* default address; change if A0–A5 pads are soldered */
#define PCA_FREQ   1000   /* PWM output frequency in Hz */

/* DRV8871 #1 — LEFT side motor pair */
#define PCA_L1_IN1   1    /* Left-Front  motor IN1 (PWM for FWD) */
#define PCA_L1_IN2   0    /* Left-Front  motor IN2 (PWM for REV) */
#define PCA_L1_IN3   2    /* Left-Rear   motor IN1 (PWM for FWD) */
#define PCA_L1_IN4   3    /* Left-Rear   motor IN2 (PWM for REV) */
#define PCA_L1_ENA   8    /* Legacy L298N ENA channel (silenced to 0) */
#define PCA_L1_ENB   9    /* Legacy L298N ENB channel (silenced to 0) */

/* DRV8871 #2 — RIGHT side motor pair */
#define PCA_L2_IN1   4    /* Right-Rear motor IN1 (physically wired to rear) */
#define PCA_L2_IN2   5    /* Right-Rear motor IN2 */
#define PCA_L2_IN3   7    /* Right-Front  motor IN1 (physically wired to front) */
#define PCA_L2_IN4   6    /* Right-Front  motor IN2 */
#define PCA_L2_ENA  10    /* Legacy L298N ENA channel (silenced to 0) */
#define PCA_L2_ENB  11    /* Legacy L298N ENB channel (silenced to 0) */

/* PCA9685 runs on pure software bit-bang I2C over (PCA_SDA, PCA_SCL) — no Wire1/HW I2C FSM. */

/* Encoder pins — direct ESP32 GPIO (hardware ISR required; PCA9685 is output-only). */
#define SPEED_LEFT  25    /* Left  encoder ISR - GPIO25 */
#define SPEED_RIGHT 32    /* Right encoder ISR - GPIO32 (physically disconnected when ENC_SINGLE_SIDE=1) */

/* Single-encoder mode: right encoder is physically disconnected on this car.
 * Enabling SPEED_RIGHT with INPUT_PULLUP lets motor PWM EMI trigger phantom ticks on
 * the floating GPIO32 pin, inflating odom 4x and cutting MOVE_DOWN/FIND_SPACE short.
 * Override with -D ENC_SINGLE_SIDE=0 only if a right encoder is physically wired. */
#ifndef ENC_SINGLE_SIDE
#define ENC_SINGLE_SIDE 1
#endif

/* ── CAL: calibration constants — MEASURE on the real car (docs/16 §3) ───────────────── */
#define ENC_METRES_PER_TICK 0.0168299f /* CAL: wheel travel per left-encoder tick. */
#define MOTOR_VMAX_MPS 2.50f      /* CAL: car speed at full PWM (255). */
#define MOTOR_MIN_PWM 200          /* CAL: smallest PWM that actually moves the car. */
#define GYRO_Z_SIGN (+1.0f)       /* CAL: +1 if CCW gyro reads positive; -1 if gyro Z-axis points
                                   * down (CW produces positive raw rate). Flip if turns map
                                   * backwards. REP-103 convention: CCW positive.
                                   * Mount the selected IMU with Z-axis pointing UP so CCW = positive raw
                                   * rate → sign = +1. */
#define WHEEL_BASE_M 0.16f        /* track width for the differential mixer. */

#if ULTRA_ENABLE_WIFI
#define AP_SSID "UltraSLAM"     /* the car's WiFi hotspot name */
#define AP_PASS "ultraslam"     /* >= 8 chars; change before real use */
#endif

/* ───────────────────────────── encoder ISRs (count up) ───────────────────────────── */
/* Fix (2026-07-17): LM393 optical comparators have no hysteresis; slow rotation and
 * WiFi power-rail noise cause contact bounce → 30-50 counts per real slot instead of 10,
 * and 100s of phantom counts per second when the wheel is near a slot edge.
 * A 2 ms debounce gate rejects any FALLING edge arriving within 2000 µs of the last
 * accepted edge. At max speed (slot interval ~14 ms) and slowest turn (slot interval
 * ~255 ms), legitimate edges are always ≥14 ms apart — 7× above the gate. */
#define ENC_DEBOUNCE_US 28000UL /* 28 ms — suppresses motor-EMI & comparator bounce on encoder lines.
                                  * Max accepted rate ≈ 35.7 ticks/s (~0.60 m/s at 14 ticks/rev,
                                  * ~0.39 m/s at 20 ticks/rev); car cruises at ~0.15–0.25 m/s (44–112 ms/tick).
                                  * Hardware fix: also add 100nF cap across each encoder OUT/GND. */
static volatile uint32_t g_right_pulses = 0;
#if !ENC_SINGLE_SIDE
static volatile uint32_t g_right_last_us = 0;  /* must be volatile: read+write in ISR */
static void IRAM_ATTR rightSpeedISR() {
  const uint32_t now = micros();
  if (now - g_right_last_us > ENC_DEBOUNCE_US) {
    g_right_pulses++;
    g_right_last_us = now;
  }
}
#endif
/* Left encoder — always active (GPIO25, restored by PCA9685 migration). */
static volatile uint32_t g_left_pulses = 0;
static volatile uint32_t g_left_last_us = 0;
static void IRAM_ATTR leftSpeedISR() {
  const uint32_t now = micros();
  if (now - g_left_last_us > ENC_DEBOUNCE_US) {
    g_left_pulses++;
    g_left_last_us = now;
  }
}

/* Forward declarations needed by echoISR<> template and readGyroZ_safe (defined below). */
static float g_range_cache_m[US_COUNT]; /* written by ISR, read by HAL */
static bool  g_imu_ok = false;          /* set by gyroInit(); read by readGyroZ_safe */

/* ── Fix 2: Interrupt-Driven HC-SR04 Ranging ────────────────────────────────────────
 * Previously serviceRanging() called blocking pulseIn() (timeout=15ms per sensor).
 * With 5 sensors in round-robin, the worst case was 5 × 15ms = 75ms of dead time per
 * sweep — the primary cause of DT_OVERRUN events in the log.
 *
 * Replacement: each ECHO pin has a CHANGE ISR. When ECHO rises, we record the start
 * timestamp. When it falls, we compute the pulse width and convert to metres.
 * serviceRanging() now only fires the TRIG pulse for the current sensor and advances
 * the index — it returns in < 20µs.  The FSM's 50ms tick now has ~49ms of clean CPU.
 *
 * Timeout guard: if ECHO does not fall within US_ECHO_TIMEOUT_US after rising,
 * the next serviceRanging() call (50ms later) will detect the stale timestamp and
 * force-write ULTRA_RANGE_OPEN_M, preventing a permanently stuck reading.
 *
 * Thread safety: echo ISRs run in interrupt context; only the volatile arrays are
 * shared with loop().  g_range_cache_m[] is written in the ISR and read in the HAL
 * callback.  Because float writes on ESP32 (Xtensa LX6) are not guaranteed atomic
 * when the value crosses a 4-byte boundary, we protect with a portDISABLE_INTERRUPTS
 * guard on the cache write — the window is < 10 cycles. */

#define US_ECHO_TIMEOUT_US   25000UL  /* 25ms → ~4m max range (we clip at OPEN anyway) */

static volatile uint32_t g_echo_rise_us[US_COUNT]   = {}; /* micros() at ECHO rising edge  */
static volatile uint32_t g_echo_dur_us[US_COUNT]    = {}; /* pulse width (us) captured by ISR */
static volatile bool     g_echo_pending[US_COUNT]   = {}; /* true while pulse is in-flight  */
static volatile bool     g_echo_ready[US_COUNT]     = {}; /* true when dur_us awaits Core 1 conversion */
static volatile bool     g_echo_short_pulse[US_COUNT] = {}; /* true if 60..150us contact echo seen */

static volatile int g_active_sensor = -1; /* Only listen to the sensor we just triggered */

/* One ISR template — captures CHANGE edges for sensor index `idx`.
 * STRICTLY INTEGER-ONLY: ESP32 FreeRTOS ISRs do not save/restore hardware FPU
 * registers (f0..f15, b0); any float math here corrupts loop() yaw/odom/FSM state. */
template<int IDX>
static void IRAM_ATTR echoISR() {
  /* FATAL FLAW FIX: The HC-SR04 ECHO wires act as antennas for motor EMI during turns.
   * If we don't gate this, all 5 sensors process thousands of fake interrupts per second,
   * starving Core 1 and triggering the watchdog. */
  if (IDX != g_active_sensor) return;

  const uint32_t now = micros();
  if (gpio_get_level((gpio_num_t)US_ECHO[IDX])) {
    /* Rising edge — start timing */
    g_echo_rise_us[IDX]  = now;
    g_echo_pending[IDX]  = true;
  } else if (g_echo_pending[IDX]) {
    /* Falling edge — always clear g_echo_pending so short EMI spikes never poison later edges */
    g_echo_pending[IDX] = false;
    const uint32_t dur = now - g_echo_rise_us[IDX];

    if (dur > 150UL) {
      g_echo_short_pulse[IDX] = false;
      g_active_sensor         = -1; /* Done listening, close the gate until next TRIG */
      g_echo_dur_us[IDX]      = dur;
      g_echo_ready[IDX]       = true;
    } else if (dur >= 60UL) {
      /* Record possible <=2.5cm bumper-contact pulse without closing the gate early */
      g_echo_short_pulse[IDX] = true;
    }
  }
}

/* Concrete ISR instances — one per sensor (templates resolved at compile time). */
static void IRAM_ATTR echoISR0() { echoISR<0>(); }
static void IRAM_ATTR echoISR1() { echoISR<1>(); }
static void IRAM_ATTR echoISR2() { echoISR<2>(); }
static void IRAM_ATTR echoISR3() { echoISR<3>(); }
static void IRAM_ATTR echoISR4() { echoISR<4>(); }
static void (* const g_echoISRs[US_COUNT])() = {
  echoISR0, echoISR1, echoISR2, echoISR3, echoISR4
};


#define MPU6500_PWR_MGMT_1   0x6B
#define MPU6500_CONFIG       0x1A
#define MPU6500_GYRO_CONFIG  0x1B
#define MPU6500_ACCEL_XOUT_H 0x3B
#define MPU6500_ACCEL_YOUT_H 0x3D
#define MPU6500_ACCEL_ZOUT_H 0x3F
#define MPU6500_GYRO_XOUT_H  0x43
#define MPU6500_GYRO_YOUT_H  0x45
#define MPU6500_GYRO_ZOUT_H  0x47
#define MPU6500_LSB_PER_DPS  131.0f

void webLog(const char *level, const char *tag, const char *msg); /* forward decl (non-static for ultra_api / core linkage) */

#if USE_SPI_GYRO
/* BMI323 primary 4-wire SPI; register definitions per Bosch BST-BMI323-DS000.
 * Its registers are 16-bit little-endian and each SPI read has one dummy byte.
 * Hardware SPI has no slave clock stretching/ACK wait. Do not infer a fault
 * from identical samples: a stationary gyro can legitimately repeat values. */
#include <SPI.h>
static SPIClass g_imu_spi(VSPI);
static const SPISettings kImuSPI(IMU_SPI_HZ, MSBFIRST, SPI_MODE0);
#ifndef DEBUG_PRINTF
#define DEBUG_PRINTF(...)
#endif
static uint8_t g_gyro_fail_count = 0;
bool g_gyro_abort_turn = false;

enum : uint8_t {
  BMI323_REG_CHIP_ID   = 0x00,
  BMI323_REG_ERR       = 0x01,
  BMI323_REG_STATUS    = 0x02,
  BMI323_REG_ACC_X     = 0x03,
  BMI323_REG_ACC_Y     = 0x04,
  BMI323_REG_ACC_Z     = 0x05,
  BMI323_REG_GYR_X     = 0x06,
  BMI323_REG_GYR_Y     = 0x07,
  BMI323_REG_GYR_Z     = 0x08,
  BMI323_REG_FIFO_FILL = 0x15,
  BMI323_REG_FIFO_DATA = 0x16,
  BMI323_REG_ACC_CONF  = 0x20,
  BMI323_REG_GYR_CONF  = 0x21,
  BMI323_REG_FIFO_CONF = 0x36,
  BMI323_REG_FIFO_CTRL = 0x37,
  BMI323_REG_CMD       = 0x7E,
};
static const uint16_t BMI323_CHIP_ID        = 0x0043;
static const uint16_t BMI323_ACC_CONFIG     = 0x7088; /* HP, no avg, ODR/4 BW, +/-2g, 100 Hz */
static const uint16_t BMI323_GYR_CONFIG     = 0x7098; /* HP, no avg, ODR/4 BW, +/-250 dps, 100 Hz */
static const uint16_t BMI323_FIFO_CONF_GYR  = 0x0400; /* gyr_en=1 (headerless 3-word XYZ @ 100Hz, stream mode, 1024 words = 341 frames = 3.41s) */
static const uint16_t BMI323_FIFO_FLUSH     = 0x0001;
static const uint16_t BMI323_CMD_SOFT_RESET = 0xDEAF;

static void gyroSPI_writeWord(uint8_t reg, uint16_t value) {
  g_imu_spi.beginTransaction(kImuSPI);
  digitalWrite(IMU_SPI_CS, LOW);
  g_imu_spi.transfer(reg & 0x7F);
  g_imu_spi.transfer((uint8_t)value);
  g_imu_spi.transfer((uint8_t)(value >> 8));
  digitalWrite(IMU_SPI_CS, HIGH);
  g_imu_spi.endTransaction();
}

static uint16_t gyroSPI_readWord(uint8_t reg) {
  g_imu_spi.beginTransaction(kImuSPI);
  digitalWrite(IMU_SPI_CS, LOW);
  g_imu_spi.transfer(reg | 0x80);
  g_imu_spi.transfer(0); /* BMI323 SPI read dummy byte */
  const uint8_t lo = g_imu_spi.transfer(0);
  const uint8_t hi = g_imu_spi.transfer(0);
  digitalWrite(IMU_SPI_CS, HIGH);
  g_imu_spi.endTransaction();
  return (uint16_t)lo | ((uint16_t)hi << 8);
}

static bool gyroConfigOK() {
  return ((gyroSPI_readWord(BMI323_REG_CHIP_ID) & 0xFF) == (BMI323_CHIP_ID & 0xFF)) &&
#if USE_TILT_COMP_GYRO
         gyroSPI_readWord(BMI323_REG_ACC_CONF) == BMI323_ACC_CONFIG &&
#endif
         gyroSPI_readWord(BMI323_REG_GYR_CONF) == BMI323_GYR_CONFIG &&
         gyroSPI_readWord(BMI323_REG_FIFO_CONF) == BMI323_FIFO_CONF_GYR &&
         !(gyroSPI_readWord(BMI323_REG_ERR) & 0x0041); /* fatal or invalid gyro configuration */
}

static void gyroFlushFIFO() {
  if (g_imu_ok) {
    gyroSPI_writeWord(BMI323_REG_FIFO_CTRL, BMI323_FIFO_FLUSH);
  }
}

static bool gyroInit() {
  /* The first read selects SPI after power-up or reset; discard its result. */
  (void)gyroSPI_readWord(BMI323_REG_CHIP_ID);
  const uint16_t id1 = gyroSPI_readWord(BMI323_REG_CHIP_ID);
  if ((id1 & 0xFF) != (BMI323_CHIP_ID & 0xFF)) {
    DEBUG_PRINTF("  BMI323: ID mismatch! Expected 0x43, got 0x%02X (word: 0x%04X)\n", (id1 & 0xFF), id1);
    return false;
  }
  DEBUG_PRINTF("  BMI323: Chip ID verified (0x%04X, rev 0x%02X)\n", id1, (uint8_t)(id1 >> 8));
  gyroSPI_writeWord(BMI323_REG_CMD, BMI323_CMD_SOFT_RESET);
  delay(2); /* Bosch specifies 1.5 ms minimum reset delay. */
  (void)gyroSPI_readWord(BMI323_REG_CHIP_ID); /* re-select SPI after reset */
  const uint16_t id2 = gyroSPI_readWord(BMI323_REG_CHIP_ID);
  if ((id2 & 0xFF) != (BMI323_CHIP_ID & 0xFF)) return false;
#if USE_TILT_COMP_GYRO
  gyroSPI_writeWord(BMI323_REG_ACC_CONF, BMI323_ACC_CONFIG);
#endif
  gyroSPI_writeWord(BMI323_REG_GYR_CONF, BMI323_GYR_CONFIG);
  gyroSPI_writeWord(BMI323_REG_FIFO_CONF, BMI323_FIFO_CONF_GYR);
  gyroSPI_writeWord(BMI323_REG_FIFO_CTRL, BMI323_FIFO_FLUSH);
  delay(20); /* high-performance gyro startup plus filter settling */
  gyroSPI_writeWord(BMI323_REG_FIFO_CTRL, BMI323_FIFO_FLUSH);
  return gyroConfigOK();
}

#define GYRO_SPI_RECOVER_THRESHOLD 5

static void gyroSPI_recover() {
  /* Ensure CS line is cycled HIGH -> LOW -> HIGH to flush any partial or glitched SPI frame */
  digitalWrite(IMU_SPI_CS, HIGH);
  delayMicroseconds(10);
  digitalWrite(IMU_SPI_CS, LOW);
  delayMicroseconds(10);
  digitalWrite(IMU_SPI_CS, HIGH);
  delayMicroseconds(10);
}

static float readGyroZ_safe() {
  /* Direct reading of Bosch BMI323 GYR_Z over SPI.
   * Note: Do NOT poll STATUS bit 6 (drdy_gyr) here; BMI323 clears drdy_gyr once GYR_Z
   * is read, so asynchronous polling between 100Hz ODR ticks returns false NANs,
   * which triggered Zero-Order Hold (ZOH) mid-turn and accumulated phantom yaw drift.
   * Register 0x08 always holds the latest valid filtered angular velocity. */
  const int16_t raw = (int16_t)gyroSPI_readWord(BMI323_REG_GYR_Z);
  if (raw == INT16_MIN) {
    if (g_gyro_fail_count < 255) ++g_gyro_fail_count;

    /* After GYRO_SPI_RECOVER_THRESHOLD consecutive failures (or periodically every 20),
     * cycle CS and re-initialize BMI323 over SPI. Bosch sensors reset into I2C mode
     * after voltage dips or motor transients; gyroInit() selects SPI and re-arms registers. */
    if (g_gyro_fail_count == GYRO_SPI_RECOVER_THRESHOLD ||
        (g_gyro_fail_count > GYRO_SPI_RECOVER_THRESHOLD && (g_gyro_fail_count % 20) == 0)) {
#if ULTRA_ENABLE_WIFI
      webLog("warn", "GYRO_WARN",
             "[SPI_RECOVER] BMI323 SPI read failed — cycling CS + re-initializing gyro");
#endif
      gyroSPI_recover();
      g_imu_ok = gyroInit();
      extern uint32_t g_yaw_last_us;
      g_yaw_last_us = micros(); /* clamp dt so settling delay is not integrated as phantom yaw */
      if (!g_imu_ok) {
#if ULTRA_ENABLE_WIFI
        webLog("error", "GYRO_WARN", "[SPI_RECOVER] BMI323 reinit FAILED after recovery");
#endif
      }
    }
    return NAN; /* BMI323 marks invalid data with 0x8000. */
  }
  g_gyro_fail_count = 0;
  return (float)raw / 131.072f * ((float)M_PI / 180.0f);
}

#if USE_TILT_COMP_GYRO
static bool readGyro3_safe(float &gx, float &gy, float &gz) {
  const int16_t rx = (int16_t)gyroSPI_readWord(BMI323_REG_GYR_X);
  const int16_t ry = (int16_t)gyroSPI_readWord(BMI323_REG_GYR_Y);
  const int16_t rz = (int16_t)gyroSPI_readWord(BMI323_REG_GYR_Z);
  if (rx == INT16_MIN || ry == INT16_MIN || rz == INT16_MIN) {
    if (g_gyro_fail_count < 255) ++g_gyro_fail_count;
    if (g_gyro_fail_count == GYRO_SPI_RECOVER_THRESHOLD ||
        (g_gyro_fail_count > GYRO_SPI_RECOVER_THRESHOLD && (g_gyro_fail_count % 20) == 0)) {
#if ULTRA_ENABLE_WIFI
      webLog("warn", "GYRO_WARN",
             "[SPI_RECOVER] BMI323 SPI read failed — cycling CS + re-initializing gyro");
#endif
      gyroSPI_recover();
      g_imu_ok = gyroInit();
      extern uint32_t g_yaw_last_us;
      g_yaw_last_us = micros();
      if (!g_imu_ok) {
#if ULTRA_ENABLE_WIFI
        webLog("error", "GYRO_WARN", "[SPI_RECOVER] BMI323 reinit FAILED after recovery");
#endif
      }
    }
    return false;
  }
  g_gyro_fail_count = 0;
  const float scale = (float)M_PI / (180.0f * 131.072f);
  gx = (float)rx * scale;
  gy = (float)ry * scale;
  gz = (float)rz * scale;
  return true;
}

static bool readAccel3_safe(float &ax, float &ay, float &az) {
  const int16_t rx = (int16_t)gyroSPI_readWord(BMI323_REG_ACC_X);
  const int16_t ry = (int16_t)gyroSPI_readWord(BMI323_REG_ACC_Y);
  const int16_t rz = (int16_t)gyroSPI_readWord(BMI323_REG_ACC_Z);
  if (rx == INT16_MIN || ry == INT16_MIN || rz == INT16_MIN) return false;
  ax = (float)rx;
  ay = (float)ry;
  az = (float)rz;
  return true;
}
#endif

#else
/* ===================== BIT-BANG I2C DRIVER (For Current MPU-6050) ===================== 
 * Pure software I2C bypassing the ESP32 hardware peripheral entirely.
 * If motor noise hits the line, we manually timeout and abort the transaction instantly.
 * The maximum freeze is ~2ms instead of 1000ms. */
#include "driver/gpio.h"
#include "rom/ets_sys.h"

#define I2C_ADDR_6050 0x68

static void i2c_bb_delay() {
  esp_rom_delay_us(4); // ~125 kHz max speed
}

static void i2c_bb_init() {
  /* Configure pins as Open Drain: driven LOW to send 0, floated HIGH (pullup) to send 1 */
  gpio_set_direction((gpio_num_t)MPU_SDA, GPIO_MODE_INPUT_OUTPUT_OD);
  gpio_set_direction((gpio_num_t)MPU_SCL, GPIO_MODE_INPUT_OUTPUT_OD);
  gpio_set_level((gpio_num_t)MPU_SDA, 1);
  gpio_set_level((gpio_num_t)MPU_SCL, 1);
}

/* ── Fix 1: I2C Bus Recovery (9-clock unstick) ────────────────────────────────────────
 * If SDA is held LOW by a slave after a power-glitch or mid-transaction freeze, the master
 * can never complete a START condition. The I2C spec (§3.1.16) mandates sending up to 9
 * SCL pulses to force the slave to release SDA (finishing any partial byte it was clocking).
 * Then we send a manual STOP condition and re-initialise the bit-bang driver.
 *
 * Why millis() won't freeze here: this function is called only AFTER a transaction already
 * failed (gyroBB_readReg16 returned INT16_MIN). At that point the bus is already in a bad
 * state; these 9 pulses take < 100µs and we never wait for SDA inside a critical section. */
static void i2c_bb_recover() {
  /* Step 1: Clock 9 SCL pulses — enough to flush any partial byte the slave is holding */
  gpio_set_direction((gpio_num_t)MPU_SDA, GPIO_MODE_INPUT_OUTPUT_OD);
  gpio_set_direction((gpio_num_t)MPU_SCL, GPIO_MODE_OUTPUT);
  for (int i = 0; i < 9; i++) {
    gpio_set_level((gpio_num_t)MPU_SCL, 1);
    esp_rom_delay_us(5);
    gpio_set_level((gpio_num_t)MPU_SCL, 0);
    esp_rom_delay_us(5);
    /* Check if SDA released — stop early if bus is already free */
    if (gpio_get_level((gpio_num_t)MPU_SDA) == 1) break;
  }
  /* Step 2: Send a STOP condition to reset any slave in an active transaction state */
  gpio_set_direction((gpio_num_t)MPU_SDA, GPIO_MODE_OUTPUT);
  gpio_set_level((gpio_num_t)MPU_SDA, 0);
  esp_rom_delay_us(5);
  gpio_set_level((gpio_num_t)MPU_SCL, 1);
  esp_rom_delay_us(5);
  gpio_set_level((gpio_num_t)MPU_SDA, 1); /* SDA rises while SCL is HIGH → STOP */
  esp_rom_delay_us(5);
  /* Step 3: Re-initialise the bit-bang driver (re-configures pins as open-drain) */
  i2c_bb_init();
}

static void i2c_bb_start() {
  gpio_set_level((gpio_num_t)MPU_SDA, 1);
  gpio_set_level((gpio_num_t)MPU_SCL, 1);
  i2c_bb_delay();
  gpio_set_level((gpio_num_t)MPU_SDA, 0); // pull SDA low while SCL high
  i2c_bb_delay();
  gpio_set_level((gpio_num_t)MPU_SCL, 0);
  i2c_bb_delay();
}

static void i2c_bb_stop() {
  gpio_set_level((gpio_num_t)MPU_SDA, 0);
  i2c_bb_delay();
  gpio_set_level((gpio_num_t)MPU_SCL, 1);
  i2c_bb_delay();
  gpio_set_level((gpio_num_t)MPU_SDA, 1); // release SDA while SCL high
  i2c_bb_delay();
}

static bool i2c_bb_write_byte(uint8_t data) {
  for (int i = 0; i < 8; i++) {
    gpio_set_level((gpio_num_t)MPU_SDA, (data & 0x80) ? 1 : 0);
    data <<= 1;
    i2c_bb_delay();
    gpio_set_level((gpio_num_t)MPU_SCL, 1);
    i2c_bb_delay();
    gpio_set_level((gpio_num_t)MPU_SCL, 0);
  }
  /* Read ACK bit */
  gpio_set_level((gpio_num_t)MPU_SDA, 1); // Float to read
  i2c_bb_delay();
  gpio_set_level((gpio_num_t)MPU_SCL, 1);
  i2c_bb_delay();
  /* In software we *could* wait here for clock stretching, but our primary goal 
   * is preventing infinite freezes. So we just sample and move on. */
  bool ack = (gpio_get_level((gpio_num_t)MPU_SDA) == 0);
  gpio_set_level((gpio_num_t)MPU_SCL, 0);
  return ack;
}

static uint8_t i2c_bb_read_byte(bool send_ack) {
  uint8_t data = 0;
  gpio_set_level((gpio_num_t)MPU_SDA, 1); // Float to read
  for (int i = 0; i < 8; i++) {
    data <<= 1;
    i2c_bb_delay();
    gpio_set_level((gpio_num_t)MPU_SCL, 1);
    i2c_bb_delay();
    if (gpio_get_level((gpio_num_t)MPU_SDA)) {
      data |= 1;
    }
    gpio_set_level((gpio_num_t)MPU_SCL, 0);
  }
  /* Send ACK (0) or NACK (1) */
  gpio_set_level((gpio_num_t)MPU_SDA, send_ack ? 0 : 1);
  i2c_bb_delay();
  gpio_set_level((gpio_num_t)MPU_SCL, 1);
  i2c_bb_delay();
  gpio_set_level((gpio_num_t)MPU_SCL, 0);
  return data;
}

static bool gyroBB_writeReg(uint8_t reg, uint8_t val) {
  i2c_bb_start();
  if (!i2c_bb_write_byte(I2C_ADDR_6050 << 1)) { i2c_bb_stop(); return false; }
  if (!i2c_bb_write_byte(reg))                { i2c_bb_stop(); return false; }
  if (!i2c_bb_write_byte(val))                { i2c_bb_stop(); return false; }
  i2c_bb_stop();
  return true;
}

static int16_t gyroBB_readReg16(uint8_t reg) {
  i2c_bb_start();
  if (!i2c_bb_write_byte(I2C_ADDR_6050 << 1)) { i2c_bb_stop(); return INT16_MIN; }
  if (!i2c_bb_write_byte(reg))                { i2c_bb_stop(); return INT16_MIN; }
  
  i2c_bb_start(); // repeated start for reading
  if (!i2c_bb_write_byte((I2C_ADDR_6050 << 1) | 1)) { i2c_bb_stop(); return INT16_MIN; }
  
  uint8_t hi = i2c_bb_read_byte(true);
  uint8_t lo = i2c_bb_read_byte(false); // NACK the last byte
  i2c_bb_stop();
  return (int16_t)((hi << 8) | lo);
}

static bool gyroInit() {
  i2c_bb_init();
  gyroBB_writeReg(MPU6500_PWR_MGMT_1, 0x00);
  delay(100);
  gyroBB_writeReg(MPU6500_CONFIG, 0x04);
  delay(10);
  gyroBB_writeReg(MPU6500_GYRO_CONFIG, 0x00);
  delay(10);
  /* WHO_AM_I verification */
  i2c_bb_start();
  if (!i2c_bb_write_byte(I2C_ADDR_6050 << 1)) { i2c_bb_stop(); return false; }
  if (!i2c_bb_write_byte(0x75))               { i2c_bb_stop(); return false; }
  i2c_bb_start();
  if (!i2c_bb_write_byte((I2C_ADDR_6050 << 1) | 1)) { i2c_bb_stop(); return false; }
  uint8_t who = i2c_bb_read_byte(false);
  i2c_bb_stop();
  /* 0x68 = typical MPU6050, 0x72 = variant, 0x70 = MPU6500 */
  return (who == 0x68 || who == 0x70 || who == 0x71 || who == 0x72);
}

static uint8_t g_gyro_fail_count = 0;
bool g_gyro_abort_turn = false;

/* ── Fix 1 threshold: after this many consecutive NAN reads, attempt bus recovery ── */
#define GYRO_RECOVER_THRESHOLD 5

static float readGyroZ_safe() {
  const int16_t raw = gyroBB_readReg16(MPU6500_GYRO_ZOUT_H);
  if (raw == INT16_MIN) {
    /* Bit-bang transaction failed — SDA may be stuck low or slave in bad state.
     * Increment fail counter and return NAN immediately (no blocking wait). */
    g_gyro_fail_count++;

    /* Fix 1: After GYRO_RECOVER_THRESHOLD consecutive failures, run the 9-clock
     * bus recovery sequence. This unsticks any slave holding SDA low and costs
     * < 100µs — safe to call from the main loop without disturbing the FSM tick. */
    if (g_gyro_fail_count == GYRO_RECOVER_THRESHOLD) {
#if ULTRA_ENABLE_WIFI
      webLog("warn", "GYRO_WARN",
             "[I2C_RECOVER] SDA stuck — running 9-clock recovery + MPU reinit");
#endif
      i2c_bb_recover();            /* clock out stuck slave, send STOP, reinit pins */
      g_imu_ok = gyroInit();   /* re-establish MPU6050 register config.
                                   * gyroInit() calls delay(100) internally.  That
                                   * 100 ms of real elapsed time is NOT reflected in
                                   * g_yaw_last_us, so the NEXT hal_read_yaw_rad() call
                                   * computes an artificially large dt.  Worse, the
                                   * MPU6050 datasheet (§6.3) warns that the GYRO_ZOUT
                                   * register holds stale / power-on residual data for
                                   * ~1 sample after PWR_MGMT_1 is de-asserted.
                                   * Combined effect: stale_gz * large_dt → large phantom
                                   * yaw jump, logged as [YAW_JUMP] yaw_prev=X → yaw=0.
                                   *
                                   * Fix: clamp g_yaw_last_us forward to "now" so the
                                   * next dt computation only covers the real inter-tick
                                   * gap (~50 ms), and force-discard the first post-reinit
                                   * sample by leaving fail_count elevated so the next
                                   * readGyroZ_safe() call still returns NAN (ZOH) before
                                   * the stale register value is integrated. */
      extern uint32_t g_yaw_last_us; /* defined later; non-static so extern is legal */
      g_yaw_last_us = micros();   /* clamp dt — absorb the delay(100) silently */
      /* fail_count intentionally NOT reset: leaves it at GYRO_RECOVER_THRESHOLD so
       * the very next read (still stale post-reinit output) is discarded as NAN/ZOH.
       * It resets to 0 on the first genuinely fresh reading below. */
      if (!g_imu_ok) {
#if ULTRA_ENABLE_WIFI
        webLog("error", "GYRO_WARN", "[I2C_RECOVER] MPU reinit FAILED after recovery");
#endif
      }
    }
    return NAN;
  }
  g_gyro_fail_count = 0;
  return (float)raw / MPU6500_LSB_PER_DPS * ((float)M_PI / 180.0f);
}

#if USE_TILT_COMP_GYRO
static bool readGyro3_safe(float &gx, float &gy, float &gz) {
  const int16_t rx = gyroBB_readReg16(MPU6500_GYRO_XOUT_H);
  const int16_t ry = gyroBB_readReg16(MPU6500_GYRO_YOUT_H);
  const int16_t rz = gyroBB_readReg16(MPU6500_GYRO_ZOUT_H);
  if (rx == INT16_MIN || ry == INT16_MIN || rz == INT16_MIN) {
    g_gyro_fail_count++;
    if (g_gyro_fail_count == GYRO_RECOVER_THRESHOLD) {
#if ULTRA_ENABLE_WIFI
      webLog("warn", "GYRO_WARN",
             "[I2C_RECOVER] SDA stuck — running 9-clock recovery + MPU reinit");
#endif
      i2c_bb_recover();
      g_imu_ok = gyroInit();
      extern uint32_t g_yaw_last_us;
      g_yaw_last_us = micros();
      if (!g_imu_ok) {
#if ULTRA_ENABLE_WIFI
        webLog("error", "GYRO_WARN", "[I2C_RECOVER] MPU reinit FAILED after recovery");
#endif
      }
    }
    return false;
  }
  g_gyro_fail_count = 0;
  const float scale = (float)M_PI / (180.0f * MPU6500_LSB_PER_DPS);
  gx = (float)rx * scale;
  gy = (float)ry * scale;
  gz = (float)rz * scale;
  return true;
}

static bool readAccel3_safe(float &ax, float &ay, float &az) {
  const int16_t rx = gyroBB_readReg16(MPU6500_ACCEL_XOUT_H);
  const int16_t ry = gyroBB_readReg16(MPU6500_ACCEL_YOUT_H);
  const int16_t rz = gyroBB_readReg16(MPU6500_ACCEL_ZOUT_H);
  if (rx == INT16_MIN || ry == INT16_MIN || rz == INT16_MIN) return false;
  ax = (float)rx;
  ay = (float)ry;
  az = (float)rz;
  return true;
}
#endif
#endif

/* ── PCA9685 Software Bit-Bang I2C (Motor bus on PCA_SDA / PCA_SCL) ─────────────────
 * Pure software open-drain I2C bypassing ESP32's hardware I2C peripheral FSM completely.
 * Eliminates the ~1.0s ESP-IDF driver/i2c hardware stalls under motor EMI; every transaction
 * is deterministic (~360 us for a 5-byte PWM update) and bounded by g_pca_mutex. */
#include "driver/gpio.h"
#include "rom/ets_sys.h"
#define PCA_I2C_PORT        1 /* unused legacy identifier kept for log compatibility */

/* Core 0 Motor Watchdog / Core 1 collision guard */
static volatile uint32_t g_last_loop_ms = 0;
static SemaphoreHandle_t g_pca_mutex = NULL;

static inline bool pcaLock(uint32_t timeout_ms) {
  if (g_pca_mutex == NULL) return true;
  return xSemaphoreTakeRecursive(g_pca_mutex, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

static inline void pcaUnlock(bool locked) {
  if (locked && g_pca_mutex != NULL) {
    xSemaphoreGiveRecursive(g_pca_mutex);
  }
}

/* Snapshot Core 1's timestamp BEFORE millis() so a concurrent update from Core 1
 * cannot cause unsigned (now - last) underflow to 0xFFFFFFFF (>400). */
static inline int32_t loopStallMs() {
  const uint32_t last = g_last_loop_ms;
  if (last == 0) return 0;
  const uint32_t now = millis();
  return (int32_t)(now - last);
}

/* Health and recovery state for PCA9685 motor bus (protected by g_pca_mutex except volatile read-only flags) */
#define PCA_I2C_FAIL_THRESHOLD   4
#define PCA_RECOVER_COOLDOWN_MS  250UL
#define PCA_FAULT_OUTAGE_MS      500UL
static uint8_t           g_pca_fail_count      = 0;
static uint32_t          g_pca_last_recover_ms = 0;
static uint32_t          g_pca_bad_since_ms    = 0;
static volatile bool     g_pca_bus_degraded    = false;
static volatile bool     g_pca_bus_fault       = false;
static volatile uint32_t g_pca_err_count       = 0;
static volatile uint32_t g_pca_reinstall_count = 0;
static volatile int32_t  g_pca_last_err        = 0;

static inline void pcaBB_delay() {
  esp_rom_delay_us(4); /* ~125 kHz bit-bang clock */
}

static void pcaBB_initPins() {
  gpio_set_direction((gpio_num_t)PCA_SDA, GPIO_MODE_INPUT_OUTPUT_OD);
  gpio_set_direction((gpio_num_t)PCA_SCL, GPIO_MODE_INPUT_OUTPUT_OD);
  gpio_pullup_en((gpio_num_t)PCA_SDA);
  gpio_pullup_en((gpio_num_t)PCA_SCL);
  gpio_set_level((gpio_num_t)PCA_SDA, 1);
  gpio_set_level((gpio_num_t)PCA_SCL, 1);
}

static void pcaBB_start() {
  gpio_set_level((gpio_num_t)PCA_SDA, 1);
  gpio_set_level((gpio_num_t)PCA_SCL, 1);
  pcaBB_delay();
  gpio_set_level((gpio_num_t)PCA_SDA, 0);
  pcaBB_delay();
  gpio_set_level((gpio_num_t)PCA_SCL, 0);
  pcaBB_delay();
}

static void pcaBB_stop() {
  gpio_set_level((gpio_num_t)PCA_SDA, 0);
  pcaBB_delay();
  gpio_set_level((gpio_num_t)PCA_SCL, 1);
  pcaBB_delay();
  gpio_set_level((gpio_num_t)PCA_SDA, 1);
  pcaBB_delay();
}

static bool pcaBB_writeByte(uint8_t data) {
  for (int i = 0; i < 8; i++) {
    gpio_set_level((gpio_num_t)PCA_SDA, (data & 0x80) ? 1 : 0);
    data <<= 1;
    pcaBB_delay();
    gpio_set_level((gpio_num_t)PCA_SCL, 1);
    pcaBB_delay();
    gpio_set_level((gpio_num_t)PCA_SCL, 0);
  }
  /* Read ACK bit */
  gpio_set_level((gpio_num_t)PCA_SDA, 1);
  pcaBB_delay();
  gpio_set_level((gpio_num_t)PCA_SCL, 1);
  pcaBB_delay();
  const bool ack = (gpio_get_level((gpio_num_t)PCA_SDA) == 0);
  gpio_set_level((gpio_num_t)PCA_SCL, 0);
  return ack;
}

static bool pcaBB_writeBytes(uint8_t addr7, const uint8_t *data, size_t len) {
  pcaBB_start();
  if (!pcaBB_writeByte((uint8_t)(addr7 << 1))) {
    pcaBB_stop();
    return false;
  }
  for (size_t i = 0; i < len; ++i) {
    if (!pcaBB_writeByte(data[i])) {
      pcaBB_stop();
      return false;
    }
  }
  pcaBB_stop();
  return true;
}

static uint8_t pcaBB_readByte(bool ack) {
  gpio_set_level((gpio_num_t)PCA_SDA, 1); /* Release SDA for open-drain slave drive */
  uint8_t data = 0;
  for (int i = 0; i < 8; i++) {
    pcaBB_delay();
    gpio_set_level((gpio_num_t)PCA_SCL, 1);
    pcaBB_delay();
    data = (uint8_t)((data << 1) | (gpio_get_level((gpio_num_t)PCA_SDA) ? 1 : 0));
    gpio_set_level((gpio_num_t)PCA_SCL, 0);
  }
  gpio_set_level((gpio_num_t)PCA_SDA, ack ? 0 : 1);
  pcaBB_delay();
  gpio_set_level((gpio_num_t)PCA_SCL, 1);
  pcaBB_delay();
  gpio_set_level((gpio_num_t)PCA_SCL, 0);
  gpio_set_level((gpio_num_t)PCA_SDA, 1);
  return data;
}

static bool pcaBB_readReg8(uint8_t addr7, uint8_t reg, uint8_t &val_out) {
  pcaBB_start();
  if (!pcaBB_writeByte((uint8_t)(addr7 << 1)) || !pcaBB_writeByte(reg)) {
    pcaBB_stop();
    return false;
  }
  pcaBB_stop();
  pcaBB_start();
  if (!pcaBB_writeByte((uint8_t)((addr7 << 1) | 1U))) {
    pcaBB_stop();
    return false;
  }
  val_out = pcaBB_readByte(false); /* NACK on single-byte register read */
  pcaBB_stop();
  return true;
}

/* Re-initialise and wake up the PCA9685 chip over bit-bang I2C after recovery/boot */
static bool pca_chip_init() {
  bool ok = true;

  /* Step 1: Put PCA9685 into sleep mode with Auto-Increment enabled. */
  const uint8_t mode1_sleep[2] = { 0x00, 0x31 }; /* MODE1 (0x00): SLEEP=1, AI=1, ALLCALL=1 */
  ok &= pcaBB_writeBytes(PCA_ADDR, mode1_sleep, sizeof(mode1_sleep));

  /* Step 1b: Force all 16 channels Full-OFF BEFORE waking/restarting so stale latched
   * motor PWM registers can never re-arm and spin the robot uncontrollably on recovery. */
  const uint8_t all_off[5] = { 0xFA, 0x00, 0x00, 0x00, 0x10 }; /* ALL_LED_ON/OFF: OFF_H.FULL_OFF=1 */
  ok &= pcaBB_writeBytes(PCA_ADDR, all_off, sizeof(all_off));

  /* Step 2: Write prescale for 1000 Hz PWM (round(27MHz / (4096 * 1000)) - 1 = 6). */
  const uint8_t prescale_cmd[2] = { 0xFE, 0x06 };
  ok &= pcaBB_writeBytes(PCA_ADDR, prescale_cmd, sizeof(prescale_cmd));

  /* Step 3: Wake chip from sleep (SLEEP=0, AI=1, ALLCALL=1) */
  const uint8_t mode1_wake[2] = { 0x00, 0x21 };
  ok &= pcaBB_writeBytes(PCA_ADDR, mode1_wake, sizeof(mode1_wake));
  delayMicroseconds(500); /* Datasheet mandates >= 500us for internal oscillator to stabilize */

  /* Step 4: Set RESTART bit in MODE1 to re-arm PWM output logic */
  const uint8_t mode1_restart[2] = { 0x00, 0xA1 };
  ok &= pcaBB_writeBytes(PCA_ADDR, mode1_restart, sizeof(mode1_restart));

  /* Step 5: Configure MODE2 (0x01) for totem-pole / push-pull output (OUTDRV=1, bit 2) */
  const uint8_t mode2_cmd[2] = { 0x01, 0x04 };
  ok &= pcaBB_writeBytes(PCA_ADDR, mode2_cmd, sizeof(mode2_cmd));

  /* Legacy L298N ENA/ENB channels silenced once at init/recovery */
  static const uint8_t kLegacyEnCh[4] = { PCA_L1_ENA, PCA_L1_ENB, PCA_L2_ENA, PCA_L2_ENB };
  for (uint8_t idx = 0; idx < 4; idx++) {
    const uint8_t off_cmd[5] = { (uint8_t)(0x06 + 4 * kLegacyEnCh[idx]), 0, 0, 0x00, 0x10 };
    ok &= pcaBB_writeBytes(PCA_ADDR, off_cmd, sizeof(off_cmd));
  }
  return ok;
}

static bool pcaI2C_install(bool force = false) {
  const bool locked = pcaLock(50);
  if (!locked) return false;
  const uint32_t now_ms = millis();
  if (!force && g_pca_last_recover_ms != 0 &&
      (uint32_t)(now_ms - g_pca_last_recover_ms) < PCA_RECOVER_COOLDOWN_MS) {
    pcaUnlock(locked);
    return false;
  }
  const bool is_runtime_recover = (g_pca_last_recover_ms != 0);
  g_pca_last_recover_ms = now_ms ? now_ms : 1;
  if (is_runtime_recover) {
    g_pca_reinstall_count = g_pca_reinstall_count + 1;
  }

  /* Bus recovery: pulse SCL up to 9 times if slave is holding SDA low (I2C spec 3.1.16) */
  gpio_set_direction((gpio_num_t)PCA_SDA, GPIO_MODE_INPUT_OUTPUT_OD);
  gpio_set_direction((gpio_num_t)PCA_SCL, GPIO_MODE_OUTPUT);
  for (int i = 0; i < 9; i++) {
    gpio_set_level((gpio_num_t)PCA_SCL, 1);
    esp_rom_delay_us(5);
    gpio_set_level((gpio_num_t)PCA_SCL, 0);
    esp_rom_delay_us(5);
    if (gpio_get_level((gpio_num_t)PCA_SDA) == 1) break;
  }
  /* Manual STOP condition, then init open-drain pins */
  gpio_set_direction((gpio_num_t)PCA_SDA, GPIO_MODE_OUTPUT);
  gpio_set_level((gpio_num_t)PCA_SDA, 0);
  esp_rom_delay_us(5);
  gpio_set_level((gpio_num_t)PCA_SCL, 1);
  esp_rom_delay_us(5);
  gpio_set_level((gpio_num_t)PCA_SDA, 1);
  esp_rom_delay_us(5);

  pcaBB_initPins();

  /* Re-initialize PCA9685 chip configuration and wake from sleep */
  const bool init_ok = pca_chip_init();
  pcaUnlock(locked);
  return init_ok;
}


/* ── Core 0 Motor Watchdog ────────────────────────────────────────────────────────
 * The watchdog protects against main-loop stalls (long operations,
 * OTA, WiFi buffer flush). This watchdog runs on Core 0 and cuts motors if Core 1
 * has been frozen for >400ms, preventing runaway driving in any freeze scenario. */
static volatile float g_curr_cmd_lin = 0.0f;
static volatile float g_curr_cmd_ang = 0.0f;

/* ── Crash/Reboot diagnostics (survives brownout, panic, and WDT resets) ─────────── */
struct RtcBreadcrumb {
  uint32_t magic;
  uint32_t uptime_s;
  uint32_t free_heap;
  float    cmd_lin;
  float    cmd_ang;
  uint8_t  fsm_state;
  char     checkpoint[24];
};
static RTC_NOINIT_ATTR RtcBreadcrumb g_rtc_crumb;
static constexpr uint32_t RTC_CRUMB_MAGIC = 0x554C5452UL; /* "ULTR" */
static esp_reset_reason_t g_boot_reset_reason = ESP_RST_UNKNOWN;
static RtcBreadcrumb      g_prev_crumb = {};
static bool               g_prev_crumb_valid = false;

static const char *resetReasonStr(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_EXT:      return "EXT_PIN";
    case ESP_RST_SW:       return "SW_RESET";
    case ESP_RST_PANIC:    return "PANIC";
    case ESP_RST_INT_WDT:  return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT:      return "WDT";
    case ESP_RST_DEEPSLEEP:return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_SDIO:     return "SDIO";
    default:               return "UNKNOWN";
  }
}

static inline void setBreadcrumb(const char *cp) {
  g_rtc_crumb.magic     = RTC_CRUMB_MAGIC;
  g_rtc_crumb.uptime_s  = millis() / 1000UL;
  g_rtc_crumb.free_heap = ESP.getFreeHeap();
  g_rtc_crumb.cmd_lin   = g_curr_cmd_lin;
  g_rtc_crumb.cmd_ang   = g_curr_cmd_ang;
  strncpy(g_rtc_crumb.checkpoint, cp, sizeof(g_rtc_crumb.checkpoint) - 1);
  g_rtc_crumb.checkpoint[sizeof(g_rtc_crumb.checkpoint) - 1] = '\0';
}

static void motor_watchdog_task(void *arg) {
  (void)arg;
  while (true) {
    const bool motors_active = (fabsf(g_curr_cmd_lin) > 0.01f || fabsf(g_curr_cmd_ang) > 0.01f);
    if (motors_active && loopStallMs() > 400) {
      if (pcaLock(20)) {
        for (uint8_t ch = 0; ch < 12; ch++) {
           /* Hardcoded setPin to 0 over bit-bang I2C */
           const uint8_t buf[5] = { (uint8_t)(0x06 + 4 * ch), 0, 0, (uint8_t)(4096 & 0xFF), (uint8_t)(4096 >> 8) };
           pcaBB_writeBytes(PCA_ADDR, buf, sizeof(buf));
        }
        pcaUnlock(true);
#if ULTRA_ENABLE_WIFI
        webLog("warn", "SYS", "[WATCHDOG] Loop blocked >400ms! Motors CUT by Core 0 to prevent runaway spin.");
#endif
        /* Wait for loop to unblock before checking again */
        while (loopStallMs() > 400) vTaskDelay(pdMS_TO_TICKS(50));
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

static bool pcaI2C_setPin(uint8_t ch, uint16_t val) {
  if (!pcaLock(30)) {
    g_pca_err_count = g_pca_err_count + 1;
    g_pca_bus_degraded = true;
    return false;
  }
  uint16_t on, off;
  if (val >= 4095) {
    on = 4096; off = 0;
  } else if (val == 0) {
    on = 0; off = 4096;
  } else {
    on = 0; off = val;
  }
  uint8_t buf[5];
  buf[0] = 0x06 + 4 * ch; /* LED0_ON_L register */
  buf[1] = on;
  buf[2] = on >> 8;
  buf[3] = off;
  buf[4] = off >> 8;

  const bool ok = pcaBB_writeBytes(PCA_ADDR, buf, sizeof(buf));

  if (!ok) {
    const uint32_t now_ms = millis();
    g_pca_err_count = g_pca_err_count + 1;
    g_pca_last_err = -1;
    g_pca_bus_degraded = true;
    if (g_pca_bad_since_ms == 0) {
      g_pca_bad_since_ms = now_ms ? now_ms : 1;
    }
    if ((uint32_t)(now_ms - g_pca_bad_since_ms) >= PCA_FAULT_OUTAGE_MS) {
      g_pca_bus_fault = true;
    }
    if (++g_pca_fail_count >= PCA_I2C_FAIL_THRESHOLD) {
      g_pca_fail_count = 0;
      /* Rate-limited PCA9685 bus recovery: avoid multi-reinstall hangs inside a single tick. */
      pcaI2C_install(false);
    }
    pcaUnlock(true);
    return false;
  }

  if (g_pca_fail_count > 0) g_pca_fail_count--;
  g_pca_bad_since_ms = 0;
  g_pca_bus_degraded = false;
  g_pca_bus_fault = false;
  pcaUnlock(true);
  return true;
}


/* ───────────────────────────── HAL state — continued ────────────────────────────── */
/* (gyroI2C_install / gyroI2C_readReg16 / gyroI2C_writeReg / i2c_bus_recover removed:
 *  IMU transport is selected by USE_SPI_GYRO above.) */

/* g_imu_ok and g_range_cache_m are forward-declared above (before echoISR<> template). */
static int g_range_rr = 0;

static float g_gyro_z_bias = 0.0f;
static float g_gyro_bias_x = 0.0f, g_gyro_bias_y = 0.0f, g_gyro_bias_z = 0.0f;
static float g_last_raw_gx = 0.0f, g_last_raw_gy = 0.0f, g_last_raw_gz = 0.0f;
static bool g_tilt_comp_enabled = (USE_TILT_COMP_GYRO != 0);
static float g_up_x = 0.0f, g_up_y = 0.0f, g_up_z = 1.0f; /* unit "world up" in IMU frame */
static volatile float g_live_up_x = 0.0f, g_live_up_y = 0.0f, g_live_up_z = 1.0f;
static volatile bool  g_live_up_ok = false;

static bool readAccelUnitVec(float &ux, float &uy, float &uz) {
#if USE_TILT_COMP_GYRO
  float ax = 0.0f, ay = 0.0f, az = 0.0f;
  if (!readAccel3_safe(ax, ay, az)) return false;
  const float norm = sqrtf(ax * ax + ay * ay + az * az);
  if (norm <= 1e-3f) return false;
  ux = ax / norm;
  uy = ay / norm;
  uz = az / norm;
  return true;
#else
  (void)ux; (void)uy; (void)uz;
  return false;
#endif
}

static float vecAngleDeg(float ax, float ay, float az, float bx, float by, float bz) {
  float dot = ax * bx + ay * by + az * bz;
  if (dot >  1.0f) dot =  1.0f;
  if (dot < -1.0f) dot = -1.0f;
  return acosf(dot) * 57.2957795f;
}

/* Returns raw yaw rate (rad/s) around world vertical when tilt-comp is active,
 * or legacy Z-axis rate (gz) when disabled. */
static float readYawRateRaw_safe() {
#if USE_TILT_COMP_GYRO
  if (g_tilt_comp_enabled) {
    float gx, gy, gz;
    if (!readGyro3_safe(gx, gy, gz)) return NAN;
    g_last_raw_gx = gx;
    g_last_raw_gy = gy;
    g_last_raw_gz = gz;
    return gx * g_up_x + gy * g_up_y + gz * g_up_z;
  }
#endif
  const float gz = readGyroZ_safe();
  g_last_raw_gx = 0.0f;
  g_last_raw_gy = 0.0f;
  g_last_raw_gz = isnan(gz) ? 0.0f : gz;
  return gz;
}
float g_last_gyro_rate = 0.0f; /* fresh bias-corrected angular velocity (rad/s) */
static float g_last_yaw_dt_s = 0.0f; /* elapsed dt of last real IMU read (0 if skipped <6ms) */
static float g_yaw = 0.0f;
uint32_t g_yaw_last_us = 0; /* non-static: readGyroZ_safe() uses an earlier extern-decl to clamp dt after MPU reinit */
static int g_drive_sign = 0;
static double g_odom_m = 0.0;
static uint32_t g_odom_last_tot   = 0;
static uint32_t g_odom_left_last  = 0; /* per-encoder snapshots for outlier rejection */
#if !ENC_SINGLE_SIDE
static uint32_t g_odom_right_last = 0;
#endif

/* ── Adaptive EWMA bias state (Fix 2026-07-17) ────────────────────────────────────────
 * Snapshots of encoder counts taken at the START of each hal_read_yaw_rad() call.
 * Used to decide whether the wheels were stationary during the previous integration
 * interval — the primary gate for the EWMA bias update. */
static uint32_t g_ewma_enc_snap_l = 0;
static uint32_t g_ewma_enc_snap_r = 0;
/* Tuning: time constant τ = 1/(α × 25 Hz).
 * α = 0.005 → τ = 8.0 s. Corrects 95% of a thermal bias step in ~24 s. */

/* ── Periodic re-calibration state (Fix 2026-07-17) ──────────────────────────────────
 * Encoder snapshots for the 10-second stationary guard in the periodic re-cal trigger. */
static uint32_t g_recal_enc_snap_l = 0;
static uint32_t g_recal_enc_snap_r = 0;
static uint32_t g_recal_enc_still_since_ms = 0;
static uint32_t g_last_recal_ms = 0;
#define GYRO_RECAL_INTERVAL_MS   30000UL  /* 30 seconds periodic fallback (was 60s) */
#define GYRO_RECAL_STILL_MS       3000UL  /* encoders quiet for 3 s (achievable between mapping blocks) */


/* Boot calibration: measures 60 samples over 600 ms, sets the initial bias (and
 * measures the gravity "up" vector when tilt-comp is enabled), then resets g_yaw to 0.
 * MUST only be called at boot (resets heading reference). */
static void calibrateGyroBias() {
  if (!g_imu_ok)
    return;
  const int N = 60;
#if USE_TILT_COMP_GYRO
  if (g_tilt_comp_enabled) {
    float sum_gx = 0.0f, sum_gy = 0.0f, sum_gz = 0.0f;
    float sum_ax = 0.0f, sum_ay = 0.0f, sum_az = 0.0f;
    int valid_g = 0, valid_a = 0;
    for (int i = 0; i < N; ++i) {
      float gx, gy, gz;
      if (readGyro3_safe(gx, gy, gz)) {
        sum_gx += gx; sum_gy += gy; sum_gz += gz;
        valid_g++;
      }
      float ax, ay, az;
      if (readAccel3_safe(ax, ay, az)) {
        sum_ax += ax; sum_ay += ay; sum_az += az;
        valid_a++;
      }
      delay(10);
    }
    if (valid_a > 0) {
      const float norm = sqrtf(sum_ax * sum_ax + sum_ay * sum_ay + sum_az * sum_az);
      if (norm > 1e-3f) {
        g_up_x = sum_ax / norm;
        g_up_y = sum_ay / norm;
        g_up_z = sum_az / norm;
        g_live_up_x = g_up_x;
        g_live_up_y = g_up_y;
        g_live_up_z = g_up_z;
        g_live_up_ok = true;
      }
    }
    if (valid_g > 0) {
      g_gyro_bias_x = sum_gx / (float)valid_g;
      g_gyro_bias_y = sum_gy / (float)valid_g;
      g_gyro_bias_z = sum_gz / (float)valid_g;
      g_gyro_z_bias = g_gyro_bias_x * g_up_x + g_gyro_bias_y * g_up_y + g_gyro_bias_z * g_up_z;
    } else {
      g_gyro_bias_x = g_gyro_bias_y = g_gyro_bias_z = 0.0f;
      g_gyro_z_bias = 0.0f;
    }
    g_yaw = 0.0f;
    g_yaw_last_us = micros();
#if USE_SPI_GYRO
    gyroFlushFIFO();
#endif
    char calib_msg[140];
    snprintf(calib_msg, sizeof(calib_msg),
             "Gyro bias=%.5f rad/s (%.3f deg/s) up=(%.3f,%.3f,%.3f) [g=%d/%d a=%d/%d]",
             g_gyro_z_bias, g_gyro_z_bias * 57.2958f,
             g_up_x, g_up_y, g_up_z, valid_g, N, valid_a, N);
#if ULTRA_ENABLE_WIFI
    webLog("info", "CALIB", calib_msg);
#endif
    DEBUG_PRINTF("[CALIB] %s\n", calib_msg);
    return;
  }
#endif
  float sum = 0.0f;
  int valid_samples = 0;
  for (int i = 0; i < N; ++i) {
    const float gz = readYawRateRaw_safe();
    if (!isnan(gz)) {
      sum += gz;
      valid_samples++;
    }
    delay(10);
  }
  if (valid_samples > 0) {
    g_gyro_z_bias = sum / (float)valid_samples;
    g_gyro_bias_z = g_gyro_z_bias;
  } else {
    g_gyro_z_bias = 0.0f; /* fallback if completely dead */
    g_gyro_bias_z = 0.0f;
  }
  g_gyro_bias_x = g_gyro_bias_y = 0.0f;
  g_yaw = 0.0f;  /* heading reference = boot heading; correct ONLY at power-on */
  g_yaw_last_us = micros();
#if USE_SPI_GYRO
  gyroFlushFIFO();
#endif
  /* Report calibration result to the web console once WiFi is up */
  char calib_msg[90];
  snprintf(calib_msg, sizeof(calib_msg), "Gyro bias=%.5f rad/s (%.3f deg/s)  MPU=%s [%d/%d ok]",
           g_gyro_z_bias, g_gyro_z_bias * 57.2958f, g_imu_ok ? "OK" : "MISSING", valid_samples, N);
#if ULTRA_ENABLE_WIFI
  webLog("info", "CALIB", calib_msg);
#endif
  DEBUG_PRINTF("[CALIB] %s\n", calib_msg);
}

/* Periodic bias-only re-calibration (Fix 2026-07-17):
 * Updates g_gyro_z_bias from a fresh 200-sample measurement but does NOT touch g_yaw.
 * This preserves the accumulated heading so the mapper keeps its reference if the car
 * is set down at a non-zero heading between mapping sessions.
 * Race-condition safe: aborts mid-measurement if g_mapping or g_calib_active turns TRUE
 * (the AsyncWebServer WS handler runs in a separate FreeRTOS task and can flip these
 * flags at any moment, including inside the delay(3) loops below). */
/* ── WiFi/web control state: defined here (before recalibrateBiasOnly) so that the
 * periodic re-cal abort guard can reference them without forward-declaration issues.
 * The remaining WiFi-only state (server, ws, jog, calib-move) follows in the WEB block. */
#if ULTRA_ENABLE_WIFI
static bool g_mapping = false;     /* mirrors map_start/map_stop for the status message */
static bool g_calib_active = false;/* set while a calib primitive move is executing */
static bool g_nav_mode = false;    /* true while ULTRA_MODE_NAV is active (gates jog/calib) */
static bool g_hy_active = false;   /* true when hybrid-streaming is transmitting */
static bool g_ota_active = false;  /* true when OTA is streaming (halts motors & FSM) */
static int  g_nav_target_x = -1, g_nav_target_y = -1; /* cached point-to-point target */
static bool g_nav_have_target = false;
static bool g_nav_coverage = false;/* cached full-coverage toggle (nav_coverage) */

enum CalibMode { CALIB_NONE, CALIB_MOVE_FWD, CALIB_MOVE_REV, CALIB_TURN_CW, CALIB_TURN_CCW };
static CalibMode g_calib_mode = CALIB_NONE;
static float g_calib_target_odom = 0.0f;
static float g_calib_start_yaw = 0.0f;
static uint32_t g_calib_start_enc = 0; /* left encoder count at turn start (encoder fallback) */
static int g_calib_turn_stable = 0;    /* ticks held within yaw_tolerance (mirrors imuTurn stable-count) */
static bool g_calib_turn_overshot = false;
static int  g_calib_initial_dir = 0;
static float g_calib_last_ang = 0.0f;
static uint32_t g_calib_start_time_ms = 0; /* timeout watchdog for calib moves */
static float    g_calib_turn_max_dt_s = 0.0f;
static uint16_t g_calib_turn_dt30_cnt = 0;
static bool     g_calib_turn_aborted  = false;
static float    g_calib_turn_gx_deg   = 0.0f;
static float    g_calib_turn_gy_deg   = 0.0f;
static float    g_calib_turn_gz_deg   = 0.0f;
static float    g_calib_turn_tilt_deg = 0.0f;
static float    g_calib_turn_scaled_deg = 0.0f;
static float    g_calib_turn_sum_dt_s = 0.0f;
static uint16_t g_calib_turn_ticks    = 0;
static uint16_t g_calib_turn_skip6    = 0;
static float    g_calib_turn_up0_x    = 0.0f, g_calib_turn_up0_y = 0.0f, g_calib_turn_up0_z = 1.0f;
static bool     g_calib_turn_up0_ok   = false;
/* HYBRID transport state (docs/19 §7/§10): outbound back-pressure window + session flag. */
static uint32_t g_hy_seq = 0;      /* monotonic chunk sequence number                 */
static int g_hy_unacked = 0;       /* chunks sent but not yet acked by the server      */
#define HY_MAX_UNACKED 8            /* pause the sweep once this many are in flight     */
/* webLog already forward-declared above (before calibrateGyroBias) — no duplicate here. */
#endif

/* Periodic bias-only re-calibration (Fix 2026-07-17):
 * Updates g_gyro_z_bias from a fresh 200-sample measurement but does NOT touch g_yaw.
 * This preserves the accumulated heading so the mapper keeps its reference if the car
 * is set down at a non-zero heading between mapping sessions.
 * Race-condition safe: aborts mid-measurement if g_mapping or g_calib_active turns TRUE
 * (the AsyncWebServer WS handler runs in a separate FreeRTOS task and can flip these
 * flags at any moment, including inside the delay(3) loops below).
 * Only compiled when WiFi is enabled; without WiFi there is no web control layer and
 * therefore no g_mapping / g_calib_active to check against. */
#if ULTRA_ENABLE_WIFI
static void recalibrateBiasOnly() {
  if (!g_imu_ok)
    return;
  const int N = 60;
  const float MPU6050_BIAS_SHIFT_THRESHOLD = 0.005f; /* 0.005 rad/s (~0.29 deg/s) rejects hand nudges while allowing real thermal drift */
  const float MAX_SAMPLE_SPREAD = 0.025f;            /* reject if max-min across 600ms exceeds vibration/noise band */
  const int MAX_CALIB_RETRIES = 3;
  
  int calib_retries = 0;
  float previous_gyro_bias = g_gyro_z_bias;
  
  while (calib_retries < MAX_CALIB_RETRIES) {
    float sum = 0.0f;
    float min_gz = 1e9f, max_gz = -1e9f;
    int valid_samples = 0;
    webLog("info", "CALIB", "Periodic gyro re-cal started - keep car STILL");

    const uint32_t start_enc_l = g_left_pulses;
    const uint32_t start_enc_r = g_right_pulses;
    bool moved_during_sampling = false;

    for (int i = 0; i < N; ++i) {
      /* Abort immediately if a manual calibration move starts (race-condition guard). */
      if (g_calib_active) {
        webLog("warn", "CALIB", "Periodic re-cal ABORTED (manual calib started)");
        return;
      }
      if (g_left_pulses != start_enc_l || g_right_pulses != start_enc_r) {
        moved_during_sampling = true;
        break;
      }
      const float gz = readYawRateRaw_safe();
      if (!isnan(gz)) {
        sum += gz;
        if (gz < min_gz) min_gz = gz;
        if (gz > max_gz) max_gz = gz;
        valid_samples++;
      }
      vTaskDelay(pdMS_TO_TICKS(10));
      g_last_loop_ms = millis();
    }

    if (moved_during_sampling) {
      webLog("warn", "CALIB", "Encoder movement detected during sampling. Waiting & retrying...");
      calib_retries++;
      for(int k=0; k<100; k++) { vTaskDelay(pdMS_TO_TICKS(10)); g_last_loop_ms = millis(); }
      continue;
    }
    
    if (valid_samples == 0) {
      webLog("warn", "CALIB", "I2C timeout/dead bus during calibration. Retrying...");
      calib_retries++;
      for(int k=0; k<100; k++) { vTaskDelay(pdMS_TO_TICKS(10)); g_last_loop_ms = millis(); }
      continue;
    }
    
    const float new_bias = sum / (float)valid_samples;
    const float bias_shift = fabsf(new_bias - previous_gyro_bias);
    const float sample_spread = max_gz - min_gz;
    
    if (bias_shift > MPU6050_BIAS_SHIFT_THRESHOLD || sample_spread > MAX_SAMPLE_SPREAD) {
      char warn[112];
      snprintf(warn, sizeof(warn), "WARN: Unnatural bias shift (%.4f) or motion spread (%.4f). Retrying...", bias_shift, sample_spread);
      webLog("warn", "CALIB", warn);
      calib_retries++;
      for(int k=0; k<100; k++) { vTaskDelay(pdMS_TO_TICKS(10)); g_last_loop_ms = millis(); }
      continue;
    }
    
    char rb[90];
    snprintf(rb, sizeof(rb), "Periodic re-cal done: bias %.5f->%.5f rad/s [%d/%d ok]",
             g_gyro_z_bias, new_bias, valid_samples, N);
    DEBUG_PRINTF("[RECAL] %s\n", rb);
    webLog("info", "CALIB", rb);
    g_gyro_z_bias = new_bias;
    /* g_yaw intentionally NOT reset - car may be at a non-zero heading. */
    /* g_yaw_last_us intentionally NOT reset - preserves dt continuity. */
#if USE_SPI_GYRO
    gyroFlushFIFO();
#endif
    return;
  }
  
  webLog("error", "CALIB", "ERROR: Gyro recal failed 3 times. Falling back to old bias.");
  g_gyro_z_bias = previous_gyro_bias;
}
#endif /* ULTRA_ENABLE_WIFI */


/* ── Non-blocking ranging — fires TRIG only; echo is captured in integer-only ISR ──────
 * Interleaves US_FRONT in a 6-slot schedule {F, L, R, F, FL, FR} at 35ms/slot:
 *   - US_FRONT refreshes every 105ms; L/R/FL/FR refresh every 210ms with wide beam separation.
 *   - Two-ping agreement filters single-ping dips/outliers on all sensors and double-bounces on F.
 *   - Diagonals (FL/FR) promote to 1.00m immediately on timeout (never freeze phantom obstacles);
 *     sides (L/R) and close front (F<=0.25m) debounce 1 timeout before promoting to 1.00m. */
static void serviceRanging(uint32_t now_ms) {
  enum PendingKind : uint8_t { PEND_NONE = 0, PEND_DIP = 1, PEND_UP = 2 };
  static uint32_t    s_last_trig_ms = 0;
  static uint32_t    s_last_trig_us = 0;
  static PendingKind s_pending_kind[US_COUNT] = {};
  static float       s_pending_m[US_COUNT]    = {};
  static uint8_t     s_timeout_count[US_COUNT] = {};

  const uint32_t now_us = micros();
  for (int s = 0; s < US_COUNT; s++) {
    bool ready = false;
    uint32_t dur = 0;
    bool timed_out = false;
    bool had_short_pulse = false;

    portDISABLE_INTERRUPTS();
    if (g_echo_ready[s]) {
      ready = true;
      dur = g_echo_dur_us[s];
      g_echo_ready[s] = false;
      g_echo_short_pulse[s] = false;
    } else if ((g_echo_pending[s] && (uint32_t)(now_us - g_echo_rise_us[s]) > US_ECHO_TIMEOUT_US) ||
               (g_active_sensor == s && s_last_trig_us != 0 && (uint32_t)(now_us - s_last_trig_us) > US_ECHO_TIMEOUT_US + 3000UL)) {
      g_echo_pending[s] = false;
      had_short_pulse = g_echo_short_pulse[s];
      g_echo_short_pulse[s] = false;
      if (g_active_sensor == s) g_active_sensor = -1;
      timed_out = true;
    }
    portENABLE_INTERRUPTS();

    const bool fast_in_place_turn = (fabsf(g_curr_cmd_lin) < 0.05f) && (fabsf(g_curr_cmd_ang) >= 0.25f);
    const bool spike_guard_active = (g_mapping || g_nav_mode || fabsf(g_curr_cmd_lin) > 0.05f) &&
                                    !fast_in_place_turn;
    const float cache = g_range_cache_m[s];

    if (ready) {
      s_timeout_count[s] = 0;
      float m = (float)dur * 0.0001715f; /* us * 0.0343 cm/us / 2 / 100 cm/m */
      if (m < 0.02f)              m = ULTRA_RANGE_WALL_M;
      if (m > ULTRA_RANGE_OPEN_M) m = ULTRA_RANGE_OPEN_M;

      /* Symmetric 2-ping agreement for sudden dips (all sensors) and close-front
       * double-bounce upward jumps (F <= 0.20m -> >= 0.35m while driving forward).
       * Kept active even when open space (1.00m) came from timeouts, so single-ping
       * stray/crosstalk echoes in open space cannot falsely drop side readings. */
      const float drop = cache - m;
      const bool sudden_dip = (m <= 0.28f && drop >= 0.10f) ||
                              (m <= 0.55f && drop >= 0.25f) ||
                              (cache >= 0.70f && m <= 0.55f);
      const bool front_up_jump = (s == US_FRONT) && (fabsf(g_curr_cmd_lin) > 0.05f) &&
                                 (cache <= 0.20f) && (m >= 0.35f);

      if (spike_guard_active && sudden_dip) {
        const bool same_dip = (s_pending_kind[s] == PEND_DIP) &&
                              (fabsf(m - s_pending_m[s]) <= 0.12f || (m <= 0.28f && s_pending_m[s] <= 0.28f));
        if (same_dip) {
          s_pending_kind[s] = PEND_NONE;
          g_range_cache_m[s] = m;
        } else {
          s_pending_kind[s] = PEND_DIP;
          s_pending_m[s] = m;
        }
      } else if (spike_guard_active && front_up_jump) {
        if (s_pending_kind[s] == PEND_UP && s_pending_m[s] >= 0.35f) {
          s_pending_kind[s] = PEND_NONE;
          g_range_cache_m[s] = m;
        } else {
          s_pending_kind[s] = PEND_UP;
          s_pending_m[s] = m;
        }
      } else {
        s_pending_kind[s] = PEND_NONE;
        g_range_cache_m[s] = m;
      }
    } else if (timed_out) {
      if (had_short_pulse && spike_guard_active && cache <= 0.25f) {
        /* 60..150us contact echo while already <= 0.25m from obstacle: confirm on 2nd ping
         * as wall contact (0.02m) instead of promoting <=2.5cm blind zone to 1.00m open! */
        s_timeout_count[s] = 0;
        if (s_pending_kind[s] == PEND_DIP && s_pending_m[s] <= 0.05f) {
          s_pending_kind[s] = PEND_NONE;
          g_range_cache_m[s] = 0.02f;
        } else {
          s_pending_kind[s] = PEND_DIP;
          s_pending_m[s] = 0.02f;
        }
      } else {
        s_pending_kind[s] = PEND_NONE;
        const bool is_side = (s == US_LEFT || s == US_RIGHT);
        const bool hold_timeout = spike_guard_active &&
                                  ((is_side && cache < 0.60f && s_timeout_count[s] < 1) ||
                                   (s == US_FRONT && cache <= 0.25f && s_timeout_count[s] < 1));
        if (hold_timeout) {
          s_timeout_count[s]++;
        } else {
          s_timeout_count[s] = 0;
          g_range_cache_m[s] = ULTRA_RANGE_OPEN_M;
        }
      }
    }
  }

  /* Trigger next sensor every 35ms in interleaved schedule {F, L, FR, F, R, FL}
   * (105ms US_FRONT rate, 210ms for L/R/FL/FR, 105ms separation between L<->R and FL<->FR
   * to prevent cross-talk / late room echoes, 7ms guard over 28ms timeout window). */
  static const int kUsSchedule[6] = {
    US_FRONT, US_LEFT, US_FRONT_RIGHT, US_FRONT, US_RIGHT, US_FRONT_LEFT
  };
  if (s_last_trig_ms == 0 || (uint32_t)(now_ms - s_last_trig_ms) >= 35UL) {
    s_last_trig_ms = now_ms;
    s_last_trig_us = now_us;
    const int i = kUsSchedule[g_range_rr];
    portDISABLE_INTERRUPTS();
    g_echo_pending[i]     = false;
    g_echo_ready[i]       = false;
    g_echo_short_pulse[i] = false;
    g_active_sensor       = i; /* Open the ISR gate for this specific sensor */
    portENABLE_INTERRUPTS();
    digitalWrite(US_TRIG[i], LOW);
    delayMicroseconds(3);
    digitalWrite(US_TRIG[i], HIGH);
    delayMicroseconds(10);
    digitalWrite(US_TRIG[i], LOW);
    g_range_rr = (g_range_rr + 1) % 6;
  }
}

/* ───────────────────────────── HAL callbacks ─────────────────────────────────────── */
static float hal_read_distance_m(ultra_sensor_id_t sensor) {
  return (sensor >= 0 && sensor < US_COUNT) ? g_range_cache_m[sensor] : ULTRA_RANGE_OPEN_M;
}

#if USE_SPI_GYRO
/* Drain buffered 100Hz gyro frames from BMI323 2KB FIFO (max 341 frames = 3.41s)
 * after a CPU stall (>80ms), returning total integrated yaw delta in radians. */
static bool integrateGyroFIFO_onFreeze(float gyro_scale, float &dyaw_out, uint16_t &frames_out) {
  dyaw_out = 0.0f;
  frames_out = 0;
  if (!g_imu_ok) return false;

  const uint16_t fill_words = gyroSPI_readWord(BMI323_REG_FIFO_FILL) & 0x07FF;
  if (fill_words < 3 || fill_words >= 1020) {
    gyroFlushFIFO();
    return false;
  }

  const uint16_t n_frames = fill_words / 3;
  const float scale = (float)M_PI / (180.0f * 131.072f);
  constexpr float kFrameDt = 0.010f; /* BMI323_GYR_CONFIG = 100 Hz ODR */

  g_imu_spi.beginTransaction(kImuSPI);
  digitalWrite(IMU_SPI_CS, LOW);
  g_imu_spi.transfer(BMI323_REG_FIFO_DATA | 0x80);
  g_imu_spi.transfer(0); /* dummy byte */

  float accum_dyaw = 0.0f;
  uint16_t valid = 0;
  for (uint16_t i = 0; i < n_frames; ++i) {
    const uint8_t x_lo = g_imu_spi.transfer(0);
    const uint8_t x_hi = g_imu_spi.transfer(0);
    const uint8_t y_lo = g_imu_spi.transfer(0);
    const uint8_t y_hi = g_imu_spi.transfer(0);
    const uint8_t z_lo = g_imu_spi.transfer(0);
    const uint8_t z_hi = g_imu_spi.transfer(0);
    const int16_t rx = (int16_t)((uint16_t)x_lo | ((uint16_t)x_hi << 8));
    const int16_t ry = (int16_t)((uint16_t)y_lo | ((uint16_t)y_hi << 8));
    const int16_t rz = (int16_t)((uint16_t)z_lo | ((uint16_t)z_hi << 8));
    if (rx == INT16_MIN || ry == INT16_MIN || rz == INT16_MIN) continue;

    const float gx = (float)rx * scale;
    const float gy = (float)ry * scale;
    const float gz = (float)rz * scale;
    const float raw_yaw_rate = g_tilt_comp_enabled
                                 ? (gx * g_up_x + gy * g_up_y + gz * g_up_z)
                                 : gz;
    const float rate = (raw_yaw_rate - g_gyro_z_bias) * gyro_scale;
    const float frame_dyaw = GYRO_Z_SIGN * rate * kFrameDt;
    if (fabsf(rate) <= 10.0f && fabsf(frame_dyaw * 57.2958f) <= 5.0f) {
      accum_dyaw += frame_dyaw;
      ++valid;
    }
  }
  digitalWrite(IMU_SPI_CS, HIGH);
  g_imu_spi.endTransaction();
  gyroFlushFIFO();

  if (valid == 0) return false;
  dyaw_out = accum_dyaw;
  frames_out = valid;
  return true;
}
#endif

static float hal_read_yaw_rad(void) {
  if (g_imu_ok) {
    const uint32_t prev_us = g_yaw_last_us;
    /* Guard against rapid re-entry (<6ms): BMI323 hardware ODR is 10ms (100Hz).
     * If called again within <6ms (e.g. 10ms turn tick + 50ms loop collision),
     * return current g_yaw without polling early and triggering a false ZOH. */
    if (prev_us > 0 && (micros() - prev_us < 6000UL)) {
#if ULTRA_ENABLE_WIFI
      if (g_calib_active && (g_calib_mode == CALIB_TURN_CW || g_calib_mode == CALIB_TURN_CCW)) {
        ++g_calib_turn_skip6;
      }
#endif
      g_last_yaw_dt_s = 0.0f;
      return g_yaw;
    }
    const float gz = readYawRateRaw_safe();
    const uint32_t sample_us = micros();
    const bool i2c_recovered = (g_yaw_last_us != prev_us);
    float dt;
    if (i2c_recovered) {
      /* readGyroZ_safe() ran gyroInit() + settling delay and already reset g_yaw_last_us.
       * Preserve its timestamp and skip integration on this recovery tick (avoids uint32 underflow). */
      dt = 0.0f;
    } else {
      dt = (prev_us == 0) ? 0.0f : (sample_us - prev_us) * 1e-6f;
      g_yaw_last_us = sample_us;
    }

    static float s_last_good_rate = 0.0f;
    static float s_yaw_prev       = 0.0f; /* yaw at START of this tick, for jump detection */
    float rate = 0.0f;

    /* ── Anomaly flags (evaluated before integration, logged after) ── */
    /* Physical sanity gate: reject corrupted ADC/I2C/SPI readings (>10.0 rad/s ≈ 573°/s, NaN, Inf).
     * The physical DC motors cannot rotate the loaded chassis faster than ~1.0 rad/s. */
    const bool rate_insane   = isnan(gz) || isinf(gz) || (fabsf(gz - g_gyro_z_bias) > 10.0f);
    const bool zoh_active    = rate_insane;
    const bool dt_overrun    = (dt > 0.080f);                        /* >80 ms tick */
    const float raw_dt       = dt;                                   /* preserve real elapsed dt for logs */
    g_last_yaw_dt_s          = raw_dt;
    const bool zoh_mid_turn  = zoh_active && (fabsf(g_curr_cmd_ang) > 0.01f);

    bool fifo_recovered = false;
    float fifo_dyaw = 0.0f;
    uint16_t fifo_frames = 0;

    if (dt_overrun) {
#if USE_SPI_GYRO
      ultra_config_t cfg_fifo;
      ultra_get_config(&cfg_fifo);
      const float gscale = (cfg_fifo.imu_gyro_scale >= 0.5f && cfg_fifo.imu_gyro_scale <= 1.5f)
                               ? cfg_fifo.imu_gyro_scale : 1.0f;
      if (integrateGyroFIFO_onFreeze(gscale, fifo_dyaw, fifo_frames)) {
        fifo_recovered = true;
      }
#endif
      dt = 0.0f;
    } else {
#if USE_SPI_GYRO
      gyroFlushFIFO();
#endif
    }

    if (zoh_active) {
      /* I2C read failed or rate exceeded physical plausibility (>10 rad/s).
       * Zero-Order Hold: assume the angular velocity is the same as the last
       * successful read, rather than integrating corrupted spikes or dropping dt. */
      rate = s_last_good_rate;
      g_last_gyro_rate = rate;
    } else {
      ultra_config_t cfg_scale;
      ultra_get_config(&cfg_scale);
      const float gyro_scale = (cfg_scale.imu_gyro_scale >= 0.5f && cfg_scale.imu_gyro_scale <= 1.5f)
                                   ? cfg_scale.imu_gyro_scale
                                   : 1.0f;
      rate = (gz - g_gyro_z_bias) * gyro_scale;
      s_last_good_rate = rate;
      g_last_gyro_rate = rate;

      /* ── Adaptive EWMA bias update ───────────────────────────────────────────────────
       * Only update bias on SUCCESSFUL reads AND when the wheels are truly stopped.
       *
       * FIX: loop() runs at 25Hz, but encoders at 0.5m/s only tick at ~14Hz. This means
       * wheels_still evaluated to TRUE 50% of the time while driving straight! The
       * estimator was actively absorbing physical driving vibration as "bias", causing
       * massive artificial drift.
       * Added a hard gate on g_curr_cmd_lin == 0 so bias only updates when parked. */
      const uint32_t cur_l = g_left_pulses;
      const uint32_t cur_r = g_right_pulses;
      const bool wheels_still = (cur_l == g_ewma_enc_snap_l) && (cur_r == g_ewma_enc_snap_r);
      g_ewma_enc_snap_l = cur_l;
      g_ewma_enc_snap_r = cur_r;

      const bool is_commanded_stop = (fabsf(g_curr_cmd_lin) < 0.01f) && (fabsf(g_curr_cmd_ang) < 0.01f);
      /* Use BIAS-CORRECTED rate (not raw gz) for the rotation gate.
       * Raw gz includes the bias itself (~0.024 rad/s) so checking gz < 0.05
       * could pass even during slow real rotation. The corrected rate is centred
       * on zero, so any real motion clearly exceeds the 0.02 rad/s threshold.
       * 0.02 rad/s ≈ 1.1 deg/s — well above sensor noise (~0.005 rad/s)
       * but well below the slowest turn we ever command. */
      const bool not_rotating = (fabsf(rate) < 0.02f);

      static uint32_t s_stop_since_ms = 0;
      if (is_commanded_stop && wheels_still && not_rotating) {
        if (s_stop_since_ms == 0) {
          s_stop_since_ms = millis();
        } else if (millis() - s_stop_since_ms > 1000) {
          /* Only update bias after 1000ms of absolute physical stillness. This prevents
           * deceleration spikes during brief mid-block yaw corrections or FSM state
           * transitions from corrupting the bias. */
          g_gyro_z_bias = (1.0f - 0.005f) * g_gyro_z_bias + 0.005f * gz;
          g_gyro_bias_x = (1.0f - 0.005f) * g_gyro_bias_x + 0.005f * g_last_raw_gx;
          g_gyro_bias_y = (1.0f - 0.005f) * g_gyro_bias_y + 0.005f * g_last_raw_gy;
          g_gyro_bias_z = (1.0f - 0.005f) * g_gyro_bias_z + 0.005f * g_last_raw_gz;
        }
      } else {
        s_stop_since_ms = 0;
      }
    }

    s_yaw_prev = g_yaw;
    g_yaw += fifo_recovered ? fifo_dyaw : (GYRO_Z_SIGN * rate * dt);
    while (g_yaw >  (float)M_PI) g_yaw -= 2.0f * (float)M_PI;
    while (g_yaw <= -(float)M_PI) g_yaw += 2.0f * (float)M_PI;

    float dyaw_rad = g_yaw - s_yaw_prev;
    while (dyaw_rad >  (float)M_PI) dyaw_rad -= 2.0f * (float)M_PI;
    while (dyaw_rad <= -(float)M_PI) dyaw_rad += 2.0f * (float)M_PI;
    const float dyaw_deg = dyaw_rad * 57.2958f;
    const bool  yaw_jump = !fifo_recovered && (fabsf(dyaw_deg) > 5.0f);   /* >5° in one 50ms tick is physically impossible */

    if (yaw_jump) {
      /* CRITICAL FIX: Discard and revert the jump!
       * Allowing an unphysical spike to corrupt g_yaw permanently rotates the
       * robot's coordinate system, causing all subsequent turns and straight drives to tilt. */
      g_yaw = s_yaw_prev;
    }

#if ULTRA_ENABLE_WIFI
    if (!yaw_jump && g_calib_active &&
        (g_calib_mode == CALIB_TURN_CW || g_calib_mode == CALIB_TURN_CCW)) {
      constexpr float kRadToDeg = 57.2957795f;
      g_calib_turn_sum_dt_s   += dt;
      ++g_calib_turn_ticks;
      g_calib_turn_scaled_deg += GYRO_Z_SIGN * rate * dt * kRadToDeg;
      if (!zoh_active) {
        g_calib_turn_tilt_deg += GYRO_Z_SIGN * (gz - g_gyro_z_bias) * dt * kRadToDeg;
        g_calib_turn_gx_deg   += (g_last_raw_gx - g_gyro_bias_x) * dt * kRadToDeg;
        g_calib_turn_gy_deg   += (g_last_raw_gy - g_gyro_bias_y) * dt * kRadToDeg;
        g_calib_turn_gz_deg   += GYRO_Z_SIGN * (g_last_raw_gz - g_gyro_bias_z) * dt * kRadToDeg;
      }
    }
    /* ── Gyro telemetry logging → ultra_download.log ──────────────────────────────────
     *
     * TWO tiers so the log does not flood with 20Hz info lines in normal operation:
     *
     * TIER 1 — ANOMALY (warn, always emitted immediately):
     *   Fires on any of:
     *     ZOH during active turn  → [ZOH_TURN]  I2C failed while cmd_ang ≠ 0
     *     Tick overrun >80ms      → [DT_OVERRUN] loop() blocked (US pulse? recovery?)
     *     Single-tick jump >5°    → [YAW_JUMP]   physics-impossible heading step
     *   Each line includes the full internal state snapshot so you can correlate with
     *   the GYRO_WARN [I2C_RECOVER] line that may precede it.
     *
     * TIER 2 — NORMAL TICK (info, throttled to ~2Hz):
     *   Continuous trace of gz/bias/rate/yaw/dt during normal operation.
     *   Gives context around anomalies in the downloaded log. */

    /* TIER 1 — anomaly lines (throttled to max 4Hz to prevent AsyncTCP buffer exhaustion) */
    static uint32_t s_last_zoh_warn_ms = 0;
    if (zoh_mid_turn) {
      if (g_gyro_fail_count > 10) {
        g_gyro_abort_turn = true;
      }
      const uint32_t now_zoh_ms = millis();
      if (now_zoh_ms - s_last_zoh_warn_ms >= 250) {
        s_last_zoh_warn_ms = now_zoh_ms;
        char amsg[128];
        snprintf(amsg, sizeof(amsg),
                 "[ZOH_TURN] IMU sample unavailable mid-turn! cmd_ang=%.3f  ZOH_rate=%.4f  dt=%.3fs  yaw=%.2fdeg  spi_frozen=%u",
                 g_curr_cmd_ang, s_last_good_rate, raw_dt, g_yaw * 57.2958f, (unsigned)g_gyro_fail_count);
        webLog("warn", "GYRO_WARN", amsg);
      }
    }
    static uint32_t s_last_dt_warn_ms = 0;
    if (dt_overrun) {
      const uint32_t now_dt_ms = millis();
      if (now_dt_ms - s_last_dt_warn_ms >= 250) {
        s_last_dt_warn_ms = now_dt_ms;
        char amsg[160];
        if (fifo_recovered) {
          snprintf(amsg, sizeof(amsg),
                   "[FIFO_RECOVER] dt=%.3fs (>80ms) — integrated %u BMI323 FIFO frames (Δyaw=%.2fdeg)  yaw=%.2fdeg",
                   raw_dt, (unsigned)fifo_frames, fifo_dyaw * 57.2958f, g_yaw * 57.2958f);
        } else {
          snprintf(amsg, sizeof(amsg),
                   "[DT_SKIP] dt=%.3fs (>80ms) — integration skipped (ZOH hold)  yaw=%.2fdeg  gz=%s  rate=%.4f  cmd_ang=%.3f  spi_frozen=%u",
                   raw_dt, g_yaw * 57.2958f, zoh_active ? "NAN(ZOH)" : "ok", rate, g_curr_cmd_ang, (unsigned)g_gyro_fail_count);
        }
        webLog("warn", "GYRO_WARN", amsg);
      }
    }
    if (yaw_jump) {
      char amsg[160];
      snprintf(amsg, sizeof(amsg),
               "[YAW_JUMP] Δyaw=%.2fdeg in one tick! REVERTED & DISCARDED  yaw_reverted=%.2f  rate=%.4f  dt=%.3fs  ZOH=%d",
               dyaw_deg, g_yaw * 57.2958f, rate, raw_dt, (int)(zoh_active || dt_overrun));
      webLog("warn", "GYRO_WARN", amsg);
    }

    /* TIER 2 — normal 2Hz trace */
    static uint32_t s_gyro_log_last_ms = 0;
    const uint32_t now_ms = millis();
    if (now_ms - s_gyro_log_last_ms >= 500) {
      s_gyro_log_last_ms = now_ms;
      char nmsg[128];
      snprintf(nmsg, sizeof(nmsg),
               "gz=%.5f  bias=%.5f  rate=%.5f  yaw=%.2fdeg  dt=%.3fs  ZOH=%d  cmd_ang=%.3f  spi_frozen=%u",
               zoh_active ? 0.0f : gz, g_gyro_z_bias,
               rate, g_yaw * 57.2958f, raw_dt, (int)(zoh_active || dt_overrun),
               g_curr_cmd_ang, (unsigned)g_gyro_fail_count);
      webLog("info", "GYRO", nmsg);
    }
#endif /* ULTRA_ENABLE_WIFI */
  }
  return g_yaw;
}


static float hal_read_odom_m(void) {
#if ENC_SINGLE_SIDE
  const uint32_t lnow = g_left_pulses;
  const uint32_t dl   = lnow - g_odom_left_last;
  g_odom_left_last    = lnow;
  g_odom_last_tot     = lnow;
  const uint32_t d_eff = dl;
#else
  const uint32_t lnow = g_left_pulses;
  const uint32_t rnow = g_right_pulses;
  const uint32_t dl   = lnow - g_odom_left_last;  /* delta this tick */
  const uint32_t dr   = rnow - g_odom_right_last;
  g_odom_left_last  = lnow;
  g_odom_right_last = rnow;
  g_odom_last_tot   = lnow + rnow; /* keep in sync for legacy readers */

  uint32_t d_eff;
  if (dl == 0 && dr == 0) {
    d_eff = 0;                          /* both stopped */
  } else if (dl == 0) {
    d_eff = dr;                         /* left silent */
  } else if (dr == 0) {
    d_eff = dl;                         /* right silent - use left alone */
  } else if (dl > dr * 2u) {
    d_eff = dr;                         /* left > 2x right -> trust right */
  } else if (dr > dl * 2u) {
    d_eff = dl;                         /* right > 2x left -> trust left */
  } else {
    d_eff = (dl + dr) >> 1u;            /* normal average */
  }
#endif

  /* Hold g_drive_sign during post-stop deceleration coasting so slow-tick pulses
   * (>50 ms apart on low-CPR discs) are integrated instead of dropped on the first
   * zero-delta tick. Only clear once wheels have been quiet for >= 400 ms with lin == 0
   * (pure in-place turns already clear g_drive_sign = 0 in hal_set_velocity/turn). */
  static uint32_t s_last_lin_motion_ms = 0;
  const uint32_t odom_now_ms = millis();
  if (d_eff > 0 || fabsf(g_curr_cmd_lin) >= 1e-4f) {
    s_last_lin_motion_ms = odom_now_ms;
  } else if ((uint32_t)(odom_now_ms - s_last_lin_motion_ms) >= 400UL) {
    g_drive_sign = 0; /* wheels at full rest: clear coasting sign */
  }

  ultra_config_t c;
  ultra_get_config(&c);
  
  if (g_drive_sign != 0) {
      g_odom_m += (double)g_drive_sign * (double)d_eff * (double)c.metres_per_tick;
  }
  /* If g_drive_sign == 0 (in-place turn), we intentionally ignore encoder ticks.
   * A differential drive robot turning in place should not accumulate forward
   * scalar odometry, otherwise the 1D FSM block gates trigger prematurely
   * and absolute pose drifts backwards. */
  return (float)g_odom_m;
}

/* ── Per-side start-delay (stiff-motor fix) ────────────────────────────────────────────
 * When motors transition stopped→moving, each motor's PWM is held at 0 for a configurable
 * number of milliseconds before being released.  Per-motor delays layer on top of per-side
 * delays: effective enable time = max(per_side_deadline, per_motor_deadline).
 * Per-motor stop delays allow silencing a high-inertia motor early so all wheels stop together.
 * All delays are tunable live from the web config panel (no reflash needed). */
static uint32_t g_fl_enable_ms = 0; /* FL enabled when millis() >= this */
static uint32_t g_rl_enable_ms = 0; /* RL enabled when millis() >= this */
static uint32_t g_fr_enable_ms = 0; /* FR enabled when millis() >= this */
static uint32_t g_rr_enable_ms = 0; /* RR enabled when millis() >= this */
static uint32_t g_fl_stop_ms   = 0; /* FL silenced when millis() >= this (0 = never) */
static uint32_t g_rl_stop_ms   = 0; /* RL silenced when millis() >= this (0 = never) */
static uint32_t g_fr_stop_ms   = 0; /* FR silenced when millis() >= this (0 = never) */
static uint32_t g_rr_stop_ms   = 0; /* RR silenced when millis() >= this (0 = never) */
static bool     g_was_moving   = false;
static bool     g_turn_motors_stopped = false; /* set true after first hal_set_velocity(0,0) in HOLD; cleared at turn start */

/* ── PCA9685 motor helpers ───────────────────────────────────────────────────────────── */

/* Drive a PCA9685 channel fully HIGH (4095) or fully LOW (0) — used for IN1–IN4 direction. */
static inline bool pcaDigital(uint8_t ch, bool high) {
  return pcaI2C_setPin(ch, high ? 4095 : 0);
}

/* Write an 8-bit PWM value (0–255) to a PCA9685 channel, scaled to 12-bit (0–4095). */
static inline bool pcaPwm(uint8_t ch, int pwm8) {
  if (pwm8 <= 0)   return pcaI2C_setPin(ch, 0);
  if (pwm8 >= 255) return pcaI2C_setPin(ch, 4095);
  return pcaI2C_setPin(ch, (uint16_t)((uint32_t)pwm8 * 4095u / 255u));
}

/* Map a 0–1 magnitude through a motor's [min_pwm, max_pwm] transfer curve.
 * mag=0  → 0 (stopped),   mag>0 → linearly interpolated within [min_pwm, max_pwm].
 * This replaces the old single MOTOR_MIN_PWM floor for all motors. */
static inline int applyMotorCurve(float mag, float min_pwm, float max_pwm) {
  if (mag <= 0.0f)  return 0;
  if (mag >  1.0f)  mag = 1.0f;
  const float out = min_pwm + (max_pwm - min_pwm) * mag;
  return constrain((int)(out + 0.5f), 0, 255);
}

static bool     g_motor_coast_latched = false; /* true after DRV8871 IN1=IN2=0 coast is latched */
static bool     g_motor_brake_latched = false; /* true while DRV8871 IN1=IN2=4095 short-brake is latched */
static bool     g_turn_active = false;         /* true while a pure turn owns the motors */
static bool     g_turn_creep_driven = false;   /* true once creep motor pulses have driven this turn */

static const uint8_t kMotorPwmPins[8] = {
  PCA_L1_IN1, PCA_L1_IN2, PCA_L1_IN3, PCA_L1_IN4,
  PCA_L2_IN1, PCA_L2_IN2, PCA_L2_IN3, PCA_L2_IN4
};

/* Silences / coasts all 4 motors on DRV8871.
 * Only sets g_motor_coast_latched when all 8 I2C channel writes succeed so any
 * transient bus drop is automatically retried on the very next tick. */
static inline void cutAllMotorPwm() {
  bool all_ok = true;
  for (uint8_t i = 0; i < 8; i++) {
    if (!pcaPwm(kMotorPwmPins[i], 0)) all_ok = false;
  }
  g_motor_coast_latched = all_ok;
  g_motor_brake_latched = false;
}

/* Coast all 4 motors on DRV8871 (IN1=0, IN2=0). Latch avoids repeating
 * 8 I2C writes on consecutive 10ms ticks once coast is already confirmed. */
static inline void coastAllMotors() {
  if (g_motor_coast_latched) return;
  cutAllMotorPwm();
}

/* Active H-bridge brake on DRV8871 (IN1=4095, IN2=4095 shorts motor windings).
 * Engaged ONLY after creep-zone motor pulses (never during FAST -> CREEP coast-down).
 * Only latches once all 8 I2C writes succeed. */
static inline void brakeAllMotors() {
  if (g_motor_brake_latched) return;
  bool all_ok = true;
  for (uint8_t i = 0; i < 8; i++) {
    if (!pcaDigital(kMotorPwmPins[i], true)) all_ok = false;
  }
  g_motor_brake_latched = all_ok;
  g_motor_coast_latched = false;
}

/* Drive one physical motor via DRV8871 (IN1 and IN2 PWM/direction lines).
 * All signals go through the PCA9685 — no direct ESP32 GPIO writes for motor control.
 *
 * pca_in1/in2  : PCA9685 channels for the DRV8871 IN1/IN2 inputs.
 * pca_ena      : PCA9685 channel for legacy L298N ENA/ENB (silenced to 0).
 * v_mps        : commanded wheel speed in m/s (signed; negative = reverse).
 * pwm_trim     : additive PWM offset (per-side trim + per-motor individual trim).
 * enable_at_ms : millis() timestamp — PWM held 0 until this time (start-delay).
 * stop_at_ms   : millis() timestamp — PWM forced 0 after this time (stop-early, 0=off).
 * min_pwm      : pickup-from-idle floor for this motor (from motor curve config).
 * max_pwm      : full-speed ceiling for this motor (from motor curve config).
 */
static void setMotorPwmDir(const char* name, uint8_t pca_in1, uint8_t pca_in2,
                           uint8_t pca_ena,
                           float v_mps, int pwm_trim,
                           uint32_t enable_at_ms, uint32_t stop_at_ms,
                           float min_pwm, float max_pwm) {
  ultra_config_t cfg_live;
  ultra_get_config(&cfg_live);
  float vmax = cfg_live.speed_mps > 0.1f ? cfg_live.speed_mps : 2.50f;
  float mag = fabsf(v_mps) / vmax;

  if (mag > 1.0f) mag = 1.0f;
  int pwm = applyMotorCurve(mag, min_pwm, max_pwm);
  /* Per-motor trim: additive offset applied after curve (does not affect zero/stopped state). */
  if (pwm > 0) {
    pwm += pwm_trim;
    if (pwm > 255) pwm = 255;
    if (pwm < 0)   pwm = 0;
  }
  const uint32_t now_ms = millis();
  /* Start-delay: hold at 0 until enable_at_ms. */
  if (pwm > 0 && now_ms < enable_at_ms) {
    pwm = 0;
    DEBUG_PRINTF("[MOTOR %s] START DELAY ACTIVE: holding at 0 (now=%u < enable=%u)\n", name, now_ms, enable_at_ms);
  }
  /* Stop-early: silence this motor once its stop deadline passes (0 = disabled). */
  if (pwm > 0 && stop_at_ms > 0 && now_ms >= stop_at_ms) {
    pwm = 0;
    DEBUG_PRINTF("[MOTOR %s] STOP EARLY ACTIVE: cut to 0 (now=%u >= stop=%u)\n", name, now_ms, stop_at_ms);
  }

  /* DRV8871 2-pin H-Bridge Control:
   * Stopped / Idle (pwm == 0 or |v_mps| < 1e-4): both IN1 and IN2 must be 0 (Coast/Stop).
   * Forward (v_mps >= 0): IN1 = PWM, IN2 = 0.
   * Reverse (v_mps <  0): IN1 = 0,   IN2 = PWM.
   */
  g_motor_coast_latched = false;
  g_motor_brake_latched = false;
  if (pwm <= 0 || fabsf(v_mps) < 1e-4f) {
    pcaPwm(pca_in1, 0);
    pcaPwm(pca_in2, 0);
  } else if (v_mps >= 0.0f) {
    pcaPwm(pca_in1, pwm);
    pcaPwm(pca_in2, 0);
  } else {
    pcaPwm(pca_in1, 0);
    pcaPwm(pca_in2, pwm);
  }

  /* Legacy ENA/ENB channel is silenced once at init/recovery (saves 4 I2C writes/tick) */
  (void)pca_ena;
}

/* Forward declaration for pure turn interception in hal_set_velocity */
static void hal_set_turn_direct(float ang, float turn_max_vel, const ultra_config_t &cfg, bool is_creep);

/* Drive a pure turn in creep mode, or govern speed when angular rate exceeds creep ceiling.
 * During initial FAST -> CREEP coast-down (g_turn_creep_driven == false), let the chassis
 * coast (IN1=0, IN2=0) without slamming short-brake. Once creep pulses step in
 * (g_turn_creep_driven == true), engage active short-brake after creep corrections. */
static inline bool driveCreepTurnOrStop(float creep_ang, const ultra_config_t &cfg) {
  const float lim = cfg.turn_creep_vel * 1.5f;
  const float rate_limit = (lim > 0.06f) ? lim : 0.06f;
  if (fabsf(g_last_gyro_rate) > rate_limit) {
    g_turn_active = true;
    if (g_turn_creep_driven) {
      brakeAllMotors();
    } else {
      coastAllMotors();
    }
    return false;
  }
  hal_set_turn_direct(creep_ang, cfg.turn_max_vel, cfg, true);
  return true;
}

/* Slew-rate limiter / soft-start acceleration ramp on linear velocity:
 * When accelerating from a standstill or lower speed, ramp linear_mps over ~200ms
 * (max acceleration = 2.5 m/s²). This eliminates the sudden stall inrush current spike
 * from all 4 DC motors that causes initial chassis twisting on single-encoder hardware.
 * Deceleration (braking / stopping) is applied immediately without lag for obstacle safety. */
static void hal_set_velocity(float linear_mps, float angular_radps) {
  g_curr_cmd_lin = linear_mps;
  g_curr_cmd_ang = angular_radps;
  if (linear_mps > 1e-4f) {
    g_drive_sign = 1;
  } else if (linear_mps < -1e-4f) {
    g_drive_sign = -1;
  } else if (fabsf(angular_radps) >= 1e-3f) {
    /* Pure in-place turn: ignore encoder ticks so 1D odometry does not accumulate */
    g_drive_sign = 0;
  }
  /* When linear_mps == 0 and angular_radps == 0 (straight-line coast or pause between blocks):
   * keep previous g_drive_sign so forward/reverse coasting ticks while decelerating to a stop
   * are preserved until the wheels actually stop (handled in hal_read_odom_m). */

  const uint32_t now = millis();
  static float s_ramped_lin = 0.0f;
  static uint32_t s_last_ramp_ms = 0;

  if (s_last_ramp_ms == 0) {
    s_last_ramp_ms = now;
  }
  const float dt_s = (now >= s_last_ramp_ms) ? ((now - s_last_ramp_ms) * 0.001f) : 0.05f;
  s_last_ramp_ms = now;
  const float clamped_dt = (dt_s > 0.100f) ? 0.05f : (dt_s < 0.001f ? 0.001f : dt_s);
  const float max_accel = 2.5f; /* 2.5 m/s² -> ramps 0 to 0.5 m/s in 200 ms */
  const float max_step = max_accel * clamped_dt;

  if (fabsf(linear_mps) < 1e-4f) {
    /* Commanded stop or pure turn: reset ramped speed immediately (instant braking) */
    s_ramped_lin = 0.0f;
  } else if (linear_mps > 0.0f) {
    if (linear_mps > s_ramped_lin) {
      s_ramped_lin += max_step;
      if (s_ramped_lin > linear_mps) s_ramped_lin = linear_mps;
    } else {
      /* Decelerating while moving forward: immediate tracking */
      s_ramped_lin = linear_mps;
    }
  } else { /* linear_mps < 0.0f (reverse) */
    if (linear_mps < s_ramped_lin) {
      s_ramped_lin -= max_step;
      if (s_ramped_lin < linear_mps) s_ramped_lin = linear_mps;
    } else {
      s_ramped_lin = linear_mps;
    }
  }

  const float eff_lin = s_ramped_lin;
  const float ang_hw = angular_radps;
  /* Use wheel_base_m from live config so it is tunable from the dashboard. */
  ultra_config_t cfg;
  ultra_get_config(&cfg);
  const float wb = cfg.wheel_base_m > 0.01f ? cfg.wheel_base_m : WHEEL_BASE_M;
  /* FIX (yaw steering authority): 4WD skid-steer differential with scrub authority.
   * On a 4WD chassis with rubber tires, turning requires overcoming lateral tire scrub.
   * The pure geometric unicycle model (wb * 0.5) produces only 1-7 PWM counts delta
   * at full forward speed, which is insufficient to turn against tire scrub.
   * Using an effective skid-steer multiplier of 3.0 provides genuine, progressive
   * differential torque (15-30 PWM counts delta on inner wheels at moderate steering)
   * while keeping outer wheels clamped to linear_mps. */
  const float skid_steer_mult = 1.8f;
  const float half_diff = ang_hw * (wb * 0.5f) * skid_steer_mult;
  const float v_fast    = fabsf(eff_lin) + fabsf(half_diff);
  const float scale     = (v_fast > 1e-4f) ? (fabsf(eff_lin) / v_fast) : 1.0f;
  const float vl        = (eff_lin - half_diff) * scale;
  const float vr        = (eff_lin + half_diff) * scale;

  const bool now_moving = (fabsf(vl) > 1e-3f || fabsf(vr) > 1e-3f);

  /* Transition detection for start/stop delays.
   * hal.set_velocity is wrapped in loop() to ensure it is only called once per tick,
   * meaning stop↔run transitions are strictly reliable for all modes. */
  const bool is_pure_turn = (fabsf(linear_mps) < 1e-4f);
  bool is_turn = is_pure_turn;
#if ULTRA_ENABLE_WIFI
  is_turn = is_turn || (g_calib_active && (g_calib_mode == CALIB_TURN_CW || g_calib_mode == CALIB_TURN_CCW));
#endif

  if (now_moving && !g_was_moving) {
    /* stop→run: arm per-motor enable timestamps. */
    if (!is_turn) {
      const uint32_t left_side_ms  = now + (uint32_t)(cfg.motor_left_start_delay_ms  + 0.5f);
      const uint32_t right_side_ms = now + (uint32_t)(cfg.motor_right_start_delay_ms + 0.5f);
      auto motorEnableMs = [&](uint32_t side_ms, float per_motor_ms) -> uint32_t {
        uint32_t pm = now + (uint32_t)(per_motor_ms + 0.5f);
        return (pm > side_ms) ? pm : side_ms;
      };
      g_fl_enable_ms = motorEnableMs(left_side_ms,  cfg.motor_fl_start_delay_ms);
      g_rl_enable_ms = motorEnableMs(left_side_ms,  cfg.motor_rl_start_delay_ms);
      g_fr_enable_ms = motorEnableMs(right_side_ms, cfg.motor_fr_start_delay_ms);
      g_rr_enable_ms = motorEnableMs(right_side_ms, cfg.motor_rr_start_delay_ms);
      DEBUG_PRINTF("[TIMING] Start Armed (now=%u). Enable ms -> FL:%u RL:%u FR:%u RR:%u\n", 
                    now, g_fl_enable_ms, g_rl_enable_ms, g_fr_enable_ms, g_rr_enable_ms);
    }
    g_fl_stop_ms = g_rl_stop_ms = g_fr_stop_ms = g_rr_stop_ms = 0;
  } else if (!now_moving && g_was_moving) {
    /* run→stop: arm per-motor stop-early timestamps. */
    if (!is_turn) {
      auto motorStopMs = [&](float stop_delay_ms) -> uint32_t {
        if (stop_delay_ms <= 0.5f) return 0;
        uint32_t d = (uint32_t)(stop_delay_ms + 0.5f);
        return (now >= d) ? (now - d) : 0;
      };
      g_fl_stop_ms = motorStopMs(cfg.motor_fl_stop_delay_ms);
      g_rl_stop_ms = motorStopMs(cfg.motor_rl_stop_delay_ms);
      g_fr_stop_ms = motorStopMs(cfg.motor_fr_stop_delay_ms);
      g_rr_stop_ms = motorStopMs(cfg.motor_rr_stop_delay_ms);
      DEBUG_PRINTF("[TIMING] Stop Armed (now=%u). Silence after -> FL:%u RL:%u FR:%u RR:%u\n", 
                    now, g_fl_stop_ms, g_rl_stop_ms, g_fr_stop_ms, g_rr_stop_ms);
    }
  }
  g_was_moving = now_moving;

  if (fabsf(linear_mps) < 1e-4f && fabsf(angular_radps) < 1e-3f) {
    /* Pure-turn HOLD / direction-reversal pause:
     * Actively short-brake ONLY when settling from creep-induced movement (g_turn_creep_driven),
     * otherwise coast; always release to coast once angular rate settles below 0.05 rad/s. */
    if (g_turn_active) {
      if (g_turn_creep_driven && fabsf(g_last_gyro_rate) >= 0.05f) {
        brakeAllMotors();
      } else {
        coastAllMotors();
        if (fabsf(g_last_gyro_rate) < 0.05f) {
          g_turn_active = false;
          g_turn_creep_driven = false;
        }
      }
      g_was_moving = false;
      return;
    }
  } else if (fabsf(linear_mps) >= 1e-4f) {
    g_turn_active = false;
    g_turn_creep_driven = false;
  }

  /* INTERCEPT: If this is a pure turn (e.g. from the SLAM corner-align),
   * the omni-wheel formula below calculates a tiny magnitude (~0.006) which 
   * maps to min_pwm + 1. Redirect pure turns to the direct turn driver. */
  if (fabsf(linear_mps) < 1e-4f && fabsf(angular_radps) >= 1e-3f) {
    /* Use is_creep = false so it uses proportional FAST mode, or true if it's very slow. 
     * Mapping turn_vel is usually 0.15 rad/s, which is below max. */
    const bool is_creep = fabsf(angular_radps) <= (cfg.turn_creep_vel + 1e-4f);
    if (is_creep) {
      if (!driveCreepTurnOrStop(angular_radps, cfg)) {
        g_was_moving = true;
      }
      return;
    }
    hal_set_turn_direct(angular_radps, cfg.turn_max_vel, cfg, false);
    return;
  }

  /* Side trim + individual motor trim combined into one additive offset per motor (symmetric rounding). */
  const int trim_fl = (int)lroundf(cfg.motor_left_trim  + cfg.motor_fl_trim);
  const int trim_rl = (int)lroundf(cfg.motor_left_trim  + cfg.motor_rl_trim);
  const int trim_fr = (int)lroundf(cfg.motor_right_trim + cfg.motor_fr_trim);
  const int trim_rr = (int)lroundf(cfg.motor_right_trim + cfg.motor_rr_trim);
  /* Drive all four motors with their own PWM curve + per-motor enable/stop timestamps. */
  setMotorPwmDir("FL", PCA_L1_IN1, PCA_L1_IN2, PCA_L1_ENA, vl, trim_fl, g_fl_enable_ms, g_fl_stop_ms,
                 cfg.motor_fl_min_pwm, cfg.motor_fl_max_pwm);
  setMotorPwmDir("RL", PCA_L1_IN3, PCA_L1_IN4, PCA_L1_ENB, vl, trim_rl, g_rl_enable_ms, g_rl_stop_ms,
                 cfg.motor_rl_min_pwm, cfg.motor_rl_max_pwm);
  setMotorPwmDir("RR", PCA_L2_IN1, PCA_L2_IN2, PCA_L2_ENA, vr, trim_rr, g_rr_enable_ms, g_rr_stop_ms,
                 cfg.motor_rr_min_pwm, cfg.motor_rr_max_pwm);
  setMotorPwmDir("FR", PCA_L2_IN3, PCA_L2_IN4, PCA_L2_ENB, vr, trim_fr, g_fr_enable_ms, g_fr_stop_ms,
                 cfg.motor_fr_min_pwm, cfg.motor_fr_max_pwm);
}

/* Direct-PWM turn driver — maps angular velocity to motor PWM using:
 *   fraction = |ang| / turn_max_vel   (0..1)
 *   PWM      = min_pwm + (max_pwm - min_pwm) * fraction
 *
 * Why hal_set_velocity(0, ang) does NOT work for turns:
 *   It computes mag = wheel_speed / MOTOR_VMAX_MPS = |ang| * wb/2 / 2.5
 *   = 0.25 * 0.065 / 2.5 = 0.0065  →  PWM = min_pwm + 1 for both FAST
 *   and CREEP. Both zones produce identical ~71 PWM — no visible slowdown.
 *
 * ang < 0  →  CW  (left fwd,  right backward)
 * ang > 0  →  CCW (left back, right fwd)
 * ang = 0  →  stop (calls hal_set_velocity to keep g_was_moving correct)
 */
static void hal_set_turn_direct(float ang, float turn_max_vel, const ultra_config_t &cfg, bool is_creep) {
  g_drive_sign = 0; /* In-place direct turn: zero linear odometry accumulation */
  if (fabsf(ang) < 1e-4f || turn_max_vel < 1e-3f) {
    hal_set_velocity(0.0f, 0.0f);
    return;
  }
  /* Keep Core 0 runaway watchdog and 1Hz telemetry aware of active direct-turn rotation. */
  g_curr_cmd_lin = 0.0f;
  g_curr_cmd_ang = ang;

  float frac = fabsf(ang) / turn_max_vel;
  if (frac > 1.0f) frac = 1.0f;

  (void)is_creep;
  /* Map frac (0.0=min_pwm, 1.0=max_pwm) through each motor's transfer curve.
   * In creep mode (ang = s * turn_creep_vel), frac = turn_creep_vel / turn_max_vel.
   * This gives genuine, smooth speed reduction in the creep zone and respects
   * max_pwm (never over-revving 200 RPM front motors with 102 PWM). */
  auto turnPwm = [](float mn, float mx, float f) -> int {
    if (f <= 0.0f) return 0;
    if (f > 1.0f)  f = 1.0f;
    const float out = mn + (mx - mn) * f;
    return constrain((int)(out + 0.5f), 0, (int)(mx + 0.5f));
  };
  const int pwm_fl = turnPwm(cfg.motor_fl_min_pwm, cfg.motor_fl_max_pwm, frac);
  const int pwm_rl = turnPwm(cfg.motor_rl_min_pwm, cfg.motor_rl_max_pwm, frac);
  const int pwm_fr = turnPwm(cfg.motor_fr_min_pwm, cfg.motor_fr_max_pwm, frac);
  const int pwm_rr = turnPwm(cfg.motor_rr_min_pwm, cfg.motor_rr_max_pwm, frac);

  /* CW (ang<0): left side forward, right side backward.
   * CCW (ang>0): left side backward, right side forward. */
  const bool cw = (ang < 0.0f);
  g_motor_coast_latched = false;
  g_motor_brake_latched = false;
  g_turn_active = true;
  g_turn_creep_driven = is_creep;

  if (cw) {
    /* Left side forward (IN1=PWM, IN2=0) */
    pcaPwm(PCA_L1_IN1, pwm_fl); pcaPwm(PCA_L1_IN2, 0);      /* FL */
    pcaPwm(PCA_L1_IN3, pwm_rl); pcaPwm(PCA_L1_IN4, 0);      /* RL */
    /* Right side backward (IN1=0, IN2=PWM) */
    pcaPwm(PCA_L2_IN1, 0);      pcaPwm(PCA_L2_IN2, pwm_rr); /* RR */
    pcaPwm(PCA_L2_IN3, 0);      pcaPwm(PCA_L2_IN4, pwm_fr); /* FR */
  } else {
    /* Left side backward (IN1=0, IN2=PWM) */
    pcaPwm(PCA_L1_IN1, 0);      pcaPwm(PCA_L1_IN2, pwm_fl); /* FL */
    pcaPwm(PCA_L1_IN3, 0);      pcaPwm(PCA_L1_IN4, pwm_rl); /* RL */
    /* Right side forward (IN1=PWM, IN2=0) */
    pcaPwm(PCA_L2_IN1, pwm_rr); pcaPwm(PCA_L2_IN2, 0);      /* RR */
    pcaPwm(PCA_L2_IN3, pwm_fr); pcaPwm(PCA_L2_IN4, 0);      /* FR */
  }

  /* Legacy ENA/ENB lines are silenced once at init/recovery */

  DEBUG_PRINTF("[TURN-PWM] %s frac=%.3f FL:%d RL:%d FR:%d RR:%d\n",
                cw ? "CW" : "CCW", frac, pwm_fl, pwm_rl, pwm_fr, pwm_rr);
  g_was_moving = true;
}

static void hal_log_line(const char *line) {
  DEBUG_PRINTLN(line);
#if ULTRA_ENABLE_WIFI
  webLog("info", "CORE", line); /* mirror core log lines to the dashboard log console */
#endif
}

/* ═════════════════════════════ WEB: wireless dashboard + calibration ═══════════════════
 * SoftAP hotspot + AsyncWebServer serving the LittleFS dashboard (embedded/data/, uploaded
 * via `pio run -e esp32dev -t uploadfs`) and the WebSocket protocol it speaks (matches
 * web/mock_server.py): WS /ws {status,config,ack,...}; HTTP /map.json /map.txt /config.json
 * /config/export /estop. Join WiFi "UltraSLAM", browse http://192.168.4.1/.
 * Entirely removable: build with -D ULTRA_ENABLE_WIFI=0. */
#if ULTRA_ENABLE_WIFI
static AsyncWebServer g_server(80);
static AsyncWebSocket g_ws("/ws");
/* NOTE: g_mapping and g_calib_active are defined earlier (before recalibrateBiasOnly)
 * so they are visible to that function without forward declarations. */
static String g_controller_id = "";  /* client_id of whoever has control (empty = no one) */
static String g_upload_buf = "";      /* accumulates a POSTed /map/upload body */
static float g_jog_lin = 0, g_jog_ang = 0;
static uint32_t g_jog_until = 0; /* dead-man: jog expires if not refreshed */

/* The config field table — one entry per ultra_config_t tunable, JSON key == field name.
 * Used for BOTH serialize and deserialize so the two can never drift apart. */
#define ULTRA_CFG_FIELDS(XF, XU, XB, XI)                                                            \
  XF(car_width_m) XF(car_length_m) XF(wheel_base_m) XF(oneblock_dist_m) XF(metres_per_tick)        \
  XU(encoder_ticks_per_rev) XF(distance_per_rev_m) XF(corner_align_front_mount_m)                  \
  XF(wall_snap_side_mount_m) XF(corner_detect_m) XB(corner_align_enable)                           \
  XF(corner_align_wall_conv_m) XU(corner_align_settle_ticks) XB(wall_snap_enable) XF(wall_snap_k)  \
  XF(wall_snap_min_m) XF(wall_snap_max_m) XF(wall_snap_gate_m) XF(wall_snap_max_corr_cells)        \
  XB(wall_snap_front) XB(wall_snap_hard_mode) XF(wall_snap_hard_k) XF(wall_snap_hard_max_gate_rad) XF(wall_snap_hard_max_corr_rad) \
  XB(slip_ff_enable) XF(slip_ff_k) XF(slip_ewma_alpha) XU(slip_min_samples)    \
  XF(slip_max_per_m) XU(slip_skip_after_turn) XF(slip_ff_max_corr_cells) XF(turn_skid_comp_cw_m)   \
  XF(turn_skid_comp_ccw_m) XB(lock_perp_axis) XB(lock_perp_monitor_enable) XF(lock_perp_budget_m)  \
  XF(speed_mps) XF(turn_kp) XF(heading_ki) XF(turn_max_vel) XF(turn_creep_zone) XF(turn_creep_vel) \
  XU(turn_stable_ticks) XF(yaw_tolerance) XF(heading_correction_kp) XF(heading_max_correction)     \
  XB(use_proportional_turn) XB(pose_anchored_blocks) XF(lattice_phase_clamp_m) XF(realign_yaw_threshold_deg)                 \
  XF(reaim_yaw_threshold) XU(reaim_lookahead_cells) XF(min_safe_dist) XF(min_safe_dist_side)       \
  XF(min_safe_dist_front) XF(corner_front_block_max_m) XF(iterable_dist) XF(iterable_dist_find_space) XU(side_confirm_ticks) XF(find_space_overshoot_m)    \
  XF(reentry_hysteresis) XF(commit_roundoff) XF(commit_wobble_m) XF(overshoot_ignore_ratio)       \
  XF(forward_brake_margin_m) XF(step_down_brake_margin_m) XF(reverse_brake_margin_m) XF(wall_near_dist) XF(turn_front_margin)   \
  XF(free_max_side_dist) XF(parallel_extra_margin) XF(corner_front_block_max)                      \
  XF(motor_left_trim) XF(motor_right_trim)                                                         \
  XF(motor_left_start_delay_ms) XF(motor_right_start_delay_ms)                                     \
  XF(motor_fl_start_delay_ms) XF(motor_rl_start_delay_ms)                                          \
  XF(motor_fr_start_delay_ms) XF(motor_rr_start_delay_ms)                                          \
  XF(motor_fl_stop_delay_ms)  XF(motor_rl_stop_delay_ms)                                           \
  XF(motor_fr_stop_delay_ms)  XF(motor_rr_stop_delay_ms)                                           \
  XF(motor_fl_min_pwm) XF(motor_fl_max_pwm)                                                        \
  XF(motor_rl_min_pwm) XF(motor_rl_max_pwm)                                                        \
  XF(motor_fr_min_pwm) XF(motor_fr_max_pwm)                                                        \
  XF(motor_rr_min_pwm) XF(motor_rr_max_pwm)                                                        \
  XF(motor_fl_trim) XF(motor_rl_trim) XF(motor_fr_trim) XF(motor_rr_trim)                          \
  XF(imu_gyro_bias_radps) XF(imu_gyro_scale) XU(map_size) XU(initial_mapsize)                     \
  XB(explore_unknown_enabled) XB(explore_pose_anchored) XI(explore_turn_penalty)                   \
  XU(wait_scan_ticks) XU(obstacle_confirm_ticks) XF(pose_gate_enc_safety) XF(nav_inflate_cost)     \
  XB(nav_inflate_no_diag) XF(turn_penalty) XU(noise_tolerance_blocks) XU(hybrid_band_cols)         \
  XU(turn_timeout_ticks)

static void configToJson(const ultra_config_t &c, JsonObject o) {
#define XF(n) o[#n] = c.n;
#define XU(n) o[#n] = c.n;
#define XB(n) o[#n] = c.n;
#define XI(n) o[#n] = c.n;
  ULTRA_CFG_FIELDS(XF, XU, XB, XI)
#undef XF
#undef XU
#undef XB
#undef XI
}

static inline void recomputeMetresPerTick(ultra_config_t &c) {
  if (c.encoder_ticks_per_rev > 0 && c.distance_per_rev_m > 0.0f) {
    c.metres_per_tick = c.distance_per_rev_m / (float)c.encoder_ticks_per_rev;
  }
}

static void jsonToConfig(JsonObjectConst o, ultra_config_t &c) {
#define XF(n) c.n = o[#n] | c.n;
#define XU(n) c.n = o[#n] | c.n;
#define XB(n) c.n = o[#n] | c.n;
#define XI(n) c.n = o[#n] | c.n;
  ULTRA_CFG_FIELDS(XF, XU, XB, XI)
#undef XF
#undef XU
#undef XB
#undef XI

  /* Always derive metres_per_tick from distance_per_rev_m / encoder_ticks_per_rev so
   * updating ticks-per-rev or wheel circumference takes effect immediately without drift. */
  recomputeMetresPerTick(c);

  if (c.turn_creep_zone > 3.14159f) {
    /* If user entered in degrees (e.g. 15.0 deg), convert to radians */
    c.turn_creep_zone = c.turn_creep_zone * ((float)M_PI / 180.0f);
  }

  if (c.yaw_tolerance > 0.5f) {
    /* If user entered in degrees on web dashboard (e.g. 1.0 deg or 1.5 deg), convert to radians */
    c.yaw_tolerance = c.yaw_tolerance * ((float)M_PI / 180.0f);
  }

  /* Clamp creep velocity so it acts as a true creep and prevents massive
   * 100% PWM direction-reversals if the car overshoots a turn target. */
  if (c.turn_creep_vel > c.turn_max_vel * 0.5f) {
    c.turn_creep_vel = c.turn_max_vel * 0.5f;
  }
}

/* Build the rich status message (shape matches mock_server.py to_status). */
static void buildStatus(String &out) {
  ultra_status_t st;
  ultra_get_status(&st);
  JsonDocument doc;
  doc["type"] = "status";
  doc["ts"] = millis() / 1000.0;  // device uptime (no NTP on SoftAP); display only
  doc["controller_id"] = g_controller_id.isEmpty() ? nullptr : g_controller_id.c_str();

  doc["mode"] = (st.mode == ULTRA_MODE_NAV)          ? "nav"
                : (st.mode == ULTRA_MODE_MAP_HYBRID) ? "map_hybrid"
                : g_mapping                          ? "map_offline"
                                                     : "idle";
  doc["state"] = g_calib_active ? "calib"
                 : (st.mode == ULTRA_MODE_NAV) ? ultra_nav_state_name(st.state)
                                               : ultra_state_name(st.state);
  doc["estopped"] = st.estopped;
  JsonObject pose = doc["pose"].to<JsonObject>();
  pose["cell_x"] = st.cell_x;
  pose["cell_y"] = st.cell_y;
  pose["heading_rad"] = g_yaw;
  pose["heading_deg"] = g_yaw * 57.29578f;
  JsonObject tel = doc["telemetry"].to<JsonObject>();
  JsonObject us = tel["us"].to<JsonObject>();
  us["front"] = g_range_cache_m[US_FRONT];
  us["front_left"] = g_range_cache_m[US_FRONT_LEFT];
  us["front_right"] = g_range_cache_m[US_FRONT_RIGHT];
  us["left"] = g_range_cache_m[US_LEFT];
  us["right"] = g_range_cache_m[US_RIGHT];
  tel["yaw_rad"] = g_yaw;
  tel["yaw_deg"] = g_yaw * 57.29578f;
  tel["odom_m"] = (float)g_odom_m;
  ultra_config_t c;
  ultra_get_config(&c);
  JsonObject margins = tel["margins"].to<JsonObject>();
  margins["min_safe_front"] = c.min_safe_dist_front;
  margins["min_safe_side"]  = c.min_safe_dist_side;
  margins["brake"]          = c.forward_brake_margin_m;
  margins["step_down_brake"]      = c.step_down_brake_margin_m;
  margins["rev_brake"]          = c.reverse_brake_margin_m;
  JsonObject enc = tel["enc_ticks"].to<JsonObject>();
  enc["left"]  = g_left_pulses;   /* GPIO25 — dual-encoder active */
  enc["right"] = g_right_pulses;  /* GPIO32 */
  JsonObject cmd = tel["cmd"].to<JsonObject>();
  cmd["lin"] = g_curr_cmd_lin;
  cmd["ang"] = g_curr_cmd_ang;
  JsonObject mp = doc["map"].to<JsonObject>();
  mp["w"] = st.map_w;
  mp["h"] = st.map_h;
  mp["blocks_mapped"] = st.blocks_mapped;
  mp["full"] = false;
  JsonObject links = doc["links"].to<JsonObject>();
  links["free_heap"] = ESP.getFreeHeap();
  links["wifi_dbm"] = 0;
  if (st.mode == ULTRA_MODE_NAV) {
    JsonObject nav = doc["nav"].to<JsonObject>();
    nav["active"] = st.nav_active;
    nav["coverage"] = g_nav_coverage;
    nav["path_len"] = st.nav_path_len;
    nav["arrived"] = st.nav_arrived;
    nav["replanning"] = st.nav_replanning;
    if (g_nav_have_target) {
      JsonObject tgt = nav["target"].to<JsonObject>();
      tgt["x"] = g_nav_target_x;
      tgt["y"] = g_nav_target_y;
    } else {
      nav["target"] = nullptr;
    }
    /* planned route as [[x,y],...] for the dashboard path overlay (bounded) */
    static int32_t path_xy[2 * 128];
    const int np = ultra_nav_get_path(path_xy, 128);
    JsonArray parr = nav["path"].to<JsonArray>();
    for (int i = 0; i < np; ++i) {
      JsonArray p = parr.add<JsonArray>();
      p.add(path_xy[2 * i]);
      p.add(path_xy[2 * i + 1]);
    }
  }
  serializeJson(doc, out);
}

static void sendConfig(AsyncWebSocketClient *client) {
  ultra_config_t c;
  ultra_get_config(&c);
  JsonDocument doc;
  doc["type"] = "config";
  configToJson(c, doc["config"].to<JsonObject>());
  String out;
  serializeJson(doc, out);
  client->text(out);
}

static void ackTo(AsyncWebSocketClient *client, const char *ref, bool ok, const char *msg) {
  JsonDocument d;
  d["type"] = "ack";
  d["ref"] = ref;
  d["ok"] = ok;
  d["msg"] = msg;
  String s;
  serializeJson(d, s);
  client->text(s);
}

/* Broadcast a structured log line to the dashboard log console ({type:"log"} — docs/10 Phase 5).
 * Level is "info"|"warn"|"error"; tag is a short source label (e.g. "NAV","MAP","CALIB"). */

static void mapLogAscii(const char* context) {
  uint16_t w = 0, h = 0;
  const uint8_t *g = ultra_get_grid_packed(&w, &h);
  if (!g) return; // Hybrid mode or unallocated

  char header[64];
  snprintf(header, sizeof(header), "ASCII MAP (%s) - %dx%d:", context, w, h);
  webLog("info", "MAP", header);
  
  // Format grid to ASCII string buffer
  // Note: WebSocket payload max size might limit huge maps, but 40x40 is ~1700 bytes
  String out;
  out.reserve(w * h + h + 16);
  for (uint16_t y = 0; y < h; y++) {
    for (uint16_t x = 0; x < w; x++) {
      const int i = y * w + x;
      uint8_t v = (g[i >> 2] >> ((i & 3) * 2)) & 0x3;
      if (v == 0) out += "?";
      else if (v == 1) out += ".";
      else if (v == 2) out += "#";
      else if (v == 3) out += "*"; // Not used natively, but safe to include
      else out += "?";
    }
    out += "\n";
  }
  webLog("info", "MAP_ASCII", out.c_str());
}

static volatile int  g_ws_client_count = 0;
static volatile bool g_pending_rezero    = false;
static volatile bool g_pending_map_stop  = false;
static volatile bool g_pending_nav_stop  = false;

static void mapLogMiniAscii(const char* context, int cx, int cy, int radius = 3) {
  if (g_ws_client_count == 0) return;
  uint16_t w = 0, h = 0;
  const uint8_t *g = ultra_get_grid_packed(&w, &h);
  if (!g) return;

  if (radius < 0) radius = 0;
  if (radius > 6) radius = 6; /* max (13*13 + 13 newlines + NUL = 183 bytes) <= sizeof(out) & WebLogMsg::msg */

  char header[64];
  snprintf(header, sizeof(header), "MINI MAP (%s) - %dx%d around (%d,%d):", context, 2*radius+1, 2*radius+1, cx, cy);
  webLog("info", "MAP", header);

  /* Stack buffer avoids heap churn on Core 1 during FSM ticks */
  char out[200];
  size_t pos = 0;
  for (int y = cy - radius; y <= cy + radius; y++) {
    for (int x = cx - radius; x <= cx + radius; x++) {
      if (pos + 2 >= sizeof(out)) break;
      if (x < 0 || x >= w || y < 0 || y >= h) {
        out[pos++] = ' ';
      } else if (x == cx && y == cy) {
        out[pos++] = 'C'; // Car position
      } else {
        const int i = y * w + x;
        uint8_t v = (g[i >> 2] >> ((i & 3) * 2)) & 0x3;
        if (v == 0) out[pos++] = '?';
        else if (v == 1) out[pos++] = '.';
        else if (v == 2) out[pos++] = '#';
        else out[pos++] = '?';
      }
    }
    if (pos + 1 < sizeof(out)) out[pos++] = '\n';
  }
  out[pos] = '\0';
  webLog("info", "MAP_ASCII", out);
}

struct WebLogMsg {
    uint8_t type; /* 0 = webLog, 1 = webBroadcast (dynStr or status), 2 = raw JSON in msg[] */
    char level[8];
    char tag[16];
    char msg[256];
    char* dynStr; /* dynamically allocated string for large broadcasts */
};
static QueueHandle_t g_weblog_queue = NULL;
static void webBegin();
static void webLogTask(void *pvParameters) {
  webBegin();
  WebLogMsg logMsg;
  uint8_t cleanup_div = 0;
  while (true) {
    if (xQueueReceive(g_weblog_queue, &logMsg, pdMS_TO_TICKS(50)) == pdTRUE) {
      if (g_ws_client_count == 0) {
        if (logMsg.type == 1 && logMsg.dynStr) free(logMsg.dynStr);
      } else if (logMsg.type == 1) {
        if (logMsg.dynStr) {
          g_ws.textAll(logMsg.dynStr);
          free(logMsg.dynStr);
        } else {
          String s;
          buildStatus(s);
          g_ws.textAll(s);
        }
      } else if (logMsg.type == 2) {
        g_ws.textAll(logMsg.msg);
      } else {
        JsonDocument d;
        d["type"] = "log";
        d["ts"] = millis() / 1000.0;
        d["level"] = logMsg.level;
        d["tag"] = logMsg.tag;
        d["msg"] = logMsg.msg;
        String s;
        serializeJson(d, s);
        g_ws.textAll(s);
      }
    }
#if ULTRA_ENABLE_WIFI
    if (++cleanup_div >= 20) {
      cleanup_div = 0;
      g_ws.cleanupClients();
    }
#endif
  }
}

void webLog(const char *level, const char *tag, const char *msg) {
  if (g_ws_client_count == 0 || g_weblog_queue == NULL)
    return;
  WebLogMsg logMsg;
  logMsg.type = 0;
  logMsg.dynStr = nullptr;
  strncpy(logMsg.level, level, sizeof(logMsg.level)-1); logMsg.level[sizeof(logMsg.level)-1] = '\0';
  strncpy(logMsg.tag, tag, sizeof(logMsg.tag)-1);       logMsg.tag[sizeof(logMsg.tag)-1] = '\0';
  strncpy(logMsg.msg, msg, sizeof(logMsg.msg)-1);       logMsg.msg[sizeof(logMsg.msg)-1] = '\0';
  xQueueSend(g_weblog_queue, &logMsg, 0);
}

/* Queue a small pre-formatted JSON string for Core 0 WebSocket broadcast (zero heap alloc). */
static void webSendRaw(const char *json) {
  if (g_ws_client_count == 0 || g_weblog_queue == NULL || !json)
    return;
  WebLogMsg logMsg;
  logMsg.type = 2;
  logMsg.dynStr = nullptr;
  logMsg.level[0] = '\0';
  logMsg.tag[0] = '\0';
  strncpy(logMsg.msg, json, sizeof(logMsg.msg) - 1);
  logMsg.msg[sizeof(logMsg.msg) - 1] = '\0';
  xQueueSend(g_weblog_queue, &logMsg, 0);
}

/* HAL map_chunk sink (docs/19 §7): an evicted band line → a `map_chunk` WS message with a
 * sequence number. Queued via g_weblog_queue so g_ws.textAll() always runs on Core 0. */
static void hal_map_chunk(int32_t gx, int32_t gy, bool horiz, int32_t n, const uint8_t *vals) {
  if (g_ws_client_count == 0 || g_weblog_queue == NULL)
    return; /* guarded by hal_hybrid_can_send, but be safe */
  JsonDocument d;
  d["type"] = "map_chunk";
  d["seq"] = g_hy_seq;
  d["gx"] = gx;
  d["gy"] = gy;
  d["horiz"] = horiz;
  d["n"] = n;
  JsonArray a = d["cells"].to<JsonArray>();
  for (int i = 0; i < n; ++i)
    a.add(vals[i]);
  const size_t jlen = measureJson(d);
  char *buf = (char *)malloc(jlen + 1);
  if (!buf)
    return;
  serializeJson(d, buf, jlen + 1);
  WebLogMsg msg;
  memset(&msg, 0, sizeof(msg));
  msg.type = 1;
  msg.dynStr = buf;
  if (xQueueSend(g_weblog_queue, &msg, 0) != pdTRUE) {
    free(buf);
    return;
  }
  g_hy_seq++;
  g_hy_unacked++;
}

/* HAL back-pressure (docs/19 §10): the core pauses the sweep while this is false — i.e. no client
 * is connected (link down) or too many chunks are unacked. Pausing stops motion → no new cells. */
static bool hal_hybrid_can_send(void) {
  return g_ws_client_count > 0 && g_hy_unacked < HY_MAX_UNACKED;
}

static void onWsMessage(AsyncWebSocketClient *client, const char *data) {
  JsonDocument msg;
  if (deserializeJson(msg, data))
    return;
  const char *type = msg["type"] | "";
  const char *client_id = msg["client_id"] | "";

  if (!strcmp(type, "hello")) {
    ackTo(client, type, true, "");
  } else if (!strcmp(type, "take_control")) {
    g_controller_id = client_id;  // This client now has control
    ackTo(client, type, true, "");
  } else if (!strcmp(type, "release_control")) {
    if (!strcmp(g_controller_id.c_str(), client_id)) {
      g_controller_id = "";  // Release control only if this client has it
    }
    ackTo(client, type, true, "");
  } else if (!strcmp(type, "log_filter")) {
    ackTo(client, type, true, "");
  } else if (!strcmp(type, "estop")) {
    ultra_estop();
    cutAllMotorPwm();
    g_mapping = false;
    g_calib_active = false;
    webLog("error", "SYS", "E-STOP latched — all motion halted");
    ackTo(client, "estop", true, "");
  } else if (!strcmp(type, "clear_estop")) {
    ultra_clear_estop();
    webLog("info", "SYS", "E-stop cleared");
    ackTo(client, "clear_estop", true, "");
  } else if (!strcmp(type, "set_mode")) {
    /* the dashboard's Nav tab "use current on-device map" sends set_mode:"nav" — adopt the
     * mapper's just-built grid and enter NAV. Any other mode returns to IDLE. */
    const char *m = msg["mode"] | "idle";
    if (!strcmp(m, "nav")) {
      const bool ok = ultra_nav_use_current_map();
      if (ok) {
        ultra_set_mode(ULTRA_MODE_NAV);
        g_mapping = false;
        g_calib_active = false;
        g_nav_mode = true;
        g_nav_have_target = false;
        g_nav_coverage = false;
        webLog("info", "NAV", "Nav mode: adopted current on-device map");
      } else {
        webLog("warn", "NAV", "Nav mode rejected: no map on device (map a room or upload one)");
      }
      ackTo(client, "set_mode", ok, ok ? "" : "no on-device map");
    } else {
      ultra_set_mode(ULTRA_MODE_IDLE);
      g_nav_mode = false;
      ackTo(client, "set_mode", true, "");
    }
  } else if (!strcmp(type, "map_start")) {
    /* hybrid: msg {"hybrid":true} OR cfg.mapping_mode==MAP_HYBRID → stream to the server; else the
     * on-device bounded offline map. */
    ultra_config_t c;
    ultra_get_config(&c);
    const bool hybrid = (msg["hybrid"] | false) || (c.mapping_mode == ULTRA_MODE_MAP_HYBRID);
    g_calib_active = false;
    g_nav_mode = false;
    g_yaw = 0.0f;
    g_last_gyro_rate = 0.0f;
    g_yaw_last_us = micros();
    g_odom_m = 0.0;
    if (hybrid) {
      uint16_t bc = c.hybrid_band_cols ? c.hybrid_band_cols : 512; /* band_cols from RAM budget */
      g_hy_seq = 0;
      g_hy_unacked = 0;
      { /* map_meta so the server can scale/label the global map (docs/19 §6) */
        JsonDocument m;
        m["type"] = "map_meta";
        m["mode"] = "hybrid";
        m["cell_size_m"] = c.oneblock_dist_m;
        m["band_cols"] = bc;
        String s; serializeJson(m, s); webSendRaw(s.c_str());
      }
      const bool ok = ultra_hybrid_begin(bc);
      g_mapping = ok;
      g_hy_active = ok;
      webLog(ok ? "info" : "error", "MAP",
             ok ? "Hybrid mapping started (streaming to server)" : "Hybrid begin failed (RAM?)");
      ackTo(client, "map_start", ok, ok ? "" : "hybrid begin failed");
    } else {
      /* Allocate mapper buffers on demand — the exact RAM cost is incurred only now,
       * not at boot, so the WiFi hotspot can start cleanly with a full heap. */
      {
        char alloc_info[80];
        snprintf(alloc_info, sizeof(alloc_info),
                 "Allocating mapper (map_size=%u)  free heap before=%u",
                 (unsigned)c.map_size, (unsigned)ESP.getFreeHeap());
        webLog("info", "MAP", alloc_info);
        DEBUG_PRINTF("[MAP] %s\n", alloc_info);
      }
      if (!ultra_map_alloc(c.map_size)) {
        webLog("error", "MAP", "ultra_map_alloc FAILED — not enough RAM (try smaller map_size)");
        DEBUG_PRINTLN("[MAP] ultra_map_alloc FAILED");
        ackTo(client, "map_start", false, "alloc failed — out of RAM");
        return;
      }
      /* Log FSM state BEFORE starting so we can diagnose if start() fails to escape STOPPED */
      {
        ultra_status_t pre;
        if (ultra_get_status(&pre)) {
          char premsg[80];
          snprintf(premsg, sizeof(premsg),
                   "map_start received — FSM state BEFORE: %s  yaw=%.3fdeg  odom=%.3fm",
                   ultra_state_name(pre.state), g_yaw * 57.2958f, (float)g_odom_m);
          webLog("info", "MAP", premsg);
          DEBUG_PRINTF("[MAP] %s\n", premsg);
        }
      }
      ultra_set_mode(ULTRA_MODE_MAP_OFFLINE);
      g_mapping = true;
      g_hy_active = false;
      /* Log FSM state AFTER starting — must be IDLE or CORNER_ALIGN, NOT STOPPED */
      {
        ultra_status_t post;
        if (ultra_get_status(&post)) {
          char postmsg[120];
          snprintf(postmsg, sizeof(postmsg),
                   "Mapping STARTED — FSM state: %s  heap=%u  oneblock=%.3fm  speed=%.2fmps",
                   ultra_state_name(post.state), (unsigned)ESP.getFreeHeap(),
                   c.oneblock_dist_m, c.speed_mps);
          webLog(ultra_state_name(post.state)[0] == 'S' ? "error" : "info", "MAP", postmsg);
          DEBUG_PRINTF("[MAP] %s\n", postmsg);
          if (ultra_state_name(post.state)[0] == 'S') {
            webLog("error", "MAP",
                   "BUG: FSM stayed in STOPPED after map_start! Re-flash or reset.");
          }
        }
      }
      ackTo(client, "map_start", true, "");
    }
  } else if (!strcmp(type, "chunk_ack")) {
    if (g_hy_unacked > 0) g_hy_unacked--; /* release a back-pressure slot */
  } else if (!strcmp(type, "map_stop")) {
    g_pending_map_stop = true;
    ackTo(client, "map_stop", true, "");
  } else if (!strcmp(type, "config_get")) {
    sendConfig(client);
  } else if (!strcmp(type, "config_apply")) {
    ultra_config_t c;
    ultra_get_config(&c);
    jsonToConfig(msg["config"], c);
    ultra_apply_config(&c);
    /* Phase 3 — NVS persistence: write the applied config to flash so it survives reboots. */
    {
      Preferences nvs;
      if (nvs.begin("ultraslam", false)) {          /* false = read-write */
        nvs.putBytes("cfg", &c, sizeof(c));
        nvs.end();
        webLog("info", "NVS", "Config saved to NVS flash.");
      } else {
        webLog("warn", "NVS", "NVS open failed — config NOT persisted.");
      }
    }
    ackTo(client, "config_apply", true, "");
  } else if (!strcmp(type, "jog")) {
    g_jog_lin = msg["lin"] | 0.0f;
    g_jog_ang = msg["ang"] | 0.0f;
    g_jog_until = millis() + 400; /* dead-man */
    g_calib_active = false;
    ackTo(client, "jog", true, "");
  } else if (!strcmp(type, "rezero")) {
    g_pending_rezero = true;
    ackTo(client, "rezero", true, "");
  } else if (!strcmp(type, "calib_cmd")) {
    const char *cmd = msg["cmd"] | "";
    if (!strcmp(cmd, "stop")) {
      g_calib_active = false;
      webLog("info", "CALIB", "Calibration stopped");
    } else {
      { char b[48]; snprintf(b, sizeof(b), "Calibration: %s", cmd); webLog("info", "CALIB", b); }
      ultra_config_t c;
      ultra_get_config(&c);
      if (!strcmp(cmd, "move_one_block")) {
        g_calib_mode = CALIB_MOVE_FWD;
        g_calib_target_odom = (float)g_odom_m + c.oneblock_dist_m;
        g_calib_start_time_ms = millis();
        g_fl_enable_ms = g_rl_enable_ms = g_fr_enable_ms = g_rr_enable_ms = 0;
        g_fl_stop_ms   = g_rl_stop_ms   = g_fr_stop_ms   = g_rr_stop_ms   = 0;
        g_calib_active = true;
      } else if (!strcmp(cmd, "move_one_block_reverse")) {
        g_calib_mode = CALIB_MOVE_REV;
        g_calib_target_odom = (float)g_odom_m - c.oneblock_dist_m;
        g_calib_start_time_ms = millis();
        g_fl_enable_ms = g_rl_enable_ms = g_fr_enable_ms = g_rr_enable_ms = 0;
        g_fl_stop_ms   = g_rl_stop_ms   = g_fr_stop_ms   = g_rr_stop_ms   = 0;
        g_calib_active = true;
      } else if (!strcmp(cmd, "turn_90_cw") || !strcmp(cmd, "turn_90_ccw")) {
        const bool is_ccw = !strcmp(cmd, "turn_90_ccw");
        g_calib_mode = is_ccw ? CALIB_TURN_CCW : CALIB_TURN_CW;
        g_calib_start_yaw = g_yaw;
        g_calib_start_enc = g_left_pulses;
        g_calib_turn_stable = 0;
        g_calib_turn_overshot = false;
        g_calib_initial_dir = is_ccw ? 1 : -1;
        g_calib_last_ang = 0.0f;
        g_calib_turn_max_dt_s = 0.0f;
        g_calib_turn_dt30_cnt = 0;
        g_calib_turn_aborted  = false;
        g_calib_turn_gx_deg   = 0.0f;
        g_calib_turn_gy_deg   = 0.0f;
        g_calib_turn_gz_deg   = 0.0f;
        g_calib_turn_tilt_deg = 0.0f;
        g_calib_turn_scaled_deg = 0.0f;
        g_calib_turn_sum_dt_s = 0.0f;
        g_calib_turn_ticks    = 0;
        g_calib_turn_skip6    = 0;
        g_calib_turn_up0_x    = g_live_up_x;
        g_calib_turn_up0_y    = g_live_up_y;
        g_calib_turn_up0_z    = g_live_up_z;
        g_calib_turn_up0_ok   = g_live_up_ok;
        g_turn_motors_stopped = false;
        g_turn_creep_driven   = false;
        /* Disable per-motor start/stop delays for turns — irrelevant for point-turns
         * and caused hold/creep oscillation from repeated stop-delay retriggering. */
        g_fl_enable_ms = g_rl_enable_ms = g_fr_enable_ms = g_rr_enable_ms = 0;
        g_fl_stop_ms   = g_rl_stop_ms   = g_fr_stop_ms   = g_rr_stop_ms   = 0;
        g_was_moving = false;
        g_calib_active = true;
      }
    }
    ackTo(client, "calib_cmd", true, "");
  } else if (!strcmp(type, "nav_set_start")) {
    /* place the car at the start cell + fix the lattice (corner-align if enabled). */
    const int nx = msg["x"] | -1, ny = msg["y"] | -1;
    const float heading_deg = msg["heading_deg"] | 0.0f;
    const float map_yaw_rad = heading_deg * 0.0174532925f;
    if (!g_nav_mode) {
      ackTo(client, "nav_set_start", false, "not in nav mode (load a map first)");
    } else {
      const bool ok = ultra_nav_set_position(nx, ny, map_yaw_rad);
      g_nav_have_target = false;
      g_nav_coverage = false;
      if (ok) {
        char b[64];
        snprintf(b, sizeof(b), "Start cell (%d,%d) @ %.0f deg set; calibrating heading/anchor", nx, ny, heading_deg);
        webLog("info", "NAV", b);
      } else {
        webLog("warn", "NAV", "Start cell rejected (out of bounds / no odom yet)");
      }
      ackTo(client, "nav_set_start", ok, "");
    }
  } else if (!strcmp(type, "nav_set_target")) {
    /* cache the target; navigation begins on nav_start (matches the dashboard's step flow) */
    const int nx = msg["x"] | -1, ny = msg["y"] | -1;
    const bool ok = ultra_nav_target_valid(nx, ny);
    if (ok) {
      g_nav_target_x = nx;
      g_nav_target_y = ny;
      g_nav_have_target = true;
      g_nav_coverage = false;
    }
    ackTo(client, "nav_set_target", ok, ok ? "" : "target not a free cell");
  } else if (!strcmp(type, "nav_coverage")) {
    g_nav_coverage = msg["enable"] | false;
    if (g_nav_coverage) g_nav_have_target = false;
    ackTo(client, "nav_coverage", true, "");
  } else if (!strcmp(type, "nav_start")) {
    bool ok;
    if (g_nav_coverage) {
      ok = ultra_nav_start_scan();
      if (ok) webLog("info", "NAV", "Full-coverage scan started");
    } else if (g_nav_have_target) {
      ok = ultra_nav_set_target(g_nav_target_x, g_nav_target_y);
      if (ok) {
        char b[64];
        snprintf(b, sizeof(b), "Navigating to (%d,%d)", g_nav_target_x, g_nav_target_y);
        webLog("info", "NAV", b);
      }
    } else {
      ok = false;
    }
    if (!ok) webLog("warn", "NAV", "Cannot start nav (still calibrating, or no target set)");
    ackTo(client, "nav_start", ok, ok ? "" : "not ready (calibrating / no target)");
  } else if (!strcmp(type, "nav_stop")) {
    g_pending_nav_stop = true;
    ackTo(client, "nav_stop", true, "");
  } else {
    ackTo(client, type, true, ""); /* calib_cmd variants, etc. — acked (not all implemented) */
  }
}

static void onWsEvent(AsyncWebSocket *, AsyncWebSocketClient *client, AwsEventType ev, void *arg,
                      uint8_t *data, size_t len) {
  switch (ev) {
  case WS_EVT_CONNECT: {
    g_ws_client_count = (int)g_ws.count();
    char connmsg[96];
    snprintf(connmsg, sizeof(connmsg), "Client id=%lu connected from %s  heap=%u bytes",
             (unsigned long)client->id(), client->remoteIP().toString().c_str(), (unsigned)ESP.getFreeHeap());
    DEBUG_PRINTF("[WS] %s\n", connmsg);
    /* Send a greeting log immediately so the client sees something right away */
    webLog("info", "SYS", connmsg);
    {
      char rstmsg[160];
      if (g_prev_crumb_valid) {
        snprintf(rstmsg, sizeof(rstmsg),
                 "Boot reset_reason=%s | prev: up=%lus heap=%lu cmd=(%.2f,%.2f) cp=%s",
                 resetReasonStr(g_boot_reset_reason),
                 (unsigned long)g_prev_crumb.uptime_s,
                 (unsigned long)g_prev_crumb.free_heap,
                 g_prev_crumb.cmd_lin, g_prev_crumb.cmd_ang,
                 g_prev_crumb.checkpoint);
      } else {
        snprintf(rstmsg, sizeof(rstmsg), "Boot reset_reason=%s (no prev RTC breadcrumb)",
                 resetReasonStr(g_boot_reset_reason));
      }
      webLog((g_boot_reset_reason == ESP_RST_POWERON || g_boot_reset_reason == ESP_RST_SW) ? "info" : "warn",
             "SYS", rstmsg);
    }
    /* Also send current state so client is synchronised immediately */
    {
      ultra_status_t st;
      if (ultra_get_status(&st)) {
        char stmsg[80];
        const char *sn = (st.mode == ULTRA_MODE_NAV) ? ultra_nav_state_name(st.state)
                                                      : ultra_state_name(st.state);
        snprintf(stmsg, sizeof(stmsg), "Current FSM state: %s  mode=%s  active=%d",
                 sn,
                 (st.mode == ULTRA_MODE_NAV ? "nav" :
                  st.mode == ULTRA_MODE_MAP_HYBRID ? "map_hybrid" :
                  g_mapping ? "map_offline" : "idle"),
                 (int)st.nav_active);
        webLog("info", "SYS", stmsg);
      }
      /* Sensor snapshot on connect so we can verify sensor wiring right away */
      char snmsg[120];
      snprintf(snmsg, sizeof(snmsg),
               "Sensors F=%.2f FL=%.2f FR=%.2f L=%.2f R=%.2f  yaw=%.3f deg  odom=%.3fm",
               g_range_cache_m[US_FRONT], g_range_cache_m[US_FRONT_LEFT],
               g_range_cache_m[US_FRONT_RIGHT], g_range_cache_m[US_LEFT],
               g_range_cache_m[US_RIGHT], g_yaw * 57.2958f, (float)g_odom_m);
      webLog("info", "HAL", snmsg);
      char encmsg[80];
      snprintf(encmsg, sizeof(encmsg), "Encoders L=%lu R=%lu  bias=%.5f rad/s  MPU=%s",
               (unsigned long)g_left_pulses, (unsigned long)g_right_pulses,
               g_gyro_z_bias, g_imu_ok ? "OK" : "MISSING");
      webLog("info", "HAL", encmsg);
      const float lux = g_live_up_x, luy = g_live_up_y, luz = g_live_up_z;
      const float boot_shift = g_live_up_ok ? vecAngleDeg(g_up_x, g_up_y, g_up_z, lux, luy, luz) : -1.0f;
      char imumsg[192];
      snprintf(imumsg, sizeof(imumsg),
               "IMU=%s tilt_comp=%d boot_up=(%.4f,%.4f,%.4f) now_up=(%.4f,%.4f,%.4f) shift=%.2fdeg",
               USE_SPI_GYRO ? "BMI323_SPI" : "MPU6050_I2C",
               (int)g_tilt_comp_enabled,
               g_up_x, g_up_y, g_up_z,
               lux, luy, luz, boot_shift);
      webLog("info", "HAL", imumsg);
    }
    return;
  }
  case WS_EVT_DISCONNECT: {
    g_ws_client_count = (int)g_ws.count();
    char discmsg[48];
    snprintf(discmsg, sizeof(discmsg), "Client id=%lu disconnected", (unsigned long)client->id());
    DEBUG_PRINTF("[WS] %s\n", discmsg);
    webLog("info", "SYS", discmsg);
    return;
  }
  case WS_EVT_ERROR:
    DEBUG_PRINTF("[WS] ERROR id=%lu\n", (unsigned long)client->id());
    return;
  case WS_EVT_DATA: {
    AwsFrameInfo *info = (AwsFrameInfo *)arg;
    if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
      String buf = String((const char *)data, len); /* single-frame JSON message */
      DEBUG_PRINTF("[WS] RX: %s\n", buf.c_str());
      onWsMessage(client, buf.c_str());
    }
    return;
  }
  default:
    return;
  }
}

static void httpMapJson(AsyncWebServerRequest *req) {
  uint16_t w = 0, h = 0;
  const uint8_t *g = ultra_get_grid_packed(&w, &h);
  JsonDocument doc;
  doc["w"] = w;
  doc["h"] = h;
  JsonArray cells = doc["cells"].to<JsonArray>();
  if (g)
    for (int i = 0; i < (int)w * h; ++i)
      cells.add((g[i >> 2] >> ((i & 3) * 2)) & 0x3);
  String out;
  serializeJson(doc, out);
  req->send(200, "application/json", out);
}

static void httpMapTxt(AsyncWebServerRequest *req) {
  uint16_t w = 0, h = 0;
  const uint8_t *g = ultra_get_grid_packed(&w, &h);
  String out;
  if (g) {
    out.reserve((size_t)(w + 1) * h);
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        const int i = y * w + x;
        const uint8_t v = (g[i >> 2] >> ((i & 3) * 2)) & 0x3;
        out += (v == 2 ? '#' : (v == 1 ? '.' : '?'));
      }
      out += '\n';
    }
  }
  req->send(200, "text/plain", out);
}

static void httpConfigJson(AsyncWebServerRequest *req) {
  ultra_config_t c;
  ultra_get_config(&c);
  JsonDocument doc;
  configToJson(c, doc.to<JsonObject>());
  String out;
  serializeJson(doc, out);
  req->send(200, "application/json", out);
}

static bool g_should_reboot = false;

static void webBegin() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false); /* Disable WiFi modem sleep to eliminate 100-300ms clock-switch stalls */
  if (!LittleFS.begin(true)) {
    DEBUG_PRINTLN("  LittleFS mount FAILED — run `pio run -e esp32dev -t uploadfs` to flash the UI.");
  } else {
    DEBUG_PRINTLN("  LittleFS files:");
    File root = LittleFS.open("/");
    for (File f = root.openNextFile(); f; f = root.openNextFile())
      DEBUG_PRINTF("    %s  (%u bytes)\n", f.name(), (unsigned)f.size());
  }

  g_ws.onEvent(onWsEvent);
  g_server.addHandler(&g_ws);
  g_server.on("/map.json", HTTP_GET, httpMapJson);
  g_server.on("/map.txt", HTTP_GET, httpMapTxt);
  g_server.on("/config.json", HTTP_GET, httpConfigJson);
  /* Map upload for nav: the dashboard POSTs a raw `?`/`.`/`#` map body. Load it into the nav
   * grid and enter NAV mode here (so app.js need not also send set_mode). */
  g_server.on(
      "/map/upload", HTTP_POST,
      [](AsyncWebServerRequest *req) {
        const bool ok = ultra_nav_load_map(g_upload_buf.c_str());
        if (ok) {
          ultra_set_mode(ULTRA_MODE_NAV);
          g_mapping = false;
          g_calib_active = false;
          g_nav_mode = true;
          g_nav_have_target = false;
          g_nav_coverage = false;
          webLog("info", "NAV", "Map uploaded; entered nav mode");
        } else {
          webLog("warn", "NAV", "Map upload rejected (invalid or larger than 128x128)");
        }
        g_upload_buf = "";
        req->send(200, "application/json",
                  ok ? "{\"ok\":true,\"msg\":\"loaded\"}"
                     : "{\"ok\":false,\"msg\":\"invalid map or too large\"}");
      },
      NULL,
      [](AsyncWebServerRequest *, uint8_t *data, size_t len, size_t index, size_t) {
        if (index == 0)
          g_upload_buf = "";
        for (size_t i = 0; i < len && g_upload_buf.length() < 32768; ++i)
          g_upload_buf += (char)data[i];
      });
  g_server.on("/estop", HTTP_POST, [](AsyncWebServerRequest *r) {
    ultra_estop();
    cutAllMotorPwm();
    g_mapping = false;
    r->send(200, "application/json", "{\"ok\":true,\"msg\":\"E-stop latched\"}");
  });
  g_server.on("/reset", HTTP_POST, [](AsyncWebServerRequest *r) {
    ultra_estop();
    cutAllMotorPwm();
    g_mapping = false;
    g_hy_active = false;
    g_nav_mode = false;
    g_calib_active = false;
    r->send(200, "application/json", "{\"ok\":true,\"msg\":\"Rebooting ESP...\"}");
    g_should_reboot = true;
  });
  g_server.on("/config/export", HTTP_GET, [](AsyncWebServerRequest *r) {
    ultra_config_t c;
    ultra_get_config(&c);
    JsonDocument doc;
    configToJson(c, doc["config"].to<JsonObject>());
    /* a paste-ready C initializer of the calibrated tunables */
    String ci = "ultra_config_t cfg = {\n";
#define XF(n) ci += "    ." #n " = " + String(c.n, 6) + "f,\n";
#define XU(n) ci += "    ." #n " = " + String((unsigned long)c.n) + ",\n";
#define XB(n) ci += "    ." #n " = " + String(c.n ? "true" : "false") + ",\n";
#define XI(n) ci += "    ." #n " = " + String((long)c.n) + ",\n";
    ULTRA_CFG_FIELDS(XF, XU, XB, XI)
#undef XF
#undef XU
#undef XB
#undef XI
    ci += "};\n";
    doc["c_initializer"] = ci;
    String out;
    serializeJson(doc, out);
    r->send(200, "application/json", out);
  });
  /* serve the dashboard (index.html, app.js, style.css, …) from LittleFS */
  
  g_server.on("/update", HTTP_POST, [](AsyncWebServerRequest *request) {
    bool shouldReboot = !Update.hasError();
    AsyncWebServerResponse *response = request->beginResponse(200, "text/plain", shouldReboot ? "OK" : "FAIL");
    response->addHeader("Connection", "close");
    request->send(response);
  }, [](AsyncWebServerRequest *request, String filename, size_t index, uint8_t *data, size_t len, bool final) {
    if (!index) {
      g_ota_active = true; // Suspend FSM, Motors, and WebSockets
      hal_set_velocity(0.0f, 0.0f);
      DEBUG_PRINTF("Update Start: %s\n", filename.c_str());
      int cmd = (filename.indexOf("littlefs") >= 0 || filename.indexOf("spiffs") >= 0) ? U_SPIFFS : U_FLASH;
      if (cmd == U_SPIFFS) {
        LittleFS.end();
      }
      if (!Update.begin(UPDATE_SIZE_UNKNOWN, cmd)) {
        Update.printError(Serial);
      }
    }
    if (!Update.hasError()) {
      if (Update.write(data, len) != len) {
        Update.printError(Serial);
      }
    }
    if (final) {
      if (Update.end(true)) {
        DEBUG_PRINTF("Update Success: %uB\n", (unsigned)(index + len));
        g_should_reboot = true;
      } else {
        Update.printError(Serial);
      }
    }
  });

  g_server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html").setCacheControl("no-cache, no-store, must-revalidate");
  g_server.begin();
  DEBUG_PRINTF("  WiFi AP '%s' up -> http://%s/   free heap=%u\n", AP_SSID,
                WiFi.softAPIP().toString().c_str(), (unsigned)ESP.getFreeHeap());
}

/* Push status to all WS clients; call at ~5 Hz from loop. */
static void webBroadcast() {
  if (g_ws_client_count == 0 || g_weblog_queue == NULL)
    return;
  WebLogMsg logMsg;
  logMsg.type = 1;
  logMsg.dynStr = nullptr; /* Signal webLogTask on Core 0 to serialize status */
  xQueueSend(g_weblog_queue, &logMsg, 0);
}
#else
void webLog(const char *level, const char *tag, const char *msg) {
  (void)level; (void)tag; (void)msg;
}
#endif /* ULTRA_ENABLE_WIFI */

/* ───────────────────────────── lifecycle ─────────────────────────────────────────── */
static uint32_t g_last_tick_ms = 0;

void setup() {
  g_boot_reset_reason = esp_reset_reason();
  if (g_rtc_crumb.magic == RTC_CRUMB_MAGIC) {
    g_prev_crumb = g_rtc_crumb;
    g_prev_crumb_valid = true;
  }
  setBreadcrumb("BOOT_SETUP");

  Serial.begin(115200);
  delay(200);

  /* Shared PCA9685 I2C mutex must exist before Core 0 motor_watchdog_task starts */
  g_pca_mutex = xSemaphoreCreateRecursiveMutex();

#if ULTRA_ENABLE_WIFI
  g_weblog_queue = xQueueCreate(40, sizeof(WebLogMsg));
  /* Fix 3: Pin webLogTask to Core 0 (alongside WiFi stack + motor watchdog).
   * Core 1 owns the FSM, gyro reads, encoder ISRs, and ultra_update() — keeping all
   * WebSocket serialization, JSON building and ws.cleanupClients() on Core 0 ensures
   * those operations never preempt the FSM tick or stall the gyro I2C transaction. */
  xTaskCreatePinnedToCore(webLogTask, "webLogTask", 8192, NULL, 1, NULL, 0);
#endif

  /* Start the motor watchdog on Core 0 to protect against Core 1 I2C freezes */
  xTaskCreatePinnedToCore(motor_watchdog_task, "motor_wdg", 4096, NULL, 5, NULL, 0);
  DEBUG_PRINTLN();
  DEBUG_PRINTLN("Ultrasonic-SLAM ESP32 firmware (real HAL)");

  /* ── RTC GPIO release for encoder pin GPIO32 (XTAL_32K_P) ──────────────────────────
   * GPIO32 is the 32 kHz RTC crystal pin; rtc_gpio_deinit() releases it to the normal
   * GPIO matrix so it can be used as a digital input for the right encoder ISR.
   * Motor PWM is now handled by the PCA9685 — no LEDC pins need releasing. */
#if defined(CONFIG_IDF_TARGET_ESP32)
  if (rtc_gpio_is_valid_gpio((gpio_num_t)SPEED_RIGHT))
    rtc_gpio_deinit((gpio_num_t)SPEED_RIGHT);
#endif

  /* ── Bus initialisation ─────────────────────────────────────────────────────────────
   * PCA9685 motor expander: Wire1 (I2C_NUM_1) — motors are isolated on their own bus. */

#if USE_SPI_GYRO
  /* Explicit routing avoids default VSPI GPIO18/19/23 used elsewhere. */
  digitalWrite(IMU_SPI_CS, HIGH);
  pinMode(IMU_SPI_CS, OUTPUT);
  g_imu_spi.begin(IMU_SPI_SCLK, IMU_SPI_MISO, IMU_SPI_MOSI, IMU_SPI_CS);
#else
  /* MPU6050 Bit-Bang I2C Init (pins configured inside gyroInit) */
#endif

  /* PCA9685 pure software bit-bang I2C init on (PCA_SDA, PCA_SCL) */
  pcaI2C_install(true);

  /* Zero all motor channels explicitly for a clean known state. */
  for (uint8_t ch = 0; ch <= 11; ch++)
    pcaI2C_setPin(ch, 0);
  DEBUG_PRINTF("  PCA9685 @ 0x%02X init OK — motor PWM freq=%d Hz\n", PCA_ADDR, PCA_FREQ);

  for (int i = 0; i < US_COUNT; ++i) {
    pinMode(US_TRIG[i], OUTPUT);
    digitalWrite(US_TRIG[i], LOW);
    pinMode(US_ECHO[i], INPUT);
    g_range_cache_m[i] = ULTRA_RANGE_OPEN_M;
    /* Fix 2: attach CHANGE ISR — captures both the rising (pulse start) and
     * falling (pulse end) edges of the ECHO pin for non-blocking ranging. */
    attachInterrupt(digitalPinToInterrupt(US_ECHO[i]), g_echoISRs[i], CHANGE);
  }

  pinMode(SPEED_LEFT,  INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(SPEED_LEFT),  leftSpeedISR,  FALLING);
#if !ENC_SINGLE_SIDE
  pinMode(SPEED_RIGHT, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(SPEED_RIGHT), rightSpeedISR, FALLING);
#endif

  delay(100); /* settle before MPU probe */
  g_imu_ok = gyroInit(); /* init + WHO_AM_I verify */
#if USE_SPI_GYRO
  DEBUG_PRINTF("  BMI323 (SPI): %s\n", g_imu_ok ? "OK" : "NOT FOUND (yaw will hold 0)");
#else
  DEBUG_PRINTF("  MPU (BitBang I2C): %s\n", g_imu_ok ? "OK" : "NOT FOUND (yaw will hold 0)");
#endif

  DEBUG_PRINTLN("  Calibrating gyro bias — keep the car STILL...");
  calibrateGyroBias();
  DEBUG_PRINTF("  gyro_z bias = %.5f rad/s\n", g_gyro_z_bias);

  ultra_config_t cfg;
  ultra_config_default(&cfg);
  /* Phase 3 — NVS: restore a previously-saved config (survives power cycle).
   * If the NVS blob is the right size AND all motor curve values are sane (>0),
   * it replaces the defaults.  We then re-apply the compile-time constants that
   * must always match the hardware (metres_per_tick, map_size, etc.) so they
   * cannot be accidentally broken by a stale NVS blob. */
  {
    Preferences nvs;
    if (nvs.begin("ultraslam", true)) {     /* true = read-only */
      ultra_config_t stored;
      const size_t n = nvs.getBytes("cfg", &stored, sizeof(stored));
      nvs.end();
      if (n == sizeof(ultra_config_t) && stored.motor_fl_max_pwm > 0.0f) {
        cfg = stored;
        /* Keep explore/slip/wall_snap OFF by default for mapper & nav */
        cfg.explore_unknown_enabled = false;
        cfg.wall_snap_enable = false;
        cfg.wall_snap_front = false;
        cfg.slip_ff_enable = false;
        cfg.wall_snap_hard_mode = false;
        /* Force corrected tuning params so stale NVS blobs cannot re-introduce bugs.
         * When user saves from dashboard, these new values persist going forward. */
        if (stored.turn_creep_zone < 0.05f || stored.turn_creep_zone > 1.20f) {
          cfg.turn_creep_zone        = 0.75f; /* default 0.75 rad (~43 deg) creep zone: allows gentle deceleration near target */
        }
        if (stored.reaim_yaw_threshold < 0.05f || stored.reaim_yaw_threshold > 0.20f) {
          cfg.reaim_yaw_threshold    = 0.087f; /* default 0.087 rad (~5.0 deg) cross-track re-aim dead-band */
        }
        if (stored.yaw_tolerance > 0.025f || stored.yaw_tolerance < 0.005f) {
          cfg.yaw_tolerance          = 0.015f; /* ~0.86 deg tight gate (with active H-bridge braking) */
        }
        if (stored.heading_ki <= 0.0f || stored.heading_ki > 5.0f) {
          cfg.heading_ki             = 1.2f;   /* persistent straight-drive PI integrator gain */
        }
        if (stored.imu_gyro_scale < 0.5f || stored.imu_gyro_scale > 1.5f) {
          cfg.imu_gyro_scale         = 1.0f;   /* multiplicative gyro sensitivity calibration */
        }
        cfg.find_space_overshoot_m = 0.13f; /* force 13 cm past corner before turning in FIND_SPACE (override stale NVS 0.20m) */
        /* Upgrade stale 0.05 creep velocity to 0.075 so corner turns don't stall, while letting
         * dashboard-tuned values in [0.055, 0.25] persist across reboots. */
        if (stored.turn_creep_vel <= 0.052f || stored.turn_creep_vel > 0.25f) {
          cfg.turn_creep_vel         = 0.075f;
        }
        cfg.corner_front_block_max_m = 0.50f;  /* was 1.0m — diagonal triggered at 90cm */
        cfg.parallel_extra_margin    = 0.05f;  /* was 0.20m — L/R walls marked at 50cm */
        cfg.obstacle_confirm_ticks   = 8;
        cfg.side_confirm_ticks       = 40; /* force delay so rear clears wall */
        if (stored.iterable_dist_find_space < 0.55f) {
          cfg.iterable_dist_find_space = 0.60f; /* default 0.60m for reliable gap detection in corridors */
        }
        if (stored.wait_scan_ticks < 8) {
          cfg.wait_scan_ticks          = 8;  /* at least 8 ticks (400ms) for multi-cycle sensor integration */
        }
        cfg.turn_kp                  = 4.5f; /* force stronger continuous steering */
        cfg.realign_yaw_threshold_deg = 3.0f; /* was 1.0 - small errors handled by in-motion PID, avoid lateral scrub from imuTurns */
        cfg.step_down_brake_margin_m = 0.0f; /* force 0.0m so stale NVS (0.1m) does not shorten MOVE_DOWN */
        cfg.corner_align_wall_conv_m = 0.22f; /* force 0.22m to match physical arena standoff; prevents stale NVS (0.35m) from forcing -8.5 deg tilt */
        /* Clear premature stop delays: single rear encoder cars must never cut rear wheels early */
        cfg.motor_fl_stop_delay_ms   = 0.0f;
        cfg.motor_rl_stop_delay_ms   = 0.0f;
        cfg.motor_fr_stop_delay_ms   = 0.0f;
        cfg.motor_rr_stop_delay_ms   = 0.0f;
        /* Cap stale NVS speed & rear max PWM to match real chassis traction (Fix 1),
         * while letting lower dashboard-tuned values persist across reboots. */
        if (stored.speed_mps >= 0.45f) {
          cfg.speed_mps = 0.25f;
        }
        if (stored.motor_rl_max_pwm >= 190.0f) {
          cfg.motor_rl_max_pwm = 140.0f;
        }
        if (stored.motor_rr_max_pwm >= 190.0f) {
          cfg.motor_rr_max_pwm = 140.0f;
        }
        DEBUG_PRINTLN("  NVS: motor curves + config restored from flash.");
      } else {
        DEBUG_PRINTLN("  NVS: no valid saved config found — using defaults.");
      }
    } else {
      DEBUG_PRINTLN("  NVS: namespace not found — first boot, using defaults.");
    }
  }
  /* Only apply default hardware constants if NVS is empty, making them overridable from dashboard */
  if (cfg.encoder_ticks_per_rev == 0) {
    cfg.encoder_ticks_per_rev = 14;
  }
  if (cfg.distance_per_rev_m == 0.0f) {
    cfg.distance_per_rev_m = 0.2356f;
  }

  cfg.map_size = 64; /* arena side length — alloc happens lazily on map_start, not at boot */
  cfg.mapping_mode = ULTRA_MODE_IDLE; /* boot idle; start mapping from the dashboard ("start"
                                       * -> map_start). Keeps the car still during calibration. */
  recomputeMetresPerTick(cfg);
  if (cfg.metres_per_tick == 0.0f) {
    cfg.metres_per_tick = ENC_METRES_PER_TICK;
  }

  ultra_hal_t hal = {};
  hal.read_distance_m = [](void *, ultra_sensor_id_t s) { return hal_read_distance_m(s); };
  hal.read_yaw_rad = [](void *) { return hal_read_yaw_rad(); };
  hal.read_odom_m = [](void *) { return hal_read_odom_m(); };
  /* Bind the core wrapper instead of hal_set_velocity directly. This blocks the core's
   * idle 0,0 commands when a manual override (jog/calib) is active, fixing the double-call bug. */
  hal.set_velocity = [](void *, float lin, float ang) {
    bool manual_override = g_calib_active || ((int32_t)(g_jog_until - millis()) > 0);
    if (manual_override) return;
    hal_set_velocity(lin, ang);
  };
  hal.log_line = [](void *, const char *line) { hal_log_line(line); };
#if ULTRA_ENABLE_WIFI
  hal.map_chunk = [](void *, int32_t gx, int32_t gy, bool horiz, int32_t n, const uint8_t *vals) {
    hal_map_chunk(gx, gy, horiz, n, vals);
  };
  hal.hybrid_can_send = [](void *) { return hal_hybrid_can_send(); };
#endif

  DEBUG_PRINTF("  free heap after  begin = %u bytes  (map_size=%u)\n",
                (unsigned)ESP.getFreeHeap(), (unsigned)cfg.map_size);
  if (!ultra_begin(&cfg, &hal)) {
    DEBUG_PRINTLN("ultra_begin FAILED — halting.");
    while (true)
      delay(1000);
  }
  DEBUG_PRINTF("  free heap after  begin = %u bytes  (map_size=%u)\n",
                (unsigned)ESP.getFreeHeap(), (unsigned)cfg.map_size);

#if ULTRA_ENABLE_WIFI
  // webBegin() is now called from webLogTask (pinned to Core 0) to prevent WiFi from blocking Core 1.
#else
  DEBUG_PRINTLN("WiFi/Web/Dashboard DISABLED (ULTRA_ENABLE_WIFI=0).");
#endif

  /* Anchor all tick timestamps at end of setup() so the first loop() tick does not
   * trip FREEZE_RECOVER (>500ms since boot) or integrate setup duration into yaw. */
  const uint32_t boot_done_ms = millis();
  g_last_loop_ms = boot_done_ms;
  g_last_tick_ms = boot_done_ms;
  g_yaw_last_us  = micros();

  DEBUG_PRINTLN("Core begun. Round-robin ranging + 50 ms FSM tick.");
  DEBUG_PRINTLN(">>> Verify CAL: constants (ENC_METRES_PER_TICK, MOTOR_VMAX_MPS, GYRO_Z_SIGN). <<<");
}

/* High-frequency turn FSM: runs every 10ms independently of the 50ms ultra_update() tick.
 *
 * Design decisions:
 *   1. Per-motor start/stop delays are DISABLED during turns (zeroed at turn start).
 *      Turns are point-turns; motor inertia matching is irrelevant and the delays caused
 *      Hold→Creep oscillation by re-arming start timestamps on every HOLD tick.
 *   2. g_yaw is NOT re-read manually here. hal_read_yaw_rad() integrates dt from micros().
 *      The 50ms ultra_update() already calls it via the HAL. An extra manual call here
 *      would double-integrate the same dt window and create a 2x yaw drift.
 *   3. Hold exit uses creep-zone hysteresis: once HOLD is entered, we only exit back to
 *      CREEP if |err| > turn_creep_zone (not just > yaw_tolerance). This prevents gyro
 *      noise from bouncing the FSM between HOLD and CREEP every 10ms tick.
 *   4. Motors are stopped ONCE on the first HOLD tick and NOT called again while stable,
 *      preventing repeated stop-transition armings. */
static uint32_t g_last_turn_tick_ms = 0;

#if ULTRA_ENABLE_WIFI
/* Record turn dt jitter and abort calibration turns if a >80ms [DT_SKIP] stall occurred. */
static void checkCalibTurnDt() {
  if (!g_calib_active || (g_calib_mode != CALIB_TURN_CW && g_calib_mode != CALIB_TURN_CCW)) {
    return;
  }
  if (g_last_yaw_dt_s <= 0.0f) return;
  if (g_last_yaw_dt_s > g_calib_turn_max_dt_s) g_calib_turn_max_dt_s = g_last_yaw_dt_s;
  if (g_last_yaw_dt_s > 0.030f) ++g_calib_turn_dt30_cnt;
  if (g_last_yaw_dt_s > 0.080f) {
    g_calib_active = false;
    g_calib_turn_aborted = true;
    g_calib_turn_stable = 0;
    g_turn_motors_stopped = false;
    hal_set_velocity(0.0f, 0.0f);
    webLog("warn", "CALIB", "Turn ABORTED after >80ms [DT_SKIP] freeze — uncounted spin avoided");
  }
}
#endif

/* Monitor PCA9685 I2C bus health on Core 1: emit throttled warnings/recovery logs and
 * latch E-STOP if the motor driver stays unresponsive >= PCA_FAULT_OUTAGE_MS during motion. */
static void pcaServiceFaults(uint32_t now_ms) {
  static bool s_was_degraded = false;
  static bool s_fault_halted = false;
  static uint32_t s_last_warn_log_ms = 0;
  static uint32_t s_logged_errs = 0;
  static uint32_t s_logged_reinstalls = 0;
  static uint32_t s_reinstalls_at_degrade = 0;

  const bool degraded = g_pca_bus_degraded;
  const bool fault = g_pca_bus_fault;
  const uint32_t errs = g_pca_err_count;
  const uint32_t reinstalls = g_pca_reinstall_count;

  if (degraded && (!s_was_degraded || (uint32_t)(now_ms - s_last_warn_log_ms) >= 1000UL)) {
    if (!s_was_degraded) {
      s_reinstalls_at_degrade = reinstalls;
    }
    s_last_warn_log_ms = now_ms;
#if ULTRA_ENABLE_WIFI
    char msg[128];
    snprintf(msg, sizeof(msg),
             "[PCA_I2C] err=%ld (+%lu errs, +%lu recover, total_rec=%lu) fault=%d",
             (long)g_pca_last_err,
             (unsigned long)(errs - s_logged_errs),
             (unsigned long)(reinstalls - s_logged_reinstalls),
             (unsigned long)reinstalls,
             fault ? 1 : 0);
    webLog(fault ? "error" : "warn", "SYS", msg);
#endif
    s_logged_errs = errs;
    s_logged_reinstalls = reinstalls;
    s_was_degraded = true;
  } else if (!degraded && s_was_degraded) {
    /* Only force chip re-init if the PCA9685 actually dropped into SLEEP=1 (brownout/POR)
     * or fails a MODE1 read; sleeping/restarting an awake chip mid-drive disrupts PWM. */
    bool need_reinit = false;
    if (reinstalls == s_reinstalls_at_degrade) {
      uint8_t mode1 = 0;
      const bool locked = pcaLock(30);
      if (!locked) {
        need_reinit = true;
      } else {
        const bool read_ok = pcaBB_readReg8(PCA_ADDR, 0x00, mode1);
        pcaUnlock(locked);
        if (!read_ok || (mode1 & 0x10) != 0) {
          need_reinit = true;
        }
      }
    }
    if (need_reinit) {
      pcaI2C_install(true);
    }
    g_motor_coast_latched = false;
    g_motor_brake_latched = false;
    const uint32_t rec_now = g_pca_reinstall_count;
#if ULTRA_ENABLE_WIFI
    char msg[96];
    snprintf(msg, sizeof(msg),
             "[PCA_I2C] Motor bus recovered cleanly (total_rec=%lu)",
             (unsigned long)rec_now);
    webLog("info", "SYS", msg);
#endif
    s_was_degraded = false;
    s_fault_halted = false;
    s_logged_errs = errs;
    s_logged_reinstalls = rec_now;
  }

  if (fault && !s_fault_halted) {
    s_fault_halted = true;
    g_turn_active = false;
    g_turn_creep_driven = false;
#if ULTRA_ENABLE_WIFI
    const bool motion_active = g_mapping || g_nav_mode || g_calib_active || ((int32_t)(g_jog_until - now_ms) > 0);
    if (motion_active) {
      ultra_estop();
      g_mapping = false;
      g_hy_active = false;
      g_nav_mode = false;
      g_calib_active = false;
      g_fl_stop_ms = g_rl_stop_ms = g_fr_stop_ms = g_rr_stop_ms = 0;
      cutAllMotorPwm();
      webLog("error", "SYS",
             "[PCA_I2C] Motor bus offline >=500ms — E-STOP latched to prevent blind/runaway motion");
    }
#else
    ultra_estop();
    cutAllMotorPwm();
#endif
  }
}

void loop() {
  g_last_loop_ms = millis();
  setBreadcrumb("LOOP_TOP");
  
#if ULTRA_ENABLE_WIFI
  if (g_should_reboot) {
    delay(100);
    ESP.restart();
  }
  if (g_ota_active) {
    return; /* Suspend all tasks while OTA is streaming to prevent CPU/TCP starvation */
  }
  if (g_pending_map_stop) {
    g_pending_map_stop = false;
    if (g_mapping && !g_hy_active) {
      mapLogAscii("Final Map");
    }
    ultra_set_mode(ULTRA_MODE_IDLE);
    g_mapping = false;
    g_hy_active = false;
    g_calib_active = false;
    ultra_map_free();
    { char hm[48]; snprintf(hm, sizeof(hm), "Mapping stopped  free heap=%u", (unsigned)ESP.getFreeHeap()); webLog("info", "MAP", hm); }
  }
  if (g_pending_nav_stop) {
    g_pending_nav_stop = false;
    ultra_nav_stop();
    ultra_nav_free();
    g_nav_mode = false;
    { char hm[48]; snprintf(hm, sizeof(hm), "Navigation stopped  free heap=%u", (unsigned)ESP.getFreeHeap()); webLog("info", "NAV", hm); }
  }
  if (g_pending_rezero) {
    g_pending_rezero = false;
    calibrateGyroBias();
  }
#endif

  const uint32_t now = millis();
  pcaServiceFaults(now);
  serviceRanging(now);

  /* ── 10ms turn FSM tick ────────────────────────────────────────────────     */
#if ULTRA_ENABLE_WIFI
  if (!g_mapping && !g_nav_mode && g_calib_active &&
      (g_calib_mode == CALIB_TURN_CW || g_calib_mode == CALIB_TURN_CCW) &&
      (now - g_last_turn_tick_ms >= 10)) {
    g_last_turn_tick_ms = now;
    ultra_config_t c;
    ultra_get_config(&c);

    hal_read_yaw_rad(); /* Keep yaw strictly fresh at 10ms so FSM can react instantly */
    checkCalibTurnDt();

    if (g_calib_active) {
    const float target_yaw = g_calib_start_yaw +
      ((g_calib_mode == CALIB_TURN_CCW) ? (float)M_PI / 2.0f : -(float)M_PI / 2.0f);
    float err = target_yaw - g_yaw;
    while (err >  (float)M_PI) err -= 2.0f * (float)M_PI;
    while (err <= -(float)M_PI) err += 2.0f * (float)M_PI;

    DEBUG_PRINTF("[TURN:DECISION] tick=%u err=%.4f target=%.4f yaw=%.4f (tol=%.4f creep=%.4f)\n",
                  now, err, target_yaw, g_yaw, c.yaw_tolerance, c.turn_creep_zone);

    if (fabsf(err) < c.yaw_tolerance) {
      /* Zone 3: HOLD */
      hal_set_velocity(0.0f, 0.0f);
      g_calib_last_ang = 0.0f;
      /* CRITICAL FIX: Only count as stable if robot is PHYSICALLY SETTLED (< 0.05 rad/s ≈ 2.8°/s)!
       * If robot is flying through the tolerance gate at 25°/s, do NOT terminate mid-flight! */
      if (fabsf(g_last_gyro_rate) < 0.05f) {
        ++g_calib_turn_stable;
      } else {
        g_calib_turn_stable = 0;
      }
      DEBUG_PRINTF("[TURN] HOLD  err=%.4f stable=%d/%d rate=%.4f yaw=%.4f target=%.4f\n",
                    err, g_calib_turn_stable, (int)c.turn_stable_ticks, g_last_gyro_rate, g_yaw, target_yaw);
      if (g_calib_turn_stable >= (int)c.turn_stable_ticks) {
        g_calib_turn_stable = 0;
        g_turn_motors_stopped = false;
        g_calib_active = false;
        g_calib_turn_overshot = false;
        g_calib_initial_dir = 0;
        DEBUG_PRINTF("[TURN] DONE  yaw=%.4f target=%.4f finalErr=%.4f\n",
                      g_yaw, target_yaw, err);
      }
    } else {
      g_calib_turn_stable = 0;
      const float s = (err > 0.0f) ? 1.0f : -1.0f;

      /* Detect overshoot: error sign opposes initial turn direction */
      if (g_calib_initial_dir != 0 && ((g_calib_initial_dir > 0 && err < 0) || (g_calib_initial_dir < 0 && err > 0))) {
        g_calib_turn_overshot = true;
      }

      /* Dynamic brake on direction reversal: 1 tick pause before reversing */
      if (g_calib_last_ang != 0.0f && ((g_calib_last_ang > 0 && s < 0) || (g_calib_last_ang < 0 && s > 0))) {
        hal_set_velocity(0.0f, 0.0f);
        g_calib_last_ang = 0.0f;
      } else {
        /* Overshoot recovery provision: creep back up to ~20 deg (0.35 rad) */
        const float overshoot_recovery_zone = (c.turn_creep_zone > 0.35f) ? c.turn_creep_zone : 0.35f;
        const bool in_creep = (fabsf(err) <= c.turn_creep_zone) || 
                              (g_calib_turn_overshot && fabsf(err) <= overshoot_recovery_zone);

        if (in_creep) {
          /* Zone 2: CREEP with closed-loop rate damping.
           * Coast smoothly down from FAST, then active-brake after creep pulses. */
          const float creep_ang = s * c.turn_creep_vel;
          g_calib_last_ang = driveCreepTurnOrStop(creep_ang, c) ? creep_ang : 0.0f;
          DEBUG_PRINTF("[TURN] CREEP err=%.4f rate=%.4f overshot=%d yaw=%.4f target=%.4f\n",
                        err, g_last_gyro_rate, (int)g_calib_turn_overshot, g_yaw, target_yaw);
        } else {
          /* Zone 1: FAST via hal_set_turn_direct */
          float a = c.turn_kp * err;
          if (a >  c.turn_max_vel) a =  c.turn_max_vel;
          if (a < -c.turn_max_vel) a = -c.turn_max_vel;
          hal_set_turn_direct(a, c.turn_max_vel, c, false); /* is_creep = false */
          g_calib_last_ang = a;
          DEBUG_PRINTF("[TURN] FAST  err=%.4f ang=%.4f yaw=%.4f target=%.4f\n",
                        err, a, g_yaw, target_yaw);
        }
      }
    }
    } /* if (g_calib_active) */
  }
#endif

  /* ── 10ms turn rate governor for mapping & navigation pure turns ────────── */
  static uint32_t s_last_map_turn_damp_ms = 0;
  if ((g_mapping || g_nav_mode) &&
      fabsf(g_curr_cmd_lin) < 1e-4f && fabsf(g_curr_cmd_ang) >= 1e-3f &&
      (now - s_last_map_turn_damp_ms >= 10)) {
    s_last_map_turn_damp_ms = now;
    hal_read_yaw_rad(); /* Keep yaw and gyro rate strictly fresh at 10ms */
    ultra_config_t c;
    ultra_get_config(&c);
    const bool is_creep = fabsf(g_curr_cmd_ang) <= (c.turn_creep_vel + 1e-4f);
    if (is_creep) {
      driveCreepTurnOrStop(g_curr_cmd_ang, c);
    }
  }

  if (now - g_last_tick_ms < 50) {
    return;
  }

  /* Drain yaw/FIFO BEFORE FREEZE_RECOVER so gyroInit() never discards buffered stall frames. */
  hal_read_yaw_rad();

  /* Fix 5: Motor driver keepalive + gyro reinit after a large loop freeze.
   * If the main loop was blocked for > 500ms (OTA, flash write, rare WiFi stall),
   * the PCA9685 may have silently hit its own hardware watchdog and stopped driving
   * motors even though the FSM still commands lin > 0.  Re-initialising the I2C
   * driver and zeroing-then-restoring the motor channels wakes the driver cleanly.
   * We also clamp the tick interval so the yaw integrator doesn't receive a huge dt
   * and produce a phantom heading jump that confuses the FSM for the rest of the run. */
  const uint32_t raw_tick_dt_ms = now - g_last_tick_ms;
  if (raw_tick_dt_ms > 500) {
#if ULTRA_ENABLE_WIFI
    char fmsg[96];
    snprintf(fmsg, sizeof(fmsg),
             "[FREEZE_RECOVER] Detected %.3fs freeze — reinit PCA9685 + gyro; clamping dt",
             raw_tick_dt_ms / 1000.0f);
    webLog("warn", "SYS", fmsg);
#endif
    /* Reinit PCA9685 I2C driver — this re-arms the hardware and flushes any stuck state. */
    pcaI2C_install(true);
    /* Zero all motor channels so the driver starts from a known state. The FSM will
     * re-issue its commanded velocity on the very next ultra_update() call. */
    for (uint8_t ch = 0; ch <= 11; ch++) {
      pcaI2C_setPin(ch, 0);
    }
    g_motor_coast_latched = false;
    g_motor_brake_latched = false;
    g_turn_active = false;
    g_turn_creep_driven = false;
    /* Reinit gyro if it was previously OK — re-configures its registers after
     * any power glitch that may have reset the MPU6050 internal state. */
    if (g_imu_ok) {
      g_imu_ok = gyroInit();
    }
    /* Reset timestamps to NOW after recovery so hal_read_yaw_rad() discards the
     * freeze duration instead of integrating phantom yaw over the stalled interval. */
    g_yaw_last_us  = micros();
    g_last_loop_ms = millis();
#if ULTRA_ENABLE_WIFI
    if (g_calib_active && (g_calib_mode == CALIB_TURN_CW || g_calib_mode == CALIB_TURN_CCW)) {
      g_calib_active = false;
      g_calib_turn_aborted = true;
      g_calib_turn_stable = 0;
      g_turn_motors_stopped = false;
      g_curr_cmd_lin = 0.0f;
      g_curr_cmd_ang = 0.0f;
      webLog("warn", "CALIB", "Calibration turn ABORTED due to >500ms loop freeze");
    }
#endif
  }
  g_last_tick_ms = millis();

  /* Unconditionally integrate yaw at 20Hz. If we don't do this, pausing the FSM
   * stops yaw integration, leading to a huge dt on resume. */
  hal_read_yaw_rad();
#if ULTRA_ENABLE_WIFI
  checkCalibTurnDt();
#endif

  ultra_update();

#if ULTRA_ENABLE_WIFI
  /* manual jog override (calibration): drive the motors directly while the dead-man is live
   * and the FSM isn't mapping OR navigating — lets you push the car under web control to
   * measure distances. Gated off during nav so it can't fight the autonomous motor command. */
  if (!g_mapping && !g_nav_mode) {
    if ((int32_t)(g_jog_until - now) > 0) {
      hal_set_velocity(g_jog_lin, g_jog_ang);
    } else if (g_calib_active) {
      ultra_config_t c;
      ultra_get_config(&c);
      float lin = 0.0f, ang = 0.0f;
      if (g_calib_mode == CALIB_MOVE_FWD) {
        const float brake_odom = g_calib_target_odom - c.forward_brake_margin_m;
        const bool timed_out = (g_calib_start_time_ms > 0 && (now - g_calib_start_time_ms > 5000));
        if ((float)g_odom_m >= brake_odom || timed_out) {
          if (timed_out) {
            DEBUG_PRINTF("[CALIB] MOVE_FWD TIMEOUT (>5s) at odom=%.3f / target=%.3f\n", (float)g_odom_m, brake_odom);
#if ULTRA_ENABLE_WIFI
            webLog("warn", "CALIB", "move_one_block timeout after 5s — halted");
#endif
          } else {
            DEBUG_PRINTF("[CALIB] MOVE_FWD complete at odom=%.3f\n", (float)g_odom_m);
#if ULTRA_ENABLE_WIFI
            webLog("info", "CALIB", "move_one_block complete");
#endif
          }
          g_calib_active = false;
          g_fl_stop_ms = g_rl_stop_ms = g_fr_stop_ms = g_rr_stop_ms = 0;
          hal_set_velocity(0.0f, 0.0f);
          return;
        } else {
          lin = c.speed_mps > 0.0f ? c.speed_mps : 0.5f;
        }
      } else if (g_calib_mode == CALIB_MOVE_REV) {
        const float brake_odom = g_calib_target_odom + c.reverse_brake_margin_m;
        const bool timed_out = (g_calib_start_time_ms > 0 && (now - g_calib_start_time_ms > 5000));
        if ((float)g_odom_m <= brake_odom || timed_out) {
          if (timed_out) {
            DEBUG_PRINTF("[CALIB] MOVE_REV TIMEOUT (>5s) at odom=%.3f / target=%.3f\n", (float)g_odom_m, brake_odom);
#if ULTRA_ENABLE_WIFI
            webLog("warn", "CALIB", "move_one_block_reverse timeout after 5s — halted");
#endif
          } else {
            DEBUG_PRINTF("[CALIB] MOVE_REV complete at odom=%.3f\n", (float)g_odom_m);
#if ULTRA_ENABLE_WIFI
            webLog("info", "CALIB", "move_one_block_reverse complete");
#endif
          }
          g_calib_active = false;
          g_fl_stop_ms = g_rl_stop_ms = g_fr_stop_ms = g_rr_stop_ms = 0;
          hal_set_velocity(0.0f, 0.0f);
          return;
        } else {
          lin = -(c.speed_mps > 0.0f ? c.speed_mps : 0.5f);
        }
      } else if (g_calib_mode == CALIB_TURN_CW || g_calib_mode == CALIB_TURN_CCW) {
        /* ROOT-CAUSE FIX: ultra_update() (called at the top of this 50ms tick) always
         * runs g_core.step() which returns DriveCmd{0,0} when the FSM is IDLE (not
         * mapping/nav), then calls hal_set_velocity(0,0) → zeroes all motor PWM.
         * This overwrites every motor command the 10ms turn FSM issued above.
         *
         * Fix: mirror the jog path — re-run the proportional controller HERE, after
         * ultra_update(), to override the zero. The 10ms path still runs for fast
         * inter-tick updates; this 50ms path ensures motors are always driven. */
        if (g_calib_active) {
          const float target_yaw = g_calib_start_yaw +
            ((g_calib_mode == CALIB_TURN_CCW) ? (float)M_PI / 2.0f : -(float)M_PI / 2.0f);
          float err = target_yaw - g_yaw;
          while (err >  (float)M_PI) err -= 2.0f * (float)M_PI;
          while (err <= -(float)M_PI) err += 2.0f * (float)M_PI;

          if (fabsf(err) < c.yaw_tolerance) {
            /* Within tolerance: hold motors — let 10ms FSM handle stable-tick counting */
            hal_set_velocity(0.0f, 0.0f);
          } else {
            const float s = (err > 0.0f) ? 1.0f : -1.0f;
            /* Track overshoot at 50ms resolution as well */
            if (g_calib_initial_dir != 0 &&
                ((g_calib_initial_dir > 0 && err < 0) || (g_calib_initial_dir < 0 && err > 0))) {
              g_calib_turn_overshot = true;
            }
            /* Dynamic brake on direction reversal: 1 tick pause before reversing */
            if (g_calib_last_ang != 0.0f && ((g_calib_last_ang > 0 && s < 0) || (g_calib_last_ang < 0 && s > 0))) {
              hal_set_velocity(0.0f, 0.0f);
              g_calib_last_ang = 0.0f;
            } else {
              const float overshoot_recovery_zone = (c.turn_creep_zone > 0.35f) ? c.turn_creep_zone : 0.35f;
              const bool in_creep = (fabsf(err) <= c.turn_creep_zone) ||
                                    (g_calib_turn_overshot && fabsf(err) <= overshoot_recovery_zone);
              if (in_creep) {
                const float creep_ang = s * c.turn_creep_vel;
                g_calib_last_ang = driveCreepTurnOrStop(creep_ang, c) ? creep_ang : 0.0f;
              } else {
              float a = c.turn_kp * err;
              if (a >  c.turn_max_vel) a =  c.turn_max_vel;
              if (a < -c.turn_max_vel) a = -c.turn_max_vel;
              hal_set_turn_direct(a, c.turn_max_vel, c, false);
              g_calib_last_ang = a;
            }
            }
          }
        }
        /* Skip generic hal_set_velocity below — turn path owns the motors directly */
      }
      if (g_calib_mode != CALIB_TURN_CW && g_calib_mode != CALIB_TURN_CCW) {
        hal_set_velocity(lin, ang);
      }
    } else {
      hal_set_velocity(0.0f, 0.0f); /* manual override inactive: ensure car stops */
    }
  }

  /* ── Debug/log stream (docs/10 Phase 5): synthesize log lines from FSM/calib activity so the
   * dashboard log console shows what the car is doing (the cores are pure-compute — they don't
   * log themselves). Edge-triggered to avoid flooding. Also relays nav arrived/blocked events. */
  static uint32_t s_last_transition_ms = 0;
  {
    ultra_status_t st;
    ultra_get_status(&st);
    static uint8_t prev_state = 255;
    static uint8_t prev_mode = 255;
    if (st.state != prev_state || (uint8_t)st.mode != prev_mode) {
      s_last_transition_ms = now;
      const char *nm = (st.mode == ULTRA_MODE_NAV) ? ultra_nav_state_name(st.state)
                                                   : ultra_state_name(st.state);
      /* Include full telemetry on every state transition so each line is self-contained */
      char tmsg[160];
      snprintf(tmsg, sizeof(tmsg),
               "%s | cell=(%ld,%ld) yaw=%.2fdeg F=%.2f L=%.2f R=%.2f odom=%.3fm encL=%lu encR=%lu",
               nm, (long)st.cell_x, (long)st.cell_y, g_yaw * 57.2958f,
               g_range_cache_m[US_FRONT], g_range_cache_m[US_LEFT], g_range_cache_m[US_RIGHT],
               (float)g_odom_m, (unsigned long)g_left_pulses, (unsigned long)g_right_pulses);
      webLog("info", (st.mode == ULTRA_MODE_NAV) ? "NAV" : "MAP", tmsg);
      prev_state = st.state;
      prev_mode = (uint8_t)st.mode;
    }
    if (st.mode == ULTRA_MODE_NAV) {
      const int ev = ultra_nav_take_event();
      if (ev == 1) {
        webSendRaw("{\"type\":\"event\",\"kind\":\"nav_arrived\"}");
        webLog("info", "NAV", g_nav_coverage ? "Full-coverage scan complete" : "Arrived at target");
      } else if (ev == 2) {
        webSendRaw("{\"type\":\"event\",\"kind\":\"nav_blocked\"}");
        webLog("warn", "NAV", "No path to target — navigation halted");
      }
    }
    /* hybrid: the sweep finished → tell the server to finalize + render the global map */
    if (g_hy_active && st.mode == ULTRA_MODE_MAP_HYBRID &&
        !strcmp(ultra_state_name(st.state), "STOPPED")) {
      webSendRaw("{\"type\":\"map_done\"}");
      webLog("info", "MAP", "Hybrid map complete — server finalizing");
      g_hy_active = false;
      g_mapping = false;
    }
    static bool prev_calib = false;
    if (prev_calib && !g_calib_active) {
      if (g_calib_turn_aborted) {
        char cmsg[112];
        snprintf(cmsg, sizeof(cmsg), "Calibration primitive ABORTED (max_dt=%.3fs, dt>30ms=%u)",
                 g_calib_turn_max_dt_s, (unsigned)g_calib_turn_dt30_cnt);
        webLog("warn", "CALIB", cmsg);
      } else if (g_calib_mode == CALIB_TURN_CW || g_calib_mode == CALIB_TURN_CCW) {
        char cmsg[140];
        snprintf(cmsg, sizeof(cmsg),
                 "Calibration primitive complete (max_dt=%.3fs, dt>30ms=%u, sum_dt=%.3fs, ticks=%u, skip6=%u)",
                 g_calib_turn_max_dt_s, (unsigned)g_calib_turn_dt30_cnt,
                 g_calib_turn_sum_dt_s, (unsigned)g_calib_turn_ticks, (unsigned)g_calib_turn_skip6);
        webLog("info", "CALIB", cmsg);

        float up1_x = 0.0f, up1_y = 0.0f, up1_z = 1.0f;
        const bool up1_ok = g_imu_ok && readAccelUnitVec(up1_x, up1_y, up1_z);
        if (up1_ok) {
          g_live_up_x = up1_x; g_live_up_y = up1_y; g_live_up_z = up1_z; g_live_up_ok = true;
        }
        const float g_norm_deg = sqrtf(g_calib_turn_gx_deg * g_calib_turn_gx_deg +
                                       g_calib_turn_gy_deg * g_calib_turn_gy_deg +
                                       g_calib_turn_gz_deg * g_calib_turn_gz_deg);
        const float shift_boot = up1_ok ? vecAngleDeg(g_up_x, g_up_y, g_up_z, up1_x, up1_y, up1_z) : -1.0f;
        const float shift_turn = (up1_ok && g_calib_turn_up0_ok)
                                     ? vecAngleDeg(g_calib_turn_up0_x, g_calib_turn_up0_y, g_calib_turn_up0_z,
                                                   up1_x, up1_y, up1_z)
                                     : -1.0f;
        char vmsg[240];
        snprintf(vmsg, sizeof(vmsg),
                 "[TURN_VEC] scaled=%.3fdeg tilt_raw=%.3fdeg z_raw=%.3fdeg g_vec=(%.2f,%.2f,%.2f)|%.3f up_now=(%.4f,%.4f,%.4f) dBoot=%.2f dTurn=%.2f",
                 g_calib_turn_scaled_deg, g_calib_turn_tilt_deg, g_calib_turn_gz_deg,
                 g_calib_turn_gx_deg, g_calib_turn_gy_deg, g_calib_turn_gz_deg, g_norm_deg,
                 up1_ok ? up1_x : 0.0f, up1_ok ? up1_y : 0.0f, up1_ok ? up1_z : 0.0f,
                 shift_boot, shift_turn);
        webLog("info", "CALIB", vmsg);
      } else {
        webLog("info", "CALIB", "Calibration primitive complete");
      }
    }
    prev_calib = g_calib_active;
  }

  static uint32_t last_bcast = 0;
  if (now - last_bcast >= 200) { /* ~5 Hz status push to the dashboard */
    last_bcast = now;
    webBroadcast();
  }
#endif

  static uint32_t last_log = 0;
  if (now - last_log >= 1000) {
    last_log = now;
    if (g_imu_ok && !g_calib_active && !g_turn_active && !g_mapping && !g_nav_mode) {
      float ux = 0.0f, uy = 0.0f, uz = 1.0f;
      if (readAccelUnitVec(ux, uy, uz)) {
        g_live_up_x = ux; g_live_up_y = uy; g_live_up_z = uz; g_live_up_ok = true;
      }
    }
    ultra_status_t st;
    if (ultra_get_status(&st)) {
      /* ── Serial heartbeat (existing) ── */
      const char *sname = (st.mode == ULTRA_MODE_NAV) ? ultra_nav_state_name(st.state)
                                                      : ultra_state_name(st.state);
      DEBUG_PRINTF("  %-18s cell=(%ld,%ld) free=%lu yaw=%.2f bias=%.5f encL=%lu encR=%lu "
                    "F=%.2f FL=%.2f FR=%.2f L=%.2f R=%.2f  heap=%u\n",
                    sname, (long)st.cell_x, (long)st.cell_y,
                    (unsigned long)st.blocks_mapped, g_yaw, g_gyro_z_bias,
                    (unsigned long)g_left_pulses, (unsigned long)g_right_pulses,
                    g_range_cache_m[US_FRONT], g_range_cache_m[US_FRONT_LEFT],
                    g_range_cache_m[US_FRONT_RIGHT], g_range_cache_m[US_LEFT],
                    g_range_cache_m[US_RIGHT], (unsigned)ESP.getFreeHeap());
#if ULTRA_ENABLE_WIFI
      /* ── WiFi 1 Hz heartbeat: sensor snapshot ── */
      {
        char smsg[120];
        snprintf(smsg, sizeof(smsg),
                 "[1Hz] F=%.2f FL=%.2f FR=%.2f L=%.2f R=%.2f  yaw=%.2fdeg  odom=%.3fm",
                 g_range_cache_m[US_FRONT], g_range_cache_m[US_FRONT_LEFT],
                 g_range_cache_m[US_FRONT_RIGHT], g_range_cache_m[US_LEFT],
                 g_range_cache_m[US_RIGHT], g_yaw * 57.2958f, (float)g_odom_m);
        webLog("info", "HAL", smsg);
      }
      /* ── WiFi 1 Hz: FSM + encoder + heading ── */
      {
        char fmsg[120];
        snprintf(fmsg, sizeof(fmsg),
                 "[1Hz] state=%s  cell=(%ld,%ld)  maps=%lu  encL=%lu encR=%lu  bias=%.5f",
                 sname, (long)st.cell_x, (long)st.cell_y,
                 (unsigned long)st.blocks_mapped,
                 (unsigned long)g_left_pulses, (unsigned long)g_right_pulses,
                 g_gyro_z_bias);
        webLog("info", "FSM", fmsg);
      }
      /* ── WiFi 1 Hz: motor commands ── */
      {
        char cmsg[64];
        snprintf(cmsg, sizeof(cmsg),
                 "[1Hz] cmd: lin=%.3f ang=%.3f  heap=%u  uptime=%lus",
                 g_curr_cmd_lin, g_curr_cmd_ang,
                 (unsigned)ESP.getFreeHeap(), (unsigned long)(now / 1000));
        webLog("info", "HAL", cmsg);
      }
#endif
    }
  }

#if ULTRA_ENABLE_WIFI
  /* Defer mini-map snapshot off 1Hz log bursts, FSM state transitions, and active turns. */
  static uint32_t last_mini = 0;
  if (g_mapping && (now - last_mini >= 2000) &&
      (now - last_log >= 400) &&
      (now - s_last_transition_ms >= 200) &&
      (fabsf(g_curr_cmd_ang) < 0.1f)) {
    ultra_status_t st_mini;
    if (ultra_get_status(&st_mini)) {
      last_mini = now;
      mapLogMiniAscii("Live", st_mini.cell_x, st_mini.cell_y, 4); // 9x9 grid around car
    }
  }
#endif

  /* ── Gyro recalibration semaphore ─────────────────────────────────────────────────────
   * Problem: recalibrateBiasOnly() needs physical standstill (600ms of still samples)
   * but the mapping FSM only parks for ~50ms between corrections. Waiting for stillness
   * passively is unpredictable and may never fire during active mapping.
   *
   * Solution: a 4-state semaphore that cooperates with the API pause/resume hook.
   *
   *  RECAL_IDLE        — normal operation, counting down to next recal window.
   *  RECAL_PENDING     — timer fired while car was moving; flag raised, waiting for
   *                      a natural motion boundary (lin_cmd == 0).
   *  RECAL_SETTLING    — API is paused, motors commanded to zero; waiting SETTLE_MS
   *                      for physical momentum to die and gyro vibration to damp.
   *  RECAL_RUNNING     — recalibrateBiasOnly() executing (600ms); resumes after.
   *
   * The API is chassis-blind: ultra_pause() / ultra_resume() are generic hooks.
   * The WHY (gyro recal) is entirely contained in this firmware layer.           */
  #define GYRO_RECAL_SETTLE_MS 1500UL  /* ms to wait after motors stop before sampling */
  enum class RecalState : uint8_t { IDLE, PENDING, SETTLING, RUNNING };
  static RecalState s_recal = RecalState::IDLE;
  static uint32_t s_settle_start_ms = 0;

  /* Always advance the interval timer even when paused, so the window stays accurate. */
  if (g_left_pulses != g_recal_enc_snap_l || g_right_pulses != g_recal_enc_snap_r) {
    g_recal_enc_snap_l = g_left_pulses;
    g_recal_enc_snap_r = g_right_pulses;
    g_recal_enc_still_since_ms = now;
  }

  switch (s_recal) {

    case RecalState::IDLE: {
      /* Only run periodic gyro recalibration during active mapping/navigation —
       * never in IDLE (where the user may align/test on the bench) or mid-calib turn. */
#if ULTRA_ENABLE_WIFI
      const bool auto_mission_active = (g_mapping || g_nav_mode) && !g_calib_active;
#else
      const bool auto_mission_active = true;
#endif
      if (!auto_mission_active) {
        g_last_recal_ms = now;
        break;
      }
      ultra_status_t st;
      const bool have_st = ultra_get_status(&st);
      /* In NAV mode, do not arm recal while awaiting position, corner-aligning, idle,
       * arrived, or stopped — otherwise a pending pause request ambushes the next nav_start. */
      const bool nav_stationary_or_setup =
          have_st && (st.mode == ULTRA_MODE_NAV) &&
          (st.state == 0 /* AWAITING_POSITION */ || st.state == 1 /* CORNER_ALIGN */ ||
           st.state == 2 /* IDLE */ || st.state == 8 /* ARRIVED */ || st.state == 11 /* STOPPED */);
      if (nav_stationary_or_setup) {
        g_last_recal_ms = now;
        break;
      }
      /* Opportunistic recalibration (>=15s since last recal):
       *  - Mapping: NEXT_ROW (MapperState::NEXT_ROW == 5)
       *  - Navigation: TURNING (NavState::TURNING == 4), which settles for wait_scan_ticks
       *    completely still before entering PAUSED at checkPauseRequest(NavState::MOVING).
       * Fallback: periodic timer every GYRO_RECAL_INTERVAL_MS (30s). */
      const bool is_nav = have_st && (st.mode == ULTRA_MODE_NAV);
      const bool in_opportunistic_boundary =
          have_st && (now - g_last_recal_ms >= 15000UL) &&
          (is_nav ? (st.state == 4 /* NavState::TURNING */)
                  : (st.state == 5 /* MapperState::NEXT_ROW */));
      const bool timer_due = (now - g_last_recal_ms >= GYRO_RECAL_INTERVAL_MS);
      if (in_opportunistic_boundary || timer_due) {
        ultra_request_pause(); /* Ask FSM to park at next atomic block or turn boundary */
        s_recal = RecalState::PENDING;
        s_settle_start_ms = now;
#if ULTRA_ENABLE_WIFI
        webLog("info", "RECAL", in_opportunistic_boundary
               ? (is_nav ? "[GYRO_RECAL] Opportunistic recal at TURNING — requested FSM safe pause"
                         : "[GYRO_RECAL] Opportunistic recal at NEXT_ROW — requested FSM safe pause")
               : "[GYRO_RECAL] Recal due (timer) — requested FSM safe pause at next block/turn");
#endif
        DEBUG_PRINTLN("[RECAL] Recal due - requested FSM safe pause");
      }
      break;
    }

    case RecalState::PENDING: {
#if ULTRA_ENABLE_WIFI
      if (!((g_mapping || g_nav_mode) && !g_calib_active)) {
        ultra_resume();
        g_last_recal_ms = now;
        s_recal = RecalState::IDLE;
        break;
      }
#endif
      /* Wait for FSM to enter PAUSED at an atomic block or turn boundary */
      if (ultra_is_paused()) {
        s_settle_start_ms = now;
        s_recal = RecalState::SETTLING;
      } else if (now - s_settle_start_ms > 20000UL) {
        /* Safety timeout (20s): if FSM did not reach a pause (e.g. car blocked), defer */
        ultra_resume(); // clear any pending pause request
        g_last_recal_ms = now;
        s_recal = RecalState::IDLE;
        DEBUG_PRINTLN("[RECAL] Pause request timed out (20s) - deferred");
      }
      break;
    }

    case RecalState::SETTLING: {
      static uint32_t s_gyro_still_since_ms = 0;
#if ULTRA_ENABLE_WIFI
      if (!((g_mapping || g_nav_mode) && !g_calib_active)) {
        ultra_resume();
        g_last_recal_ms = now;
        s_gyro_still_since_ms = 0;
        s_recal = RecalState::IDLE;
        break;
      }
#endif
      if (!ultra_is_paused()) {
        /* FSM unexpectedly left pause */
        s_gyro_still_since_ms = 0;
        s_recal = RecalState::IDLE;
        break;
      }
      /* Ensure motors are commanded to halt during settle */
      hal_set_velocity(0.0f, 0.0f);

      if (fabsf(g_last_gyro_rate) > 0.015f || s_gyro_still_since_ms == 0) {
        s_gyro_still_since_ms = now;
      }

      /* Wait at least 1200ms since pause began, encoders silent >= 1000ms,
       * AND corrected gyro rate quiet (<0.015 rad/s) for >= 800ms. */
      const bool settle_time_ok = (now - s_settle_start_ms >= 1200UL);
      const bool enc_silent_ok  = (now - g_recal_enc_still_since_ms >= 1000UL);
      const bool gyro_still_ok  = (now - s_gyro_still_since_ms >= 800UL);

      if (settle_time_ok && enc_silent_ok && gyro_still_ok) {
        s_recal = RecalState::RUNNING;
        g_last_recal_ms = now;
#if ULTRA_ENABLE_WIFI
        webLog("info", "RECAL", "[GYRO_RECAL] FSM paused & verified still — sampling gyro bias (600ms)");
#endif
        DEBUG_PRINTLN("[RECAL] FSM paused & verified still. Sampling gyro bias now (600ms)...");
        recalibrateBiasOnly();
        /* After recal, resume the FSM and go back to IDLE */
        ultra_resume();
        s_gyro_still_since_ms = 0;
        s_recal = RecalState::IDLE;
#if ULTRA_ENABLE_WIFI
        webLog("info", "RECAL", "[GYRO_RECAL] Done — FSM resumed");
#endif
        DEBUG_PRINTLN("[RECAL] Done, FSM resumed");

        /* Prevent the 600ms calibration delay from triggering FREEZE_RECOVER or DT_SKIP */
        const uint32_t done_ms = millis();
        g_last_loop_ms      = done_ms;
        g_last_tick_ms      = done_ms;
        g_last_turn_tick_ms = done_ms;
        g_yaw_last_us       = micros();
      } else if (now - s_settle_start_ms > 20000UL) {
        /* Safety timeout (20s): if car never settles, resume */
        ultra_resume();
        g_last_recal_ms = now;
        s_recal = RecalState::IDLE;
        DEBUG_PRINTLN("[RECAL] Settle timed out (20s) - deferred");
      }
      break;
    }

    case RecalState::RUNNING:
      /* Safeguard for transitions */
      ultra_resume();
      s_recal = RecalState::IDLE;
      break;
  }
}
