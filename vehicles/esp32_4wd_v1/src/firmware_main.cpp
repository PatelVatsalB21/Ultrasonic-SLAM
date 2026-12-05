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

/* PCA9685 global instance using the second hardware I2C bus (Wire1) */
static Adafruit_PWMServoDriver g_pca(PCA_ADDR, Wire1);

/* Encoder pins — direct ESP32 GPIO (hardware ISR required; PCA9685 is output-only). */
#define SPEED_LEFT  25    /* Left  encoder ISR - GPIO25 (Restored) */
#define SPEED_RIGHT 32    /* Right encoder ISR — GPIO32 (unchanged) */

/* ── CAL: calibration constants — MEASURE on the real car (docs/16 §3) ───────────────── */
/* Dual-encoder mode is now always active — both SPEED_LEFT (GPIO25) and SPEED_RIGHT (GPIO32)
 * are wired and running. ENC_SINGLE_SIDE has been removed (PCA9685 migration freed GPIO25).
 * ENC_METRES_PER_TICK is the per-wheel value; hal_read_odom_m averages left + right. */

#define ENC_METRES_PER_TICK 0.0168299f /* CAL: 0.2199m wheel circ / 40 ticks-per-rev. */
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
#define ENC_DEBOUNCE_US 10000UL /* 10 ms — suppresses motor-EMI noise on encoder lines.
                                  * Real min slot interval at max speed ≈ 22 ms (20 slots,
                                  * 219 mm circumference, 0.5 m/s) — 2× margin.
                                  * Hardware fix: also add 100nF cap across each encoder OUT/GND. */
static volatile uint32_t g_right_pulses = 0;
static volatile uint32_t g_right_last_us = 0;  /* must be volatile: read+write in ISR */
static void IRAM_ATTR rightSpeedISR() {
  const uint32_t now = micros();
  if (now - g_right_last_us > ENC_DEBOUNCE_US) {
    g_right_pulses++;
    g_right_last_us = now;
  }
}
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

static volatile uint32_t g_echo_rise_us[US_COUNT] = {};  /* micros() at ECHO rising edge  */
static volatile bool     g_echo_pending[US_COUNT]  = {}; /* true while pulse is in-flight  */

static volatile int g_active_sensor = -1; /* Only listen to the sensor we just triggered */

/* One ISR template — captures CHANGE edges for sensor index `idx`. */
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
  } else {
    /* Falling edge — pulse complete, compute distance */
    if (g_echo_pending[IDX]) {
      const uint32_t dur = now - g_echo_rise_us[IDX];
      
      /* EMI SPIKE REJECTOR: The HC-SR04 has a physical blanking interval. Any pulse
       * shorter than ~150µs (2.5cm) is physically impossible and is guaranteed to be
       * an EMI noise spike from the brushed motors. If we accept it, the FSM thinks
       * there is a wall 1cm away and violently swerves, causing a crash. */
      if (dur > 150) {
        g_echo_pending[IDX] = false;
        g_active_sensor = -1; /* Done listening, close the gate until next TRIG */
        
        float m = (float)dur * 0.0343f / 2.0f / 100.0f; /* µs → metres */
        if (m < 0.02f)            m = ULTRA_RANGE_WALL_M;
        if (m > ULTRA_RANGE_OPEN_M) m = ULTRA_RANGE_OPEN_M;
        portDISABLE_INTERRUPTS();
        g_range_cache_m[IDX] = m;
        portENABLE_INTERRUPTS();
      }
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
#define MPU6500_GYRO_ZOUT_H  0x47
#define MPU6500_LSB_PER_DPS  131.0f

static void webLog(const char *level, const char *tag, const char *msg); /* forward decl */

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
  BMI323_REG_CHIP_ID  = 0x00,
  BMI323_REG_ERR      = 0x01,
  BMI323_REG_STATUS   = 0x02,
  BMI323_REG_GYR_Z    = 0x08,
  BMI323_REG_GYR_CONF = 0x21,
  BMI323_REG_CMD      = 0x7E,
};
static const uint16_t BMI323_CHIP_ID       = 0x0043;
static const uint16_t BMI323_GYR_CONFIG    = 0x7098; /* HP, no avg, ODR/4 BW, +/-250 dps, 100 Hz */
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
         gyroSPI_readWord(BMI323_REG_GYR_CONF) == BMI323_GYR_CONFIG &&
         !(gyroSPI_readWord(BMI323_REG_ERR) & 0x0041); /* fatal or invalid gyro configuration */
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
  gyroSPI_writeWord(BMI323_REG_GYR_CONF, BMI323_GYR_CONFIG);
  delay(20); /* high-performance gyro startup plus filter settling */
  return gyroConfigOK();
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
    return NAN; /* BMI323 marks invalid data with 0x8000. */
  }
  g_gyro_fail_count = 0;
  return (float)raw / 131.072f * ((float)M_PI / 180.0f);
}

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
#endif

/* ── PCA9685 I2C (Motor bus on I2C_NUM_1) ─────────────────────────────────────────── */
#include "driver/i2c.h"
#define PCA_I2C_PORT        I2C_NUM_1
#define PCA_I2C_TIMEOUT_MS  8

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

/* Re-initialise and wake up the PCA9685 chip over I2C after a bus recovery, freeze, or brownout reset */
static void pca_chip_init() {
  /* Step 1: Put PCA9685 into sleep mode with Auto-Increment enabled.
   * PRE_SCALE (0xFE) can ONLY be written while SLEEP bit (bit 4) of MODE1 is 1. */
  uint8_t mode1_sleep[2] = { 0x00, 0x31 }; /* MODE1 (0x00): SLEEP=1, AI=1, ALLCALL=1 */
  i2c_master_write_to_device(PCA_I2C_PORT, PCA_ADDR, mode1_sleep, sizeof(mode1_sleep), pdMS_TO_TICKS(PCA_I2C_TIMEOUT_MS));

  /* Step 2: Write prescale for 1000 Hz PWM.
   * prescale = round(osc_freq / (4096 * update_rate)) - 1
   * For 27MHz oscillator (setOscillatorFrequency(27000000)) and 1000Hz:
   * round(27000000 / (4096 * 1000)) - 1 = 6 (0x06). */
  uint8_t prescale_cmd[2] = { 0xFE, 0x06 }; /* PRE_SCALE register (0xFE) */
  i2c_master_write_to_device(PCA_I2C_PORT, PCA_ADDR, prescale_cmd, sizeof(prescale_cmd), pdMS_TO_TICKS(PCA_I2C_TIMEOUT_MS));

  /* Step 3: Wake chip from sleep (SLEEP=0, AI=1, ALLCALL=1) */
  uint8_t mode1_wake[2] = { 0x00, 0x21 }; /* MODE1 (0x00): SLEEP=0, AI=1, ALLCALL=1 */
  i2c_master_write_to_device(PCA_I2C_PORT, PCA_ADDR, mode1_wake, sizeof(mode1_wake), pdMS_TO_TICKS(PCA_I2C_TIMEOUT_MS));
  delayMicroseconds(500); /* Datasheet mandates >= 500us for internal oscillator to stabilize */

  /* Step 4: Set RESTART bit in MODE1 to re-arm PWM output logic */
  uint8_t mode1_restart[2] = { 0x00, 0xA1 }; /* MODE1 (0x00): RESTART=1, AI=1, ALLCALL=1 */
  i2c_master_write_to_device(PCA_I2C_PORT, PCA_ADDR, mode1_restart, sizeof(mode1_restart), pdMS_TO_TICKS(PCA_I2C_TIMEOUT_MS));

  /* Step 5: Configure MODE2 (0x01) for totem-pole / push-pull output (OUTDRV=1, bit 2) */
  uint8_t mode2_cmd[2] = { 0x01, 0x04 }; /* MODE2 (0x01): OUTDRV=1 */
  i2c_master_write_to_device(PCA_I2C_PORT, PCA_ADDR, mode2_cmd, sizeof(mode2_cmd), pdMS_TO_TICKS(PCA_I2C_TIMEOUT_MS));
}

static void pcaI2C_install() {
  const bool locked = pcaLock(50);
  if (!locked) return;
  i2c_driver_delete(PCA_I2C_PORT);
  delay(5);

  /* Bus recovery: if motor electrical noise glitched the bus mid-transaction,
   * PCA9685 may be holding SDA low waiting for more clocks. Pulse SCL up to 9
   * times to force the slave to release SDA (I2C spec 3.1.16). */
  gpio_set_direction((gpio_num_t)PCA_SDA, GPIO_MODE_INPUT_OUTPUT_OD);
  gpio_set_direction((gpio_num_t)PCA_SCL, GPIO_MODE_OUTPUT);
  for (int i = 0; i < 9; i++) {
    gpio_set_level((gpio_num_t)PCA_SCL, 1);
    esp_rom_delay_us(5);
    gpio_set_level((gpio_num_t)PCA_SCL, 0);
    esp_rom_delay_us(5);
    if (gpio_get_level((gpio_num_t)PCA_SDA) == 1) break;
  }
  /* Send a manual STOP condition to complete any aborted transaction */
  gpio_set_direction((gpio_num_t)PCA_SDA, GPIO_MODE_OUTPUT);
  gpio_set_level((gpio_num_t)PCA_SDA, 0);
  esp_rom_delay_us(5);
  gpio_set_level((gpio_num_t)PCA_SCL, 1);
  esp_rom_delay_us(5);
  gpio_set_level((gpio_num_t)PCA_SDA, 1);
  esp_rom_delay_us(5);

  const i2c_config_t conf = {
    .mode             = I2C_MODE_MASTER,
    .sda_io_num       = PCA_SDA,
    .scl_io_num       = PCA_SCL,
    .sda_pullup_en    = GPIO_PULLUP_ENABLE,
    .scl_pullup_en    = GPIO_PULLUP_ENABLE,
    .master           = { .clk_speed = 50000 },
    .clk_flags        = 0,
  };
  i2c_param_config(PCA_I2C_PORT, &conf);
  i2c_driver_install(PCA_I2C_PORT, I2C_MODE_MASTER, 0, 0, 0);

  /* Prevent 1.015s CPU hangs: cap the hardware I2C timeout in APB clock cycles.
   * 80,000 cycles @ 80 MHz APB = 1 ms hardware timeout. If motor noise causes
   * lost ACKs or line contention, the call will fail fast (~1 ms) instead of
   * stalling loop() for over 1 second! */
  i2c_set_timeout(PCA_I2C_PORT, 80000);

  /* Re-initialize PCA9685 chip configuration and wake from sleep */
  pca_chip_init();
  pcaUnlock(locked);
}


/* ── Core 0 Motor Watchdog ────────────────────────────────────────────────────────
 * The watchdog protects against main-loop stalls (long operations,
 * OTA, WiFi buffer flush). This watchdog runs on Core 0 and cuts motors if Core 1
 * has been frozen for >400ms, preventing runaway driving in any freeze scenario. */
static volatile float g_curr_cmd_lin = 0.0f;
static volatile float g_curr_cmd_ang = 0.0f;

static void motor_watchdog_task(void *arg) {
  (void)arg;
  while (true) {
    const bool motors_active = (fabsf(g_curr_cmd_lin) > 0.01f || fabsf(g_curr_cmd_ang) > 0.01f);
    if (motors_active && loopStallMs() > 400) {
      if (pcaLock(20)) {
        for (uint8_t ch = 0; ch < 12; ch++) {
           /* Hardcoded setPin to 0 */
           uint8_t buf[5] = { (uint8_t)(0x06 + 4 * ch), 0, 0, (uint8_t)(4096 & 0xFF), (uint8_t)(4096 >> 8) };
           i2c_master_write_to_device(PCA_I2C_PORT, 0x40, buf, 5, pdMS_TO_TICKS(8));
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

static uint8_t g_pca_fail_count = 0;
#define PCA_I2C_FAIL_THRESHOLD 4
static void pcaI2C_setPin(uint8_t ch, uint16_t val) {
  if (!pcaLock(30)) return;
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
  
  const esp_err_t err = i2c_master_write_to_device(
      PCA_I2C_PORT, 0x40, buf, 5, pdMS_TO_TICKS(PCA_I2C_TIMEOUT_MS));
      
  if (err != ESP_OK) {
    if (++g_pca_fail_count >= PCA_I2C_FAIL_THRESHOLD) {
      g_pca_fail_count = 0;
      /* PCA9685 bus recovery: just reinstall the driver. Motor bus has pull-ups. */
      pcaI2C_install();
    }
  } else {
    g_pca_fail_count = 0;
  }
  pcaUnlock(true);
}


/* ───────────────────────────── HAL state — continued ────────────────────────────── */
/* (gyroI2C_install / gyroI2C_readReg16 / gyroI2C_writeReg / i2c_bus_recover removed:
 *  IMU transport is selected by USE_SPI_GYRO above.) */

/* g_imu_ok and g_range_cache_m are forward-declared above (before echoISR<> template). */
static int g_range_rr = 0;

static float g_gyro_z_bias = 0.0f;
float g_last_gyro_rate = 0.0f; /* fresh bias-corrected angular velocity (rad/s) */
static float g_yaw = 0.0f;
uint32_t g_yaw_last_us = 0; /* non-static: readGyroZ_safe() uses an earlier extern-decl to clamp dt after MPU reinit */
static int g_drive_sign = 0;
static double g_odom_m = 0.0;
static uint32_t g_odom_last_tot   = 0;
static uint32_t g_odom_left_last  = 0; /* per-encoder snapshots for outlier rejection */
static uint32_t g_odom_right_last = 0;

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
#define GYRO_RECAL_INTERVAL_MS   60000UL  /* 1 minute (was 2 min) — more frequent recals reduce accumulated yaw drift */
#define GYRO_RECAL_STILL_MS       3000UL  /* encoders quiet for 3 s (achievable between mapping blocks) */


/* Boot calibration: measures 200 samples over 600 ms, sets the initial bias, then
 * resets g_yaw to 0.  MUST only be called at boot (resets heading reference). */
static void calibrateGyroBias() {
  if (!g_imu_ok)
    return;
  const int N = 60;
  float sum = 0.0f;
  int valid_samples = 0;
  for (int i = 0; i < N; ++i) {
    const float gz = readGyroZ_safe();
    if (!isnan(gz)) {
      sum += gz;
      valid_samples++;
    }
    delay(10);
  }
  if (valid_samples > 0) {
    g_gyro_z_bias = sum / (float)valid_samples;
  } else {
    g_gyro_z_bias = 0.0f; /* fallback if completely dead */
  }
  g_yaw = 0.0f;  /* heading reference = boot heading; correct ONLY at power-on */
  g_yaw_last_us = micros();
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
  const float MPU6050_BIAS_SHIFT_THRESHOLD = 0.005f;
  const int MAX_CALIB_RETRIES = 3;
  
  int calib_retries = 0;
  float previous_gyro_bias = g_gyro_z_bias;
  
  while (calib_retries < MAX_CALIB_RETRIES) {
    float sum = 0.0f;
    int valid_samples = 0;
    webLog("info", "CALIB", "Periodic gyro re-cal started - keep car STILL");
    
    for (int i = 0; i < N; ++i) {
      /* Abort immediately if a manual calibration move starts (race-condition guard). */
      if (g_calib_active) {
        webLog("warn", "CALIB", "Periodic re-cal ABORTED (manual calib started)");
        return;
      }
      const float gz = readGyroZ_safe();
      if (!isnan(gz)) {
        sum += gz;
        valid_samples++;
      }
      vTaskDelay(pdMS_TO_TICKS(10));
      g_last_loop_ms = millis();
    }
    
    if (valid_samples == 0) {
      webLog("warn", "CALIB", "I2C timeout/dead bus during calibration. Retrying...");
      calib_retries++;
      for(int k=0; k<100; k++) { vTaskDelay(pdMS_TO_TICKS(10)); g_last_loop_ms = millis(); }
      continue;
    }
    
    const float new_bias = sum / (float)valid_samples;
    float bias_shift = fabsf(new_bias - previous_gyro_bias);
    
    if (bias_shift > MPU6050_BIAS_SHIFT_THRESHOLD) {
      char warn[90];
      snprintf(warn, sizeof(warn), "WARN: Unnatural bias shift (%.4f). Moving? Retrying...", bias_shift);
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
    return;
  }
  
  webLog("error", "CALIB", "ERROR: Gyro recal failed 3 times. Falling back to old bias.");
  g_gyro_z_bias = previous_gyro_bias;
}
#endif /* ULTRA_ENABLE_WIFI */


/* ── Fix 2: Non-blocking ranging — fires TRIG only; echo is captured by ISR ─────────
 * This function returns in < 20µs (just a TRIG pulse + round-robin advance).
 * The actual distance measurement is done asynchronously in the echoISR<IDX>() handlers.
 * Timeout guard: if a sensor's echo never arrives, force OPEN after US_ECHO_TIMEOUT_US. */
static void serviceRanging() {
  const uint32_t now_us = micros();
  /* Timeout guard: if a previous echo never fell within the timeout window,
   * clear the pending flag and leave the cached value as OPEN (no update needed,
   * cache was already initialised to OPEN at boot). */
  for (int s = 0; s < US_COUNT; s++) {
    if (g_echo_pending[s] && (now_us - g_echo_rise_us[s] > US_ECHO_TIMEOUT_US)) {
      g_echo_pending[s] = false;
      portDISABLE_INTERRUPTS();
      g_range_cache_m[s] = ULTRA_RANGE_OPEN_M;
      portENABLE_INTERRUPTS();
    }
  }
  /* Fire TRIG pulse for the current round-robin sensor (10µs HIGH pulse per datasheet). */
  const int i = g_range_rr;
  g_active_sensor = i; /* Open the ISR gate for this specific sensor */
  digitalWrite(US_TRIG[i], LOW);
  delayMicroseconds(3);
  digitalWrite(US_TRIG[i], HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG[i], LOW);
  /* Advance round-robin — the ISR will write g_range_cache_m[i] when echo returns. */
  g_range_rr = (i + 1) % US_COUNT;
}

/* ───────────────────────────── HAL callbacks ─────────────────────────────────────── */
static float hal_read_distance_m(ultra_sensor_id_t sensor) {
  return (sensor >= 0 && sensor < US_COUNT) ? g_range_cache_m[sensor] : ULTRA_RANGE_OPEN_M;
}

static float hal_read_yaw_rad(void) {
  if (g_imu_ok) {
    const uint32_t prev_us = g_yaw_last_us;
    /* Guard against rapid re-entry (<6ms): BMI323 hardware ODR is 10ms (100Hz).
     * If called again within <6ms (e.g. 10ms turn tick + 50ms loop collision),
     * return current g_yaw without polling early and triggering a false ZOH. */
    if (prev_us > 0 && (micros() - prev_us < 6000UL)) {
      return g_yaw;
    }
    const float gz = readGyroZ_safe();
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
    const bool zoh_active    = isnan(gz);
    const bool dt_overrun    = (dt > 0.080f);                        /* >80 ms tick */
    const float raw_dt       = dt;                                   /* preserve real elapsed dt for logs */
    const bool zoh_mid_turn  = zoh_active && (fabsf(g_curr_cmd_ang) > 0.01f);

    /* ── FIX 1 + FIX 2: DT_OVERRUN — skip integration + engage ZOH hold ────────────────
     *
     * WHAT HAPPENS DURING A FREEZE:
     *   If Core 1 stalls for >80ms, `dt` accumulates the whole gap while `gz` reflects
     *   only the angular rate at wake-up (after the car may have slowed or stopped).
     *   Integrating `gz * huge_dt` or retroactive `s_last_good_rate * huge_dt` injects
     *   phantom yaw offset that rotates the heading reference.
     *
     * FIX:
     *   When dt > 80ms, force dt = 0.0f before `g_yaw += ...` so this stale interval is
     *   skipped, and mark ZOH active in telemetry. Keeping dt sane also requires that
     *   normal loop ticks stay <80ms and g_yaw_last_us is reset after intentional pauses. */
    if (dt_overrun) {
      dt = 0.0f;
    }

    if (zoh_active) {
      /* I2C read failed. Zero-Order Hold: assume the angular velocity is the same
       * as the last successful read, rather than dropping the dt window or assuming
       * it was zero. This prevents physical overshoot caused by missing integration
       * ticks during high-speed turns when I2C is most vulnerable to motor EMI. */
      rate = s_last_good_rate;
      g_last_gyro_rate = rate;
    } else {
      rate = gz - g_gyro_z_bias;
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
      const float corrected_rate = gz - g_gyro_z_bias;
      const bool not_rotating = (fabsf(corrected_rate) < 0.02f);

      static uint32_t s_stop_since_ms = 0;
      if (is_commanded_stop && wheels_still && not_rotating) {
        if (s_stop_since_ms == 0) {
          s_stop_since_ms = millis();
        } else if (millis() - s_stop_since_ms > 1000) {
          /* Only update bias after 1000ms of absolute physical stillness. This prevents
           * deceleration spikes during brief mid-block yaw corrections or FSM state
           * transitions from corrupting the bias. */
          g_gyro_z_bias = (1.0f - 0.005f) * g_gyro_z_bias + 0.005f * gz;
        }
      } else {
        s_stop_since_ms = 0;
      }
    }

    s_yaw_prev = g_yaw;
    g_yaw += GYRO_Z_SIGN * rate * dt;
    while (g_yaw >  (float)M_PI) g_yaw -= 2.0f * (float)M_PI;
    while (g_yaw <= -(float)M_PI) g_yaw += 2.0f * (float)M_PI;

#if ULTRA_ENABLE_WIFI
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

    float dyaw_rad = g_yaw - s_yaw_prev;
    while (dyaw_rad >  (float)M_PI) dyaw_rad -= 2.0f * (float)M_PI;
    while (dyaw_rad <= -(float)M_PI) dyaw_rad += 2.0f * (float)M_PI;
    const float dyaw_deg = dyaw_rad * 57.2958f;
    const bool  yaw_jump = (fabsf(dyaw_deg) > 5.0f);   /* >5° in one 50ms tick is suspicious */

    /* TIER 1 — anomaly lines */
    if (zoh_mid_turn) {
      if (g_gyro_fail_count > 10) {
        g_gyro_abort_turn = true;
      }
      char amsg[128];
      snprintf(amsg, sizeof(amsg),
               "[ZOH_TURN] IMU sample unavailable mid-turn! cmd_ang=%.3f  ZOH_rate=%.4f  dt=%.3fs  yaw=%.2fdeg  spi_frozen=%u",
               g_curr_cmd_ang, s_last_good_rate, raw_dt, g_yaw * 57.2958f, (unsigned)g_gyro_fail_count);
      webLog("warn", "GYRO_WARN", amsg);
    }
    if (dt_overrun) {
      char amsg[160];
      snprintf(amsg, sizeof(amsg),
               "[DT_SKIP] dt=%.3fs (>80ms) — integration skipped (ZOH hold)  yaw=%.2fdeg  gz=%s  rate=%.4f  cmd_ang=%.3f  spi_frozen=%u",
               raw_dt, g_yaw * 57.2958f, zoh_active ? "NAN(ZOH)" : "ok", rate, g_curr_cmd_ang, (unsigned)g_gyro_fail_count);
      webLog("warn", "GYRO_WARN", amsg);
    }
    if (yaw_jump) {
      char amsg[128];
      snprintf(amsg, sizeof(amsg),
               "[YAW_JUMP] Δyaw=%.2fdeg in one tick!  yaw_prev=%.2f → yaw=%.2f  rate=%.4f  dt=%.3fs  ZOH=%d",
               dyaw_deg, s_yaw_prev * 57.2958f, g_yaw * 57.2958f, rate, raw_dt, (int)(zoh_active || dt_overrun));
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
static inline void pcaDigital(uint8_t ch, bool high) {
  pcaI2C_setPin(ch, high ? 4095 : 0);
}

/* Write an 8-bit PWM value (0–255) to a PCA9685 channel, scaled to 12-bit (0–4095).
 * Used for motor ENA/ENB channels (PCA_L1_ENA, PCA_L1_ENB, PCA_L2_ENA, PCA_L2_ENB). */
static inline void pcaPwm(uint8_t ch, int pwm8) {
  if (pwm8 <= 0)        { pcaI2C_setPin(ch, 0);    return; }
  if (pwm8 >= 255)      { pcaI2C_setPin(ch, 4095); return; }
  pcaI2C_setPin(ch, (uint16_t)((uint32_t)pwm8 * 4095u / 255u));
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

/* Silences / coasts all 4 motors on DRV8871 (and clears legacy ENA channels) */
static inline void cutAllMotorPwm() {
  pcaPwm(PCA_L1_IN1, 0);
  pcaPwm(PCA_L1_IN2, 0);
  pcaPwm(PCA_L1_IN3, 0);
  pcaPwm(PCA_L1_IN4, 0);
  pcaPwm(PCA_L2_IN1, 0);
  pcaPwm(PCA_L2_IN2, 0);
  pcaPwm(PCA_L2_IN3, 0);
  pcaPwm(PCA_L2_IN4, 0);
  pcaPwm(PCA_L1_ENA, 0);
  pcaPwm(PCA_L1_ENB, 0);
  pcaPwm(PCA_L2_ENA, 0);
  pcaPwm(PCA_L2_ENB, 0);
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

  /* Legacy ENA channel kept 0 */
  if (pca_ena <= 15) {
    pcaPwm(pca_ena, 0);
  }
}

/* Forward declaration for pure turn interception in hal_set_velocity */
static void hal_set_turn_direct(float ang, float turn_max_vel, const ultra_config_t &cfg, bool is_creep);

/* TODO (FIX2): Slew-rate limiter / soft-start acceleration ramp.
 * When accelerating from a standstill (e.g. transitioning from CORNER_ALIGN to MOVE_FORWARD),
 * ramp linear_mps over ~150-200ms instead of jumping instantaneously from 0 to full speed.
 * This will eliminate the sudden stall inrush current spike from all 4 DC motors that causes
 * the initial voltage sag. Keeping mapping algorithm untouched for now. */
static void hal_set_velocity(float linear_mps, float angular_radps) {
  g_curr_cmd_lin = linear_mps;
  g_curr_cmd_ang = angular_radps;
  g_drive_sign = (linear_mps > 1e-4f) ? 1 : (linear_mps < -1e-4f ? -1 : 0);
  const float ang_hw = angular_radps;
  /* Use wheel_base_m from live config so it is tunable from the dashboard. */
  ultra_config_t cfg;
  ultra_get_config(&cfg);
  const float wb = cfg.wheel_base_m > 0.01f ? cfg.wheel_base_m : WHEEL_BASE_M;
  /* FIX (yaw steering authority): symmetric differential with headroom.
   * Old formula: vl = lin - Δ, vr = lin + Δ — when lin == vmax, the outer wheel
   * immediately saturates (mag > 1.0 clamped to 1.0), leaving only 1–3 PWM counts
   * of differential — insufficient to steer a 4WD skid-steer against tire scrub.
   *
   * New formula: scale both wheels so max(|vl|, |vr|) == |lin|, preserving the
   * full speed magnitude on the faster side while pulling the slower side down by
   * the full differential amount. Neither wheel can saturate during forward driving.
   *
   * When ang == 0 (straight-line): half_diff = 0, scale = 1.0 → identical to old.
   * When ang != 0: scale < 1.0 — both wheels reduce slightly so the outer wheel
   * stays at linear_mps and the inner wheel drops by the full 2*half_diff. */
  const float half_diff = ang_hw * (wb * 0.5f);
  const float v_fast    = fabsf(linear_mps) + fabsf(half_diff);
  const float scale     = (v_fast > 1e-4f) ? (fabsf(linear_mps) / v_fast) : 1.0f;
  const float vl        = (linear_mps - half_diff) * scale;
  const float vr        = (linear_mps + half_diff) * scale;

  const bool now_moving = (fabsf(vl) > 1e-3f || fabsf(vr) > 1e-3f);
  const uint32_t now = millis();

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

  /* INTERCEPT: If this is a pure turn (e.g. from the SLAM corner-align),
   * the omni-wheel formula below calculates a tiny magnitude (~0.006) which 
   * maps to min_pwm + 1. Redirect pure turns to the direct turn driver. */
  if (fabsf(linear_mps) < 1e-4f && fabsf(angular_radps) >= 1e-3f) {
    /* Use is_creep = false so it uses proportional FAST mode, or true if it's very slow. 
     * Mapping turn_vel is usually 0.15 rad/s, which is below max. */
    bool is_creep = fabsf(angular_radps) <= (cfg.turn_creep_vel + 1e-4f);
    const float rate_limit = (cfg.turn_creep_vel * 1.5f > 0.06f) ? (cfg.turn_creep_vel * 1.5f) : 0.06f;
    if (is_creep && fabsf(g_last_gyro_rate) > rate_limit) {
      /* Already spinning faster than creep velocity — brake! */
      cutAllMotorPwm();
      g_was_moving = true;
      return;
    }
    hal_set_turn_direct(angular_radps, cfg.turn_max_vel, cfg, is_creep);
    return;
  }

  /* Side trim + individual motor trim combined into one additive offset per motor. */
  const int trim_fl = (int)(cfg.motor_left_trim  + cfg.motor_fl_trim + 0.5f);
  const int trim_rl = (int)(cfg.motor_left_trim  + cfg.motor_rl_trim + 0.5f);
  const int trim_fr = (int)(cfg.motor_right_trim + cfg.motor_fr_trim + 0.5f);
  const int trim_rr = (int)(cfg.motor_right_trim + cfg.motor_rr_trim + 0.5f);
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
  if (fabsf(ang) < 1e-4f || turn_max_vel < 1e-3f) {
    hal_set_velocity(0.0f, 0.0f);
    return;
  }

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

  /* Legacy ENA/ENB lines silenced */
  pcaPwm(PCA_L1_ENA, 0);
  pcaPwm(PCA_L1_ENB, 0);
  pcaPwm(PCA_L2_ENA, 0);
  pcaPwm(PCA_L2_ENB, 0);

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
  XF(speed_mps) XF(turn_kp) XF(turn_max_vel) XF(turn_creep_zone) XF(turn_creep_vel)                \
  XU(turn_stable_ticks) XF(yaw_tolerance) XF(heading_correction_kp) XF(heading_max_correction)     \
  XB(use_proportional_turn) XB(pose_anchored_blocks) XF(lattice_phase_clamp_m) XF(realign_yaw_threshold_deg)                 \
  XF(reaim_yaw_threshold) XU(reaim_lookahead_cells) XF(min_safe_dist) XF(min_safe_dist_side)       \
  XF(min_safe_dist_front) XF(corner_front_block_max_m) XF(iterable_dist) XF(iterable_dist_find_space) XU(side_confirm_ticks) XF(find_space_overshoot_m)    \
  XF(reentry_hysteresis) XF(commit_roundoff) XF(overshoot_ignore_ratio)                        \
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
  XF(imu_gyro_bias_radps) XU(map_size) XU(initial_mapsize)                                         \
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

static void mapLogMiniAscii(const char* context, int cx, int cy, int radius = 3) {
  if (g_ws.count() == 0) return;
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
  while (true) {
    if (xQueueReceive(g_weblog_queue, &logMsg, pdMS_TO_TICKS(50)) == pdTRUE) {
      if (g_ws.count() == 0) {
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
    g_ws.cleanupClients();
#endif
  }
}

static void webLog(const char *level, const char *tag, const char *msg) {
  if (g_ws.count() == 0 || g_weblog_queue == NULL)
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
  if (g_ws.count() == 0 || g_weblog_queue == NULL || !json)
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
  if (g_ws.count() == 0 || g_weblog_queue == NULL)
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
  String s;
  serializeJson(d, s);
  char *buf = strdup(s.c_str());
  if (!buf)
    return;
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
  return g_ws.count() > 0 && g_hy_unacked < HY_MAX_UNACKED;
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
        String s; serializeJson(m, s); g_ws.textAll(s);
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
      if (g_mapping && !g_hy_active) {
         mapLogAscii("Final Map");
      }
      ultra_set_mode(ULTRA_MODE_IDLE);
    ultra_set_mode(ULTRA_MODE_IDLE);
    g_mapping = false;
    g_hy_active = false;
    g_calib_active = false;
    ultra_map_free(); /* return mapper grid + explore scratch to the heap */
    { char hm[48]; snprintf(hm, sizeof(hm), "Mapping stopped  free heap=%u", (unsigned)ESP.getFreeHeap()); webLog("info", "MAP", hm); }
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
    calibrateGyroBias();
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
      } else if (!strcmp(cmd, "turn_90_cw")) {
        g_calib_mode = CALIB_TURN_CW;
        g_calib_start_yaw = g_yaw;
        g_calib_start_enc = g_left_pulses;
        g_calib_turn_stable = 0;
        g_calib_turn_overshot = false;
        g_calib_initial_dir = -1;
        g_calib_last_ang = 0.0f;
        g_turn_motors_stopped = false;
        /* Disable per-motor start/stop delays for turns — irrelevant for point-turns
         * and caused hold/creep oscillation from repeated stop-delay retriggering. */
        g_fl_enable_ms = g_rl_enable_ms = g_fr_enable_ms = g_rr_enable_ms = 0;
        g_fl_stop_ms   = g_rl_stop_ms   = g_fr_stop_ms   = g_rr_stop_ms   = 0;
        g_was_moving = false;
        g_calib_active = true;
      } else if (!strcmp(cmd, "turn_90_ccw")) {
        g_calib_mode = CALIB_TURN_CCW;
        g_calib_start_yaw = g_yaw;
        g_calib_start_enc = g_left_pulses;
        g_calib_turn_stable = 0;
        g_calib_turn_overshot = false;
        g_calib_initial_dir = 1;
        g_calib_last_ang = 0.0f;
        g_turn_motors_stopped = false;
        g_fl_enable_ms = g_rl_enable_ms = g_fr_enable_ms = g_rr_enable_ms = 0;
        g_fl_stop_ms   = g_rl_stop_ms   = g_fr_stop_ms   = g_rr_stop_ms   = 0;
        g_was_moving = false;
        g_calib_active = true;
      }
    }
    ackTo(client, "calib_cmd", true, "");
  } else if (!strcmp(type, "nav_set_start")) {
    /* place the car at the start cell + fix the lattice (corner-align if enabled). map_yaw=0:
     * the car must face the map's +X (same heading it had when mapping began). */
    const int nx = msg["x"] | -1, ny = msg["y"] | -1;
    if (!g_nav_mode) {
      ackTo(client, "nav_set_start", false, "not in nav mode (load a map first)");
    } else {
      const bool ok = ultra_nav_set_position(nx, ny, 0.0f);
      g_nav_have_target = false;
      g_nav_coverage = false;
      if (ok) {
        char b[64];
        snprintf(b, sizeof(b), "Start cell (%d,%d) set; calibrating heading/anchor", nx, ny);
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
    ultra_nav_stop();
    ultra_nav_free(); /* return nav grid + Dijkstra scratch to the heap */
    g_nav_mode = false;
    { char hm[48]; snprintf(hm, sizeof(hm), "Navigation stopped  free heap=%u", (unsigned)ESP.getFreeHeap()); webLog("info", "NAV", hm); }
    ackTo(client, "nav_stop", true, "");
  } else {
    ackTo(client, type, true, ""); /* calib_cmd variants, etc. — acked (not all implemented) */
  }
}

static void onWsEvent(AsyncWebSocket *, AsyncWebSocketClient *client, AwsEventType ev, void *arg,
                      uint8_t *data, size_t len) {
  switch (ev) {
  case WS_EVT_CONNECT: {
    char connmsg[96];
    snprintf(connmsg, sizeof(connmsg), "Client id=%u connected from %s  heap=%u bytes",
             client->id(), client->remoteIP().toString().c_str(), (unsigned)ESP.getFreeHeap());
    DEBUG_PRINTF("[WS] %s\n", connmsg);
    /* Send a greeting log immediately so the client sees something right away */
    webLog("info", "SYS", connmsg);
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
    }
    return;
  }
  case WS_EVT_DISCONNECT: {
    char discmsg[48];
    snprintf(discmsg, sizeof(discmsg), "Client id=%u disconnected", client->id());
    DEBUG_PRINTF("[WS] %s\n", discmsg);
    webLog("info", "SYS", discmsg);
    return;
  }
  case WS_EVT_ERROR:
    DEBUG_PRINTF("[WS] ERROR id=%u\n", client->id());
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

  g_server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  g_server.begin();
  DEBUG_PRINTF("  WiFi AP '%s' up -> http://%s/   free heap=%u\n", AP_SSID,
                WiFi.softAPIP().toString().c_str(), (unsigned)ESP.getFreeHeap());
}

/* Push status to all WS clients; call at ~5 Hz from loop. */
static void webBroadcast() {
  if (g_ws.count() == 0 || g_weblog_queue == NULL)
    return;
  WebLogMsg logMsg;
  logMsg.type = 1;
  logMsg.dynStr = nullptr; /* Signal webLogTask on Core 0 to serialize status */
  xQueueSend(g_weblog_queue, &logMsg, 0);
}
#endif /* ULTRA_ENABLE_WIFI */

/* ───────────────────────────── lifecycle ─────────────────────────────────────────── */
static uint32_t g_last_tick_ms = 0;

void setup() {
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
  xTaskCreatePinnedToCore(webLogTask, "webLogTask", 4096, NULL, 1, NULL, 0);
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

  /* PCA9685 I2C init on Wire1 */
  Wire1.begin(PCA_SDA, PCA_SCL);
  Wire1.setClock(50000);
  g_pca.begin();
  g_pca.setOscillatorFrequency(27000000);
  g_pca.setPWMFreq(PCA_FREQ);
  pcaI2C_install(); /* hand off Wire1 to ESP-IDF for 8ms timeout enforcement */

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

  /* Dual-encoder mode: both sides active (GPIO25 left, GPIO32 right). */
  pinMode(SPEED_LEFT,  INPUT_PULLUP);
  pinMode(SPEED_RIGHT, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(SPEED_LEFT),  leftSpeedISR,  FALLING);
  attachInterrupt(digitalPinToInterrupt(SPEED_RIGHT), rightSpeedISR, FALLING);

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
        /* Force these advanced features OFF on boot (per user request) */
        cfg.explore_unknown_enabled = false;
        cfg.wall_snap_enable = false;
        cfg.slip_ff_enable = false;
        /* Force corrected tuning params so stale NVS blobs cannot re-introduce bugs.
         * When user saves from dashboard, these new values persist going forward. */
        if (stored.turn_creep_zone < 0.05f || stored.turn_creep_zone > 0.40f) {
          cfg.turn_creep_zone        = 0.26f; /* default 0.26 rad (~15 deg) creep zone: fast turn for 75 deg, creep for 15 deg */
        }
        if (stored.yaw_tolerance > 0.025f || stored.yaw_tolerance < 0.005f) {
          cfg.yaw_tolerance          = 0.02f; /* 0.02 rad = ~1.15 deg tight gate (replaces stale 0.05 rad / 2.86 deg) */
        }
        if (stored.find_space_overshoot_m < 0.05f || stored.find_space_overshoot_m > 0.50f) {
          cfg.find_space_overshoot_m = 0.13f; /* default 13 cm past corner before turning in FIND_SPACE */
        }
        cfg.turn_creep_vel           = 0.05f; /* force safe creep to prevent brownouts on overshoot reversal */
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
        cfg.turn_kp                  = 2.5f; /* force stronger continuous steering */
        cfg.realign_yaw_threshold_deg = 3.0f; /* was 1.0 - small errors handled by in-motion PID, avoid lateral scrub from imuTurns */
        cfg.step_down_brake_margin_m = 0.0f; /* force 0.0m so stale NVS (0.1m) does not shorten MOVE_DOWN */
        /* Clear premature stop delays: single rear encoder cars must never cut rear wheels early */
        cfg.motor_fl_stop_delay_ms   = 0.0f;
        cfg.motor_rl_stop_delay_ms   = 0.0f;
        cfg.motor_fr_stop_delay_ms   = 0.0f;
        cfg.motor_rr_stop_delay_ms   = 0.0f;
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
  if (cfg.metres_per_tick == 0.0f) {
    cfg.metres_per_tick = ENC_METRES_PER_TICK;
  }

  ultra_hal_t hal = {};
  hal.read_distance_m = hal_read_distance_m;
  hal.read_yaw_rad = hal_read_yaw_rad;
  hal.read_odom_m = hal_read_odom_m;
  /* Bind the core wrapper instead of hal_set_velocity directly. This blocks the core's
   * idle 0,0 commands when a manual override (jog/calib) is active, fixing the double-call bug. */
  hal.set_velocity = [](float lin, float ang) {
    bool manual_override = g_calib_active || ((int32_t)(g_jog_until - millis()) > 0);
    if (manual_override) return;
    hal_set_velocity(lin, ang);
  };
  hal.log_line = hal_log_line;
#if ULTRA_ENABLE_WIFI
  hal.map_chunk = hal_map_chunk;             /* hybrid streaming (docs/19) — WiFi only */
  hal.hybrid_can_send = hal_hybrid_can_send; /* back-pressure gate                     */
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


void loop() {
  g_last_loop_ms = millis();
  
#if ULTRA_ENABLE_WIFI
  if (g_should_reboot) {
    delay(100);
    ESP.restart();
  }
  if (g_ota_active) {
    return; /* Suspend all tasks while OTA is streaming to prevent CPU/TCP starvation */
  }
#endif

  const uint32_t now = millis();

  /* ── 10ms turn FSM tick ────────────────────────────────────────────────     */
#if ULTRA_ENABLE_WIFI
  if (!g_mapping && !g_nav_mode && g_calib_active &&
      (g_calib_mode == CALIB_TURN_CW || g_calib_mode == CALIB_TURN_CCW) &&
      (now - g_last_turn_tick_ms >= 10)) {
    g_last_turn_tick_ms = now;
    ultra_config_t c;
    ultra_get_config(&c);

    hal_read_yaw_rad(); /* Keep yaw strictly fresh at 10ms so FSM can react instantly */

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
           * Geared DC motors with min_pwm can accelerate to 25 deg/sec if powered continuously.
           * If actual rotation rate exceeds desired creep speed, cut motor PWM for this tick (brake)
           * so friction/back-EMF governs speed to true creep_vel! */
          const float current_rate = fabsf(g_last_gyro_rate);
          const float creep_ang = s * c.turn_creep_vel;
          const float rate_limit = (c.turn_creep_vel * 1.5f > 0.06f) ? (c.turn_creep_vel * 1.5f) : 0.06f;
          if (current_rate > rate_limit) {
            hal_set_velocity(0.0f, 0.0f);
            g_calib_last_ang = 0.0f;
          } else {
            hal_set_turn_direct(creep_ang, c.turn_max_vel, c, true);
            g_calib_last_ang = creep_ang;
          }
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
      const float current_rate = fabsf(g_last_gyro_rate);
      const float rate_limit = (c.turn_creep_vel * 1.5f > 0.06f) ? (c.turn_creep_vel * 1.5f) : 0.06f;
      if (current_rate > rate_limit) {
        /* Cut motor PWM for this 10ms slice to brake */
        cutAllMotorPwm();
      } else {
        /* Re-assert creep turn drive */
        hal_set_turn_direct(g_curr_cmd_ang, c.turn_max_vel, c, true);
      }
    }
  }

  if (now - g_last_tick_ms < 50) {
    return;
  }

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
    pcaI2C_install();
    /* Zero all motor channels so the driver starts from a known state. The FSM will
     * re-issue its commanded velocity on the very next ultra_update() call. */
    for (uint8_t ch = 0; ch <= 11; ch++) {
      pcaI2C_setPin(ch, 0);
    }
    /* Reinit gyro if it was previously OK — re-configures its registers after
     * any power glitch that may have reset the MPU6050 internal state. */
    if (g_imu_ok) {
      g_imu_ok = gyroInit();
    }
    /* Reset timestamps to NOW after recovery so hal_read_yaw_rad() discards the
     * freeze duration instead of integrating phantom yaw over the stalled interval. */
    g_yaw_last_us  = micros();
    g_last_loop_ms = millis();
  }
  g_last_tick_ms = millis();

  /* Unconditionally integrate yaw at 20Hz. If we don't do this, pausing the FSM
   * stops yaw integration, leading to a huge dt on resume. */
  hal_read_yaw_rad();

  serviceRanging();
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
                const float current_rate = fabsf(g_last_gyro_rate);
                const float creep_ang = s * c.turn_creep_vel;
                const float rate_limit = (c.turn_creep_vel * 1.5f > 0.06f) ? (c.turn_creep_vel * 1.5f) : 0.06f;
                if (current_rate > rate_limit) {
                  hal_set_velocity(0.0f, 0.0f);
                  g_calib_last_ang = 0.0f;
                } else {
                  hal_set_turn_direct(creep_ang, c.turn_max_vel, c, true);
                  g_calib_last_ang = creep_ang;
                }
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
    if (prev_calib && !g_calib_active)
      webLog("info", "CALIB", "Calibration primitive complete");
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

    case RecalState::IDLE:
      /* Check if a new recalibration window is due. */
      if (now - g_last_recal_ms >= GYRO_RECAL_INTERVAL_MS) {
        s_recal = RecalState::PENDING;
#if ULTRA_ENABLE_WIFI
        webLog("info", "RECAL", "[GYRO_RECAL] Recal due — waiting for motion boundary to pause FSM");
#endif
        DEBUG_PRINTLN("[RECAL] Recal due - flagged PENDING");
      }
      break;

    case RecalState::PENDING:
      /* Gyro wants recal. Wait for the FSM to reach a natural motion boundary:
       * either the car is not in an active mapping/nav run (g_mapping == false),
       * OR the motor command has settled to zero (cmd_lin near 0 for a tick).
       * We read the car's commanded velocity via g_curr_cmd_lin which is set by
       * hal_set_velocity() — the most recent velocity the FSM issued.
       * Do NOT force-pause mid-turn or mid-forward-drive. */
      if (!g_mapping || (fabsf(g_curr_cmd_lin) < 0.01f && fabsf(g_curr_cmd_ang) < 0.01f)) {
        /* Pause the FSM — motors will be commanded to 0 by ultra_update() each tick. */
        ultra_pause();
        s_settle_start_ms = now;
        s_recal = RecalState::SETTLING;
#if ULTRA_ENABLE_WIFI
        webLog("info", "RECAL", "[GYRO_RECAL] FSM paused for gyro recal — settling motors");
#endif
        DEBUG_PRINTLN("[RECAL] FSM paused, settling...");
      }
      break;

    case RecalState::SETTLING:
      /* Motors are being held at zero by the paused API. Wait for physical momentum
       * and vibration to die before taking bias samples. */
      if (now - s_settle_start_ms >= GYRO_RECAL_SETTLE_MS) {
        s_recal = RecalState::RUNNING;
        /* recalibrateBiasOnly() takes ~600ms (200 samples × 3ms delay) synchronously.
         * loop() is blocked during this time. That is acceptable: the API is already
         * paused so the FSM is not advancing, and ul_update() will re-zero motors if
         * any timer fires inside the WS task. */
        g_last_recal_ms = now;
        DEBUG_PRINTLN("[RECAL] Sampling gyro bias now (600ms)...");
        recalibrateBiasOnly();
        /* After recal, resume the FSM and go back to IDLE. */
        ultra_resume();
        s_recal = RecalState::IDLE;
#if ULTRA_ENABLE_WIFI
        webLog("info", "RECAL", "[GYRO_RECAL] Done — FSM resumed");
#endif
        DEBUG_PRINTLN("[RECAL] Done, FSM resumed");
        
        /* FIX: Prevent the intentional 600ms calibration delay from triggering
         * FREEZE_RECOVER, motor_watchdog_task, or a 0.66s [DT_SKIP] on the next tick. */
        const uint32_t done_ms = millis();
        g_last_loop_ms      = done_ms;
        g_last_tick_ms      = done_ms;
        g_last_turn_tick_ms = done_ms;
        g_yaw_last_us       = micros();
      }
      break;

    case RecalState::RUNNING:
      /* Should never be reached: RUNNING → IDLE atomically inside SETTLING. Safeguard. */
      ultra_resume();
      s_recal = RecalState::IDLE;
      break;
  }
}
