#pragma once
// ================================================================
//  PINS.H — Self-Balancing Robot (Cellus)
//  ESP32-S3-DEV-N16R8 (16MB Flash, 8MB Octal PSRAM)
// ================================================================

// ── TMC2209 #1 (LEFT motor) ─────────────────────────────────────
#define STEP1_PIN    6
#define DIR1_PIN     7
#define EN1_PIN      4
#define UART1_TX     5      // TX only — one-way, no RX wire

// ── TMC2209 #2 (RIGHT motor) ────────────────────────────────────
#define STEP2_PIN    40
#define DIR2_PIN     39
#define EN2_PIN      42
#define UART2_TX     41     // TX only — one-way, no RX wire

// ── Shared dummy RX for HardwareSerial (never wired) ─────────────
#define DUMMY_RX     10     // Safe, unused pin

// ── Left Eye OLED (SH1106) — software I2C ────────────────────────
#define LEFT_EYE_SDA   17
#define LEFT_EYE_SCL   18    

// ── Right Eye OLED (SH1106) — software I2C ───────────────────────
#define RIGHT_EYE_SDA  16
#define RIGHT_EYE_SCL  15

// ── WS2812B LEDs (via 74AHCT125 level shifter) ───────────────────
// CHANGED from 36 to 38 to avoid Octal PSRAM bus conflict (33-37)
#define LED_PIN      38
#define NUM_LEDS     62

// ── MPU-9250 — hardware I2C ──────────────────────────────────────
// CHANGED from 47/48 to 42/41 to avoid onboard NeoPixel conflict (48)
#define MPU_SDA      9
#define MPU_SCL      8

// ── I2C Addresses ────────────────────────────────────────────────
#define MPU9250_ADDR     0x68   // AD0 tied to GND
#define OLED_ADDR        0x3C   // both eyes same address, separate buses

// ── Motor parameters ─────────────────────────────────────────────
#define MICROSTEPS        4
#define STEPS_PER_REV     200
#define MAX_SPEED_DEFAULT 5000  // steps/sec
#define R_SENSE           0.11f // TMC2209 sense resistor ohms

// ── Boot button ──────────────────────────────────────────────────
#define BOOT_BUTTON  0  // Safe for input, excluded from motor control

// ── Robot identity — change per physical robot ───────────────────
#define MY_ROBOT_ID  3   // 1, 2, 3, or 4