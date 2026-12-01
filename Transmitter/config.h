#pragma once

// ─────────────────────────────────────────────────────────────
//  config.h  —  All hardware pins & tunable constants
//  DIY RC Transmitter  |  ESP32-S3 DevKit N16R8
// ─────────────────────────────────────────────────────────────

// ── ADC / Joystick Pins ──────────────────────────────────────
#define PIN_THR_Y       2     // Left  stick Y  (Throttle)
#define PIN_YAW_X       1     // Left  stick X  (Yaw)
#define PIN_PITCH_Y     3     // Right stick Y  (Pitch)
#define PIN_ROLL_X      4     // Right stick X  (Roll)

// ── Switch Pins ──────────────────────────────────────────────
#define PIN_SW_MODE     5     // 2-Pos switch (HIGH = Manual, LOW = Stabilized)
#define PIN_SW_ARM      7     // 2-Pos switch (Arm/Disarm)

// ── LED / Buzzer Pins ────────────────────────────────────────
#define PIN_LED_GREEN   15    // Solid = linked | Blink = searching
#define PIN_LED_BLUE    16    // Blinks on telemetry packet
#define PIN_BUZZER      11    // Active buzzer

// ── ST7789 TFT Display Pins (7-Pin SPI) ──────────────────────
#define PIN_TFT_MOSI    14    // SDA pin on display
#define PIN_TFT_SCLK    47    // SCL pin on display
#define PIN_TFT_CS      -1    // Not used on 7-pin modules
#define PIN_TFT_DC      10    // DC / RS pin
#define PIN_TFT_RST     8     // RES / RST pin
#define PIN_TFT_BLK     41    // BLK (Backlight control)

// ── SSD1306 0.96" OLED Display Pins (4-Pin I2C) ──────────────
#define PIN_OLED_SDA    12    // I2C SDA
#define PIN_OLED_SCL    13    // I2C SCL
#define OLED_I2C_ADDR   0x3C  // Standard SSD1306 I2C address (0x3C or 0x3D)
#define OLED_WIDTH      128   // OLED pixel width
#define OLED_HEIGHT     64    // OLED pixel height
#define OLED_RESET      -1    // 4-pin OLED shares MCU reset

// ── E32-900T30D (868 MHz) ────────────────────────────────────
#define PIN_E32_TX      18    // ESP32 TX  →  E32 RX
#define PIN_E32_RX      17    // ESP32 RX  ←  E32 TX
#define PIN_E32_M0      39    // Normal operation
#define PIN_E32_M1      40    // Normal operation
#define PIN_E32_AUX     21    // Input monitoring

#define E32_SERIAL      Serial1
#define E32_BAUD        115200

// ── Protocol ─────────────────────────────────────────────────
#define PACKET_HEADER           0x55
#define CONTROL_PACKET_ID       0xA1
#define TELEMETRY_PACKET_ID     0xB2
#define BIND_KEY                0x4B52  

// ── Timing ───────────────────────────────────────────────────
#define TX_RATE_HZ              20      // Reduced to 20Hz to prevent half-duplex buffer collapse
#define TX_INTERVAL_MS          (1000 / TX_RATE_HZ)
#define SIGNAL_LOST_MS          1000    
#define BLUE_LED_BLINK_MS       15      

// ── ADC ──────────────────────────────────────────────────────
#define ADC_RESOLUTION          12      // 0–4095
#define ADC_SAMPLES             4       

// ── NVS Namespace ────────────────────────────────────────────
#define NVS_NAMESPACE           "rctx"

#ifndef PIN_HAPTIC
#define PIN_HAPTIC              42
#endif