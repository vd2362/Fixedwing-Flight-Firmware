#include "display.h"
#include "config.h"
#include <SPI.h>
#include <Wire.h>
#include <TFT_eSPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define DISPLAY_REFRESH_MS  16       // ~60Hz refresh rate for ST7789 PFD
#define OLED_REFRESH_MS     100      // 10Hz refresh rate for I2C OLED telemetry
#define OLED_I2C_FREQ       100000UL // 100kHz standard mode for stable ESP32-S3 i2c-ng

#define BAR_HEIGHT          26       // Header & footer height in pixels

static TFT_eSPI* tft = nullptr;
static TFT_eSprite* sprite = nullptr;
static Adafruit_SSD1306* oled = nullptr;
static bool _oledReady = false;

static uint32_t _lastDrawMs     = 0;
static uint32_t _lastOledDrawMs = 0;
static volatile bool _forceRedraw = false;

// Helper to verify the OLED physically ACKs on the I2C bus before streaming data
static uint8_t probeOledAddress() {
  const uint8_t candidates[2] = { OLED_I2C_ADDR, 0x3D };
  for (int i = 0; i < 2; i++) {
    Wire.beginTransmission(candidates[i]);
    if (Wire.endTransmission() == 0) {
      return candidates[i];
    }
  }
  return 0; // No ACK received
}

void displayInit() {
  // ── 1. Initialize SSD1306 (2nd Display - I2C) First ─────────
  Wire.setPins(PIN_OLED_SDA, PIN_OLED_SCL);
  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL, OLED_I2C_FREQ);
  delay(20); // Allow OLED power rail to settle

  uint8_t detectedAddr = probeOledAddress();
  if (detectedAddr != 0) {
    if (oled == nullptr) {
      // Lock clkDuring and clkAfter both to 100kHz so Adafruit_SSD1306 never resets Wire clock
      oled = new Adafruit_SSD1306(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET, OLED_I2C_FREQ, OLED_I2C_FREQ);
    }

    // Pass reset=true, periphBegin=false so Adafruit_SSD1306 does NOT call Wire.begin() again
    if (oled->begin(SSD1306_SWITCHCAPVCC, detectedAddr, true, false)) {
      _oledReady = true;
      oled->clearDisplay();
      oled->display();
      Serial.printf("[DISPLAY] SSD1306 OLED ready at I2C 0x%02X (SDA=%d, SCL=%d)\n",
                    detectedAddr, PIN_OLED_SDA, PIN_OLED_SCL);
    } else {
      _oledReady = false;
      Serial.println("[ERR] SSD1306 RAM buffer allocation failed!");
    }
  } else {
    _oledReady = false;
    Serial.printf("[WARN] SSD1306 OLED not detected on SDA=GPIO%d, SCL=GPIO%d! Check wiring/power.\n",
                  PIN_OLED_SDA, PIN_OLED_SCL);
  }

  // ── 2. Initialize ST7789 (1st Display - SPI) ────────────────
  if (tft == nullptr) {
    tft = new TFT_eSPI();
  }
  if (sprite == nullptr) {
    sprite = new TFT_eSprite(tft);
  }

  pinMode(PIN_TFT_BLK, OUTPUT);
  digitalWrite(PIN_TFT_BLK, HIGH);

  tft->begin();
  tft->setRotation(0); // Flipped 180° from 2 -> 0 to fix upside-down orientation
  tft->fillScreen(TFT_BLACK);

  // Force 8-bit color to halve the memory requirement to ~57KB
  sprite->setColorDepth(8);

  if (sprite->createSprite(TFT_WIDTH, TFT_HEIGHT) == nullptr) {
    Serial.println("[ERR] FATAL: Not enough RAM to create the display sprite.");
  }

  // Show synchronized startup splash on both displays
  displaySplash();
}

void displaySplash() {
  // Prepare 1st display (ST7789)
  if (sprite != nullptr && sprite->created()) {
    sprite->fillSprite(TFT_BLACK);
    sprite->setTextColor(TFT_WHITE, TFT_BLACK);
    sprite->setTextSize(4);
    sprite->setCursor(25, 100);
    sprite->print("HELLO VD");
    sprite->pushSprite(0, 0);
  }

  // Prepare 2nd display (SSD1306 OLED) 
  if (_oledReady && oled != nullptr) {
    oled->clearDisplay();
    oled->setTextColor(SSD1306_WHITE);
    oled->setTextSize(2);
    oled->setCursor(16, 24);
    oled->print("HELLO VD");
    oled->display();
  }

  // Hold text on both displays simultaneously
  delay(10000);

  // Clear 1st display
  if (sprite != nullptr && sprite->created()) {
    sprite->fillSprite(TFT_BLACK);
    sprite->pushSprite(0, 0);
  }

  // Clear 2nd display
  if (_oledReady && oled != nullptr) {
    oled->clearDisplay();
    oled->display();
  }
}

static void updateOledTelemetry(const TelemetryPacket& tlm, bool linked) {
  if (!_oledReady || oled == nullptr) return;

  oled->clearDisplay();
  oled->setTextWrap(false);
  oled->setTextColor(SSD1306_WHITE);

  // Convert distance from meters to kilometers
  float distKm = tlm.distHome / 1000.0f;

  // ── Row 1: Speed (KM/Hr) (Y = 2) ───────────────────────────
  oled->setTextSize(1);
  oled->setCursor(0, 5);
  oled->print("SPD:");
  oled->setTextSize(2);
  oled->setCursor(30, 0);
  if (linked) {
    oled->print(String(tlm.speed, 1));
  } else {
    oled->print("---");
  }
  oled->setTextSize(1);
  oled->setCursor(98, 5);
  oled->print("km/h");

  // ── Row 2: Altitude (Meters) (Y = 24) ──────────────────────
  oled->setTextSize(1);
  oled->setCursor(0, 29);
  oled->print("ALT:");
  oled->setTextSize(2);
  oled->setCursor(30, 24);
  if (linked) {
    oled->print(String(tlm.altitude, 1));
  } else {
    oled->print("---");
  }
  oled->setTextSize(1);
  oled->setCursor(104, 29);
  oled->print("m");

  // ── Row 3: Distance from Home (Kms) (Y = 48) ───────────────
  oled->setTextSize(1);
  oled->setCursor(0, 53);
  oled->print("DST:");
  oled->setTextSize(2);
  oled->setCursor(30, 48);
  if (linked) {
    oled->print(String(distKm, 2));
  } else {
    oled->print("---");
  }
  oled->setTextSize(1);
  oled->setCursor(104, 53);
  oled->print("km");

  oled->display();
}

void displayUpdate(const ControlPacket& ctrl, const TelemetryPacket& tlm, bool linked) {
  uint32_t now = millis();
  bool force = _forceRedraw;
  if (!force && (now - _lastDrawMs < DISPLAY_REFRESH_MS)) return;

  _lastDrawMs = now;
  if (_forceRedraw) _forceRedraw = false;

  // ── 1. Update ST7789 (1st Display) ──────────────────────────
  if (sprite != nullptr && sprite->created()) {
    sprite->fillSprite(TFT_BLACK);
    sprite->setTextWrap(false);
    sprite->setTextSize(1);

    int cx = TFT_WIDTH / 2;
    int cy = TFT_HEIGHT / 2;

    // Artificial Horizon & Pitch Ladder
    if (linked) {
      float pitchOffset = tlm.pitch * 3.0f;
      float rollRad = -tlm.roll * DEG_TO_RAD;
      float cosR = cos(rollRad);
      float sinR = sin(rollRad);

      int hLen = 80;
      int hx1 = cx - (int)(hLen * cosR);
      int hy1 = cy + (int)pitchOffset - (int)(hLen * sinR);
      int hx2 = cx + (int)(hLen * cosR);
      int hy2 = cy + (int)pitchOffset + (int)(hLen * sinR);
      sprite->drawLine(hx1, hy1, hx2, hy2, TFT_GREEN);
      sprite->drawLine(hx1, hy1 - 1, hx2, hy2 - 1, TFT_GREEN);

      for (int i = -30; i <= 30; i += 10) {
        if (i == 0) continue;

        int rungOffset = (int)((tlm.pitch - i) * 3.0f);
        if (abs(rungOffset) > 75) continue;

        int rLen = (i % 20 == 0) ? 30 : 15;
        uint16_t color = (i > 0) ? TFT_CYAN : TFT_ORANGE;

        int rx1 = cx - (int)(rLen * cosR);
        int ry1 = cy + rungOffset - (int)(rLen * sinR);
        int rx2 = cx + (int)(rLen * cosR);
        int ry2 = cy + rungOffset + (int)(rLen * sinR);

        sprite->drawLine(rx1, ry1, rx2, ry2, color);
      }
    } else {
      sprite->setTextColor(TFT_RED, TFT_BLACK);
      sprite->drawCentreString("NO TELEMETRY", cx, cy + 35, 2);
    }

    // Fixed Center Aircraft Reference Reticle
    sprite->drawFastHLine(cx - 30, cy, 20, TFT_YELLOW);
    sprite->drawFastHLine(cx + 10, cy, 20, TFT_YELLOW);
    sprite->drawFastVLine(cx, cy - 10, 10, TFT_YELLOW);
    sprite->drawFastVLine(cx - 30, cy, 5, TFT_YELLOW);
    sprite->drawFastVLine(cx + 30, cy, 5, TFT_YELLOW);

    // ── Top Header (Black background + White divider line) ────
    sprite->fillRect(0, 0, TFT_WIDTH, BAR_HEIGHT, TFT_BLACK);
    sprite->drawFastHLine(0, BAR_HEIGHT, TFT_WIDTH, TFT_WHITE);

    if (linked) {
      sprite->setTextColor(TFT_GREEN, TFT_BLACK);
      sprite->drawString("LINK", 6, 5, 2);
    } else {
      sprite->setTextColor(TFT_RED, TFT_BLACK);
      sprite->drawString("LOST", 6, 5, 2);
    }

    // Selected Flight Mode in Header (White = MANUAL, Cyan = STABILIZED)
    bool isStabilized = (ctrl.flightMode == FLIGHT_MODE_STABILIZED || ctrl.flightMode == 1);
    sprite->setTextColor(isStabilized ? TFT_CYAN : TFT_WHITE, TFT_BLACK);
    sprite->drawCentreString(getFlightModeName(ctrl.flightMode), cx, 5, 2);

    // Battery percentage in high-contrast yellow
    sprite->setTextColor(TFT_YELLOW, TFT_BLACK);
    sprite->drawRightString(String(tlm.battPercent) + "%", TFT_WIDTH - 6, 5, 2);

    // ── Bottom Footer (Black background + White divider line) ─
    sprite->fillRect(0, TFT_HEIGHT - BAR_HEIGHT, TFT_WIDTH, BAR_HEIGHT, TFT_BLACK);
    sprite->drawFastHLine(0, TFT_HEIGHT - BAR_HEIGHT, TFT_WIDTH, TFT_WHITE);

    if (ctrl.aux3) {
      sprite->setTextColor(TFT_RED, TFT_BLACK);
      sprite->drawString("ARMED", 6, TFT_HEIGHT - 21, 2);
    } else {
      sprite->setTextColor(TFT_GREEN, TFT_BLACK);
      sprite->drawString("DISARM", 6, TFT_HEIGHT - 21, 2);
    }

    // Mode Control Status on Right Side of Footer
    if (isStabilized) {
      sprite->setTextColor(TFT_CYAN, TFT_BLACK);
      sprite->drawRightString("ALT+SPD LCK", TFT_WIDTH - 6, TFT_HEIGHT - 21, 2);
    } else {
      sprite->setTextColor(TFT_WHITE, TFT_BLACK);
      sprite->drawRightString("FULL CTRL", TFT_WIDTH - 6, TFT_HEIGHT - 21, 2);
    }

    sprite->pushSprite(0, 0);
  }

  // ── 2. Update SSD1306 OLED (2nd Display) ────────────────────
  if (force || (now - _lastOledDrawMs >= OLED_REFRESH_MS)) {
    _lastOledDrawMs = now;
    updateOledTelemetry(tlm, linked);
  }
}

void displayForceRefresh() {
  _forceRedraw = true;
}

void displayWarning(const char* line1, const char* line2) {
  if (sprite != nullptr && sprite->created()) {
    sprite->fillSprite(TFT_RED);
    sprite->setTextColor(TFT_WHITE, TFT_RED);
    sprite->setTextSize(3);
    sprite->drawCentreString("WARNING", 120, 40, 1);

    sprite->setTextSize(2);
    if (line1) sprite->drawCentreString(line1, 120, 100, 1);
    if (line2) sprite->drawCentreString(line2, 120, 140, 1);

    sprite->pushSprite(0, 0);
  }

  if (_oledReady && oled != nullptr) {
    oled->clearDisplay();
    oled->setTextColor(SSD1306_WHITE);
    oled->setTextSize(2);
    oled->setCursor(20, 0);
    oled->print("WARNING");
    oled->setTextSize(1);
    if (line1) {
      oled->setCursor(0, 28);
      oled->print(line1);
    }
    if (line2) {
      oled->setCursor(0, 44);
      oled->print(line2);
    }
    oled->display();
  }
}