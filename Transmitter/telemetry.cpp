// ─────────────────────────────────────────────────────────────
//  telemetry.cpp  —  Telemetry state + Asynchronous Alarm & Haptic Engine
// ─────────────────────────────────────────────────────────────
#include "telemetry.h"
#include "config.h"
#include "inputs.h"
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

static TelemetryPacket _latest;
static uint32_t        _lastTlmMs     = 0;
static uint32_t        _blueLedOffMs  = 0; 
static volatile bool   _linked        = false;
static volatile bool   _hasLinkedOnce = false; 

// ── Alarm & Haptic Cue State ─────────────────────────────────
static volatile AlarmPriority _currentAlarm      = ALARM_NONE;
static volatile uint8_t       _pendingModePulses = 0; // 1 = Manual, 2 = Stabilized
static volatile uint16_t      _pendingArmBuzzMs  = 0; // 300ms = Armed, 100ms = Disarmed

static SemaphoreHandle_t telemetryMutex = NULL;
TaskHandle_t AlarmTaskHandle = NULL;

static AlarmPriority getCurrentAlarm() {
  AlarmPriority current = ALARM_NONE;
  if (telemetryMutex != NULL && xSemaphoreTake(telemetryMutex, portMAX_DELAY) == pdTRUE) {
    current = _currentAlarm;
    xSemaphoreGive(telemetryMutex);
  }
  return current;
}

static void setCurrentAlarm(AlarmPriority alarm) {
  if (telemetryMutex != NULL && xSemaphoreTake(telemetryMutex, portMAX_DELAY) == pdTRUE) {
    _currentAlarm = alarm;
    xSemaphoreGive(telemetryMutex);
  }
}

// Helper to allow the FreeRTOS task to wake up early if the alarm state changes
static bool interruptibleDelay(uint32_t ms, AlarmPriority activeAlarm) {
  uint32_t elapsed = 0;
  while (elapsed < ms) {
    if (getCurrentAlarm() != activeAlarm) return false; 
    vTaskDelay(pdMS_TO_TICKS(20));
    elapsed += 20;
  }
  return true;
}

// ── FREERTOS ALARM & HAPTIC ENGINE TASK (Core 0) ─────────────
void alarmTask(void *pvParameters) {
  for (;;) {
    AlarmPriority activeAlarm = getCurrentAlarm();

    if (activeAlarm == ALARM_LINK_LOST) {
      // SOS Pattern (Heavy vibration & buzzer)
      digitalWrite(PIN_BUZZER, HIGH);
      digitalWrite(PIN_HAPTIC, HIGH);
      if (!interruptibleDelay(500, activeAlarm)) continue;
      
      digitalWrite(PIN_BUZZER, LOW);
      digitalWrite(PIN_HAPTIC, LOW);
      if (!interruptibleDelay(200, activeAlarm)) continue;

    } else if (activeAlarm == ALARM_BATT_CRIT) {
      // Fast double pulse (Buzzer + Haptic)
      digitalWrite(PIN_BUZZER, HIGH);
      digitalWrite(PIN_HAPTIC, HIGH);
      if (!interruptibleDelay(100, activeAlarm)) continue;
      
      digitalWrite(PIN_BUZZER, LOW);
      digitalWrite(PIN_HAPTIC, LOW);
      if (!interruptibleDelay(100, activeAlarm)) continue;
      
      digitalWrite(PIN_BUZZER, HIGH);
      digitalWrite(PIN_HAPTIC, HIGH);
      if (!interruptibleDelay(100, activeAlarm)) continue;
      
      digitalWrite(PIN_BUZZER, LOW);
      digitalWrite(PIN_HAPTIC, LOW);
      if (!interruptibleDelay(800, activeAlarm)) continue;

    } else if (activeAlarm == ALARM_BATT_LOW) {
      // Single gentle pulse (Buzzer + Haptic)
      digitalWrite(PIN_BUZZER, HIGH);
      digitalWrite(PIN_HAPTIC, HIGH);
      if (!interruptibleDelay(150, activeAlarm)) continue;
      
      digitalWrite(PIN_BUZZER, LOW);
      digitalWrite(PIN_HAPTIC, LOW);
      if (!interruptibleDelay(2000, activeAlarm)) continue;

    } else {
      // No active emergency alarm — check for tactile switch-flip cues
      uint16_t armBuzzMs = _pendingArmBuzzMs;
      uint8_t modePulses = _pendingModePulses;

      if (armBuzzMs > 0) {
        _pendingArmBuzzMs = 0;
        digitalWrite(PIN_HAPTIC, HIGH);
        interruptibleDelay(armBuzzMs, ALARM_NONE);
        digitalWrite(PIN_HAPTIC, LOW);
        interruptibleDelay(60, ALARM_NONE);

      } else if (modePulses > 0) {
        _pendingModePulses = 0;
        for (uint8_t i = 0; i < modePulses; i++) {
          if (getCurrentAlarm() != ALARM_NONE) break;
          digitalWrite(PIN_HAPTIC, HIGH);
          if (!interruptibleDelay(80, ALARM_NONE)) break;
          digitalWrite(PIN_HAPTIC, LOW);
          if (!interruptibleDelay(80, ALARM_NONE)) break;
        }

      } else {
        // Silence
        digitalWrite(PIN_BUZZER, LOW);
        digitalWrite(PIN_HAPTIC, LOW);
        vTaskDelay(pdMS_TO_TICKS(30)); 
      }
    }
  }
}

void telemetryInit() {
  telemetryMutex = xSemaphoreCreateMutex();
  if (telemetryMutex == NULL) {
    Serial.println("[ERR] FATAL: telemetryMutex creation failed.");
    while (true) { delay(100); }
  }

  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_BLUE,  OUTPUT);
  pinMode(PIN_BUZZER,    OUTPUT);
  pinMode(PIN_HAPTIC,    OUTPUT);
  
  digitalWrite(PIN_LED_GREEN, LOW);
  digitalWrite(PIN_LED_BLUE,  LOW);
  digitalWrite(PIN_BUZZER,    LOW);
  digitalWrite(PIN_HAPTIC,    LOW);

  // Spawn the Asynchronous Alarm Engine on Core 0 (4096 bytes stack)
  BaseType_t alarmTaskResult = xTaskCreatePinnedToCore(
    alarmTask, 
    "AlarmTask", 
    4096, 
    NULL, 
    2, // Higher priority than display, lower than control loop
    &AlarmTaskHandle, 
    0
  );

  if (alarmTaskResult != pdPASS) {
    Serial.println("[ERR] FATAL: alarm task creation failed.");
    while (true) { delay(100); }
  }

  Serial.println("[TLM] Asynchronous Alarm & Haptic Engine initialised.");
}

void telemetryOnReceive(const TelemetryPacket& pkt) {
  uint32_t now = millis();
  if (telemetryMutex != NULL && xSemaphoreTake(telemetryMutex, portMAX_DELAY) == pdTRUE) {
    memcpy(&_latest, &pkt, sizeof(TelemetryPacket));
    _lastTlmMs     = now;
    _linked        = true;
    _hasLinkedOnce = true;
    xSemaphoreGive(telemetryMutex);
  }

  digitalWrite(PIN_LED_BLUE, HIGH);
  _blueLedOffMs = now + BLUE_LED_BLINK_MS; 
}

void telemetryUpdate() {
  static uint32_t lastUpdateMs = 0;
  uint32_t now = millis();

  // Turn off blue telemetry LED pulse promptly
  if (_blueLedOffMs > 0 && now >= _blueLedOffMs) {
    digitalWrite(PIN_LED_BLUE, LOW);
    _blueLedOffMs = 0; 
  }

  // Rate-limit state evaluation to 50Hz (every 20ms) to avoid mutex thrashing
  if (now - lastUpdateMs < 20) return;
  lastUpdateMs = now;

  bool signalLost = false;
  bool linked = false;
  bool hasLinkedOnce = false;
  uint32_t lastTlmMs = 0;
  float latestBattVoltage = 0.0f;

  if (telemetryMutex != NULL && xSemaphoreTake(telemetryMutex, portMAX_DELAY) == pdTRUE) {
    linked            = _linked;
    hasLinkedOnce     = _hasLinkedOnce;
    lastTlmMs         = _lastTlmMs;
    latestBattVoltage = _latest.battVoltage;
    xSemaphoreGive(telemetryMutex);
  }

  uint32_t age = now - lastTlmMs;

  if (linked) {
    if (age < SIGNAL_LOST_MS) {
      digitalWrite(PIN_LED_GREEN, HIGH);
    } else {
      if (telemetryMutex != NULL && xSemaphoreTake(telemetryMutex, portMAX_DELAY) == pdTRUE) {
        _linked = false;
        xSemaphoreGive(telemetryMutex);
      }
      linked = false;
      digitalWrite(PIN_LED_GREEN, LOW);
      Serial.println("[WARN] Telemetry link LOST!");
      signalLost = true;
    }
  } else {
    digitalWrite(PIN_LED_GREEN, (now / 500) % 2); 
    signalLost = true;
  }

  // ── 1. Detect Switch Changes for Tactile Haptic Feedback ────
  bool isArmed      = (digitalRead(PIN_SW_ARM)  == LOW);
  bool isStabilized = (digitalRead(PIN_SW_MODE) == LOW);

  // 1 pulse = Manual Mode (HIGH), 2 pulses = Stabilized Mode (LOW)
  uint8_t currentModePos = isStabilized ? 2 : 1;

  static bool    switchesInitialized = false;
  static bool    prevArmed           = false;
  static uint8_t prevModePos         = 1;

  if (!switchesInitialized) {
    prevArmed           = isArmed;
    prevModePos         = currentModePos;
    switchesInitialized = true;
  } else {
    if (isArmed != prevArmed) {
      _pendingArmBuzzMs = isArmed ? 300 : 100; // 300ms solid buzz on Arm, 100ms tap on Disarm
      prevArmed = isArmed;
    }
    if (currentModePos != prevModePos) {
      _pendingModePulses = currentModePos;     // 1 pulse for Manual, 2 pulses for Stabilized
      prevModePos = currentModePos;
    }
  }

  // ── 2. Evaluate System State & Queue Emergency Alarms ───────
  int cellCount = gInputCfg.cellCount;
  float cellVoltage = (cellCount > 0) ? (latestBattVoltage / (float)cellCount) : 0.0f;

  if (signalLost && isArmed && hasLinkedOnce) {
    setCurrentAlarm(ALARM_LINK_LOST);
  } else if (linked && cellVoltage > 1.0f && cellVoltage <= 3.0f) {
    setCurrentAlarm(ALARM_BATT_CRIT);
  } else if (linked && cellVoltage > 1.0f && cellVoltage <= 3.2f) {
    setCurrentAlarm(ALARM_BATT_LOW);
  } else {
    setCurrentAlarm(ALARM_NONE);
  }
}

void telemetryPrint() {
  TelemetryPacket t = {0};
  uint32_t lastTlmMsLocal = 0;

  if (telemetryMutex != NULL && xSemaphoreTake(telemetryMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
    t = _latest;
    lastTlmMsLocal = _lastTlmMs;
    xSemaphoreGive(telemetryMutex);
  }

  if (lastTlmMsLocal == 0) {
    Serial.println("[TLM] No telemetry received yet.");
    return;
  }
  Serial.println("─── Telemetry ──────────────────────────────────");
  Serial.printf("  GPS     : %.7f°, %.7f°  Sats: %d\n",
                t.latitude / 1e7, t.longitude / 1e7, t.satellites);
  Serial.printf("  Alt     : GPS=%.1fm  Baro=%.1fm\n",
                t.altitude, t.baroAlt);
  Serial.printf("  Attitude: P=%.1f°  R=%.1f°  Y=%.1f°\n",
                t.pitch, t.roll, t.yaw);
  Serial.printf("  Nav     : Speed=%.1fkm/h  Dist=%.2fkm  Hdg=%d°\n",
                t.speed, t.distHome / 1000.0f, t.heading);
  Serial.printf("  Battery : %.2fV  %d%%\n",
                t.battVoltage, t.battPercent);
  Serial.printf("  Link    : RSSI=%ddBm  Mode=%s  Armed=%s\n",
                t.rssi,
                getFlightModeName(t.flightMode),
                t.armed ? "YES" : "NO");
  Serial.printf("  Age     : %lums ago\n", millis() - lastTlmMsLocal);
  Serial.println("────────────────────────────────────────────────");
}

bool telemetryIsLinked() {
  bool linked = false;
  if (telemetryMutex != NULL && xSemaphoreTake(telemetryMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    linked = _linked;
    xSemaphoreGive(telemetryMutex);
  }
  return linked;
}

const TelemetryPacket& telemetryLatest() {
  static TelemetryPacket snapshot = {0};
  if (telemetryMutex != NULL && xSemaphoreTake(telemetryMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    snapshot = _latest;
    xSemaphoreGive(telemetryMutex);
  }
  return snapshot;
}