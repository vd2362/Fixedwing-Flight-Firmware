#include <Wire.h>
#include <SPI.h>
#include "config.h"
#include "packet.h"
#include "radio.h"
#include "imu.h"
#include "barometer.h"
#include "gps.h"
#include "navigation.h"
#include "flightcontrol.h"
#include "actuators.h"
#include "failsafe.h"
#include "telemetry.h"

// ── Fallback LED Pin Definitions (if not yet added to config.h) ──
#ifndef PIN_LED_ARMED
#define PIN_LED_ARMED    1   // LED 1: Solid ON = Armed, OFF = Disarmed
#endif

#ifndef PIN_LED_STATUS
#define PIN_LED_STATUS   2   // LED 2: Solid = 3D GPS Fix, Slow Blink = No Fix, Fast Strobe = Failsafe
#endif

// ── Shared State & IPC ───────────────────────────────────────
struct SharedSystemState {
  ControlPacket ctrlPkt;
  uint8_t effectiveMode;
  bool isArmed;
  bool homeValid;
  bool signalLost;
};

static SharedSystemState sysState;
static SemaphoreHandle_t stateMutex = NULL;

// Task Handles
TaskHandle_t InnerLoopTaskHandle = NULL;
TaskHandle_t OuterLoopTaskHandle = NULL;

// ─────────────────────────────────────────────────────────────
//  CORE 1: Fast Inner Stabilization Loop (500Hz / 2ms)
// ─────────────────────────────────────────────────────────────
void InnerLoopTask(void *pvParameters) {
  const TickType_t xFrequency = pdMS_TO_TICKS(2); // 2ms = 500Hz
  TickType_t xLastWakeTime = xTaskGetTickCount();

  uint16_t aileronUs = 1500, elevatorUs = 1500, rudderUs = 1500, escUs = 1000;

  ControlPacket localPkt = {};
  localPkt.header     = PACKET_HEADER;
  localPkt.packetId   = CONTROL_PACKET_ID;
  localPkt.bindKey    = BIND_KEY;
  localPkt.throttle   = 1000;
  localPkt.yaw        = 1500;
  localPkt.pitch      = 1500;
  localPkt.roll       = 1500;
  localPkt.flightMode = MODE_MANUAL;

  uint8_t localMode = MODE_MANUAL;
  bool localArmed = false;
  bool localHomeValid = false;

  for (;;) {
    // 1. Read IMU over SPI
    imuUpdate();

    // 2. Safely grab the latest commands from Core 0
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(1)) == pdTRUE) {
      localPkt       = sysState.ctrlPkt;
      localMode      = sysState.effectiveMode;
      localArmed     = sysState.isArmed;
      localHomeValid = sysState.homeValid;
      xSemaphoreGive(stateMutex);
    }

    // 3. Compute PIDs and Mixer
    flightControlUpdate(localPkt, localMode, localHomeValid,
                        aileronUs, elevatorUs, rudderUs, escUs);

    // 4. Write to Servos/ESC
    actuatorsWrite(aileronUs, elevatorUs, rudderUs, escUs, localArmed);

    // 5. Sleep until next 2ms tick
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

// ─────────────────────────────────────────────────────────────
//  CORE 0: Slow Outer I/O & Navigation Loop (50Hz / 20ms)
// ─────────────────────────────────────────────────────────────
void OuterLoopTask(void *pvParameters) {
  const TickType_t xFrequency = pdMS_TO_TICKS(20); // 20ms = 50Hz
  TickType_t xLastWakeTime = xTaskGetTickCount();

  bool prevAux3 = false;
  bool is_flying = false;
  uint8_t ledTick = 0;

  ControlPacket lastGoodPacket = {};
  lastGoodPacket.header     = PACKET_HEADER;
  lastGoodPacket.packetId   = CONTROL_PACKET_ID;
  lastGoodPacket.bindKey    = BIND_KEY;
  lastGoodPacket.throttle   = 1000;
  lastGoodPacket.yaw        = 1500;
  lastGoodPacket.pitch      = 1500;
  lastGoodPacket.roll       = 1500;
  lastGoodPacket.flightMode = MODE_MANUAL;

  for (;;) {
    // 1. Poll slow sensors
    barometerUpdate();
    gpsUpdate();
    navigationUpdate();

    // 2. Poll Radio RX
    ControlPacket fresh = lastGoodPacket;
    bool newPacket = radioReceiveControl(fresh);
    if (newPacket) {
      failsafeNotifyPacketReceived();
      lastGoodPacket = fresh;
    }

    // 3. Failsafe & Arming Logic
    bool signalLost = failsafeUpdate();
    bool localArmed = false;
    
    if (xSemaphoreTake(stateMutex, portMAX_DELAY) == pdTRUE) {
      localArmed = sysState.isArmed;
      xSemaphoreGive(stateMutex);
    }

    // Latch is_flying = true once launch is detected; only clear on disarm!
    if (localArmed) {
      if ((fresh.throttle > 1250) || (gpsGetSpeed() > 3.0f) || (barometerGetAltitude() > 5.0f)) {
        is_flying = true;
      }
    } else {
      is_flying = false;
    }

    bool aux3 = (fresh.aux3 != 0);
    if (!signalLost) {
      if (aux3 && !prevAux3 && !localArmed) {
        if (actuatorsThrottleIsLow(fresh.throttle)) {
          localArmed = true;
          is_flying = false;
          bool homeOk = navigationSaveHome();
          barometerZero();
          Serial.printf("[ARM] Armed. Home GPS: %s\n", homeOk ? "OK" : "NO FIX");
        } else {
          Serial.println("[ARM] Blocked — lower throttle stick first!");
        }
      } else if (!aux3 && prevAux3 && localArmed) {
        localArmed = false;
        is_flying = false;
        navigationReset();
        Serial.println("[ARM] Disarmed.");
      }
      prevAux3 = aux3;
    }

    // Resolve effective flight mode (2 user modes: MODE_MANUAL or MODE_STABILIZED)
    uint8_t effMode = (fresh.flightMode == MODE_MANUAL) ? MODE_MANUAL : MODE_STABILIZED;
    if (signalLost) {
      if (localArmed && is_flying) {
        effMode = MODE_RTH;
      } else {
        localArmed = false;
        effMode = MODE_MANUAL;
      }
    }

    // 4. Safely push updated state to Core 1
    if (xSemaphoreTake(stateMutex, portMAX_DELAY) == pdTRUE) {
      sysState.ctrlPkt       = fresh;
      sysState.effectiveMode = effMode;
      sysState.isArmed       = localArmed;
      sysState.homeValid     = navigationHomeValid();
      sysState.signalLost    = signalLost;
      xSemaphoreGive(stateMutex);
    }

    // 5. Update Status Indicator LEDs (50Hz tick = 20ms per count)
    digitalWrite(PIN_LED_ARMED, localArmed ? HIGH : LOW);

    ledTick++;
    if (signalLost) {
      // Fast strobe (~8.3Hz: 60ms ON, 60ms OFF) when radio link is in failsafe
      digitalWrite(PIN_LED_STATUS, ((ledTick / 3) % 2 == 0) ? HIGH : LOW);
    } else if (gpsHasFix()) {
      // Solid ON when radio link is active and 3D GPS fix is locked
      digitalWrite(PIN_LED_STATUS, HIGH);
    } else {
      // Slow blink (1Hz: 500ms ON, 500ms OFF) while searching for satellites
      digitalWrite(PIN_LED_STATUS, ((ledTick / 25) % 2 == 0) ? HIGH : LOW);
    }

    // 6. Send Telemetry at 5Hz (every 200ms)
    static TickType_t lastTlmTick = 0;
    if (xTaskGetTickCount() - lastTlmTick >= pdMS_TO_TICKS(200)) {
      lastTlmTick = xTaskGetTickCount();
      
      float pinVoltage = (analogRead(PIN_BATT_VOLTAGE) / 4095.0f) * 3.3f;
      float battVolt = pinVoltage * BATT_DIVIDER_SCALE;
      
      float pctf = ((battVolt - BATT_MIN_VOLT) / (BATT_MAX_VOLT - BATT_MIN_VOLT)) * 100.0f;
      uint8_t battPct = (uint8_t)constrain(pctf, 0.0f, 100.0f);
      
      telemetrySend(effMode, localArmed, (effMode == MODE_RTH), battVolt, battPct);
    }

    // 7. Sleep until next 20ms tick
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

// ─────────────────────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("\n╔════════════════════════════════════════╗");
  Serial.println("║  DIY RC Flight Controller | ESP32-S3   ║");
  Serial.println("╚════════════════════════════════════════╝\n");

  // 1. Initialize Mutex & Default Shared State
  stateMutex = xSemaphoreCreateMutex();
  if (stateMutex == NULL) {
    Serial.println("[ERR] FATAL: stateMutex creation failed!");
    while (true) { delay(100); }
  }

  memset(&sysState, 0, sizeof(sysState));
  sysState.ctrlPkt.header     = PACKET_HEADER;
  sysState.ctrlPkt.packetId   = CONTROL_PACKET_ID;
  sysState.ctrlPkt.bindKey    = BIND_KEY;
  sysState.ctrlPkt.throttle   = 1000;
  sysState.ctrlPkt.yaw        = 1500;
  sysState.ctrlPkt.pitch      = 1500;
  sysState.ctrlPkt.roll       = 1500;
  sysState.ctrlPkt.flightMode = MODE_MANUAL;
  sysState.effectiveMode      = MODE_MANUAL;
  sysState.isArmed            = false;

  // 2. Configure Battery ADC & Indicator LEDs
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(PIN_BATT_VOLTAGE, INPUT);

  pinMode(PIN_LED_ARMED,  OUTPUT);
  pinMode(PIN_LED_STATUS, OUTPUT);

  // Quick 3-flash boot check on both LEDs
  for (int i = 0; i < 3; i++) {
    digitalWrite(PIN_LED_ARMED,  HIGH);
    digitalWrite(PIN_LED_STATUS, HIGH);
    delay(100);
    digitalWrite(PIN_LED_ARMED,  LOW);
    digitalWrite(PIN_LED_STATUS, LOW);
    delay(100);
  }

  // 3. Initialize Peripherals & Subsystems
  actuatorsInit();
  imuInit();
  barometerInit();
  gpsInit();
  radioInit();
  failsafeInit();
  flightControlInit();
  telemetryInit();

  // 4. Launch Dual-Core FreeRTOS Tasks
  BaseType_t outerRes = xTaskCreatePinnedToCore(
    OuterLoopTask,
    "OuterLoop",
    8192,
    NULL,
    2,
    &OuterLoopTaskHandle,
    0 // Core 0: Radio, GPS, Baro, Navigation, Telemetry, LEDs
  );

  BaseType_t innerRes = xTaskCreatePinnedToCore(
    InnerLoopTask,
    "InnerLoop",
    8192,
    NULL,
    3,
    &InnerLoopTaskHandle,
    1 // Core 1: 500Hz IMU + Cascaded PID + Servo PWM
  );

  if (outerRes != pdPASS || innerRes != pdPASS) {
    Serial.println("[ERR] FATAL: FreeRTOS task creation failed!");
    while (true) { delay(100); }
  }

  Serial.println("[BOOT] Flight Controller Tasks Running.");
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}