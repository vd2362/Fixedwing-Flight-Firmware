/*
 * ════════════════════════════════════════════════════════════
 * DIY RC Plane Transmitter — Main Entry Point (Updated)
 * Hardware : ESP32-S3 DevKit N16R8 (V1.0)
 * Radio    : EByte E32-900T30D  (868 MHz, 1W)
 * ════════════════════════════════════════════════════════════
 */

#include "config.h"
#include "packet.h"
#include "radio.h"
#include "inputs.h"
#include "telemetry.h"
#include "storage.h"
#include "display.h"
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

// ── State ────────────────────────────────────────────────────
static ControlPacket   ctrlPkt;
static TelemetryPacket tlmPkt;
static uint32_t        seqNum    = 0;
static uint32_t        lastTxMs  = 0;

static SemaphoreHandle_t packetMutex;

// ── RTOS Task Handles ────────────────────────────────────────
TaskHandle_t DisplayTaskHandle;

// ─────────────────────────────────────────────────────────────
//  DISPLAY TASK (Runs entirely on Core 0)
// ─────────────────────────────────────────────────────────────
void displayTask(void * pvParameters) {
  ControlPacket localCtrl = {0};
  TelemetryPacket localTlm = {0};

  // Initialize display on Core 0 so Core 0 exclusively owns the SPI bus
  displayInit();

  for(;;) {
    bool isLinked = telemetryIsLinked(); 
    
    // Safely copy state variables to local task context
    if (xSemaphoreTake(packetMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      localCtrl = ctrlPkt;
      localTlm  = tlmPkt;
      xSemaphoreGive(packetMutex);
    }

    displayUpdate(localCtrl, localTlm, isLinked);
    
    // Yield for 10ms (~60Hz refresh rate cap in displayUpdate)
    vTaskDelay(pdMS_TO_TICKS(10)); 
  }
}

// ─────────────────────────────────────────────────────────────
//  SERIAL COMMAND HANDLER
// ─────────────────────────────────────────────────────────────
static void handleSerial() {
  if (!Serial.available()) return;
  char cmd = (char)Serial.read();
  while (Serial.available()) Serial.read();   // flush rest of line

  switch (cmd) {
    case 'C': case 'c':
      if (digitalRead(PIN_SW_ARM) == LOW) { 
        Serial.println("[ERR] Calibration blocked! Disarm the transmitter first.");
        break; 
      }
      
      inputsCalibrate();
      storageSave();
      displayForceRefresh();
      break;

    case 'S': case 's':
      storageSave();
      break;

    case 'T': case 't':
      telemetryPrint();
      break;

    case 'I': case 'i':
      inputsPrintDebug();
      break;

    case 'B': case 'b':
      if (gInputCfg.cellCount == 4) {
        gInputCfg.cellCount = 2; // Loop from 4S back to 2S
      } else {
        gInputCfg.cellCount++;   // Increment (2S -> 3S -> 4S)
      }
      storageSave();
      Serial.printf("[CMD] Battery configuration updated to %dS\n", gInputCfg.cellCount);
      break;

    case '+':
      inputsAdjustPitchTrim(+5);
      storageSave();
      displayForceRefresh();
      break;

    case '-':
      inputsAdjustPitchTrim(-5);
      storageSave();
      displayForceRefresh();
      break;

    case 'X': case 'x':
      Serial.println("[CMD] Factory reset — erasing NVS...");
      storageErase();
      break;

    case '?':
      Serial.println("\n══ RC TX Commands ══════════════════════");
      Serial.println("  C  Stick calibration");
      Serial.println("  S  Save config to flash");
      Serial.println("  T  Print telemetry");
      Serial.println("  I  Print stick raw values");
      Serial.println("  B  Cycle battery cell count (2S/3S/4S)");
      Serial.println("  +  Pitch trim +5 µs");
      Serial.println("  -  Pitch trim -5 µs");
      Serial.println("  X  Factory reset (erase flash)");
      Serial.println("  ?  This help");
      Serial.println("════════════════════════════════════════\n");
      break;

    default:
      break;
  }
}

// ─────────────────────────────────────────────────────────────
//  STARTUP LED & BUZZER FLASH
// ─────────────────────────────────────────────────────────────
static void startupBlink() {
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_BLUE, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_HAPTIC, OUTPUT);
  
  for (int i = 0; i < 3; i++) {
    digitalWrite(PIN_LED_GREEN, HIGH);
    digitalWrite(PIN_LED_BLUE,  HIGH);
    digitalWrite(PIN_BUZZER,    HIGH);
    digitalWrite(PIN_HAPTIC,    HIGH);
    delay(100);
    digitalWrite(PIN_LED_GREEN, LOW);
    digitalWrite(PIN_LED_BLUE,  LOW);
    digitalWrite(PIN_BUZZER,    LOW);
    digitalWrite(PIN_HAPTIC,    LOW);
    delay(100);
  }
}

// ─────────────────────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("\n╔══════════════════════════════════╗");
  Serial.println("║  DIY RC Transmitter  |  868 MHz  ║");
  Serial.println("║  ESP32-S3 N16R8                  ║");
  Serial.println("╚══════════════════════════════════╝\n");

  packetMutex = xSemaphoreCreateMutex();
  if (packetMutex == NULL) {
    Serial.println("[ERR] FATAL: packetMutex creation failed! Out of heap.");
    while (true) { delay(100); }
  }

  startupBlink();    
  telemetryInit();    
  storageLoad();     
  inputsInit();      
  radioInit();       

  // ── Launch Core 0 Display Task (8192 bytes stack) ──────────
  BaseType_t displayTaskResult = xTaskCreatePinnedToCore(
    displayTask,           /* Task function */
    "DisplayTask",         /* Name of task */
    8192,                  /* Stack size in bytes */
    NULL,                  /* Task input parameter */
    1,                     /* Priority of the task */
    &DisplayTaskHandle,    /* Task handle */
    0                      /* Pin to Core 0 */
  );

  if (displayTaskResult != pdPASS) {
    Serial.println("[ERR] FATAL: display task creation failed.");
    while (true) { delay(100); }
  }

  Serial.println("\n[BOOT] Ready. Type '?' for commands.");
}

// ─────────────────────────────────────────────────────────────
//  LOOP (Runs entirely on Core 1)
// ─────────────────────────────────────────────────────────────
void loop() {
  uint32_t now = millis();

  // ── 1. Read inputs & transmit control packet at 20Hz ───────
  if (now - lastTxMs >= TX_INTERVAL_MS) {
    lastTxMs = now;
    
    ControlPacket tempCtrl;
    inputsRead(tempCtrl, ++seqNum);

    // Always update shared control state so HUD & Biquad filters stay live
    if (xSemaphoreTake(packetMutex, portMAX_DELAY) == pdTRUE) {
      ctrlPkt = tempCtrl;
      xSemaphoreGive(packetMutex);
    }

    // Transmit over E32 if module buffer is ready
    if (radioIsReady()) {
      radioSendControl(tempCtrl);
    }
  }

  // ── 2. Receive telemetry (non-blocking) ────────────────────
  TelemetryPacket tempTlm;
  if (radioReceiveTelemetry(tempTlm)) {
    if (xSemaphoreTake(packetMutex, portMAX_DELAY) == pdTRUE) {
      tlmPkt = tempTlm;
      xSemaphoreGive(packetMutex);
    }
    telemetryOnReceive(tempTlm);
  }

  // ── 3. Update indicators (rate-limited internally to 50Hz) ─
  telemetryUpdate();

  // ── 4. Handle Serial debug commands ────────────────────────
  handleSerial();
}