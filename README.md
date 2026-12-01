# Fixedwing-Flight-Firmware

Modular embedded C++ / FreeRTOS firmware for a custom ESP32-S3 fixed-wing flight controller and a long-range 868 MHz LoRa handheld RC transmitter.

## System Architecture

The system is split into two independent ESP32-S3 nodes communicating over a bidirectional 868 MHz LoRa RF link:

1. **Airborne Flight Controller (`Flight_controller`)**
   - Reads real-time attitude, altitude, and GNSS position from onboard I2C and UART sensors.
   - Executes flight control loops supporting both **Manual** pass-through and **Stabilized** flight modes.
   - Drives control surfaces (aileron, elevator, rudder) and brushless ESC throttle using high-resolution ESP32 LEDC hardware PWM with watchdog-safe non-blocking arming.
   - Monitors RF link health and triggers deterministic failsafe behavior upon signal loss.
   - Streams real-time flight telemetry packets back to the ground transmitter.

2. **Handheld Ground Transmitter (`Transmitter`)**
   - Samples dual-axis analog gimbals and flight-mode toggle switches.
   - Transmits low-latency control packets over 868 MHz LoRa and receives live aircraft telemetry.
   - Renders real-time system status and telemetry across a dual-display interface (SPI IPS + I2C OLED) with audio/haptic alerts.


## Repository Structure

- **`Flight_controller`** — Airborne flight controller firmware
  - `actuators.cpp  ` — 14-bit LEDC PWM servo & brushless ESC driver
  - `barometer.cpp ` — Barometric altitude sensing (BMP280)
  - `config.h` — Pin mappings, PWM frequencies, & system constants
  - `failsafe.cpp ` — Link-loss detection & safe recovery routines
  - `flightcontrol.cpp ` — Manual & stabilized control mixing loops
  - `gps.cpp ` — NMEA GNSS parsing & position tracking (NEO-7M)
  - `imu.cpp ` — Inertial sensor acquisition & orientation (MPU-9250/6050)
  - `navigation.cpp ` — Waypoint / heading navigation logic
  - **`Transmitter`** — Handheld RC transmitter & ground telemetry firmware
  - Input sampling, 868 MHz LoRa transceiver, dual SPI/I2C displays, & alerts


## Hardware & Peripheral Interfaces

- **Microcontroller:** ESP32-S3 (Dual-Core Xtensa LX7) — *FreeRTOS Multi-Tasking*
- **RF Telemetry & Control:** Ebyte E32-900T30D (868 MHz LoRa) — *UART*
- **Inertial Measurement:** MPU-9250 / MPU-6050 IMU — *I2C*
- **Barometer:** BMP280 Pressure / Altitude Sensor — *I2C*
- **GNSS Receiver:** u-blox NEO-7M GPS — *UART (NMEA)*
- **Actuators & Propulsion:** MG90S Servos & Brushless ESC — *14-bit LEDC Hardware PWM*
- **Transmitter Displays:** 1.3" ST7789 IPS & 0.96" SSD1306 OLED — *SPI & I2C*
- **Transmitter Controls & Feedback:** Dual Analog Joysticks, Mode Switch, Buzzer & Vibration Motor — *ADC, GPIO, MOSFET PWM*


## Key Firmware Features

- **Deterministic PWM Control:** Converts microsecond pulse widths (`1000–2000 µs`) into 14-bit ESP32 LEDC duty cycles (`0–16383`) for smooth servo and throttle resolution.
- **Watchdog-Safe Initialization:** Avoids blocking delays during ESC arming to prevent task watchdog resets on boot while holding throttle safely at idle (`1000 µs`).
- **Modular Driver Abstraction:** Cleanly separates hardware drivers (`imu`, `barometer`, `gps`, `actuators`) from flight logic (`flightcontrol`, `navigation`, `failsafe`).
- **Dual-Display Ground Telemetry:** Splits high-contrast sunlight-readable telemetry and primary UI across I2C OLED and SPI IPS displays on the controller.


## Build & Flash

1. Open either `Flight_controller` or `Transmitter` in **Arduino IDE 2.x** or **PlatformIO** with the **ESP32 (v3.x)** board package installed.
2. Select the target board (**ESP32S3 Dev Module**) and verify pin definitions in `config.h` match your wiring.
3. Install required sensor/display libraries (e.g., `Adafruit_ST7789`, `Adafruit_SSD1306`, `TinyGPSPlus`, `Adafruit_BMP280`).
4. Compile and flash to each ESP32-S3 node over USB, then verify initialization logs over Serial Monitor (`115200 baud`).
