#pragma once

// ─────────────────────────────────────────────────────────────
//  config.h  —  Flight Controller pins & tunable constants
//  DIY RC Plane FC  |  ESP32-S3 + MPU-9250 (SPI) + BMP280 (I2C) + NEO-7M
//  Radio: EByte E32-900T30D (868MHz) — same module as TX
// ─────────────────────────────────────────────────────────────

// ── SPI Bus — MPU-9250 (Moved off GPIO 35-37 Octal PSRAM!) ───
#define PIN_SPI_SCK      14
#define PIN_SPI_MISO     15
#define PIN_SPI_MOSI     16
#define PIN_SPI_CS       47

#define SPI_CLOCK_HZ     8000000UL // 8MHz SPI for burst sensor reads

// ── I2C Bus — BMP280, 4.7kΩ pull-ups required ────────────────
#define PIN_I2C_SDA      8
#define PIN_I2C_SCL      9
#define I2C_CLOCK_HZ     400000UL
#define I2C_TIMEOUT_MS   10        

#define BMP280_ADDR      0x76     

// ── E32-900T30D (Serial1) ────────────────────────────────────
#define PIN_E32_TX       17       
#define PIN_E32_RX       18       
#define PIN_E32_M0       4
#define PIN_E32_M1       5
#define PIN_E32_AUX      6

#define E32_SERIAL       Serial1
#define E32_BAUD         115200

// ── NEO-7M GPS (Serial2) ─────────────────────────────────────
#define PIN_GPS_RX       38       
#define PIN_GPS_TX       39       
#define GPS_SERIAL       Serial2
#define GPS_BAUD         115200

// ── Servo / ESC Outputs (Hardware LEDC PWM) ──────────────────
#define PIN_SERVO_AILERON   10
#define PIN_SERVO_ELEVATOR  11
#define PIN_SERVO_RUDDER    12
#define PIN_ESC_THROTTLE    13

// 250Hz for modern digital metal-gear servos
#define SERVO_PWM_FREQ_HZ   250 
#define PWM_RESOLUTION_BITS 14

// ── Battery Telemetry (4S2P Li-ion) ──────────────────────────
#define PIN_BATT_VOLTAGE 7           
#define BATT_DIVIDER_SCALE 5.7f      
#define BATT_CELLS 4                 
#define BATT_MAX_VOLT (BATT_CELLS * 4.2f)
#define BATT_MIN_VOLT (BATT_CELLS * 3.0f) 

// ── Protocol — MUST MATCH TRANSMITTER'S config.h EXACTLY ─────
#define PACKET_HEADER           0x55
#define CONTROL_PACKET_ID       0xA1
#define TELEMETRY_PACKET_ID     0xB2
#define BIND_KEY                0x4B52   

// ── Flight Controller Modes (2-Pos Switch + Failsafe RTH) ────
#define MODE_MANUAL             0   // Switch Pos 1: Full manual pilot control
#define MODE_STABILIZED         2   // Switch Pos 2: Lock Altitude & Speed (user steers Roll/Yaw)
#define MODE_ALT_HOLD           2   // Alias for backward compatibility in rcfc.ino
#define MODE_RTH                4   // Failsafe Override: Autonomous Return to Home

// ── Timing ───────────────────────────────────────────────────
#define TELEMETRY_RATE_HZ       5        
#define FAILSAFE_TIMEOUT_MS     800      
#define ASSUMED_TX_HZ           20       

// ── Flight Envelope ──────────────────────────────────────────
#define MAX_BANK_ANGLE_DEG      45.0f    
#define MAX_PITCH_ANGLE_DEG     25.0f    
#define LOITER_BANK_ANGLE_DEG   15.0f    
#define RTH_MAX_BANK_DEG        25.0f    
#define RTH_MIN_ALTITUDE_M      50.0f    
#define RTH_CRUISE_THROTTLE_PCT 60       
#define GLIDE_THROTTLE_PCT      20       
#define GLIDE_PITCH_DEG          -3.0f   
#define ARM_MAX_THROTTLE_US     1100     
#define MAX_ROLL_RATE_DPS       150.0f   
#define MAX_PITCH_RATE_DPS      100.0f

// ── Cascaded PID Configuration ────────────────────────────────
#define ROLL_ANGLE_P       4.0f     
#define PITCH_ANGLE_P      4.0f     

#define ROLL_RATE_KP       2.0f     
#define ROLL_RATE_KI       0.1f     
#define ROLL_RATE_KD       0.05f    

#define PITCH_RATE_KP      2.0f     
#define PITCH_RATE_KI      0.1f     
#define PITCH_RATE_KD      0.05f    

// ── Lateral Guidance (L1 Nonlinear Path Following) ────────────
#define NAV_L1_PERIOD            15.0f
#define NAV_L1_DAMPING           0.75f

// ── TECS (Total Energy Control System) ────────────────────────
#define TECS_CRUISE_SPEED_MPS    12.0f   
#define TECS_MAX_SPEED_MPS       22.0f
#define TECS_MIN_SPEED_MPS       7.0f    

#define TECS_MAX_PITCH_DEG       20.0f
#define TECS_MIN_PITCH_DEG      -15.0f

#define TECS_MAX_THROTTLE_PCT    100.0f
#define TECS_MIN_THROTTLE_PCT    15.0f

#define TECS_THROTTLE_KP         2.5f    
#define TECS_THROTTLE_KI         0.1f

#define TECS_PITCH_KP            1.0f    
#define TECS_PITCH_KI            0.05f

// ── Status Indicator LEDs ────────────────────────────────────
#define PIN_LED_ARMED     1
#define PIN_LED_STATUS    2