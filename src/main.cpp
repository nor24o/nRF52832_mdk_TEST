#include <Arduino.h>
#include <stdarg.h>
#include <ctype.h>
#include <math.h>
#include <string.h>
#include <SPI.h>
#include <LoRa.h>
#include <bluefruit.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
#include "nrf_gpio.h"
#include "SEGGER_RTT.h"
using namespace Adafruit_LittleFS_Namespace;

// ==========================================================================
//  ULTRA-LOW-POWER CLASS-A LORA TRACKER & MULTI-MODE SENSOR NODE
// ==========================================================================
//  Selectable Telemetry Modes (button P0.21 hold 1.5s OR LoRa opcode 0x10):
//    Mode 0 (ALL)         : Full tracker (GPS + Accel + Temp + Batt + INT1/INT2)
//    Mode 1 (GPS_ONLY)    : Interval GPS + Batt + Temp (LIS3DH 500nA off -> ~2.6uA net)
//    Mode 2 (TEMP_ULP)    : Ultra-low-power Temp + Batt only (no GPS/Accel -> ~2.6uA net)
//    Mode 3 (SENSORS_ULP) : Batt + Temp + Accel + Motion/Shock (no GPS)
//    Custom mask (0x11)   : Enable/disable any individual sensor bit!
//
//  Switched-Power 1-Wire DS18B20 Bus (on isolated P0.19 / P0.20):
//    - P0.19 (DS18B20_PWR): High-drive VCC + 4.7k pull-up power (LOW = 0nA in sleep)
//    - P0.20 (DS18B20_DQ) : 1-Wire data bus supporting 1..4 probes in parallel
//    - Auto-detects probes with CRC-8; falls back to nRF52 die temp if unplugged.
//
//  Smart User Button (P0.21, 0nA GPIOTE PORT SENSE_LOW, external ~44k pull-up):
//    - Short press (<1.5s) : Instant telemetry uplink + 1 chirp
//    - Medium hold (1.5-4s): Cycle Telemetry Mode (0->1->2->3->0) + 1..4 beeps
//    - Long hold   (>=5s)  : Software reboot + descending chirp
// ==========================================================================

// ==========================================
// PIN DEFINITIONS (Verified nRF52832 Map)
// ==========================================
#define PIN_BUZZER          2   // P0.02 - piezo buzzer

// Battery voltage divider: VBAT -> R2(100k) -> P0.04(AIN2) -> R1(220k) -> GND
// Note: P0.05 (AIN3) is stiffly at VDD (~3.25V, ~75 Ohm) - NEVER drive LOW!
#define PIN_BATDIV_EN       3   // P0.03 (TR1)
#define PIN_BATV_ADC        4   // P0.04 (AIN2)
#define BAT_R1_GND        220.0f
#define BAT_R2_VBAT       100.0f
#define BAT_CAL             1.138f // Calibrated @ 3.300V PPK2 after 100ms RC settle

// MTK GNSS + TPS62740 DC/DC load switch
#define PIN_GPS_ENABLE      6   // P0.06 (HIGH = ON, LOW = OFF ~100nA)
#define PIN_GPS_NRF_RX      9   // P0.09 <- GPS TX
#define PIN_GPS_NRF_TX     10   // P0.10 -> GPS RX

// LIS3DH Accelerometer (shared SPI bus)
#define PIN_ACCEL_INT1      7   // P0.07 - movement start/stop wake IRQ
#define PIN_ACCEL_INT2      8   // P0.08 - shock/impact wake IRQ
#define PIN_ACCEL_CS       11   // P0.11 (active LOW, idle HIGH)

// SX1276 LoRa Radio (DIO1/DIO2 traces physically disconnected for DS18B20!)
#define PIN_LORA_NSS       12   // P0.12 (active LOW, idle HIGH)
#define PIN_LORA_RST       13   // P0.13 (hardware reset)
#define PIN_LORA_SCK       14   // P0.14
#define PIN_LORA_MOSI      15   // P0.15
#define PIN_LORA_MISO      16   // P0.16
#define PIN_LORA_DIO0      17   // P0.17 (TxDone / RxDone IRQ)

// Switched-Power DS18B20 1-Wire Bus (repurposed isolated P0.19 / P0.20)
#define PIN_DS18B20_PWR    19   // P0.19 - VCC + 4.7k pull-up power (HIGH=ON, LOW=0nA)
#define PIN_DS18B20_DQ     20   // P0.20 - 1-Wire DQ data line (1..4 sensors)
#define DS18B20_MAX_PROBES  4

// Physical Push-Button (external ~44k pull-up to VDD, pressed = LOW)
#define PIN_BUTTON         21   // P0.21

// LIS3DH Registers
#define LIS3DH_REG_WHOAMI       0x0F // 0x33
#define LIS3DH_REG_CTRL0        0x1E
#define LIS3DH_REG_CTRL1        0x20
#define LIS3DH_REG_CTRL2        0x21
#define LIS3DH_REG_CTRL3        0x22
#define LIS3DH_REG_CTRL4        0x23
#define LIS3DH_REG_CTRL5        0x24
#define LIS3DH_REG_CTRL6        0x25
#define LIS3DH_REG_REFERENCE    0x26
#define LIS3DH_REG_STATUS       0x27
#define LIS3DH_REG_OUT_X_L      0x28
#define LIS3DH_REG_INT1_CFG     0x30
#define LIS3DH_REG_INT1_SRC     0x31
#define LIS3DH_REG_INT1_THS     0x32
#define LIS3DH_REG_INT1_DUR     0x33
#define LIS3DH_REG_INT2_CFG     0x34
#define LIS3DH_REG_INT2_SRC     0x35
#define LIS3DH_REG_INT2_THS     0x36
#define LIS3DH_REG_INT2_DUR     0x37

// Cayenne LPP Data Types
#define LPP_DIGITAL_INPUT  0x00 // 1 byte
#define LPP_DIGITAL_OUTPUT 0x01 // 1 byte
#define LPP_ANALOG_INPUT   0x02 // 2 bytes, 0.01 signed
#define LPP_TEMPERATURE    0x67 // 2 bytes, 0.1 C signed
#define LPP_ACCELEROMETER  0x71 // 6 bytes, 0.001 G signed per axis
#define LPP_GPS            0x88 // 9 bytes, lat/lon 0.0001 deg, alt 0.01 m

// Packet Header Magic Key
#define PACKET_MAGIC_HI    0xCA
#define PACKET_MAGIC_LO    0xFE

// State Bitmask Definitions (Cayenne LPP Channel 5)
#define STATE_BOOT         (1 << 0)
#define STATE_GPS_FIX      (1 << 1)
#define STATE_GPS_CACHED   (1 << 2)
#define STATE_ACCEL_OK     (1 << 3)
#define STATE_MOTION       (1 << 4)
#define STATE_SW_RESET     (1 << 5)
#define STATE_BEACON_ON    (1 << 6)
#define STATE_LOW_BATT     (1 << 7)

// Event / Wake Flags (Cayenne LPP Channel 8)
#define EVT_TIMER          (1 << 0) // Scheduled periodic wake
#define EVT_MOTION_START   (1 << 1) // Device started moving (INT1)
#define EVT_MOTION_STOP    (1 << 2) // Device stopped moving
#define EVT_SHOCK          (1 << 3) // Shock / impact detected (INT2)
#define EVT_TRIGGERED      (1 << 4) // Button press or downlink trigger
#define EVT_IS_MOVING      (1 << 5) // Currently moving
#define EVT_WDT_RESET      (1 << 6) // Previous reset was Watchdog recovery
#define EVT_DS18B20_OK     (1 << 7) // At least 1 external DS18B20 probe read OK

// Sensor Enable Bitmask (cfg.sensorMask)
#define SENS_BATT          (1 << 0) // 0x01: Battery Voltage (Ch 1)
#define SENS_ACCEL         (1 << 1) // 0x02: LIS3DH Accel X/Y/Z (Ch 2)
#define SENS_TEMP          (1 << 2) // 0x04: DS18B20 + Die Temp (Ch 3 / Ch 10..13)
#define SENS_GPS           (1 << 3) // 0x08: MTK GNSS Location (Ch 4)
#define SENS_MOTION_IRQ    (1 << 4) // 0x10: LIS3DH INT1/INT2 hardware wake (~4uA vs 500nA)
#define SENS_BLE_SCAN      (1 << 5) // 0x20: Passive BLE Scanner (Ch 14/15)

// Curated Telemetry Mode Presets (cfg.telemetryMode)
enum TelemetryMode : uint8_t {
  TMODE_ALL         = 0, // Full tracker: Batt + Accel + Temp + GPS + INT1/INT2
  TMODE_GPS_ONLY    = 1, // Interval GPS + Batt + Temp (LIS3DH off -> ~2.6uA net sleep)
  TMODE_TEMP_ULP    = 2, // Ultra-low-power Temp + Batt only (no GPS/Accel -> ~2.6uA net sleep)
  TMODE_SENSORS_ULP = 3, // Local sensors only: Batt + Temp + Accel + Motion/Shock (no GPS)
  TMODE_COUNT       = 4
};

static uint8_t presetMaskForMode(uint8_t mode) {
  switch (mode) {
    case TMODE_ALL:         return SENS_BATT | SENS_ACCEL | SENS_TEMP | SENS_GPS | SENS_MOTION_IRQ;
    case TMODE_GPS_ONLY:    return SENS_BATT | SENS_TEMP | SENS_GPS;
    case TMODE_TEMP_ULP:    return SENS_BATT | SENS_TEMP;
    case TMODE_SENSORS_ULP: return SENS_BATT | SENS_ACCEL | SENS_TEMP | SENS_MOTION_IRQ;
    default:                return SENS_BATT | SENS_ACCEL | SENS_TEMP | SENS_GPS | SENS_MOTION_IRQ;
  }
}

static const char *modeName(uint8_t mode) {
  switch (mode) {
    case TMODE_ALL:         return "ALL";
    case TMODE_GPS_ONLY:    return "GPS_ONLY";
    case TMODE_TEMP_ULP:    return "TEMP_ULP";
    case TMODE_SENSORS_ULP: return "SENSORS_ULP";
    default:                return "CUSTOM";
  }
}

// Predefined Legal EU868 TX Channel Plans (typo-proof, matched to SX1302 8-ch gateways)
enum TxChannelPlan : uint8_t {
  CHPLAN_EU868_STD3 = 0, // 868.1 / 868.3 / 868.5 MHz (default 3-ch hop)
  CHPLAN_EU868_EXT3 = 1, // 867.1 / 867.3 / 867.5 MHz (extended 3-ch hop)
  CHPLAN_EU868_HI3  = 2, // 867.7 / 867.9 / 868.1 MHz (high 3-ch hop)
  CHPLAN_EU868_FIX0 = 3, // Fixed 868.1 MHz (CH0)
  CHPLAN_EU868_FIX1 = 4, // Fixed 868.3 MHz (CH1)
  CHPLAN_EU868_FIX2 = 5, // Fixed 868.5 MHz (CH2)
  CHPLAN_EU868_ALL8 = 6, // Full 8-ch EU868 hop (868.1..868.5 + 867.1..867.9)
  CHPLAN_COUNT      = 7
};

static const char *chPlanName(uint8_t plan) {
  switch (plan) {
    case CHPLAN_EU868_STD3: return "EU868 3ch (868.1/3/5)";
    case CHPLAN_EU868_EXT3: return "EU868 3ch (867.1/3/5)";
    case CHPLAN_EU868_HI3:  return "EU868 3ch (867.7/9/8.1)";
    case CHPLAN_EU868_FIX0: return "Fixed 868.1 MHz";
    case CHPLAN_EU868_FIX1: return "Fixed 868.3 MHz";
    case CHPLAN_EU868_FIX2: return "Fixed 868.5 MHz";
    case CHPLAN_EU868_ALL8: return "EU868 Full 8ch Hop";
    default:                return "EU868 3ch (868.1/3/5)";
  }
}

static uint32_t nextTxFreqHzForPlan(uint8_t plan, uint8_t *hopIdx) {
  static const uint32_t kStd3[3] = { 868100000UL, 868300000UL, 868500000UL };
  static const uint32_t kExt3[3] = { 867100000UL, 867300000UL, 867500000UL };
  static const uint32_t kHi3[3]  = { 867700000UL, 867900000UL, 868100000UL };
  static const uint32_t kAll8[8] = {
    868100000UL, 868300000UL, 868500000UL,
    867100000UL, 867300000UL, 867500000UL, 867700000UL, 867900000UL
  };
  uint8_t i = *hopIdx;
  switch (plan) {
    case CHPLAN_EU868_EXT3: *hopIdx = (i + 1) % 3; return kExt3[i % 3];
    case CHPLAN_EU868_HI3:  *hopIdx = (i + 1) % 3; return kHi3[i % 3];
    case CHPLAN_EU868_FIX0: return 868100000UL;
    case CHPLAN_EU868_FIX1: return 868300000UL;
    case CHPLAN_EU868_FIX2: return 868500000UL;
    case CHPLAN_EU868_ALL8: *hopIdx = (i + 1) % 8; return kAll8[i % 8];
    case CHPLAN_EU868_STD3:
    default:                *hopIdx = (i + 1) % 3; return kStd3[i % 3];
  }
}

// ==========================================
// PERSISTED CONFIGURATION
// ==========================================
#define CFG_PATH  "/tracker_cfg.bin"
#define CFG_MAGIC 0x54524B41UL // 'TRKA' (Validated presets + auto-polarity DS18B20 + custom ID)

struct Settings {
  uint32_t magic;
  uint8_t  version;
  uint8_t  telemetryMode;    // 0=ALL, 1=GPS_ONLY, 2=TEMP_ULP, 3=SENSORS_ULP
  uint8_t  sensorMask;       // Active SENS_* bitmask
  uint16_t nodeMagic;        // 2-byte LoRaHub group/network prefix (default 0xCAFE)
  uint32_t customNodeId;     // 0 = use factory chip serial (g_macId32), else custom 32-bit ID
  char     customName[16];   // "" = auto "nRF52-<ID>", else custom BLE name
  uint32_t txIntervalMs;     // Stationary / interval TX period (default 120000 ms)
  uint32_t movingIntervalMs; // Moving TX period when INT1 active (default 60000 ms)
  uint8_t  txChPlan;         // 0..6 predefined EU868 TX channel plan
  uint8_t  rxFreqPreset;     // 0 = same as TX, 1 = EU868 RX2 (869.525 MHz)
  uint16_t rxWindowMs;       // Class-A RX window duration (0 or 500..5000 ms)
  uint16_t gpsTimeoutSec;    // Max GPS acquisition window (0 or 5..180 s)
  bool     gpsMotionOnly;    // In TMODE_ALL: only run GPS on boot/move/stop/trigger
  uint8_t  sf;               // LoRa SF (7..12, default 9)
  uint32_t bw;               // LoRa BW (125000 / 250000 / 500000 Hz)
  uint8_t  cr;               // LoRa CR (5..8 -> 4/5..4/8)
  uint8_t  syncWord;         // LoRa SyncWord (0x12 private or 0x34 public)
  int8_t   txPowerDbm;       // LoRa TX Power (2..20 dBm, default 14)
  uint8_t  int1Ths;          // LIS3DH INT1 movement threshold (32mg/LSB @ +-4g; 0 = off)
  uint8_t  int2Ths;          // LIS3DH INT2 shock threshold (32mg/LSB @ +-4g; 0 = off)
  uint16_t stopDelaySec;     // Quiet seconds before declaring stopped (0 or 15..3600)
  bool     bleBeaconEnabled; // Non-connectable BLE beacon in sleep
  uint16_t bleBeaconIntMs;   // BLE beacon interval (ms)
  uint8_t  bleScanSec;       // Passive BLE scan duration (0 = off, 1..10 s)
  bool     buzzerEnabled;    // Audio chirps enabled
  bool     rxInvertIq;       // Inverted IQ for downlinks
  uint8_t  dsPinMode;        // 0=AUTO, 1=Force P0.19=PWR/P0.20=DQ, 2=Force P0.20=PWR/P0.19=DQ
  uint8_t  dsDetectedOrder;  // Persisted detected order: 0=(19=PWR,20=DQ), 1=(20=PWR,19=DQ)
  float    battCal;          // Battery ADC calibration multiplier (default 1.138)
  uint16_t lowBattMv;        // Low-battery flag threshold in mV (default 3100)
  int8_t   dieTempOffDeciC;  // Die temperature trim in 0.1 C (-100..+100)
  bool     btnLock;          // Lock runtime button mode-cycling (power-on BLE hold still works)
};

static const Settings kDefaultCfg = {
  CFG_MAGIC,
  4,
  TMODE_ALL,                                     // Default Mode 0: ALL
  SENS_BATT | SENS_ACCEL | SENS_TEMP | SENS_GPS | SENS_MOTION_IRQ,
  ((uint16_t)PACKET_MAGIC_HI << 8) | PACKET_MAGIC_LO, // 0xCAFE
  0UL,                                           // 0 = factory chip serial
  "",                                            // Auto BLE name "nRF52-<ID>"
  120000UL,                                      // 2-minute interval
  60000UL,                                       // 1-minute moving interval
  CHPLAN_EU868_STD3,                             // EU868 868.1/868.3/868.5 hop
  0,                                             // RX on same channel as TX
  1500,                                          // 1.5s Class-A RX window
  30,                                            // 30s GPS timeout
  true,                                          // Motion-only GPS in MODE_ALL
  9,                                             // SF9 (~205-310ms airtime)
  125000UL,                                      // 125 kHz
  5,                                             // CR 4/5
  0x12,                                          // Private sync word
  14,                                            // 14 dBm EU868 ERP
  8,                                             // INT1 ~256mg movement (DUR=3 -> 120ms)
  80,                                            // INT2 ~2.56g shock
  120,                                           // 120s stop delay
  false,                                         // BLE beacon off
  3000,                                          // 3s BLE beacon interval
  0,                                             // BLE scan off
  true,                                          // Buzzer on
  false,                                         // Normal IQ
  0,                                             // DS18B20 polarity: AUTO
  0,                                             // Default order: P0.19=PWR, P0.20=DQ
  BAT_CAL,                                       // 1.138f calibrated @ 3.300V
  3100,                                          // 3.10 V low-battery alert
  0,                                             // 0.0 C die temp trim
  false                                          // Runtime button unlocked
};

static Settings cfg = kDefaultCfg;

// ==========================================
// RUNTIME GLOBALS
// ==========================================
SPIClass SPI_LoRa(NRF_SPIM1, PIN_LORA_MISO, PIN_LORA_SCK, PIN_LORA_MOSI);
static const SPISettings kAccelSpi(4000000, MSBFIRST, SPI_MODE3);
static BLEUart bleuart;
static volatile bool g_bleJustConnected = false;

static uint32_t g_macId32 = 0;
static char     g_deviceName[24];
static uint8_t  g_seqNum = 0;
static bool     g_isBootCycle = true;
static bool     g_wasPinReset = false;
static bool     g_wasWdtReset = false;
static uint8_t  g_hopIndex = 0;

static inline uint32_t activeNodeId() {
  return cfg.customNodeId ? cfg.customNodeId : g_macId32;
}

static void refreshDeviceName() {
  if (cfg.customName[0] != '\0') {
    strncpy(g_deviceName, cfg.customName, sizeof(g_deviceName) - 1);
    g_deviceName[sizeof(g_deviceName) - 1] = '\0';
  } else {
    snprintf(g_deviceName, sizeof(g_deviceName), "nRF52-%08lX", (unsigned long)activeNodeId());
  }
  Bluefruit.setName(g_deviceName);
}

// Telemetry state
static uint16_t g_lastBattMv = 0;
static uint16_t g_lastBattRaw = 0;
static int16_t  g_axMg = 0, g_ayMg = 0, g_azMg = 0;
static int16_t  g_prevAxMg = 0, g_prevAyMg = 0, g_prevAzMg = 0;
static bool     g_havePrevAccel = false;
static bool     g_accelOk = false;
static bool     g_motionDetected = false;
static int16_t  g_dieTempDeciC = 250;
static uint8_t  g_dsCount = 0;
static int16_t  g_dsTempDeciC[DS18B20_MAX_PROBES] = {0};
static uint8_t  g_dsRoms[DS18B20_MAX_PROBES][8] = {{0}};
static uint8_t  g_dsPwrPin = PIN_DS18B20_PWR;
static uint8_t  g_dsDqPin  = PIN_DS18B20_DQ;
static bool     g_gpsFixThisCycle = false;
static bool     g_gpsEverFixed = false;
static double   g_fixLat = 0.0, g_fixLon = 0.0, g_fixAlt = 0.0;
static uint8_t  g_gpsSats = 0;
static uint8_t  g_stateMask = 0;
static uint8_t  g_eventMask = 0;

// Dynamic Start/Stop state machine
static bool     g_isMoving = false;
static uint32_t g_lastMotionMs = 0;
static uint32_t g_lastAlertTxMs = 0;
static const uint32_t kAlertCooldownMs = 15000UL;

// Optional BLE passive scanner results
static volatile uint8_t g_bleScanCount = 0;
static volatile int8_t  g_bleBestRssi  = -127;
static uint8_t          g_bleSeenAddrs[16][6];

// Interrupt flags from 0 nA GPIOTE PORT ISR
static volatile bool g_irqTimer   = false;
static volatile bool g_irqMotion  = false;
static volatile bool g_irqShock   = false;
static volatile bool g_irqButton  = false;
static volatile bool g_irqTrigger = false;

// FreeRTOS semaphores & RTC software timers
static SemaphoreHandle_t g_wakeSem = nullptr;
static SemaphoreHandle_t g_dio0Sem = nullptr;
static SemaphoreHandle_t g_gpsSem  = nullptr;
static SemaphoreHandle_t g_bleSem  = nullptr;
SoftwareTimer            g_wakeTimer;
SoftwareTimer            g_stopTimer;
SoftwareTimer            g_wdtFeedTimer;

// Interrupt-driven GPS UART0 RX ring buffer (power-of-2 size, lock-free SPSC)
static volatile uint8_t  g_gpsRing[256];
static volatile uint16_t g_gpsHead = 0;
static volatile uint16_t g_gpsTail = 0;

// Downlink reply & logical output
static char     g_pendingReply[80];
static bool     g_hasPendingReply = false;
static bool     g_triggerAfterRx  = false;
static bool     g_outputOn        = false;

// ==========================================================================
//  HARDWARE WATCHDOG TIMER (NRF_WDT - RUNS IN SLEEP to catch RTC1 hangs!)
// ==========================================================================
//  Runs on independent LFCLK (32.768 kHz, ~0.3 uA). A lightweight 120s RTOS
//  timer feeds it during long sleeps (<1 nA avg). If FreeRTOS/RTC1 EVER stalls
//  in sleep (e.g. with GPS rail ON), NRF_WDT unconditionally resets the MCU!
static void wdtInit(uint32_t timeoutSec) {
  NRF_WDT->CONFIG      = (WDT_CONFIG_SLEEP_Run   << WDT_CONFIG_SLEEP_Pos) |
                         (WDT_CONFIG_HALT_Pause  << WDT_CONFIG_HALT_Pos);
  NRF_WDT->CRV         = timeoutSec * 32768UL - 1UL;
  NRF_WDT->RREN        = (WDT_RREN_RR0_Enabled << WDT_RREN_RR0_Pos);
  NRF_WDT->TASKS_START = 1;
}

static inline void wdtFeed() {
  NRF_WDT->RR[0] = WDT_RR_RR_Reload;
}

static void onWdtFeedTimer(TimerHandle_t) {
  wdtFeed();
}

// Safe short delay that NEVER enters FreeRTOS tickless sleep for <10 ticks
// (avoids nRF52832 RTC1 CC[0]=COUNTER+1 compare-miss 4.55-hour hang!)
static inline void safeDelayMs(uint32_t ms) {
  if (ms == 0) return;
  if (ms < 10UL) delayMicroseconds(ms * 1000UL);
  else           delay(ms);
}

// ==========================================================================
//  0 nA GPIOTE PORT INTERRUPTS (INT1=P0.07, INT2=P0.08, DIO0=P0.17, BTN=P0.21)
// ==========================================================================
static void gpiotePortInit() {
  NRF_GPIOTE->INTENCLR    = 0xFFFFFFFFUL;
  NRF_GPIOTE->EVENTS_PORT = 0;
  NRF_P0->LATCH           = 0xFFFFFFFFUL;
  NRF_GPIOTE->INTENSET    = GPIOTE_INTENSET_PORT_Msk;
  NVIC_ClearPendingIRQ(GPIOTE_IRQn);
  NVIC_SetPriority(GPIOTE_IRQn, 6); // APP_IRQ_PRIORITY_LOW (safe for S132 + FreeRTOS)
  NVIC_EnableIRQ(GPIOTE_IRQn);
}

static inline void armPinSenseHigh(uint8_t pin) {
  NRF_P0->LATCH = (1UL << pin);
  NRF_P0->PIN_CNF[pin] = (GPIO_PIN_CNF_DIR_Input     << GPIO_PIN_CNF_DIR_Pos)   |
                         (GPIO_PIN_CNF_INPUT_Connect << GPIO_PIN_CNF_INPUT_Pos) |
                         (GPIO_PIN_CNF_PULL_Disabled << GPIO_PIN_CNF_PULL_Pos)  |
                         (GPIO_PIN_CNF_SENSE_High    << GPIO_PIN_CNF_SENSE_Pos);
}

static inline void armPinSenseLow(uint8_t pin) {
  NRF_P0->LATCH = (1UL << pin);
  // External ~44k pull-up on P0.21 -> PULL_Disabled gives 0 nA idle current!
  NRF_P0->PIN_CNF[pin] = (GPIO_PIN_CNF_DIR_Input     << GPIO_PIN_CNF_DIR_Pos)   |
                         (GPIO_PIN_CNF_INPUT_Connect << GPIO_PIN_CNF_INPUT_Pos) |
                         (GPIO_PIN_CNF_PULL_Disabled << GPIO_PIN_CNF_PULL_Pos)  |
                         (GPIO_PIN_CNF_SENSE_Low     << GPIO_PIN_CNF_SENSE_Pos);
}

static inline void disarmPinSense(uint8_t pin) {
  nrf_gpio_cfg_default(pin);
  NRF_P0->LATCH = (1UL << pin);
}

static void armButtonWake() {
  // Only arm SENSE_LOW when button is currently released (HIGH) to avoid immediate re-trigger
  NRF_P0->PIN_CNF[PIN_BUTTON] = 0x00000000UL; // Input connected, no pull
  if ((NRF_P0->IN & (1UL << PIN_BUTTON)) != 0) {
    armPinSenseLow(PIN_BUTTON);
  }
}

extern "C" void GPIOTE_IRQHandler(void) {
  if (NRF_GPIOTE->EVENTS_PORT) {
    NRF_GPIOTE->EVENTS_PORT = 0;
    uint32_t latch = NRF_P0->LATCH;
    NRF_P0->LATCH = latch;

    BaseType_t woken = pdFALSE;

    if (latch & (1UL << PIN_LORA_DIO0)) {
      NRF_P0->PIN_CNF[PIN_LORA_DIO0] = 0x00000000UL;
      if (g_dio0Sem) xSemaphoreGiveFromISR(g_dio0Sem, &woken);
    }
    if (latch & (1UL << PIN_ACCEL_INT1)) {
      NRF_P0->PIN_CNF[PIN_ACCEL_INT1] = 0x00000002UL;
      g_irqMotion = true;
      if (g_wakeSem) xSemaphoreGiveFromISR(g_wakeSem, &woken);
    }
    if (latch & (1UL << PIN_ACCEL_INT2)) {
      NRF_P0->PIN_CNF[PIN_ACCEL_INT2] = 0x00000002UL;
      g_irqShock = true;
      if (g_wakeSem) xSemaphoreGiveFromISR(g_wakeSem, &woken);
    }
    if (latch & (1UL << PIN_BUTTON)) {
      NRF_P0->PIN_CNF[PIN_BUTTON] = 0x00000000UL; // Keep readable, disarm SENSE until handled
      g_irqButton = true;
      if (g_wakeSem) xSemaphoreGiveFromISR(g_wakeSem, &woken);
      if (g_gpsSem)  xSemaphoreGiveFromISR(g_gpsSem,  &woken);
      if (g_bleSem)  xSemaphoreGiveFromISR(g_bleSem,  &woken);
    }

    __DSB();
    portYIELD_FROM_ISR(woken);
  }
}

// Hardware UART0 RX interrupt handler for MTK GNSS (zero polling, CPU sleeps between NMEA lines!)
extern "C" void UARTE0_UART0_IRQHandler(void) {
  BaseType_t woken = pdFALSE;
  bool wakeTask = false;

  if (NRF_UART0->EVENTS_ERROR) {
    NRF_UART0->EVENTS_ERROR = 0;
    NRF_UART0->ERRORSRC = 0x0F;
  }

  while (NRF_UART0->EVENTS_RXDRDY) {
    NRF_UART0->EVENTS_RXDRDY = 0;
    uint8_t c = (uint8_t)NRF_UART0->RXD;
    uint16_t next = (uint16_t)((g_gpsHead + 1U) & 0xFFU);
    if (next != g_gpsTail) {
      g_gpsRing[g_gpsHead] = c;
      g_gpsHead = next;
    }
    if (c == '\n' || ((uint16_t)((g_gpsHead - g_gpsTail) & 0xFFU) >= 128U)) {
      wakeTask = true;
    }
  }

  if (wakeTask && g_gpsSem) {
    xSemaphoreGiveFromISR(g_gpsSem, &woken);
  }
  __DSB();
  portYIELD_FROM_ISR(woken);
}

static void onWakeTimer(TimerHandle_t) {
  g_irqTimer = true;
  if (g_wakeSem) xSemaphoreGive(g_wakeSem);
}

static void onStopTimer(TimerHandle_t) {
  if (g_isMoving && g_wakeSem) xSemaphoreGive(g_wakeSem);
}

static void applyActiveWakePeriod() {
  bool motionEn = (cfg.sensorMask & SENS_MOTION_IRQ) != 0;
  uint32_t period = (motionEn && g_isMoving && cfg.movingIntervalMs >= 10000UL)
                        ? cfg.movingIntervalMs
                        : cfg.txIntervalMs;
  if (period < 10000UL) period = 10000UL;
  g_wakeTimer.setPeriod(period);
}

// ==========================================================================
//  BUZZER HELPERS (PWM0/1/2 fully disabled in sleep)
// ==========================================================================
static void buzzerPowerDown() {
  noTone(PIN_BUZZER);
  NRF_PWM0->TASKS_STOP = 1; NRF_PWM0->ENABLE = 0;
  NRF_PWM1->TASKS_STOP = 1; NRF_PWM1->ENABLE = 0;
  NRF_PWM2->TASKS_STOP = 1; NRF_PWM2->ENABLE = 0;
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
}

static void bootBeep() {
  if (!cfg.buzzerEnabled) return;
  tone(PIN_BUZZER, 2700, 60); delay(70);
  buzzerPowerDown();
}

static void beepPattern(bool rising) {
  if (!cfg.buzzerEnabled) return;
  tone(PIN_BUZZER, rising ? 2000 : 3000, 80); delay(100);
  tone(PIN_BUZZER, rising ? 3000 : 2000, 80); delay(100);
  buzzerPowerDown();
}

static void beepCount(uint8_t n, uint16_t freqHz = 2700) {
  if (!cfg.buzzerEnabled) return;
  for (uint8_t i = 0; i < n; i++) {
    tone(PIN_BUZZER, freqHz, 120);
    delay(240);
  }
  buzzerPowerDown();
}

// Forward declaration for auto-polarity persistence
static bool saveSettings();

// ==========================================================================
//  SWITCHED-POWER 1-WIRE DS18B20 DRIVER (AUTO-POLARITY P0.19 <-> P0.20)
// ==========================================================================
//  Wiring (GND -> Board GND, 4.7k pull-up between DS18B20 VDD & DQ):
//    Connect VDD & DQ to P0.19 and P0.20 in EITHER order!
//    Firmware auto-detects which pin is PWR vs DQ (CRC-8 verified) and
//    stores the detected order in LittleFS flash.
//  In sleep both P0.19 & P0.20 are driven LOW with input disconnected -> 0 nA!
static void ds18b20SelectOrder(uint8_t order) {
  if (order == 1) {
    g_dsPwrPin = PIN_DS18B20_DQ;  // P0.20 = PWR
    g_dsDqPin  = PIN_DS18B20_PWR; // P0.19 = DQ
  } else {
    g_dsPwrPin = PIN_DS18B20_PWR; // P0.19 = PWR
    g_dsDqPin  = PIN_DS18B20_DQ;  // P0.20 = DQ
  }
}

static inline void owDriveLow() {
  NRF_P0->OUTCLR = (1UL << g_dsDqPin);
  NRF_P0->PIN_CNF[g_dsDqPin] = 0x00000003UL; // Output LOW, input disconnected
}

static inline void owRelease() {
  // Input connected, no internal pull (external 4.7k pull-up to g_dsPwrPin pulls HIGH)
  NRF_P0->PIN_CNF[g_dsDqPin] = 0x00000000UL;
}

static inline bool owReadPin() {
  return (NRF_P0->IN & (1UL << g_dsDqPin)) != 0;
}

static void ds18b20PowerDown() {
  NRF_P0->OUTCLR = (1UL << PIN_DS18B20_PWR) | (1UL << PIN_DS18B20_DQ);
  NRF_P0->PIN_CNF[PIN_DS18B20_PWR] = 0x00000003UL; // Output LOW
  NRF_P0->PIN_CNF[PIN_DS18B20_DQ]  = 0x00000003UL; // Output LOW (0V matches unpowered DQ -> 0 nA!)
}

static void ds18b20PowerUp(bool highDrive) {
  owRelease();
  NRF_P0->OUTSET = (1UL << g_dsPwrPin);
  // S0S1 (0x03) during safe polarity probe; H0H1 (0x303) for full-power conversion (up to 4 probes)
  NRF_P0->PIN_CNF[g_dsPwrPin] = highDrive ? 0x00000303UL : 0x00000003UL;
  delay(12); // Sensor power-on settle
}

static bool owReset() {
  owRelease();
  uint32_t t0 = micros();
  while (!owReadPin() && (micros() - t0) < 500UL) {}
  if (!owReadPin()) return false; // Bus stuck LOW

  owDriveLow();
  delayMicroseconds(480);
  taskENTER_CRITICAL();
  owRelease();
  delayMicroseconds(70);
  bool present = !owReadPin();
  taskEXIT_CRITICAL();
  delayMicroseconds(410);
  return present;
}

static void owWriteBit(bool bit) {
  taskENTER_CRITICAL();
  if (bit) {
    owDriveLow();
    delayMicroseconds(6);
    owRelease();
    taskEXIT_CRITICAL();
    delayMicroseconds(64);
  } else {
    owDriveLow();
    delayMicroseconds(60);
    owRelease();
    taskEXIT_CRITICAL();
    delayMicroseconds(10);
  }
}

static bool owReadBit() {
  taskENTER_CRITICAL();
  owDriveLow();
  delayMicroseconds(3);
  owRelease();
  delayMicroseconds(10);
  bool bit = owReadPin();
  taskEXIT_CRITICAL();
  delayMicroseconds(55);
  return bit;
}

static void owWriteByte(uint8_t b) {
  for (uint8_t i = 0; i < 8; i++) {
    owWriteBit((b >> i) & 1);
  }
}

static uint8_t owReadByte() {
  uint8_t v = 0;
  for (uint8_t i = 0; i < 8; i++) {
    if (owReadBit()) v |= (1U << i);
  }
  return v;
}

static uint8_t owCrc8(const uint8_t *addr, uint8_t len) {
  uint8_t crc = 0;
  while (len--) {
    uint8_t inbyte = *addr++;
    for (uint8_t i = 8; i; i--) {
      uint8_t mix = (crc ^ inbyte) & 0x01;
      crc >>= 1;
      if (mix) crc ^= 0x8C;
      inbyte >>= 1;
    }
  }
  return crc;
}

// Standard Maxim AN187 1-Wire ROM Search (discovers up to DS18B20_MAX_PROBES sensors)
static uint8_t owSearchRoms(uint8_t roms[DS18B20_MAX_PROBES][8]) {
  uint8_t found = 0;
  uint8_t rom[8] = {0};
  int lastDiscrepancy = 0;
  bool lastDeviceFlag = false;

  while (!lastDeviceFlag && found < DS18B20_MAX_PROBES) {
    if (!owReset()) break;
    owWriteByte(0xF0); // SEARCH ROM

    int idBitNumber = 1;
    int lastZero = 0;
    uint8_t romByteNum = 0;
    uint8_t romByteMask = 1;
    bool searchFail = false;

    while (romByteNum < 8) {
      bool idBit    = owReadBit();
      bool cmpIdBit = owReadBit();
      if (idBit && cmpIdBit) {
        searchFail = true;
        break;
      }
      bool dir;
      if (idBit != cmpIdBit) {
        dir = idBit;
      } else {
        if (idBitNumber < lastDiscrepancy) {
          dir = (rom[romByteNum] & romByteMask) != 0;
        } else {
          dir = (idBitNumber == lastDiscrepancy);
        }
        if (!dir) lastZero = idBitNumber;
      }
      if (dir) rom[romByteNum] |= romByteMask;
      else     rom[romByteNum] &= ~romByteMask;

      owWriteBit(dir);
      idBitNumber++;
      romByteMask <<= 1;
      if (romByteMask == 0) {
        romByteNum++;
        romByteMask = 1;
      }
    }

    if (searchFail) break;
    lastDiscrepancy = lastZero;
    if (lastDiscrepancy == 0) lastDeviceFlag = true;

    // Accept DS18B20 family (0x28) with valid CRC-8
    if (rom[0] == 0x28 && owCrc8(rom, 7) == rom[7]) {
      memcpy(roms[found], rom, 8);
      found++;
    }
  }
  return found;
}

static uint8_t probeDs18b20Order(uint8_t order, uint8_t roms[DS18B20_MAX_PROBES][8]) {
  ds18b20SelectOrder(order);
  ds18b20PowerUp(false); // Standard drive during safe polarity probe
  if (!owReset()) {
    ds18b20PowerDown();
    return 0;
  }
  uint8_t nRoms = owSearchRoms(roms);
  if (nRoms == 0) {
    ds18b20PowerDown();
    return 0;
  }
  // Switch PWR pin to High-Drive H0H1 now that polarity is confirmed via CRC-8 ROM!
  NRF_P0->PIN_CNF[g_dsPwrPin] = 0x00000303UL;
  return nRoms;
}

static void sampleDs18b20Bus() {
  g_dsCount = 0;

  uint8_t firstOrder = (cfg.dsPinMode == 1) ? 0 : (cfg.dsPinMode == 2 ? 1 : (cfg.dsDetectedOrder ? 1 : 0));
  uint8_t roms[DS18B20_MAX_PROBES][8];
  uint8_t nRoms = probeDs18b20Order(firstOrder, roms);

  // If AUTO mode and nothing replied on saved polarity, safely probe swapped P0.19 <-> P0.20!
  if (nRoms == 0 && cfg.dsPinMode == 0) {
    safeDelayMs(5);
    uint8_t altOrder = firstOrder ^ 1;
    nRoms = probeDs18b20Order(altOrder, roms);
    if (nRoms > 0 && cfg.dsDetectedOrder != altOrder) {
      cfg.dsDetectedOrder = altOrder;
      saveSettings();
      SEGGER_RTT_printf(0, "[DS18B20] Auto-detected polarity: PWR=P0.%u DQ=P0.%u (saved!)\n",
                        (unsigned)g_dsPwrPin, (unsigned)g_dsDqPin);
    }
  }

  if (nRoms == 0) {
    ds18b20PowerDown();
    return;
  }

  // Configure all probes to 11-bit resolution (0.125 C, 375 ms) in volatile scratchpad
  if (owReset()) {
    owWriteByte(0xCC); // SKIP ROM
    owWriteByte(0x4E); // WRITE SCRATCHPAD
    owWriteByte(0x4B); // TH
    owWriteByte(0x46); // TL
    owWriteByte(0x5F); // Config: 11-bit (0.125 C, max 375ms)
  }

  // Start simultaneous conversion on ALL probes
  if (!owReset()) {
    ds18b20PowerDown();
    return;
  }
  owWriteByte(0xCC); // SKIP ROM
  owWriteByte(0x44); // CONVERT T

  // Single RTOS sleep for 11-bit DS18B20 conversion (385ms, zero polling)
  wdtFeed();
  vTaskDelay(pdMS_TO_TICKS(385));

  // Read each probe's 9-byte scratchpad and verify CRC-8
  for (uint8_t idx = 0; idx < nRoms; idx++) {
    if (!owReset()) continue;
    owWriteByte(0x55); // MATCH ROM
    for (uint8_t b = 0; b < 8; b++) owWriteByte(roms[idx][b]);
    owWriteByte(0xBE); // READ SCRATCHPAD
    uint8_t sp[9];
    for (uint8_t b = 0; b < 9; b++) sp[b] = owReadByte();
    if (owCrc8(sp, 8) != sp[8]) {
      SEGGER_RTT_printf(0, "[DS18B20] Probe #%u CRC error\n", (unsigned)idx);
      continue;
    }
    int16_t raw = (int16_t)((sp[1] << 8) | sp[0]);
    // raw is in 1/16 C -> convert to 0.1 C with rounding
    int32_t deciC = (raw >= 0) ? ((int32_t)raw * 10 + 8) / 16 : ((int32_t)raw * 10 - 8) / 16;
    memcpy(g_dsRoms[g_dsCount], roms[idx], 8);
    g_dsTempDeciC[g_dsCount++] = (int16_t)deciC;
    SEGGER_RTT_printf(0, "[DS18B20] #%u (PWR=P0.%u/DQ=P0.%u) ROM=%02X%02X..%02X Temp=%d.%d C\n",
                      (unsigned)(g_dsCount - 1), (unsigned)g_dsPwrPin, (unsigned)g_dsDqPin,
                      roms[idx][0], roms[idx][1], roms[idx][7],
                      (int)(deciC / 10), (int)abs(deciC % 10));
  }

  ds18b20PowerDown();
}

// ==========================================================================
//  GPS & SPI PERIPHERAL POWER MANAGEMENT
// ==========================================================================
static void gpsUartWrite(const char *s) {
  while (*s) {
    NRF_UART0->EVENTS_TXDRDY = 0;
    NRF_UART0->TXD = (uint8_t)(*s++);
    uint32_t t0 = micros();
    while (!NRF_UART0->EVENTS_TXDRDY && (micros() - t0) < 5000UL) {}
  }
}

static void gpsPowerUp() {
  pinMode(PIN_GPS_NRF_RX, INPUT);
  pinMode(PIN_GPS_NRF_TX, OUTPUT);
  digitalWrite(PIN_GPS_NRF_TX, HIGH);

  pinMode(PIN_GPS_ENABLE, OUTPUT);
  digitalWrite(PIN_GPS_ENABLE, HIGH);
  vTaskDelay(pdMS_TO_TICKS(30));

  g_gpsHead = 0;
  g_gpsTail = 0;
  if (g_gpsSem) xSemaphoreTake(g_gpsSem, 0);

  NRF_UART0->INTENCLR      = 0xFFFFFFFFUL;
  NRF_UART0->ENABLE        = 0;
  NRF_UART0->PSELTXD       = PIN_GPS_NRF_TX;
  NRF_UART0->PSELRXD       = PIN_GPS_NRF_RX;
  NRF_UART0->BAUDRATE      = 0x00275000; // 9600 baud
  NRF_UART0->CONFIG        = 0;
  NRF_UART0->EVENTS_RXDRDY = 0;
  NRF_UART0->EVENTS_ERROR  = 0;
  NRF_UART0->ERRORSRC      = 0x0F;
  NRF_UART0->ENABLE        = 4;
  NRF_UART0->INTENSET      = UART_INTENSET_RXDRDY_Msk | UART_INTENSET_ERROR_Msk;
  NVIC_ClearPendingIRQ(UARTE0_UART0_IRQn);
  NVIC_SetPriority(UARTE0_UART0_IRQn, 6); // APP_IRQ_PRIORITY_LOW (safe for S132 + FreeRTOS)
  NVIC_EnableIRQ(UARTE0_UART0_IRQn);
  NRF_UART0->TASKS_STARTRX = 1;
  NRF_UART0->TASKS_STARTTX = 1;
}

static void gpsPowerDown() {
  NVIC_DisableIRQ(UARTE0_UART0_IRQn);
  NRF_UART0->INTENCLR     = 0xFFFFFFFFUL;
  NRF_UART0->TASKS_STOPRX = 1;
  NRF_UART0->TASKS_STOPTX = 1;
  NRF_UART0->ENABLE       = 0;
  NRF_UART0->PSELTXD      = 0xFFFFFFFF;
  NRF_UART0->PSELRXD      = 0xFFFFFFFF;
  NVIC_ClearPendingIRQ(UARTE0_UART0_IRQn);

  // Errata 89 workaround (~22 uA saved)
  *(volatile uint32_t *)0x40002FFC = 0;
  *(volatile uint32_t *)0x40002FFC;
  *(volatile uint32_t *)0x40002FFC = 1;

  pinMode(PIN_GPS_ENABLE, OUTPUT);
  digitalWrite(PIN_GPS_ENABLE, LOW);

  NRF_P0->OUTCLR = (1UL << PIN_GPS_NRF_RX) | (1UL << PIN_GPS_NRF_TX);
  NRF_P0->PIN_CNF[PIN_GPS_NRF_RX] = 0x00000003UL;
  NRF_P0->PIN_CNF[PIN_GPS_NRF_TX] = 0x00000003UL;
}

static void spiEnable() {
  SPI_LoRa.begin();
  NRF_SPIM1->PSEL.SCK  = PIN_LORA_SCK;
  NRF_SPIM1->PSEL.MOSI = PIN_LORA_MOSI;
  NRF_SPIM1->PSEL.MISO = PIN_LORA_MISO;
  NRF_SPIM1->ENABLE    = (SPIM_ENABLE_ENABLE_Enabled << SPIM_ENABLE_ENABLE_Pos);

  NRF_P0->OUTSET = (1UL << PIN_LORA_RST) | (1UL << PIN_LORA_NSS) | (1UL << PIN_ACCEL_CS);
  NRF_P0->PIN_CNF[PIN_LORA_RST]  = 0x00000003UL;
  NRF_P0->PIN_CNF[PIN_LORA_NSS]  = 0x00000003UL;
  NRF_P0->PIN_CNF[PIN_ACCEL_CS]  = 0x00000003UL;
  NRF_P0->OUTCLR = (1UL << PIN_LORA_SCK) | (1UL << PIN_LORA_MOSI);
  NRF_P0->PIN_CNF[PIN_LORA_SCK]  = 0x00000301UL;
  NRF_P0->PIN_CNF[PIN_LORA_MOSI] = 0x00000303UL;
  pinMode(PIN_LORA_MISO, INPUT);
  pinMode(PIN_LORA_DIO0, INPUT);
}

static void spiDisableForSleep() {
  SPI_LoRa.end();
  NRF_SPIM1->ENABLE    = (SPIM_ENABLE_ENABLE_Disabled << SPIM_ENABLE_ENABLE_Pos);
  NRF_SPIM1->PSEL.SCK  = 0xFFFFFFFF;
  NRF_SPIM1->PSEL.MOSI = 0xFFFFFFFF;
  NRF_SPIM1->PSEL.MISO = 0xFFFFFFFF;

  // Errata 89 workaround for SPIM1
  *(volatile uint32_t *)0x40004FFC = 0;
  *(volatile uint32_t *)0x40004FFC;
  *(volatile uint32_t *)0x40004FFC = 1;

  NRF_P0->OUTSET = (1UL << PIN_LORA_NSS) | (1UL << PIN_ACCEL_CS) | (1UL << PIN_LORA_RST);
  NRF_P0->PIN_CNF[PIN_LORA_NSS] = 0x00000003UL;
  NRF_P0->PIN_CNF[PIN_ACCEL_CS] = 0x00000003UL;
  NRF_P0->PIN_CNF[PIN_LORA_RST] = 0x00000003UL;

  NRF_P0->OUTCLR = (1UL << PIN_LORA_SCK) | (1UL << PIN_LORA_MOSI);
  NRF_P0->PIN_CNF[PIN_LORA_SCK]  = 0x00000003UL;
  NRF_P0->PIN_CNF[PIN_LORA_MOSI] = 0x00000003UL;

  nrf_gpio_cfg_default(PIN_LORA_MISO);
  disarmPinSense(PIN_LORA_DIO0);
  // Note: P0.19 & P0.20 are owned by ds18b20PowerDown() (driven LOW = 0nA)
}

// ==========================================================================
//  SETTINGS PERSISTENCE (LittleFS)
// ==========================================================================
static bool saveSettings() {
  InternalFS.remove(CFG_PATH);
  File f = InternalFS.open(CFG_PATH, FILE_O_WRITE);
  if (!f) return false;
  size_t w = f.write((const uint8_t *)&cfg, sizeof(cfg));
  f.close();
  return w == sizeof(cfg);
}

static bool loadSettings() {
  File f = InternalFS.open(CFG_PATH, FILE_O_READ);
  if (!f) return false;
  Settings s;
  int n = f.read((void *)&s, sizeof(s));
  f.close();
  if (n != (int)sizeof(s) || s.magic != CFG_MAGIC || s.version != kDefaultCfg.version) return false;
  cfg = s;
  return true;
}

static void resetSettings() {
  InternalFS.remove(CFG_PATH);
  cfg = kDefaultCfg;
  saveSettings();
}

static void applyTelemetryMode(uint8_t newMode, bool beepFeedback) {
  if (newMode >= TMODE_COUNT) newMode = TMODE_ALL;
  cfg.telemetryMode = newMode;
  cfg.sensorMask    = presetMaskForMode(newMode);
  if (!(cfg.sensorMask & SENS_MOTION_IRQ)) {
    g_isMoving = false;
    g_stopTimer.stop();
  }
  saveSettings();
  applyActiveWakePeriod();
  SEGGER_RTT_printf(0, "[MODE] Switched to %u (%s) mask=0x%02X\n",
                    (unsigned)cfg.telemetryMode, modeName(cfg.telemetryMode), (unsigned)cfg.sensorMask);
  if (beepFeedback) beepCount(cfg.telemetryMode + 1);
}

// ==========================================================================
//  BATTERY VOLTAGE MEASUREMENT (100k / 220k divider, 100ms RC settle)
// ==========================================================================
static uint16_t sampleBatteryMv() {
  pinMode(PIN_BATDIV_EN, OUTPUT);
  digitalWrite(PIN_BATDIV_EN, HIGH);
  delay(100); // Let 69k || ~220nF RC filter cap charge to 99.9%

  analogReadResolution(12);
  analogReference(AR_INTERNAL);
  analogSampleTime(40);
  analogRead(PIN_BATV_ADC);
  safeDelayMs(2);
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(PIN_BATV_ADC);
  g_lastBattRaw = (uint16_t)(sum / 16);

  digitalWrite(PIN_BATDIV_EN, LOW);
  nrf_gpio_cfg_default(PIN_BATDIV_EN);
  NRF_SAADC->ENABLE = 0;
  nrf_gpio_cfg_default(PIN_BATV_ADC);

  float vadc = (g_lastBattRaw / 4095.0f) * 3.6f;
  float cal = (cfg.battCal >= 0.80f && cfg.battCal <= 1.50f) ? cfg.battCal : BAT_CAL;
  float vbat = vadc * ((BAT_R1_GND + BAT_R2_VBAT) / BAT_R1_GND) * cal;
  return (uint16_t)(vbat * 1000.0f);
}

// ==========================================================================
//  LIS3DH ACCELEROMETER (Snapshot + INT1 Movement & INT2 Shock Wake)
// ==========================================================================
static uint8_t accelReadReg(uint8_t reg) {
  SPI_LoRa.beginTransaction(kAccelSpi);
  digitalWrite(PIN_ACCEL_CS, LOW);
  SPI_LoRa.transfer(0x80 | (reg & 0x3F));
  uint8_t val = SPI_LoRa.transfer(0x00);
  digitalWrite(PIN_ACCEL_CS, HIGH);
  SPI_LoRa.endTransaction();
  return val;
}

static void accelWriteReg(uint8_t reg, uint8_t val) {
  SPI_LoRa.beginTransaction(kAccelSpi);
  digitalWrite(PIN_ACCEL_CS, LOW);
  SPI_LoRa.transfer(reg & 0x3F);
  SPI_LoRa.transfer(val);
  digitalWrite(PIN_ACCEL_CS, HIGH);
  SPI_LoRa.endTransaction();
}

static void accelReadClearIrqSources(uint8_t *int1Src, uint8_t *int2Src) {
  *int1Src = accelReadReg(LIS3DH_REG_INT1_SRC);
  *int2Src = accelReadReg(LIS3DH_REG_INT2_SRC);
}

static void sampleAccelerometer() {
  spiEnable();
  accelWriteReg(LIS3DH_REG_CTRL0, 0x90); // Disconnect internal SDO pull-up (~100uA saved)

  if (accelReadReg(LIS3DH_REG_WHOAMI) != 0x33) {
    g_accelOk = false;
    g_axMg = g_ayMg = g_azMg = 0;
    return;
  }
  g_accelOk = true;

  disarmPinSense(PIN_ACCEL_INT1);
  disarmPinSense(PIN_ACCEL_INT2);
  accelWriteReg(LIS3DH_REG_CTRL3,    0x00);
  accelWriteReg(LIS3DH_REG_CTRL6,    0x00);
  accelWriteReg(LIS3DH_REG_CTRL5,    0x00); // Clear LIR_INT1/LIR_INT2 before changing ODR/HPF!
  accelWriteReg(LIS3DH_REG_INT1_CFG, 0x00);
  accelWriteReg(LIS3DH_REG_INT2_CFG, 0x00);
  (void)accelReadReg(LIS3DH_REG_INT1_SRC);
  (void)accelReadReg(LIS3DH_REG_INT2_SRC);
  accelWriteReg(LIS3DH_REG_CTRL2, 0x00);
  accelWriteReg(LIS3DH_REG_CTRL4, 0x88); // BDU=1, +/-2g, HR 12-bit
  accelWriteReg(LIS3DH_REG_CTRL1, 0x77); // 400Hz HR (7/ODR settle = 17.5ms)
  delay(22);

  uint32_t t0 = millis();
  while (!(accelReadReg(LIS3DH_REG_STATUS) & 0x08) && (millis() - t0) < 15UL) safeDelayMs(1);

  uint8_t r[6];
  SPI_LoRa.beginTransaction(kAccelSpi);
  digitalWrite(PIN_ACCEL_CS, LOW);
  SPI_LoRa.transfer(0xC0 | LIS3DH_REG_OUT_X_L);
  for (int i = 0; i < 6; i++) r[i] = SPI_LoRa.transfer(0x00);
  digitalWrite(PIN_ACCEL_CS, HIGH);
  SPI_LoRa.endTransaction();

  g_axMg = (int16_t)(r[0] | (r[1] << 8)) >> 4;
  g_ayMg = (int16_t)(r[2] | (r[3] << 8)) >> 4;
  g_azMg = (int16_t)(r[4] | (r[5] << 8)) >> 4;

  if (g_havePrevAccel) {
    int32_t d = abs(g_axMg - g_prevAxMg) + abs(g_ayMg - g_prevAyMg) + abs(g_azMg - g_prevAzMg);
    g_motionDetected = d > 150;
  } else {
    g_motionDetected = false;
    g_havePrevAccel = true;
  }
  g_prevAxMg = g_axMg;
  g_prevAyMg = g_ayMg;
  g_prevAzMg = g_azMg;
}

static void accelArmForSleep() {
  spiEnable();
  accelWriteReg(LIS3DH_REG_CTRL0, 0x90);

  bool wantMotionIrq = ((cfg.sensorMask & SENS_MOTION_IRQ) != 0) &&
                       (cfg.int1Ths > 0 || cfg.int2Ths > 0);

  if (!wantMotionIrq) {
    // Pure 500 nA Power-Down (used in MODE_TEMP_ULP & MODE_GPS_ONLY for ~2.6uA net sleep!)
    accelWriteReg(LIS3DH_REG_CTRL3, 0x00);
    accelWriteReg(LIS3DH_REG_CTRL6, 0x00);
    accelWriteReg(LIS3DH_REG_CTRL1, 0x00);
    disarmPinSense(PIN_ACCEL_INT1);
    disarmPinSense(PIN_ACCEL_INT2);
    return;
  }

  if (accelReadReg(LIS3DH_REG_WHOAMI) != 0x33) {
    g_accelOk = false;
    disarmPinSense(PIN_ACCEL_INT1);
    disarmPinSense(PIN_ACCEL_INT2);
    return;
  }
  g_accelOk = true;

  // 25 Hz Low-Power (~4 uA), +/-4g (32 mg/LSB), HPF removes gravity in any orientation
  // Per ST LIS3DH datasheet §3.2.1 & AN3308 §4.3:
  //   1. Switching 400Hz +/-2g HR -> 25Hz +/-4g LP takes 7/ODR = 280ms to settle!
  //   2. Disable INT1/INT2, switch to 25Hz LP, wait 300ms so the ADC & HPF settle completely.
  //   3. Read REFERENCE (0x26) to zero the HPF against the settled 25Hz LP gravity vector.
  //   4. Wait 80ms (2 full 25Hz samples), THEN enable INT1/INT2 & clear latches.
  accelWriteReg(LIS3DH_REG_CTRL3,    0x00);
  accelWriteReg(LIS3DH_REG_CTRL6,    0x00);
  accelWriteReg(LIS3DH_REG_CTRL5,    0x00); // Non-latched: nRF52 GPIOTE PORT latches edges in HW!
  accelWriteReg(LIS3DH_REG_INT1_CFG, 0x00);
  accelWriteReg(LIS3DH_REG_INT2_CFG, 0x00);
  accelWriteReg(LIS3DH_REG_CTRL1,    0x3F);
  accelWriteReg(LIS3DH_REG_CTRL2,    0x03); // HPM=00 (reset by REFERENCE), HP_IA1=1, HP_IA2=1
  accelWriteReg(LIS3DH_REG_CTRL4,    0x10); // +/-4g

  vTaskDelay(pdMS_TO_TICKS(300));           // Full 7/ODR (280ms) mode-switch turn-on settle!
  (void)accelReadReg(LIS3DH_REG_REFERENCE); // Latch settled 25Hz LP gravity vector!
  vTaskDelay(pdMS_TO_TICKS(80));            // 2 full ODR samples with HPF = 0.00g

  if (cfg.int1Ths > 0) {
    accelWriteReg(LIS3DH_REG_INT1_THS, cfg.int1Ths > 127 ? 127 : cfg.int1Ths);
    accelWriteReg(LIS3DH_REG_INT1_DUR, 3);  // 3/25Hz = 120ms sustained motion
    accelWriteReg(LIS3DH_REG_INT1_CFG, 0x2A);
    accelWriteReg(LIS3DH_REG_CTRL3,    0x40);
  }

  if (cfg.int2Ths > 0) {
    accelWriteReg(LIS3DH_REG_INT2_THS, cfg.int2Ths > 127 ? 127 : cfg.int2Ths);
    accelWriteReg(LIS3DH_REG_INT2_DUR, 0);
    accelWriteReg(LIS3DH_REG_INT2_CFG, 0x2A);
    accelWriteReg(LIS3DH_REG_CTRL6,    0x20);
  }

  // Clear any startup status and log INT1/INT2 pin levels before arming GPIOTE
  uint8_t s1 = accelReadReg(LIS3DH_REG_INT1_SRC);
  uint8_t s2 = accelReadReg(LIS3DH_REG_INT2_SRC);
  NRF_P0->PIN_CNF[PIN_ACCEL_INT1] = 0x00000000UL;
  NRF_P0->PIN_CNF[PIN_ACCEL_INT2] = 0x00000000UL;
  SEGGER_RTT_printf(0, "[ACCEL ARM] s1=0x%02X s2=0x%02X P7=%d P8=%d\n",
                    s1, s2,
                    (int)((NRF_P0->IN >> PIN_ACCEL_INT1) & 1U),
                    (int)((NRF_P0->IN >> PIN_ACCEL_INT2) & 1U));

  g_irqMotion = false;
  g_irqShock  = false;
  if (cfg.int1Ths > 0) armPinSenseHigh(PIN_ACCEL_INT1); else disarmPinSense(PIN_ACCEL_INT1);
  if (cfg.int2Ths > 0) armPinSenseHigh(PIN_ACCEL_INT2); else disarmPinSense(PIN_ACCEL_INT2);
}

// ==========================================================================
//  DIE TEMPERATURE (0.1 C)
// ==========================================================================
static int16_t sampleTemperatureDeciC() {
  int32_t raw = 0;
  if (sd_temp_get(&raw) == NRF_SUCCESS) {
    return (int16_t)(((raw * 10) / 4) + cfg.dieTempOffDeciC);
  }
  return 250;
}

// ==========================================================================
//  MTK GNSS ACQUISITION (PMTK353 Multi-Constellation + GGA + Checksum)
// ==========================================================================
static int hexNib(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

static bool verifyNmeaChecksum(const char *line) {
  if (line[0] != '$') return false;
  const char *star = strchr(line, '*');
  if (!star || !star[1] || !star[2]) return false;
  int hi = hexNib(star[1]), lo = hexNib(star[2]);
  if (hi < 0 || lo < 0) return false;
  uint8_t calc = 0;
  for (const char *p = line + 1; p < star; p++) calc ^= (uint8_t)(*p);
  return calc == (uint8_t)((hi << 4) | lo);
}

static double nmeaCoordToDeg(const char *fld, char hemi) {
  double raw = atof(fld);
  int deg = (int)(raw / 100.0);
  double val = (double)deg + (raw - deg * 100.0) / 60.0;
  if (hemi == 'S' || hemi == 'W') val = -val;
  return val;
}

static bool parseNmeaSentence(char *line) {
  if (!verifyNmeaChecksum(line)) return false;
  char *star = strchr(line, '*');
  if (star) *star = '\0';

  if (strncmp(line + 3, "GGA,", 4) == 0) {
    char *f[15]; int nf = 0;
    f[nf++] = line;
    for (char *p = line; *p && nf < 15; p++) if (*p == ',') { *p = 0; f[nf++] = p + 1; }
    if (nf < 10) return false;
    g_gpsSats = (uint8_t)atoi(f[7]);
    int fixQ = f[6][0] - '0';
    if (fixQ >= 1 && fixQ <= 8 && f[2][0] && f[4][0]) {
      g_fixLat = nmeaCoordToDeg(f[2], f[3][0]);
      g_fixLon = nmeaCoordToDeg(f[4], f[5][0]);
      g_fixAlt = atof(f[9]);
      g_gpsEverFixed = true;
      return true;
    }
    return false;
  }

  if (strncmp(line + 3, "RMC,", 4) == 0) {
    char *f[13]; int nf = 0;
    f[nf++] = line;
    for (char *p = line; *p && nf < 13; p++) if (*p == ',') { *p = 0; f[nf++] = p + 1; }
    if (nf >= 7 && f[2][0] == 'A' && f[3][0] && f[5][0]) {
      g_fixLat = nmeaCoordToDeg(f[3], f[4][0]);
      g_fixLon = nmeaCoordToDeg(f[5], f[6][0]);
      g_gpsEverFixed = true;
      return true;
    }
  }
  return false;
}

static void acquireGpsBounded(bool runGps) {
  g_gpsFixThisCycle = false;
  g_gpsSats = 0;
  if (!runGps || cfg.gpsTimeoutSec == 0 || !(cfg.sensorMask & SENS_GPS)) {
    gpsPowerDown();
    return;
  }

  SEGGER_RTT_printf(0, "[GPS] Rail ON (P0.06=HIGH), timeout=%us...\n", cfg.gpsTimeoutSec);
  gpsPowerUp();

  vTaskDelay(pdMS_TO_TICKS(250));
  gpsUartWrite("$PMTK353,1,1,1,1,0*2B\r\n");
  vTaskDelay(pdMS_TO_TICKS(50));
  gpsUartWrite("$PMTK314,0,0,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0*29\r\n");

  uint32_t startMs = millis();
  uint32_t timeoutMs = (uint32_t)cfg.gpsTimeoutSec * 1000UL;
  uint32_t bytesRx = 0;
  bool sentPmtkOnBoot = false;
  static char line[112];
  uint8_t len = 0;

  // Keep button wake armed during GPS search so user can interrupt immediately!
  armButtonWake();

  // Pure interrupt-driven NMEA receive loop: CPU sleeps on g_gpsSem between 1Hz sentences!
  while (true) {
    wdtFeed();
    if (g_irqButton) {
      SEGGER_RTT_printf(0, "[GPS] Interrupted by button press!\n");
      break;
    }

    // Drain any bytes buffered by UARTE0_UART0_IRQHandler
    while (g_gpsTail != g_gpsHead) {
      char c = (char)g_gpsRing[g_gpsTail];
      g_gpsTail = (uint16_t)((g_gpsTail + 1U) & 0xFFU);
      bytesRx++;
      if (c == '\n' || c == '\r') {
        if (len > 6) {
          line[len] = 0;
          if (!sentPmtkOnBoot && strstr(line, "PMTK011")) {
            sentPmtkOnBoot = true;
            gpsUartWrite("$PMTK353,1,1,1,1,0*2B\r\n");
            gpsUartWrite("$PMTK314,0,0,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0*29\r\n");
          } else if (parseNmeaSentence(line)) {
            g_gpsFixThisCycle = true;
            break;
          }
        }
        len = 0;
      } else if (len < sizeof(line) - 1) {
        line[len++] = c;
      }
    }

    if (g_gpsFixThisCycle) break;
    uint32_t elapsed = millis() - startMs;
    if (elapsed >= timeoutMs) break;
    if (bytesRx == 0 && elapsed >= 3000UL) break;

    uint32_t rem = timeoutMs - elapsed;
    if (bytesRx == 0 && (3000UL - elapsed) < rem) rem = 3000UL - elapsed;
    uint32_t waitMs = rem > 1000UL ? 1000UL : (rem < 50UL ? 50UL : rem);
    if (g_gpsSem) xSemaphoreTake(g_gpsSem, pdMS_TO_TICKS(waitMs));
  }

  gpsPowerDown();
  SEGGER_RTT_printf(0, "[GPS] OFF. dur=%lums rx=%lu fix=%d sats=%u\n",
                    (unsigned long)(millis() - startMs), (unsigned long)bytesRx,
                    (int)g_gpsFixThisCycle, (unsigned)g_gpsSats);
}

// ==========================================================================
//  OPTIONAL PASSIVE BLE SCANNER & BLE BEACON
// ==========================================================================
static void onBleScanReport(ble_gap_evt_adv_report_t *report) {
  if (!report) return;
  if (report->rssi > g_bleBestRssi) g_bleBestRssi = report->rssi;
  for (uint8_t i = 0; i < g_bleScanCount && i < 16; i++) {
    if (memcmp(g_bleSeenAddrs[i], report->peer_addr.addr, 6) == 0) {
      Bluefruit.Scanner.resume();
      return;
    }
  }
  if (g_bleScanCount < 16) {
    memcpy(g_bleSeenAddrs[g_bleScanCount], report->peer_addr.addr, 6);
    g_bleScanCount++;
  }
  Bluefruit.Scanner.resume();
}

static void runBlePassiveScan() {
  g_bleScanCount = 0;
  g_bleBestRssi  = -127;
  if (!(cfg.sensorMask & SENS_BLE_SCAN) || cfg.bleScanSec == 0) return;

  uint8_t durSec = cfg.bleScanSec > 10 ? 10 : cfg.bleScanSec;
  Bluefruit.Scanner.setRxCallback(onBleScanReport);
  Bluefruit.Scanner.useActiveScan(false);
  Bluefruit.Scanner.setInterval(160, 80);
  Bluefruit.Scanner.start(0);
  wdtFeed();
  vTaskDelay(pdMS_TO_TICKS((uint32_t)durSec * 1000UL));
  Bluefruit.Scanner.stop();
}

#pragma pack(push, 1)
struct BleBeaconPayload {
  uint16_t companyId;
  uint8_t  magic[2];
  uint32_t macId;
  uint16_t battMv;
  int16_t  tempDeciC;
  int16_t  axMg;
  int16_t  ayMg;
  int16_t  azMg;
  uint8_t  stateMask;
  uint8_t  seqNum;
};
#pragma pack(pop)

static void updateBleBeacon() {
  if (!cfg.bleBeaconEnabled) {
    Bluefruit.Advertising.stop();
    return;
  }

  BleBeaconPayload bp;
  bp.companyId = 0xFFFF;
  bp.magic[0]  = PACKET_MAGIC_HI;
  bp.magic[1]  = PACKET_MAGIC_LO;
  bp.macId     = __builtin_bswap32(g_macId32);
  bp.battMv    = g_lastBattMv;
  bp.tempDeciC = (g_dsCount > 0) ? g_dsTempDeciC[0] : g_dieTempDeciC;
  bp.axMg      = g_axMg;
  bp.ayMg      = g_ayMg;
  bp.azMg      = g_azMg;
  bp.stateMask = g_stateMask;
  bp.seqNum    = g_seqNum;

  Bluefruit.Advertising.stop();
  Bluefruit.Advertising.clearData();
  Bluefruit.ScanResponse.clearData();
  Bluefruit.setTxPower(-4);
  Bluefruit.Advertising.restartOnDisconnect(false);
  Bluefruit.Advertising.setType(BLE_GAP_ADV_TYPE_NONCONNECTABLE_NONSCANNABLE_UNDIRECTED);
  uint16_t units = (uint16_t)(((uint32_t)cfg.bleBeaconIntMs * 16UL) / 10UL);
  if (units < 160) units = 160;
  Bluefruit.Advertising.setInterval(units, units);
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addManufacturerData(&bp, sizeof(bp));
  Bluefruit.Advertising.start(0);
}

// ==========================================================================
//  DYNAMIC CAYENNE LPP PACKET BUILDER (Omits Disabled Channels for ULP!)
// ==========================================================================
//   [0..5]   : 0xCA 0xFE + 4-byte MAC ID
//   Ch 1     : Battery Voltage (0x02)           [if SENS_BATT]
//   Ch 2     : Accelerometer X/Y/Z (0x71)       [if SENS_ACCEL]
//   Ch 3     : Primary Temp (0x67: DS18B20 #1 or Die Temp) [if SENS_TEMP]
//   Ch 4     : GPS Lat/Lon/Alt (0x88)           [if SENS_GPS]
//   Ch 5     : State Bitmask (0x00)             [always]
//   Ch 6     : Sequence Counter (0x00)          [always]
//   Ch 7     : Remote Output ON/OFF (0x01)      [always]
//   Ch 8     : Event / Wake Bitmask (0x00)      [always]
//   Ch 9     : Active Telemetry Mode (0x00)     [always: 0=ALL,1=GPS,2=TEMP_ULP,3=SENS_ULP]
//   Ch 10    : nRF52 Die Temp (0x67)            [if SENS_TEMP & DS18B20 present]
//   Ch 11..13: Extra DS18B20 #2..#4 (0x67)      [if SENS_TEMP & g_dsCount > 1]
//   Ch 14..15: BLE Scan Count + Best RSSI       [if SENS_BLE_SCAN & bleScanSec > 0]
static size_t buildLoraCayennePacket(uint8_t *out, size_t maxLen) {
  if (maxLen < 80) return 0;
  size_t n = 0;

  uint32_t nid = activeNodeId();
  out[n++] = (uint8_t)((cfg.nodeMagic >> 8) & 0xFF);
  out[n++] = (uint8_t)(cfg.nodeMagic & 0xFF);
  out[n++] = (uint8_t)((nid >> 24) & 0xFF);
  out[n++] = (uint8_t)((nid >> 16) & 0xFF);
  out[n++] = (uint8_t)((nid >> 8)  & 0xFF);
  out[n++] = (uint8_t)(nid & 0xFF);

  if (cfg.sensorMask & SENS_BATT) {
    int16_t battCentiV = (int16_t)((g_lastBattMv + 5) / 10);
    out[n++] = 0x01; out[n++] = LPP_ANALOG_INPUT;
    out[n++] = (uint8_t)((battCentiV >> 8) & 0xFF);
    out[n++] = (uint8_t)(battCentiV & 0xFF);
  }

  if (cfg.sensorMask & SENS_ACCEL) {
    out[n++] = 0x02; out[n++] = LPP_ACCELEROMETER;
    out[n++] = (uint8_t)((g_axMg >> 8) & 0xFF); out[n++] = (uint8_t)(g_axMg & 0xFF);
    out[n++] = (uint8_t)((g_ayMg >> 8) & 0xFF); out[n++] = (uint8_t)(g_ayMg & 0xFF);
    out[n++] = (uint8_t)((g_azMg >> 8) & 0xFF); out[n++] = (uint8_t)(g_azMg & 0xFF);
  }

  if (cfg.sensorMask & SENS_TEMP) {
    int16_t primaryTemp = (g_dsCount > 0) ? g_dsTempDeciC[0] : g_dieTempDeciC;
    out[n++] = 0x03; out[n++] = LPP_TEMPERATURE;
    out[n++] = (uint8_t)((primaryTemp >> 8) & 0xFF);
    out[n++] = (uint8_t)(primaryTemp & 0xFF);
  }

  if (cfg.sensorMask & SENS_GPS) {
    int32_t lat24 = (int32_t)round(g_fixLat * 10000.0);
    int32_t lon24 = (int32_t)round(g_fixLon * 10000.0);
    int32_t alt24 = (int32_t)round(g_fixAlt * 100.0);
    out[n++] = 0x04; out[n++] = LPP_GPS;
    out[n++] = (uint8_t)((lat24 >> 16) & 0xFF); out[n++] = (uint8_t)((lat24 >> 8) & 0xFF); out[n++] = (uint8_t)(lat24 & 0xFF);
    out[n++] = (uint8_t)((lon24 >> 16) & 0xFF); out[n++] = (uint8_t)((lon24 >> 8) & 0xFF); out[n++] = (uint8_t)(lon24 & 0xFF);
    out[n++] = (uint8_t)((alt24 >> 16) & 0xFF); out[n++] = (uint8_t)((alt24 >> 8) & 0xFF); out[n++] = (uint8_t)(alt24 & 0xFF);
  }

  out[n++] = 0x05; out[n++] = LPP_DIGITAL_INPUT;  out[n++] = g_stateMask;
  out[n++] = 0x06; out[n++] = LPP_DIGITAL_INPUT;  out[n++] = g_seqNum;
  out[n++] = 0x07; out[n++] = LPP_DIGITAL_OUTPUT; out[n++] = g_outputOn ? 1 : 0;
  out[n++] = 0x08; out[n++] = LPP_DIGITAL_INPUT;  out[n++] = g_eventMask;
  out[n++] = 0x09; out[n++] = LPP_DIGITAL_INPUT;  out[n++] = cfg.telemetryMode;

  // If external DS18B20 probe(s) present, also report die temp (Ch 10) & extra probes (Ch 11..13)
  if ((cfg.sensorMask & SENS_TEMP) && g_dsCount > 0) {
    out[n++] = 0x0A; out[n++] = LPP_TEMPERATURE;
    out[n++] = (uint8_t)((g_dieTempDeciC >> 8) & 0xFF);
    out[n++] = (uint8_t)(g_dieTempDeciC & 0xFF);
    for (uint8_t i = 1; i < g_dsCount && i < DS18B20_MAX_PROBES; i++) {
      out[n++] = (uint8_t)(0x0A + i); // Ch 11, 12, 13
      out[n++] = LPP_TEMPERATURE;
      out[n++] = (uint8_t)((g_dsTempDeciC[i] >> 8) & 0xFF);
      out[n++] = (uint8_t)(g_dsTempDeciC[i] & 0xFF);
    }
  }

  if ((cfg.sensorMask & SENS_BLE_SCAN) && cfg.bleScanSec > 0) {
    out[n++] = 0x0E; out[n++] = LPP_DIGITAL_INPUT; out[n++] = g_bleScanCount;
    int16_t rssiLpp = (int16_t)g_bleBestRssi * 100;
    out[n++] = 0x0F; out[n++] = LPP_ANALOG_INPUT;
    out[n++] = (uint8_t)((rssiLpp >> 8) & 0xFF);
    out[n++] = (uint8_t)(rssiLpp & 0xFF);
  }

  return n;
}

// ==========================================================================
//  SX1276 LORA RADIO HELPERS (DIO0 INTERRUPT-DRIVEN TX & RX)
// ==========================================================================
static uint8_t loraReadReg(uint8_t reg) {
  digitalWrite(PIN_LORA_NSS, LOW);
  SPI_LoRa.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
  SPI_LoRa.transfer(reg & 0x7F);
  uint8_t val = SPI_LoRa.transfer(0x00);
  SPI_LoRa.endTransaction();
  digitalWrite(PIN_LORA_NSS, HIGH);
  return val;
}

static void loraWriteReg(uint8_t reg, uint8_t val) {
  digitalWrite(PIN_LORA_NSS, LOW);
  SPI_LoRa.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
  SPI_LoRa.transfer(reg | 0x80);
  SPI_LoRa.transfer(val);
  SPI_LoRa.endTransaction();
  digitalWrite(PIN_LORA_NSS, HIGH);
}

static void applyLoraParams() {
  LoRa.sleep(); safeDelayMs(2);
  LoRa.sleep(); safeDelayMs(2);
  LoRa.idle();
  LoRa.setGain(0);
  LoRa.setSpreadingFactor(cfg.sf);
  LoRa.setSignalBandwidth(cfg.bw);
  LoRa.setCodingRate4(cfg.cr);
  LoRa.setSyncWord(cfg.syncWord);
  LoRa.setTxPower(cfg.txPowerDbm);
  LoRa.setPreambleLength(8);
  LoRa.enableCrc();
}

static uint32_t loraTransmitBlockingSafe(const uint8_t *buf, size_t len, uint32_t freqHz, uint32_t timeoutMs = 5000UL) {
  LoRa.idle();
  LoRa.disableInvertIQ();
  LoRa.setFrequency((long)freqHz);
  loraWriteReg(0x40, 0x40); // DIO0 -> TxDone
  loraWriteReg(0x12, 0xFF);

  LoRa.beginPacket();
  LoRa.write(buf, len);

  if (g_dio0Sem) xSemaphoreTake(g_dio0Sem, 0);
  armPinSenseHigh(PIN_LORA_DIO0);

  uint32_t t0 = millis();
  LoRa.endPacket(true);

  bool done = g_dio0Sem ? (xSemaphoreTake(g_dio0Sem, pdMS_TO_TICKS(timeoutMs)) == pdTRUE) : false;
  if (!done) {
    uint32_t ws = millis();
    while (!(loraReadReg(0x12) & 0x08) && (millis() - ws) < 50UL) safeDelayMs(2);
  }
  disarmPinSense(PIN_LORA_DIO0);
  loraWriteReg(0x12, 0x08);
  return millis() - t0;
}

static void loraSleepVerified() {
  spiEnable();
  loraWriteReg(0x01, 0x81); delayMicroseconds(500);
  loraWriteReg(0x01, 0x80); delayMicroseconds(500);
  uint8_t op = loraReadReg(0x01);
  if ((op & 0x07) != 0x00) {
    loraWriteReg(0x01, 0x81); safeDelayMs(2);
    loraWriteReg(0x01, 0x80); safeDelayMs(2);
    op = loraReadReg(0x01);
  }
  SEGGER_RTT_printf(0, "[LORA SLEEP] OpMode=0x%02X (%s)\n", op, (op & 0x07) == 0 ? "SLEEP ok" : "STUCK!");
}

static void rttHexDump(const char *tag, const uint8_t *p, size_t n) {
  char line[3 * 16 + 1];
  for (size_t off = 0; off < n; off += 16) {
    size_t k = 0;
    for (size_t i = off; i < n && i < off + 16; i++) k += snprintf(line + k, sizeof(line) - k, "%02X ", p[i]);
    line[k] = 0;
    SEGGER_RTT_printf(0, "%s %03u: %s\n", tag, (unsigned)off, line);
  }
}

// ==========================================================================
//  DOWNLINK COMMAND ENGINE (Binary 0x01..0x11 + ASCII-Hex + ASCII CSV)
// ==========================================================================
//  Binary opcodes:
//    01 vv     output OFF/ON
//    02 hh ll  stationary/interval TX period in seconds (uint16 BE, min 10s)
//    03        beep buzzer
//    04        trigger immediate telemetry uplink
//    05 vv     BLE beacon OFF/ON
//    06 vv     GPS timeout in seconds (0 = off)
//    07 vv     RX invert IQ OFF/ON
//    08 vv     LoRa SF (7..12)
//    09 vv     LoRa TX power dBm (2..20)
//    0A vv     LIS3DH INT1 movement threshold (0=off, 1..127 @ 32mg)
//    0B vv     LIS3DH INT2 shock threshold    (0=off, 1..127 @ 32mg)
//    0C hh ll  moving TX interval in seconds  (uint16 BE; 0=off, >=10s)
//    0D vv     passive BLE scan duration in seconds (0=off, 1..10s)
//    0E vv     motion-only GPS (0=every cycle, 1=boot/move/stop/trigger)
//    0F        factory defaults reset
//    10 vv     telemetry mode (0=ALL, 1=GPS_ONLY, 2=TEMP_ULP, 3=SENSORS_ULP)
//    11 vv     custom sensorMask bitmask (0x01..0x3F)
static bool idMatchesHex(const char *a, const char *b) {
  while (*a && *b) {
    if (toupper((unsigned char)*a) != toupper((unsigned char)*b)) return false;
    a++; b++;
  }
  return *a == *b;
}

static void handleDownlinkCommand(char *buf) {
  char idHex8[10], idHex6[8], actHex8[10];
  snprintf(idHex8, sizeof(idHex8), "%08lX", (unsigned long)g_macId32);
  snprintf(idHex6, sizeof(idHex6), "%06lX", (unsigned long)(g_macId32 & 0x00FFFFFFUL));
  snprintf(actHex8, sizeof(actHex8), "%08lX", (unsigned long)activeNodeId());

  char *id  = strtok(buf, ",");
  char *com = strtok(nullptr, ",");
  char *val = strtok(nullptr, ",");
  if (!id || !com) return;
  if (!idMatchesHex(id, actHex8) && !idMatchesHex(id, idHex8) && !idMatchesHex(id, idHex6)) return;

  if (!strcmp(com, "mode") && val) {
    applyTelemetryMode((uint8_t)atoi(val), true);
    snprintf(g_pendingReply, sizeof(g_pendingReply), "OK mode=%u(%s)", cfg.telemetryMode, modeName(cfg.telemetryMode));
    g_hasPendingReply = true;
  } else if (!strcmp(com, "mask") && val) {
    cfg.sensorMask = (uint8_t)strtoul(val, nullptr, 0);
    saveSettings();
    applyActiveWakePeriod();
    snprintf(g_pendingReply, sizeof(g_pendingReply), "OK mask=0x%02X", cfg.sensorMask);
    g_hasPendingReply = true;
  } else if (!strcmp(com, "tx") && val) {
    uint32_t ms = (uint32_t)strtoul(val, nullptr, 10);
    if (ms < 10000UL) ms = 10000UL;
    cfg.txIntervalMs = ms; saveSettings(); applyActiveWakePeriod();
    snprintf(g_pendingReply, sizeof(g_pendingReply), "OK tx=%lu", (unsigned long)cfg.txIntervalMs);
    g_hasPendingReply = true;
  } else if (!strcmp(com, "mov") && val) {
    uint32_t ms = (uint32_t)strtoul(val, nullptr, 10);
    if (ms > 0 && ms < 10000UL) ms = 10000UL;
    cfg.movingIntervalMs = ms; saveSettings(); applyActiveWakePeriod();
    snprintf(g_pendingReply, sizeof(g_pendingReply), "OK mov=%lu", (unsigned long)cfg.movingIntervalMs);
    g_hasPendingReply = true;
  } else if (!strcmp(com, "gt") && val) {
    cfg.gpsTimeoutSec = (uint16_t)constrain(atoi(val), 0, 180); saveSettings();
    snprintf(g_pendingReply, sizeof(g_pendingReply), "OK gt=%u", cfg.gpsTimeoutSec);
    g_hasPendingReply = true;
  } else if (!strcmp(com, "gpsm") && val) {
    cfg.gpsMotionOnly = (atoi(val) != 0); saveSettings();
    snprintf(g_pendingReply, sizeof(g_pendingReply), "OK gpsm=%d", (int)cfg.gpsMotionOnly);
    g_hasPendingReply = true;
  } else if (!strcmp(com, "sf") && val) {
    cfg.sf = (uint8_t)constrain(atoi(val), 7, 12); saveSettings();
    snprintf(g_pendingReply, sizeof(g_pendingReply), "OK sf=%u", cfg.sf);
    g_hasPendingReply = true;
  } else if (!strcmp(com, "pow") && val) {
    cfg.txPowerDbm = (int8_t)constrain(atoi(val), 2, 20); saveSettings();
    snprintf(g_pendingReply, sizeof(g_pendingReply), "OK pow=%d", cfg.txPowerDbm);
    g_hasPendingReply = true;
  } else if (!strcmp(com, "int1") && val) {
    cfg.int1Ths = (uint8_t)constrain(atoi(val), 0, 127); saveSettings();
    snprintf(g_pendingReply, sizeof(g_pendingReply), "OK int1=%u", cfg.int1Ths);
    g_hasPendingReply = true;
  } else if (!strcmp(com, "int2") && val) {
    cfg.int2Ths = (uint8_t)constrain(atoi(val), 0, 127); saveSettings();
    snprintf(g_pendingReply, sizeof(g_pendingReply), "OK int2=%u", cfg.int2Ths);
    g_hasPendingReply = true;
  } else if (!strcmp(com, "scan") && val) {
    cfg.bleScanSec = (uint8_t)constrain(atoi(val), 0, 10);
    if (cfg.bleScanSec > 0) cfg.sensorMask |= SENS_BLE_SCAN;
    else                    cfg.sensorMask &= ~SENS_BLE_SCAN;
    saveSettings();
    snprintf(g_pendingReply, sizeof(g_pendingReply), "OK scan=%u", cfg.bleScanSec);
    g_hasPendingReply = true;
  } else if (!strcmp(com, "beacon") && val) {
    cfg.bleBeaconEnabled = (atoi(val) != 0); saveSettings(); updateBleBeacon();
    snprintf(g_pendingReply, sizeof(g_pendingReply), "OK beacon=%d", (int)cfg.bleBeaconEnabled);
    g_hasPendingReply = true;
  } else if (!strcmp(com, "trig")) {
    g_triggerAfterRx = true;
    snprintf(g_pendingReply, sizeof(g_pendingReply), "OK trig");
    g_hasPendingReply = true;
  } else if (!strcmp(com, "b")) {
    tone(PIN_BUZZER, 2700, 100); delay(110); buzzerPowerDown();
    snprintf(g_pendingReply, sizeof(g_pendingReply), "OK beep");
    g_hasPendingReply = true;
  } else if (!strcmp(com, "z")) {
    resetSettings(); applyActiveWakePeriod();
    snprintf(g_pendingReply, sizeof(g_pendingReply), "OK reset");
    g_hasPendingReply = true;
  }
}

static void execDownlinkData(const uint8_t *d, size_t n) {
  if (n == 0) return;
  bool dirty = false;
  size_t i = 0;
  while (i < n) {
    uint8_t op = d[i++];
    switch (op) {
      case 0x01:
        if (i >= n) { i = n; break; }
        g_outputOn = (d[i++] != 0);
        beepPattern(g_outputOn);
        break;
      case 0x02: {
        if (i + 1 >= n) { i = n; break; }
        uint16_t sec = ((uint16_t)d[i] << 8) | d[i + 1]; i += 2;
        if (sec >= 10) {
          cfg.txIntervalMs = (uint32_t)sec * 1000UL; dirty = true; applyActiveWakePeriod();
        }
        break;
      }
      case 0x03:
        tone(PIN_BUZZER, 2700, 150); vTaskDelay(pdMS_TO_TICKS(170)); buzzerPowerDown();
        break;
      case 0x04:
        g_triggerAfterRx = true;
        break;
      case 0x05:
        if (i >= n) { i = n; break; }
        cfg.bleBeaconEnabled = (d[i++] != 0); dirty = true; updateBleBeacon();
        break;
      case 0x06: {
        if (i >= n) { i = n; break; }
        uint8_t v = d[i++];
        if (v == 0 || (v >= 5 && v <= 180)) { cfg.gpsTimeoutSec = v; dirty = true; }
        break;
      }
      case 0x07:
        if (i >= n) { i = n; break; }
        cfg.rxInvertIq = (d[i++] != 0); dirty = true;
        break;
      case 0x08: {
        if (i >= n) { i = n; break; }
        uint8_t v = d[i++];
        if (v >= 7 && v <= 12) { cfg.sf = v; dirty = true; }
        break;
      }
      case 0x09: {
        if (i >= n) { i = n; break; }
        uint8_t v = d[i++];
        if (v >= 2 && v <= 20) { cfg.txPowerDbm = (int8_t)v; dirty = true; }
        break;
      }
      case 0x0A: {
        if (i >= n) { i = n; break; }
        uint8_t v = d[i++];
        if (v <= 127) { cfg.int1Ths = v; dirty = true; }
        break;
      }
      case 0x0B: {
        if (i >= n) { i = n; break; }
        uint8_t v = d[i++];
        if (v <= 127) { cfg.int2Ths = v; dirty = true; }
        break;
      }
      case 0x0C: {
        if (i + 1 >= n) { i = n; break; }
        uint16_t sec = ((uint16_t)d[i] << 8) | d[i + 1]; i += 2;
        if (sec == 0 || (sec >= 10 && sec <= 3600)) {
          cfg.movingIntervalMs = (uint32_t)sec * 1000UL; dirty = true; applyActiveWakePeriod();
        }
        break;
      }
      case 0x0D: {
        if (i >= n) { i = n; break; }
        uint8_t v = d[i++];
        if (v <= 10) {
          cfg.bleScanSec = v;
          if (cfg.bleScanSec > 0) cfg.sensorMask |= SENS_BLE_SCAN;
          else                    cfg.sensorMask &= ~SENS_BLE_SCAN;
          dirty = true;
        }
        break;
      }
      case 0x0E:
        if (i >= n) { i = n; break; }
        cfg.gpsMotionOnly = (d[i++] != 0); dirty = true;
        break;
      case 0x0F:
        resetSettings(); refreshDeviceName(); applyActiveWakePeriod(); updateBleBeacon(); dirty = false;
        break;
      case 0x10: {
        if (i >= n) { i = n; break; }
        uint8_t m = d[i++];
        if (m < TMODE_COUNT) { applyTelemetryMode(m, true); dirty = false; }
        break;
      }
      case 0x11: {
        if (i >= n) { i = n; break; }
        uint8_t m = d[i++];
        if (m >= 0x01 && m <= 0x3F) { cfg.sensorMask = m; dirty = true; applyActiveWakePeriod(); }
        break;
      }
      case 0x12: {
        if (i >= n) { i = n; break; }
        uint8_t pIdx = d[i++];
        if (pIdx < CHPLAN_COUNT) { cfg.txChPlan = pIdx; g_hopIndex = 0; dirty = true; }
        break;
      }
      default:
        i = n;
        break;
    }
  }
  if (dirty) saveSettings();
}

static void sendAck(uint32_t freq, uint8_t ctrlSeq) {
  uint8_t a[13]; size_t n = 0;
  uint32_t nid = activeNodeId();
  a[n++] = (uint8_t)((cfg.nodeMagic >> 8) & 0xFF); a[n++] = (uint8_t)(cfg.nodeMagic & 0xFF);
  a[n++] = (uint8_t)(nid >> 24); a[n++] = (uint8_t)(nid >> 16);
  a[n++] = (uint8_t)(nid >> 8);  a[n++] = (uint8_t)nid;
  a[n++] = 0x07; a[n++] = LPP_DIGITAL_OUTPUT; a[n++] = g_outputOn ? 1 : 0;
  a[n++] = 0x08; a[n++] = LPP_DIGITAL_INPUT;  a[n++] = ctrlSeq & 0x0F;
  loraTransmitBlockingSafe(a, n, freq, 5000UL);
}

static bool processDownlink(uint8_t *p, size_t n, uint32_t txFreq, int depth = 0) {
  bool printable = n > 0;
  for (size_t i = 0; i < n; i++) if (p[i] < 0x20 || p[i] > 0x7E) { printable = false; break; }
  if (printable && depth == 0) {
    bool allHex = (n % 2 == 0) && n >= 2;
    for (size_t i = 0; i < n && allHex; i++) if (hexNib((char)p[i]) < 0) allHex = false;
    if (allHex) {
      static uint8_t bin[128]; size_t bn = n / 2;
      for (size_t i = 0; i < bn; i++) bin[i] = (uint8_t)((hexNib(p[2 * i]) << 4) | hexNib(p[2 * i + 1]));
      return processDownlink(bin, bn, txFreq, 1);
    }
    if (memchr(p, ',', n)) {
      static char buf[129]; size_t cn = n < 128 ? n : 128;
      memcpy(buf, p, cn); buf[cn] = 0;
      handleDownlinkCommand(buf);
      if (g_hasPendingReply) {
        g_hasPendingReply = false;
        loraTransmitBlockingSafe((const uint8_t *)g_pendingReply, strlen(g_pendingReply), txFreq, 5000UL);
        return true;
      }
      return false;
    }
  }

  if (n < 6) return false;
  uint16_t nodeId = ((uint16_t)p[0] << 8) | p[1];
  uint32_t serial = ((uint32_t)p[2] << 24) | ((uint32_t)p[3] << 16) | ((uint32_t)p[4] << 8) | p[5];
  bool nodeOk   = (nodeId == cfg.nodeMagic) || nodeId == 0xFFFF;
  bool serialOk = (serial == activeNodeId()) || (serial == g_macId32) || serial == 0xFFFFFFFFUL;
  if (!nodeOk || !serialOk) return false;

  const uint8_t *d = p + 6; size_t dn = n - 6;
  bool confirm = false; uint8_t seq = 0;
  if (dn >= 1 && (d[0] & 0x80)) {
    confirm = (d[0] & 0x10) != 0;
    seq     = d[0] & 0x0F;
    d++; dn--;
  }
  execDownlinkData(d, dn);
  if (confirm) sendAck(txFreq, seq);
  return true;
}

// ==========================================================================
//  MAIN TELEMETRY + CLASS-A CYCLE
// ==========================================================================
static void runTelemetryCycle(uint8_t evtFlags, bool runGps) {
  wdtFeed();
  uint32_t tStart = millis();
  SEGGER_RTT_printf(0, "\n=== [CYCLE #%u] Mode=%u(%s) mask=0x%02X evt=0x%02X runGps=%d ===\n",
                    (unsigned)g_seqNum, (unsigned)cfg.telemetryMode, modeName(cfg.telemetryMode),
                    (unsigned)cfg.sensorMask, (unsigned)evtFlags, (int)runGps);

  // 1. Resting Battery Voltage (before GPS/LoRa loads)
  if (cfg.sensorMask & SENS_BATT) {
    g_lastBattMv = sampleBatteryMv();
  }

  // 2. Temperature: Die Temp + Switched-Power DS18B20 1-Wire probe(s)
  g_dsCount = 0;
  if (cfg.sensorMask & SENS_TEMP) {
    g_dieTempDeciC = sampleTemperatureDeciC();
    sampleDs18b20Bus();
  }

  // 3. Settled LIS3DH Accelerometer snapshot (only if enabled in sensorMask!)
  if (cfg.sensorMask & SENS_ACCEL) {
    sampleAccelerometer();
  }

  // 4. Optional Passive BLE Scan
  runBlePassiveScan();

  // 5. Smart MTK GNSS Acquisition (only if SENS_GPS enabled)
  acquireGpsBounded(runGps);
  // If user pressed button during GPS acquisition, abort this cycle immediately
  // and let loop() handle the button press with zero 30s delay!
  if (g_irqButton) {
    loraSleepVerified();
    accelArmForSleep();
    ds18b20PowerDown();
    spiDisableForSleep();
    if (g_wakeSem) xSemaphoreGive(g_wakeSem);
    return;
  }

  // 6. Assemble State & Event Bitmasks
  g_eventMask = evtFlags;
  if (g_isMoving)     g_eventMask |= EVT_IS_MOVING;
  if (g_wasWdtReset)  g_eventMask |= EVT_WDT_RESET;
  if (g_dsCount > 0)  g_eventMask |= EVT_DS18B20_OK;

  g_stateMask = 0;
  if (g_isBootCycle)                                                    g_stateMask |= STATE_BOOT;
  if (g_gpsFixThisCycle)                                                g_stateMask |= STATE_GPS_FIX;
  if (g_gpsEverFixed)                                                   g_stateMask |= STATE_GPS_CACHED;
  if (g_accelOk)                                                        g_stateMask |= STATE_ACCEL_OK;
  if (g_motionDetected || (evtFlags & (EVT_MOTION_START | EVT_SHOCK)))  g_stateMask |= STATE_MOTION;
  if (g_wasPinReset)                                                    g_stateMask |= STATE_SW_RESET;
  if (cfg.bleBeaconEnabled)                                             g_stateMask |= STATE_BEACON_ON;
  if ((cfg.sensorMask & SENS_BATT) && g_lastBattMv < cfg.lowBattMv)     g_stateMask |= STATE_LOW_BATT;

  // 7. Refresh BLE Beacon
  updateBleBeacon();

  // 8. Build Compact Cayenne LPP Packet
  static uint8_t pkt[96];
  size_t pktLen = buildLoraCayennePacket(pkt, sizeof(pkt));
  uint32_t txFreq = nextTxFreqHzForPlan(cfg.txChPlan, &g_hopIndex);

  int16_t showT = (g_dsCount > 0) ? g_dsTempDeciC[0] : g_dieTempDeciC;
  SEGGER_RTT_printf(0, "[TELEM] Batt=%umV Temp=%d.%dC(ds=%u,die=%d.%dC) Accel=(%d,%d,%d) Len=%uB\n",
                    (unsigned)g_lastBattMv, (int)(showT / 10), (int)abs(showT % 10),
                    (unsigned)g_dsCount, (int)(g_dieTempDeciC / 10), (int)abs(g_dieTempDeciC % 10),
                    (int)g_axMg, (int)g_ayMg, (int)g_azMg, (unsigned)pktLen);
  rttHexDump("[LORA TX]", pkt, pktLen);

  // 9. Transmit over LoRa (DIO0 interrupt sleep)
  spiEnable();
  applyLoraParams();
  uint32_t txDurMs = loraTransmitBlockingSafe(pkt, pktLen, txFreq, 5000UL);
  SEGGER_RTT_printf(0, "[LORA TX DONE] freq=%lu SF%u %ddBm airtime=%lums\n",
                    (unsigned long)txFreq, (unsigned)cfg.sf, (int)cfg.txPowerDbm, (unsigned long)txDurMs);

  // 10. Class-A Receive Window (DIO0 RxDone + 50ms preamble check)
  g_triggerAfterRx = false;
  if (cfg.rxWindowMs > 0) {
    uint32_t rxFreq = (cfg.rxFreqPreset == 1) ? 869525000UL : txFreq;
    LoRa.idle();
    LoRa.setFrequency((long)rxFreq);
    if (cfg.rxInvertIq) LoRa.enableInvertIQ(); else LoRa.disableInvertIQ();
    loraWriteReg(0x0F, 0x00);
    loraWriteReg(0x0D, 0x00);
    loraWriteReg(0x12, 0xFF);
    LoRa.receive();
    loraWriteReg(0x01, 0x85);
    delayMicroseconds(200);

    if (g_dio0Sem) xSemaphoreTake(g_dio0Sem, 0);
    armPinSenseHigh(PIN_LORA_DIO0);

    uint32_t rxStart  = millis();
    uint32_t deadline = rxStart + cfg.rxWindowMs;
    const uint32_t hardLimit = rxStart + cfg.rxWindowMs + 8000UL;
    bool loggedDetect = false, loggedHeader = false;

    while ((int32_t)(millis() - deadline) < 0 && (int32_t)(millis() - hardLimit) < 0) {
      wdtFeed();
      uint32_t rem = (uint32_t)(deadline - millis());
      if (rem < 20UL) break;
      uint32_t waitMs = rem < 250UL ? rem : 250UL;
      // Interrupt-driven wait on SX1276 DIO0 (RxDone wakes instantly!)
      if (g_dio0Sem) xSemaphoreTake(g_dio0Sem, pdMS_TO_TICKS(waitMs));

      uint8_t stat = loraReadReg(0x18);
      uint8_t irq  = loraReadReg(0x12);
      if ((stat & 0x01) && !loggedDetect) {
        loggedDetect = true;
        uint32_t ext = millis() + 3000UL;
        if ((int32_t)(ext - deadline) > 0) deadline = ext;
      }
      if ((irq & 0x10) && !loggedHeader) {
        loggedHeader = true;
        uint32_t ext = millis() + 6000UL;
        if ((int32_t)(ext - deadline) > 0) deadline = ext;
      }
      if (irq & 0x40) {
        bool crcErr = (irq & 0x20) != 0;
        loraWriteReg(0x12, 0xFF);
        uint8_t len = loraReadReg(0x13);
        loraWriteReg(0x0D, loraReadReg(0x10));
        static uint8_t buf[256];
        for (uint16_t i = 0; i < len; i++) buf[i] = loraReadReg(0x00);
        if (!crcErr && processDownlink(buf, len, txFreq)) break;
        loggedDetect = loggedHeader = false;
        armPinSenseHigh(PIN_LORA_DIO0);
      }
    }
    disarmPinSense(PIN_LORA_DIO0);
    LoRa.disableInvertIQ();
  }

  // 11. Deep Sleep everything (SX1276, LIS3DH or INT1/INT2, DS18B20=0nA, Button=0nA)
  loraSleepVerified();
  accelArmForSleep();
  ds18b20PowerDown();
  spiDisableForSleep();
  armButtonWake();

  g_isBootCycle = false;
  g_wasPinReset = false;
  g_wasWdtReset = false;
  g_seqNum++;

  SEGGER_RTT_printf(0, "[SLEEP] Active=%lums Mode=%s Moving=%d\n",
                    (unsigned long)(millis() - tStart), modeName(cfg.telemetryMode), (int)g_isMoving);

  if (g_triggerAfterRx) {
    g_triggerAfterRx = false;
    g_irqTrigger = true;
    if (g_wakeSem) xSemaphoreGive(g_wakeSem);
  }
}

// ==========================================================================
//  ON-DEMAND BLE CONFIGURATION TERMINAL (Nordic UART Service / BLEUart)
// ==========================================================================
//  Entered by holding P0.21 for >= 3.0s. Zero sleep power cost when inactive!
//  Connect with nRF Connect, Bluefruit Connect, Serial Bluetooth Terminal,
//  or `python tools/test.py`. Advertises as "nRF52-<ID>".
static void onBleConnect(uint16_t) {
  g_bleJustConnected = true;
  if (g_bleSem) xSemaphoreGive(g_bleSem);
}

static void onBleRx(uint16_t) {
  if (g_bleSem) xSemaphoreGive(g_bleSem);
}

static void onBleNotify(uint16_t, bool enabled) {
  if (enabled && g_bleSem) xSemaphoreGive(g_bleSem);
}

static void bleSay(const char *s) {
  uint16_t connHdl = Bluefruit.connHandle();
  if (!Bluefruit.connected(connHdl) || !bleuart.notifyEnabled(connHdl)) return;

  BLEConnection *conn = Bluefruit.Connection(connHdl);
  size_t maxChunk = (conn && conn->getMtu() > 3) ? (size_t)(conn->getMtu() - 3) : 20U;
  if (maxChunk < 20U) maxChunk = 20U;
  if (maxChunk > 180U) maxChunk = 180U;

  char buf[132];
  size_t slen = strlen(s);
  if (slen > sizeof(buf) - 2) slen = sizeof(buf) - 2;
  memcpy(buf, s, slen);
  buf[slen++] = '\n';

  size_t off = 0;
  while (off < slen && Bluefruit.connected(connHdl) && bleuart.notifyEnabled(connHdl)) {
    size_t chunk = slen - off;
    if (chunk > maxChunk) chunk = maxChunk;
    bool sent = false;
    for (int tries = 0; tries < 35; tries++) {
      wdtFeed();
      if (!Bluefruit.connected(connHdl) || !bleuart.notifyEnabled(connHdl)) return;
      if (bleuart.write(connHdl, (const uint8_t *)(buf + off), chunk) == chunk) {
        sent = true;
        break;
      }
      delay(15); // Wait for SoftDevice HVN TX slot to free up
    }
    if (!sent) break;
    off += chunk;
    safeDelayMs(6);
  }
}

static void blePrintf(const char *fmt, ...) {
  char line[120];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof(line), fmt, ap);
  va_end(ap);
  bleSay(line);
}

static bool parseExactUint(const char *s, uint32_t *out) {
  if (!s || !*s) return false;
  char *end = nullptr;
  if (*s == '-') return false;
  unsigned long v = strtoul(s, &end, 10);
  if (end == s || *end != '\0') return false;
  *out = (uint32_t)v;
  return true;
}

static bool parseExactInt(const char *s, int32_t *out) {
  if (!s || !*s) return false;
  char *end = nullptr;
  long v = strtol(s, &end, 10);
  if (end == s || *end != '\0') return false;
  *out = (int32_t)v;
  return true;
}

static bool parseExactHex(const char *s, uint32_t *out, size_t minDigits, size_t maxDigits) {
  if (!s || !*s) return false;
  if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) s += 2;
  size_t n = strlen(s);
  if (n < minDigits || n > maxDigits) return false;
  uint32_t v = 0;
  for (size_t i = 0; i < n; i++) {
    int nib = hexNib(s[i]);
    if (nib < 0) return false;
    v = (v << 4) | (uint32_t)nib;
  }
  *out = v;
  return true;
}

static bool parseExactFloat(const char *s, float *out) {
  if (!s || !*s) return false;
  char *end = nullptr;
  float v = strtof(s, &end);
  if (end == s || *end != '\0' || isnan(v) || isinf(v)) return false;
  *out = v;
  return true;
}

static const char *dsModeDesc() {
  uint8_t ord = (cfg.dsPinMode == 1) ? 0 : (cfg.dsPinMode == 2 ? 1 : (cfg.dsDetectedOrder ? 1 : 0));
  if (cfg.dsPinMode == 0) return ord ? "AUTO (saved P20=PWR,P19=DQ)" : "AUTO (saved P19=PWR,P20=DQ)";
  return (cfg.dsPinMode == 1) ? "FORCED P19=PWR,P20=DQ" : "FORCED P20=PWR,P19=DQ";
}

static const char *fmtDeciC(char *buf, size_t n, int16_t deciC, bool showPlus = false) {
  int v = (int)deciC;
  const char *sign = (v < 0) ? "-" : (showPlus ? "+" : "");
  int av = v < 0 ? -v : v;
  snprintf(buf, n, "%s%d.%d", sign, av / 10, av % 10);
  return buf;
}

static void blePrintStatusPanel() {
  ble_gap_addr_t mac = Bluefruit.getAddr();
  uint32_t nid = activeNodeId();
  char t1[12], t2[12];
  bleSay("");
  bleSay("====== TRACKER CONFIG PANEL ======");
  blePrintf(" Name    : %s%s", g_deviceName, cfg.customName[0] ? " (custom)" : " (auto)");
  blePrintf(" Node ID : %08lX%s", (unsigned long)nid, cfg.customNodeId ? " (custom)" : " (chip)");
  blePrintf(" Chip SN : %08lX | Magic: %04X", (unsigned long)g_macId32, (unsigned)cfg.nodeMagic);
  blePrintf(" BLE MAC : %02X:%02X:%02X:%02X:%02X:%02X",
            mac.addr[5], mac.addr[4], mac.addr[3], mac.addr[2], mac.addr[1], mac.addr[0]);
  blePrintf(" Seq/Out : #%u | Out=%s | Moving=%d", (unsigned)g_seqNum, g_outputOn ? "ON" : "OFF", (int)g_isMoving);
  bleSay("--- Live Readings ---");
  blePrintf(" Battery : %u mV (raw=%u, cal=%.3f, low<%u)",
            (unsigned)g_lastBattMv, (unsigned)g_lastBattRaw, (double)cfg.battCal, (unsigned)cfg.lowBattMv);
  blePrintf(" DieTemp : %s C (trim=%s C)",
            fmtDeciC(t1, sizeof(t1), g_dieTempDeciC),
            fmtDeciC(t2, sizeof(t2), cfg.dieTempOffDeciC, true));
  blePrintf(" DS18Pin : %s", dsModeDesc());
  if (g_dsCount > 0) {
    for (uint8_t i = 0; i < g_dsCount; i++) {
      blePrintf(" DS18 #%u : %s C [%02X%02X%02X%02X%02X%02X%02X%02X]",
                (unsigned)(i + 1),
                fmtDeciC(t1, sizeof(t1), g_dsTempDeciC[i]),
                g_dsRoms[i][0], g_dsRoms[i][1], g_dsRoms[i][2], g_dsRoms[i][3],
                g_dsRoms[i][4], g_dsRoms[i][5], g_dsRoms[i][6], g_dsRoms[i][7]);
    }
  } else {
    bleSay(" DS18B20 : none detected (P0.19/P0.20)");
  }
  blePrintf(" Accel   : (%d, %d, %d) mg [%s]", (int)g_axMg, (int)g_ayMg, (int)g_azMg, g_accelOk ? "OK" : "OFF");
  blePrintf(" GPS     : fix=%d cached=%d sats=%u", (int)g_gpsFixThisCycle, (int)g_gpsEverFixed, (unsigned)g_gpsSats);
  if (g_gpsEverFixed) {
    blePrintf(" Pos     : %.5f, %.5f (%.1fm)", g_fixLat, g_fixLon, g_fixAlt);
  }
  bleSay("--- Active Config (saved) ---");
  blePrintf(" mode=%u (%s)  mask=0x%02X", (unsigned)cfg.telemetryMode, modeName(cfg.telemetryMode), (unsigned)cfg.sensorMask);
  blePrintf(" chplan=%u (%s)", (unsigned)cfg.txChPlan, chPlanName(cfg.txChPlan));
  blePrintf(" sf=%u bw=%luk cr=4/%u pow=%ddBm sw=%02X",
            (unsigned)cfg.sf, (unsigned long)(cfg.bw / 1000UL), (unsigned)cfg.cr,
            (int)cfg.txPowerDbm, (unsigned)cfg.syncWord);
  blePrintf(" rxw=%ums rxf=%u(%s) rxiq=%d",
            (unsigned)cfg.rxWindowMs, (unsigned)cfg.rxFreqPreset,
            cfg.rxFreqPreset == 1 ? "869.525" : "TX", (int)cfg.rxInvertIq);
  blePrintf(" tx=%lus  mov=%lus  stop=%us", (unsigned long)(cfg.txIntervalMs / 1000UL),
            (unsigned long)(cfg.movingIntervalMs / 1000UL), (unsigned)cfg.stopDelaySec);
  blePrintf(" gt=%us  gpsm=%d  btnlock=%d", (unsigned)cfg.gpsTimeoutSec, (int)cfg.gpsMotionOnly, (int)cfg.btnLock);
  blePrintf(" int1=%u(~%umg)  int2=%u(~%umg)", (unsigned)cfg.int1Ths, (unsigned)cfg.int1Ths * 32U,
            (unsigned)cfg.int2Ths, (unsigned)cfg.int2Ths * 32U);
  blePrintf(" beacon=%d(%ums) scan=%us buzz=%d", (int)cfg.bleBeaconEnabled,
            (unsigned)cfg.bleBeaconIntMs, (unsigned)cfg.bleScanSec, (int)cfg.buzzerEnabled);
  bleSay("Type 'm' for commands, 'q' to sleep.");
}

static void blePrintChPlans() {
  bleSay("Valid chplan presets (EU868):");
  for (uint8_t i = 0; i < CHPLAN_COUNT; i++) {
    blePrintf("  %u : %s%s", (unsigned)i, chPlanName(i), (cfg.txChPlan == i) ? " [ACTIVE]" : "");
  }
}

static void blePrintHelp() {
  bleSay("");
  bleSay("---- Commands (all strictly validated!) ----");
  bleSay(" s | read | send | q (sleep)");
  bleSay(" id <8hex|auto>   : Node ID (auto=chip SN)");
  bleSay(" magic <4hex>     : Group prefix (e.g. CAFE)");
  bleSay(" name <txt|auto>  : BLE alias (1-15 chars)");
  bleSay(" mode <0..3>      : 0=ALL 1=GPS 2=TEMP 3=SENS");
  bleSay(" mask <01..3F>    : Sensor bitmask hex");
  bleSay(" chplan <0..6>    : EU868 TX hop preset");
  bleSay(" sf <7..12>       : LoRa SF");
  bleSay(" bw <125|250|500> : LoRa BW (kHz)");
  bleSay(" cr <5..8>        : Coding rate 4/5..4/8");
  bleSay(" pow <2..20>      : TX power dBm (EU<=14)");
  bleSay(" sw <12|34>       : SyncWord (12=priv 34=pub)");
  bleSay(" rxw <0|500..5000>: RX1 window ms (0=TX-only)");
  bleSay(" rxf <0|1>        : RX freq (0=TX 1=869.525)");
  bleSay(" rxiq <0|1>       : RX inverted IQ");
  bleSay(" tx <10..86400>   : Wake interval (sec)");
  bleSay(" mov <0|10..3600> : Moving interval (sec)");
  bleSay(" gt <0|5..180>    : GPS timeout (sec)");
  bleSay(" gpsm <0|1>       : Motion-only GPS");
  bleSay(" int1/int2 <0-127>: Motion/Shock (32mg/step)");
  bleSay(" stop <0|15..3600>: Stop-moving delay (sec)");
  bleSay(" ds <auto|19|20>  : DS18B20 PWR pin polarity");
  bleSay(" bcal <0.8..1.5>  : Batt ADC cal multiplier");
  bleSay(" calbatt <mV>     : Auto-cal vs multimeter mV");
  bleSay(" lowbat <2400-3600>: Low-batt threshold (mV)");
  bleSay(" toff <-10..10>   : Die temp trim (deg C)");
  bleSay(" btnlock <0|1>    : Lock runtime button mode");
  bleSay(" beacon <0|1> | scan <0..10> | buzz <0|1>");
  bleSay(" beep | reset | reboot");
  bleSay("(Type any command alone to see valid options)");
}

// Returns: 0 = stay in BLE config, 1 = exit to sleep, 2 = exit & send LoRa uplink
static int bleExecCommand(char *line) {
  while (*line && isspace((unsigned char)*line)) line++;
  size_t len = strlen(line);
  while (len > 0 && isspace((unsigned char)line[len - 1])) line[--len] = '\0';
  if (len == 0) return 0;

  char *cmd = strtok(line, " \t,=");
  char *arg = strtok(nullptr, " \t,=");
  if (!cmd) return 0;
  for (char *p = cmd; *p; p++) *p = (char)tolower((unsigned char)*p);

  uint32_t uval = 0;
  int32_t  ival = 0;
  float    fval = 0.0f;

  if (!strcmp(cmd, "s") || !strcmp(cmd, "status") || !strcmp(cmd, "i")) {
    blePrintStatusPanel();
  } else if (!strcmp(cmd, "m") || !strcmp(cmd, "h") || !strcmp(cmd, "help") || !strcmp(cmd, "?")) {
    blePrintHelp();
  } else if (!strcmp(cmd, "q") || !strcmp(cmd, "exit")) {
    bleSay("[OK] Closing BLE config -> deep sleep.");
    return 1;
  } else if (!strcmp(cmd, "send") || !strcmp(cmd, "trig")) {
    bleSay("[OK] Closing BLE config -> sending LoRa uplink...");
    return 2;
  } else if (!strcmp(cmd, "read") || !strcmp(cmd, "r")) {
    bleSay("[...] Sampling Batt, Temp, DS18B20, Accel...");
    g_lastBattMv   = sampleBatteryMv();
    g_dieTempDeciC = sampleTemperatureDeciC();
    sampleDs18b20Bus();
    sampleAccelerometer();
    accelWriteReg(LIS3DH_REG_CTRL1, 0x00);
    spiDisableForSleep();
    blePrintf(" Batt=%umV (raw=%u) Die=%d.%dC DS=%u",
              (unsigned)g_lastBattMv, (unsigned)g_lastBattRaw,
              (int)(g_dieTempDeciC / 10), (int)abs(g_dieTempDeciC % 10), (unsigned)g_dsCount);
    blePrintf(" DS18Pin: %s", dsModeDesc());
    for (uint8_t i = 0; i < g_dsCount; i++) {
      blePrintf(" DS18 #%u = %d.%d C [%02X%02X%02X%02X%02X%02X%02X%02X]",
                (unsigned)(i + 1),
                (int)(g_dsTempDeciC[i] / 10), (int)abs(g_dsTempDeciC[i] % 10),
                g_dsRoms[i][0], g_dsRoms[i][1], g_dsRoms[i][2], g_dsRoms[i][3],
                g_dsRoms[i][4], g_dsRoms[i][5], g_dsRoms[i][6], g_dsRoms[i][7]);
    }
    blePrintf(" Accel=(%d, %d, %d) mg [%s]", (int)g_axMg, (int)g_ayMg, (int)g_azMg, g_accelOk ? "OK" : "ERR");
  } else if (!strcmp(cmd, "id")) {
    if (!arg) {
      blePrintf("Node ID=%08lX (Chip SN=%08lX). Use: id <8hex|auto>",
                (unsigned long)activeNodeId(), (unsigned long)g_macId32);
    } else if (!strcasecmp(arg, "auto") || !strcasecmp(arg, "chip") || !strcasecmp(arg, "default")) {
      cfg.customNodeId = 0;
      refreshDeviceName(); saveSettings();
      blePrintf("[OK] Node ID=auto (%08lX), Name=%s (saved)", (unsigned long)activeNodeId(), g_deviceName);
    } else if (parseExactHex(arg, &uval, 8, 8) && uval != 0x00000000UL && uval != 0xFFFFFFFFUL) {
      cfg.customNodeId = uval;
      refreshDeviceName(); saveSettings();
      blePrintf("[OK] Node ID=%08lX (Chip SN=%08lX, saved)", (unsigned long)cfg.customNodeId, (unsigned long)g_macId32);
    } else {
      bleSay("[ERR] id must be 'auto' or 8 hex digits (00000001..FFFFFFFE)");
    }
  } else if (!strcmp(cmd, "magic")) {
    if (!arg) {
      blePrintf("Magic=%04X. Use: magic <4hex> (e.g. CAFE)", (unsigned)cfg.nodeMagic);
    } else if (parseExactHex(arg, &uval, 4, 4) && uval != 0x0000U && uval != 0xFFFFU) {
      cfg.nodeMagic = (uint16_t)uval; saveSettings();
      blePrintf("[OK] Magic=%04X (saved)", (unsigned)cfg.nodeMagic);
    } else {
      bleSay("[ERR] magic must be 4 hex digits (0001..FFFE, default CAFE)");
    }
  } else if (!strcmp(cmd, "name")) {
    if (!arg) {
      blePrintf("Name=%s. Use: name <1..15 chars A-Z,0-9,-,_|auto>", g_deviceName);
    } else if (!strcasecmp(arg, "auto") || !strcasecmp(arg, "default")) {
      cfg.customName[0] = '\0';
      refreshDeviceName(); saveSettings();
      blePrintf("[OK] Name=auto (%s, saved)", g_deviceName);
    } else {
      size_t nlen = strlen(arg);
      bool ok = (nlen >= 1 && nlen <= 15);
      for (size_t i = 0; i < nlen && ok; i++) {
        char c = arg[i];
        if (!isalnum((unsigned char)c) && c != '-' && c != '_') ok = false;
      }
      if (!ok) {
        bleSay("[ERR] name must be 1..15 chars (A-Z, a-z, 0-9, '-', '_') or 'auto'");
      } else {
        strncpy(cfg.customName, arg, sizeof(cfg.customName) - 1);
        cfg.customName[sizeof(cfg.customName) - 1] = '\0';
        refreshDeviceName(); saveSettings();
        blePrintf("[OK] Name='%s' (saved, applies on next adv)", g_deviceName);
      }
    }
  } else if (!strcmp(cmd, "mode")) {
    if (!arg || !parseExactUint(arg, &uval) || uval >= TMODE_COUNT) {
      blePrintf("mode=%u (%s). Allowed: 0=ALL, 1=GPS_ONLY, 2=TEMP_ULP, 3=SENSORS_ULP",
                (unsigned)cfg.telemetryMode, modeName(cfg.telemetryMode));
    } else {
      applyTelemetryMode((uint8_t)uval, false);
      blePrintf("[OK] mode=%u (%s) mask=0x%02X (saved)", cfg.telemetryMode, modeName(cfg.telemetryMode), cfg.sensorMask);
    }
  } else if (!strcmp(cmd, "mask")) {
    if (!arg || !parseExactHex(arg, &uval, 1, 2) || uval < 0x01 || uval > 0x3F) {
      blePrintf("mask=0x%02X. Allowed hex 01..3F (01=Bat 02=Acc 04=Tmp 08=GPS 10=IRQ 20=Scan)",
                (unsigned)cfg.sensorMask);
    } else {
      cfg.sensorMask = (uint8_t)uval;
      saveSettings(); applyActiveWakePeriod();
      blePrintf("[OK] mask=0x%02X (saved)", cfg.sensorMask);
    }
  } else if (!strcmp(cmd, "chplan") || !strcmp(cmd, "ch") || !strcmp(cmd, "freq")) {
    if (!arg || !parseExactUint(arg, &uval) || uval >= CHPLAN_COUNT) {
      blePrintChPlans();
    } else {
      cfg.txChPlan = (uint8_t)uval;
      g_hopIndex = 0;
      saveSettings();
      blePrintf("[OK] chplan=%u (%s, saved)", (unsigned)cfg.txChPlan, chPlanName(cfg.txChPlan));
    }
  } else if (!strcmp(cmd, "sf")) {
    if (!arg || !parseExactUint(arg, &uval) || uval < 7 || uval > 12) {
      blePrintf("sf=%u. Allowed: 7, 8, 9, 10, 11, 12", (unsigned)cfg.sf);
    } else {
      cfg.sf = (uint8_t)uval; saveSettings();
      blePrintf("[OK] sf=%u (saved)", (unsigned)cfg.sf);
    }
  } else if (!strcmp(cmd, "bw")) {
    if (!arg || !parseExactUint(arg, &uval) || (uval != 125 && uval != 250 && uval != 500)) {
      blePrintf("bw=%lu kHz. Allowed: 125, 250, 500", (unsigned long)(cfg.bw / 1000UL));
    } else {
      cfg.bw = uval * 1000UL; saveSettings();
      blePrintf("[OK] bw=%lu kHz (saved)", (unsigned long)uval);
    }
  } else if (!strcmp(cmd, "cr")) {
    if (!arg || !parseExactUint(arg, &uval) || uval < 5 || uval > 8) {
      blePrintf("cr=%u (4/%u). Allowed: 5, 6, 7, 8", (unsigned)cfg.cr, (unsigned)cfg.cr);
    } else {
      cfg.cr = (uint8_t)uval; saveSettings();
      blePrintf("[OK] cr=4/%u (saved)", (unsigned)cfg.cr);
    }
  } else if (!strcmp(cmd, "pow")) {
    if (!arg || !parseExactInt(arg, &ival) || ival < 2 || ival > 20) {
      blePrintf("pow=%d dBm. Allowed: 2..20 (EU868 legal max 14)", (int)cfg.txPowerDbm);
    } else {
      cfg.txPowerDbm = (int8_t)ival; saveSettings();
      blePrintf("[OK] pow=%d dBm%s (saved)", (int)cfg.txPowerDbm, ival > 14 ? " [>EU14!]" : "");
    }
  } else if (!strcmp(cmd, "sw")) {
    if (!arg || !parseExactHex(arg, &uval, 2, 2) || (uval != 0x12 && uval != 0x34)) {
      blePrintf("sw=0x%02X. Allowed: 12 (private) or 34 (LoRaWAN public)", (unsigned)cfg.syncWord);
    } else {
      cfg.syncWord = (uint8_t)uval; saveSettings();
      blePrintf("[OK] syncWord=0x%02X (saved)", (unsigned)cfg.syncWord);
    }
  } else if (!strcmp(cmd, "rxw")) {
    if (!arg || !parseExactUint(arg, &uval) || (uval != 0 && (uval < 500 || uval > 5000))) {
      blePrintf("rxw=%u ms. Allowed: 0 (TX-only ULP) or 500..5000 ms", (unsigned)cfg.rxWindowMs);
    } else {
      cfg.rxWindowMs = (uint16_t)uval; saveSettings();
      blePrintf("[OK] rxw=%u ms (saved)", (unsigned)cfg.rxWindowMs);
    }
  } else if (!strcmp(cmd, "rxf")) {
    if (!arg || !parseExactUint(arg, &uval) || uval > 1) {
      blePrintf("rxf=%u. Allowed: 0 (Same as TX) or 1 (EU868 RX2 869.525 MHz)", (unsigned)cfg.rxFreqPreset);
    } else {
      cfg.rxFreqPreset = (uint8_t)uval; saveSettings();
      blePrintf("[OK] rxf=%u (%s, saved)", (unsigned)cfg.rxFreqPreset,
                cfg.rxFreqPreset == 1 ? "869.525 MHz" : "Same as TX");
    }
  } else if (!strcmp(cmd, "rxiq")) {
    if (!arg || !parseExactUint(arg, &uval) || uval > 1) {
      blePrintf("rxiq=%d. Allowed: 0 (normal) or 1 (inverted)", (int)cfg.rxInvertIq);
    } else {
      cfg.rxInvertIq = (uval == 1); saveSettings();
      blePrintf("[OK] rxiq=%d (saved)", (int)cfg.rxInvertIq);
    }
  } else if (!strcmp(cmd, "tx")) {
    if (!arg || !parseExactUint(arg, &uval) || uval < 10 || uval > 86400) {
      blePrintf("tx=%lu s. Allowed: 10..86400 s (e.g. 60, 300, 900, 3600)",
                (unsigned long)(cfg.txIntervalMs / 1000UL));
    } else {
      cfg.txIntervalMs = uval * 1000UL; saveSettings(); applyActiveWakePeriod();
      blePrintf("[OK] tx=%lu s (saved)", (unsigned long)uval);
    }
  } else if (!strcmp(cmd, "mov")) {
    if (!arg || !parseExactUint(arg, &uval) || (uval != 0 && (uval < 10 || uval > 3600))) {
      blePrintf("mov=%lu s. Allowed: 0 (off/fixed) or 10..3600 s",
                (unsigned long)(cfg.movingIntervalMs / 1000UL));
    } else {
      cfg.movingIntervalMs = uval * 1000UL; saveSettings(); applyActiveWakePeriod();
      blePrintf("[OK] mov=%lu s (saved)", (unsigned long)uval);
    }
  } else if (!strcmp(cmd, "gt")) {
    if (!arg || !parseExactUint(arg, &uval) || (uval != 0 && (uval < 5 || uval > 180))) {
      blePrintf("gt=%u s. Allowed: 0 (off) or 5..180 s", (unsigned)cfg.gpsTimeoutSec);
    } else {
      cfg.gpsTimeoutSec = (uint16_t)uval; saveSettings();
      blePrintf("[OK] gt=%u s (saved)", (unsigned)cfg.gpsTimeoutSec);
    }
  } else if (!strcmp(cmd, "gpsm")) {
    if (!arg || !parseExactUint(arg, &uval) || uval > 1) {
      blePrintf("gpsm=%d. Allowed: 0 (every wake) or 1 (motion/boot/trigger only)", (int)cfg.gpsMotionOnly);
    } else {
      cfg.gpsMotionOnly = (uval == 1); saveSettings();
      blePrintf("[OK] gpsm=%d (saved)", (int)cfg.gpsMotionOnly);
    }
  } else if (!strcmp(cmd, "int1")) {
    if (!arg || !parseExactUint(arg, &uval) || uval > 127) {
      blePrintf("int1=%u (~%umg). Allowed: 0 (off) or 1..127 (32mg/step)",
                (unsigned)cfg.int1Ths, (unsigned)cfg.int1Ths * 32U);
    } else {
      cfg.int1Ths = (uint8_t)uval; saveSettings();
      blePrintf("[OK] int1=%u (~%umg, saved)", (unsigned)cfg.int1Ths, (unsigned)cfg.int1Ths * 32U);
    }
  } else if (!strcmp(cmd, "int2")) {
    if (!arg || !parseExactUint(arg, &uval) || uval > 127) {
      blePrintf("int2=%u (~%umg). Allowed: 0 (off) or 1..127 (32mg/step)",
                (unsigned)cfg.int2Ths, (unsigned)cfg.int2Ths * 32U);
    } else {
      cfg.int2Ths = (uint8_t)uval; saveSettings();
      blePrintf("[OK] int2=%u (~%umg, saved)", (unsigned)cfg.int2Ths, (unsigned)cfg.int2Ths * 32U);
    }
  } else if (!strcmp(cmd, "stop")) {
    if (!arg || !parseExactUint(arg, &uval) || (uval != 0 && (uval < 15 || uval > 3600))) {
      blePrintf("stop=%u s. Allowed: 0 (off) or 15..3600 s", (unsigned)cfg.stopDelaySec);
    } else {
      cfg.stopDelaySec = (uint16_t)uval; saveSettings();
      blePrintf("[OK] stop=%u s (saved)", (unsigned)cfg.stopDelaySec);
    }
  } else if (!strcmp(cmd, "ds")) {
    if (!arg) {
      blePrintf("DS18B20: %s (probes=%u)", dsModeDesc(), (unsigned)g_dsCount);
      bleSay("Allowed: ds auto | ds 19 (P19=PWR,P20=DQ) | ds 20 (P20=PWR,P19=DQ)");
    } else if (!strcasecmp(arg, "auto")) {
      cfg.dsPinMode = 0; saveSettings();
      sampleDs18b20Bus();
      blePrintf("[OK] ds=%s, probes=%u (saved)", dsModeDesc(), (unsigned)g_dsCount);
    } else if (!strcmp(arg, "19")) {
      cfg.dsPinMode = 1; cfg.dsDetectedOrder = 0; saveSettings();
      sampleDs18b20Bus();
      blePrintf("[OK] ds=%s, probes=%u (saved)", dsModeDesc(), (unsigned)g_dsCount);
    } else if (!strcmp(arg, "20")) {
      cfg.dsPinMode = 2; cfg.dsDetectedOrder = 1; saveSettings();
      sampleDs18b20Bus();
      blePrintf("[OK] ds=%s, probes=%u (saved)", dsModeDesc(), (unsigned)g_dsCount);
    } else {
      bleSay("[ERR] Allowed: ds auto | ds 19 | ds 20");
    }
  } else if (!strcmp(cmd, "bcal")) {
    if (!arg || !parseExactFloat(arg, &fval) || fval < 0.80f || fval > 1.50f) {
      blePrintf("bcal=%.3f. Allowed: 0.800..1.500 (or use: calbatt <actual_mV>)", (double)cfg.battCal);
    } else {
      cfg.battCal = fval; saveSettings();
      g_lastBattMv = sampleBatteryMv();
      blePrintf("[OK] bcal=%.3f -> Batt=%umV (saved)", (double)cfg.battCal, (unsigned)g_lastBattMv);
    }
  } else if (!strcmp(cmd, "calbatt")) {
    if (!arg || !parseExactUint(arg, &uval) || uval < 2000 || uval > 4500) {
      blePrintf("Use: calbatt <multimeter_mV> (2000..4500, current=%umV)", (unsigned)g_lastBattMv);
    } else {
      g_lastBattMv = sampleBatteryMv();
      if (g_lastBattRaw > 100) {
        float vadc = (g_lastBattRaw / 4095.0f) * 3.6f;
        float rawVbat = vadc * ((BAT_R1_GND + BAT_R2_VBAT) / BAT_R1_GND);
        float newCal = ((float)uval / 1000.0f) / rawVbat;
        if (newCal >= 0.80f && newCal <= 1.50f) {
          cfg.battCal = newCal; saveSettings();
          g_lastBattMv = sampleBatteryMv();
          blePrintf("[OK] Auto-cal: bcal=%.3f -> Batt=%umV (saved)", (double)cfg.battCal, (unsigned)g_lastBattMv);
        } else {
          blePrintf("[ERR] Computed bcal=%.3f out of safe range (0.80..1.50)", (double)newCal);
        }
      } else {
        bleSay("[ERR] ADC raw too low to calibrate.");
      }
    }
  } else if (!strcmp(cmd, "lowbat")) {
    if (!arg || !parseExactUint(arg, &uval) || uval < 2400 || uval > 3600) {
      blePrintf("lowbat=%u mV. Allowed: 2400..3600 mV", (unsigned)cfg.lowBattMv);
    } else {
      cfg.lowBattMv = (uint16_t)uval; saveSettings();
      blePrintf("[OK] lowbat=%u mV (saved)", (unsigned)cfg.lowBattMv);
    }
  } else if (!strcmp(cmd, "toff")) {
    if (!arg || !parseExactFloat(arg, &fval) || fval < -10.0f || fval > 10.0f) {
      blePrintf("toff=%+d.%d C. Allowed: -10.0..+10.0 C",
                (int)(cfg.dieTempOffDeciC / 10), (int)abs(cfg.dieTempOffDeciC % 10));
    } else {
      cfg.dieTempOffDeciC = (int8_t)lroundf(fval * 10.0f);
      saveSettings();
      g_dieTempDeciC = sampleTemperatureDeciC();
      blePrintf("[OK] toff=%+d.%d C -> DieTemp=%d.%d C (saved)",
                (int)(cfg.dieTempOffDeciC / 10), (int)abs(cfg.dieTempOffDeciC % 10),
                (int)(g_dieTempDeciC / 10), (int)abs(g_dieTempDeciC % 10));
    }
  } else if (!strcmp(cmd, "btnlock")) {
    if (!arg || !parseExactUint(arg, &uval) || uval > 1) {
      blePrintf("btnlock=%d. Allowed: 0 (unlocked) or 1 (lock runtime mode switch)", (int)cfg.btnLock);
    } else {
      cfg.btnLock = (uval == 1); saveSettings();
      blePrintf("[OK] btnlock=%d (saved)", (int)cfg.btnLock);
    }
  } else if (!strcmp(cmd, "beacon")) {
    if (!arg || !parseExactUint(arg, &uval) || uval > 1) {
      blePrintf("beacon=%d. Allowed: 0 (off) or 1 (on)", (int)cfg.bleBeaconEnabled);
    } else {
      cfg.bleBeaconEnabled = (uval == 1); saveSettings();
      blePrintf("[OK] beacon=%d (saved, applies on exit)", (int)cfg.bleBeaconEnabled);
    }
  } else if (!strcmp(cmd, "scan")) {
    if (!arg || !parseExactUint(arg, &uval) || uval > 10) {
      blePrintf("scan=%u s. Allowed: 0 (off) or 1..10 s", (unsigned)cfg.bleScanSec);
    } else {
      cfg.bleScanSec = (uint8_t)uval;
      if (cfg.bleScanSec > 0) cfg.sensorMask |= SENS_BLE_SCAN;
      else                    cfg.sensorMask &= ~SENS_BLE_SCAN;
      saveSettings();
      blePrintf("[OK] scan=%u s (saved)", (unsigned)cfg.bleScanSec);
    }
  } else if (!strcmp(cmd, "buzz")) {
    if (!arg || !parseExactUint(arg, &uval) || uval > 1) {
      blePrintf("buzz=%d. Allowed: 0 (muted) or 1 (on)", (int)cfg.buzzerEnabled);
    } else {
      cfg.buzzerEnabled = (uval == 1); saveSettings();
      blePrintf("[OK] buzz=%d (saved)", (int)cfg.buzzerEnabled);
    }
  } else if (!strcmp(cmd, "beep")) {
    tone(PIN_BUZZER, 2700, 120); delay(140); buzzerPowerDown();
    bleSay("[OK] beep");
  } else if (!strcmp(cmd, "reset")) {
    resetSettings(); refreshDeviceName(); applyActiveWakePeriod();
    bleSay("[OK] Factory defaults restored.");
    blePrintStatusPanel();
  } else if (!strcmp(cmd, "reboot")) {
    bleSay("[OK] Rebooting...");
    delay(200);
    NVIC_SystemReset();
  } else {
    blePrintf("[?] Unknown: '%s' (type 'm' for valid commands)", cmd);
  }
  return 0;
}

// Opens connectable BLE UART terminal until 'q'/'send', button press, or 120s idle.
// Returns true if user requested an immediate LoRa uplink on exit ('send').
static bool g_bleUartInited = false;

static bool runBleConfigSession() {
  if (!g_bleUartInited) {
    bleuart.begin();
    bleuart.setRxCallback(onBleRx);
    bleuart.setNotifyCallback(onBleNotify);
    g_bleUartInited = true;
  }
  SEGGER_RTT_printf(0, "[BLE CFG] Opening BLE UART config terminal as '%s' (120s idle timeout)...\n", g_deviceName);
  beepPattern(true); // Rising 2-tone melody = BLE config mode active

  // Disarm accel IRQs while user configures device
  disarmPinSense(PIN_ACCEL_INT1);
  disarmPinSense(PIN_ACCEL_INT2);

  g_bleJustConnected = false;
  Bluefruit.Advertising.stop();
  Bluefruit.Advertising.clearData();
  Bluefruit.ScanResponse.clearData();
  Bluefruit.setTxPower(0);
  Bluefruit.Advertising.setType(BLE_GAP_ADV_TYPE_CONNECTABLE_SCANNABLE_UNDIRECTED);
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(bleuart);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.setInterval(80, 244); // 50ms fast, 152ms slow
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);

  uint32_t lastActivityMs = millis();
  const uint32_t kIdleTimeoutMs = 120000UL;
  char rxBuf[80];
  size_t rxLen = 0;
  int exitAction = 0;

  // Wait for user to release the power-on button before arming button-press-to-exit
  NRF_P0->PIN_CNF[PIN_BUTTON] = 0x00000000UL;
  while ((NRF_P0->IN & (1UL << PIN_BUTTON)) == 0) {
    wdtFeed();
    delay(20);
  }
  delay(150); // Debounce release
  g_irqButton = false;
  armButtonWake();

  while (exitAction == 0) {
    wdtFeed();

    if (g_bleJustConnected) {
      uint16_t ch = Bluefruit.connHandle();
      if (Bluefruit.connected(ch) && bleuart.notifyEnabled(ch)) {
        g_bleJustConnected = false;
        lastActivityMs = millis();
        delay(120); // Let MTU exchange finish cleanly
        if (g_lastBattMv == 0) {
          g_lastBattMv   = sampleBatteryMv();
          g_dieTempDeciC = sampleTemperatureDeciC();
          sampleDs18b20Bus();
          sampleAccelerometer();
          accelWriteReg(LIS3DH_REG_CTRL1, 0x00);
          ds18b20PowerDown();
          spiDisableForSleep();
          armButtonWake();
        }
        blePrintStatusPanel();
      }
    }

    while (bleuart.available()) {
      char c = (char)bleuart.read();
      lastActivityMs = millis();
      if (c == '\r' || c == '\n') {
        if (rxLen > 0) {
          rxBuf[rxLen] = '\0';
          rxLen = 0;
          exitAction = bleExecCommand(rxBuf);
          if (exitAction != 0) break;
        }
      } else if (rxLen < sizeof(rxBuf) - 1) {
        rxBuf[rxLen++] = c;
      }
    }

    // Pressing physical button exits BLE config mode cleanly
    if (g_irqButton) {
      g_irqButton = false;
      delay(40);
      while ((NRF_P0->IN & (1UL << PIN_BUTTON)) == 0) { wdtFeed(); delay(20); }
      SEGGER_RTT_printf(0, "[BLE CFG] Button pressed -> exiting BLE config\n");
      exitAction = 1;
      break;
    }

    uint32_t idleElapsed = millis() - lastActivityMs;
    if (idleElapsed >= kIdleTimeoutMs) {
      SEGGER_RTT_printf(0, "[BLE CFG] 120s idle timeout -> exiting BLE config\n");
      if (Bluefruit.connected()) bleSay("[TIMEOUT] Exiting BLE config -> deep sleep.");
      exitAction = 1;
      break;
    }

    // Event-driven wait: wakes immediately on BLE connect, CCCD notify, RX byte, or button IRQ!
    if (!bleuart.available() && !g_irqButton) {
      uint32_t rem = kIdleTimeoutMs - idleElapsed;
      uint32_t waitMs = rem > 2000UL ? 2000UL : (rem < 50UL ? 50UL : rem);
      if (g_bleSem) xSemaphoreTake(g_bleSem, pdMS_TO_TICKS(waitMs));
    }
  }

  // Cleanly disconnect & shut down connectable BLE advertising -> 0 nA overhead in sleep!
  delay(100);
  Bluefruit.Advertising.restartOnDisconnect(false);
  Bluefruit.Advertising.stop();
  uint16_t connHdl = Bluefruit.connHandle();
  if (Bluefruit.connected(connHdl)) {
    Bluefruit.disconnect(connHdl);
    delay(150);
  }
  updateBleBeacon(); // Restores OFF (default) or user's non-connectable beacon
  beepPattern(false); // Falling 2-tone = BLE config closed
  SEGGER_RTT_printf(0, "[BLE CFG] Closed. Returning to ultra-low-power mode.\n");
  return (exitAction == 2);
}

// ==========================================================================
//  SMART BUTTON HANDLER (P0.21)
//    Hold while plugging in power : Boot into BLE Config Panel ("nRF52-<ID>")
//    While running:
//      < 1.2s      : Instant telemetry uplink
//      1.2s - 5.0s : Cycle Telemetry Mode (0->1->2->3->0) + 1..4 beeps
//      >= 5.0s     : Software Reboot (keep holding to enter BLE Config Panel)
// ==========================================================================
static bool handleButtonPress(uint8_t *evtOut, bool *runGpsOut) {
  NRF_P0->PIN_CNF[PIN_BUTTON] = 0x00000000UL;
  delay(25);
  if ((NRF_P0->IN & (1UL << PIN_BUTTON)) != 0) {
    armButtonWake();
    return false;
  }
  // Immediate tactile audio click
  if (cfg.buzzerEnabled) { tone(PIN_BUZZER, 2200, 25); delay(30); buzzerPowerDown(); }

  uint32_t pressStart = millis();
  bool cueMode = false;
  while ((NRF_P0->IN & (1UL << PIN_BUTTON)) == 0) {
    wdtFeed();
    uint32_t held = millis() - pressStart;
    if (!cueMode && held >= 1200UL) {
      cueMode = true;
      if (cfg.buzzerEnabled) { tone(PIN_BUZZER, 3000, 40); delay(45); buzzerPowerDown(); }
    }
    if (held >= 5000UL) {
      SEGGER_RTT_printf(0, "[BTN] 5s hold -> Rebooting!\n");
      beepPattern(false);
      NVIC_SystemReset();
    }
    delay(20);
  }

  uint32_t heldMs = millis() - pressStart;
  armButtonWake();

  if (heldMs >= 1200UL && !cfg.btnLock) {
    uint8_t nextMode = (cfg.telemetryMode + 1) % TMODE_COUNT;
    applyTelemetryMode(nextMode, true);
    *evtOut    |= EVT_TRIGGERED;
    *runGpsOut  = (cfg.sensorMask & SENS_GPS) != 0;
    return true;
  } else {
    SEGGER_RTT_printf(0, "[BTN] Short press (%lums, lock=%d) -> Instant uplink\n",
                      (unsigned long)heldMs, (int)cfg.btnLock);
    bootBeep();
    *evtOut    |= EVT_TRIGGERED;
    *runGpsOut  = (cfg.sensorMask & SENS_GPS) != 0;
    return true;
  }
}

// ==========================================================================
//  SETUP & LOOP
// ==========================================================================
void setup() {
  // 1. Safe GPIO baseline immediately (NEVER touch P0.05!)
  NRF_P0->OUT = (1UL << PIN_ACCEL_CS) | (1UL << PIN_LORA_NSS);
  gpsPowerDown();
  ds18b20PowerDown();
  digitalWrite(PIN_BATDIV_EN, LOW);
  nrf_gpio_cfg_default(PIN_BATDIV_EN);
  buzzerPowerDown();
  pinMode(PIN_ACCEL_CS, OUTPUT); digitalWrite(PIN_ACCEL_CS, HIGH);
  pinMode(PIN_LORA_NSS, OUTPUT); digitalWrite(PIN_LORA_NSS, HIGH);
  disarmPinSense(PIN_ACCEL_INT1);
  disarmPinSense(PIN_ACCEL_INT2);

  // Check if user is holding P0.21 button while plugging in power -> BLE Config Panel!
  NRF_P0->PIN_CNF[PIN_BUTTON] = 0x00000000UL;
  delay(30); // Let external 44k pull-up settle cleanly on cold power-up
  bool bootBleConfig = ((NRF_P0->IN & (1UL << PIN_BUTTON)) == 0);

  // 2. Detect reset reason
  uint32_t resetReas = readResetReason();
  g_wasPinReset = (resetReas & POWER_RESETREAS_RESETPIN_Msk) != 0;
  g_wasWdtReset = (resetReas & POWER_RESETREAS_DOG_Msk) != 0;

  SEGGER_RTT_Init();

  g_macId32 = NRF_FICR->DEVICEADDR[0];
  snprintf(g_deviceName, sizeof(g_deviceName), "nRF52-%08lX", (unsigned long)g_macId32);
  SEGGER_RTT_printf(0, "\n[BOOT] %s (ID=%08lX, PinRst=%d, WdtRst=%d, BootBtn=%d)\n",
                    g_deviceName, (unsigned long)g_macId32,
                    (int)g_wasPinReset, (int)g_wasWdtReset, (int)bootBleConfig);

  // 3. One-time SAADC offset calibration
  analogCalibrateOffset();

  // 4. Enable SoftDevice (1 peripheral + 1 central); keep default bandwidth to fit 0x20003600 SD RAM!
  //    BLEUart is started lazily only on power-on button hold, and bleSay() chunks cleanly to MTU-3 (20B).
  bool bleOk = Bluefruit.begin(1, 1);
  SEGGER_RTT_printf(0, "[BLE] begin=%d\n", (int)bleOk);
  sd_power_dcdc_mode_set(NRF_POWER_DCDC_ENABLE);
  Bluefruit.autoConnLed(false);
  Bluefruit.setName(g_deviceName);
  Bluefruit.Periph.setConnectCallback(onBleConnect);

  InternalFS.begin();
  loadSettings();
  refreshDeviceName();
  updateBleBeacon();

  // 5. Initialize 0 nA GPIOTE PORT interrupts & FreeRTOS semaphores
  g_wakeSem = xSemaphoreCreateBinary();
  g_dio0Sem = xSemaphoreCreateBinary();
  g_gpsSem  = xSemaphoreCreateBinary();
  g_bleSem  = xSemaphoreCreateBinary();
  gpiotePortInit();

  // 6. Initialize SPI, SX1276 LoRa (sleep), and LIS3DH
  SPI_LoRa.begin();
  LoRa.setSPI(SPI_LoRa);
  LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
  uint8_t initHop = 0;
  LoRa.begin((long)nextTxFreqHzForPlan(cfg.txChPlan, &initHop));
  applyLoraParams();
  loraSleepVerified();

  accelWriteReg(LIS3DH_REG_CTRL0, 0x90);
  accelWriteReg(LIS3DH_REG_CTRL1, 0x00);
  spiDisableForSleep();

  // 7. Start Hardware Watchdog (300s timeout, RUNS IN SLEEP so even an RTC1 hang resets MCU!)
  //    A lightweight 120s RTOS timer feeds it during long intervals (<1 nA average power).
  wdtInit(300);
  g_wdtFeedTimer.begin(120000UL, onWdtFeedTimer);
  g_wdtFeedTimer.start();

  // 8. Create RTC timers (started after optional boot BLE config session)
  g_wakeTimer.begin(cfg.txIntervalMs, onWakeTimer);
  uint32_t stopMs = cfg.stopDelaySec >= 15 ? (uint32_t)cfg.stopDelaySec * 1000UL : 15000UL;
  g_stopTimer.begin(stopMs, onStopTimer, nullptr, false);

  if (bootBleConfig) {
    SEGGER_RTT_printf(0, "[BOOT] Button held on power-up -> Opening BLE Configuration Panel!\n");
    bool wantSend = runBleConfigSession();
    applyActiveWakePeriod();
    g_wakeTimer.start();
    if (wantSend) {
      g_irqTrigger = true;
      xSemaphoreGive(g_wakeSem);
    } else {
      // Go straight to ultra-low-power sleep after exiting BLE config with 'q' or button press
      accelArmForSleep();
      ds18b20PowerDown();
      spiDisableForSleep();
      armButtonWake();
      g_isBootCycle = false;
    }
  } else {
    armButtonWake();
    bootBeep();
    g_wakeTimer.start();
    g_irqTimer = true;
    xSemaphoreGive(g_wakeSem);
  }
}

void loop() {
  if (xSemaphoreTake(g_wakeSem, portMAX_DELAY) == pdTRUE) {
    wdtFeed();

    bool doTimer   = g_irqTimer;   g_irqTimer   = false;
    bool doMotion  = g_irqMotion;  g_irqMotion  = false;
    bool doShock   = g_irqShock;   g_irqShock   = false;
    bool doButton  = g_irqButton;  g_irqButton  = false;
    bool doTrigger = g_irqTrigger; g_irqTrigger = false;

    uint8_t evtFlags = 0;
    bool needTx  = false;
    bool runGps  = false;
    uint32_t now = millis();

    // Physical button (P0.21)
    if (doButton) {
      if (handleButtonPress(&evtFlags, &runGps)) {
        needTx = true;
      }
    }

    // Clear latched LIS3DH IRQ registers if accel woke us
    if (doMotion || doShock) {
      spiEnable();
      uint8_t s1 = 0, s2 = 0;
      accelReadClearIrqSources(&s1, &s2);
      SEGGER_RTT_printf(0, "[ACCEL IRQ] INT1=0x%02X INT2=0x%02X\n", s1, s2);
    }

    // Motion Start / Sustain (INT1)
    if (doMotion && (cfg.sensorMask & SENS_MOTION_IRQ)) {
      g_lastMotionMs = now;
      if (cfg.stopDelaySec >= 15) {
        g_stopTimer.setPeriod((uint32_t)cfg.stopDelaySec * 1000UL);
        g_stopTimer.start();
      }
      if (!g_isMoving) {
        g_isMoving = true;
        applyActiveWakePeriod();
        evtFlags |= EVT_MOTION_START;
        if (now - g_lastAlertTxMs >= kAlertCooldownMs || g_lastAlertTxMs == 0) {
          needTx = true;
          runGps = (cfg.sensorMask & SENS_GPS) != 0;
        }
      }
    }

    // Shock / Impact (INT2)
    if (doShock && (cfg.sensorMask & SENS_MOTION_IRQ)) {
      evtFlags |= EVT_SHOCK;
      if (now - g_lastAlertTxMs >= kAlertCooldownMs || g_lastAlertTxMs == 0) {
        needTx = true;
        runGps = ((cfg.sensorMask & SENS_GPS) != 0) && (!cfg.gpsMotionOnly || !g_gpsEverFixed);
      }
    }

    // Motion Stop transition
    if (g_isMoving && !doMotion && (cfg.sensorMask & SENS_MOTION_IRQ) &&
        cfg.stopDelaySec >= 15 &&
        (now - g_lastMotionMs) >= (uint32_t)cfg.stopDelaySec * 1000UL) {
      g_isMoving = false;
      applyActiveWakePeriod();
      evtFlags |= EVT_MOTION_STOP;
      needTx = true;
      runGps = (cfg.sensorMask & SENS_GPS) != 0;
    }

    // Periodic timer wake
    if (doTimer) {
      evtFlags |= EVT_TIMER;
      needTx = true;
      if (cfg.sensorMask & SENS_GPS) {
        // In MODE_GPS_ONLY (no motion IRQ), run GPS every interval!
        // In MODE_ALL (with motion IRQ + gpsMotionOnly), run GPS on boot or while moving!
        bool intervalGps = !(cfg.sensorMask & SENS_MOTION_IRQ) || !cfg.gpsMotionOnly;
        if (intervalGps || g_isBootCycle || g_isMoving) {
          runGps = true;
        }
      }
    }

    if (doTrigger) {
      evtFlags |= EVT_TRIGGERED;
      needTx = true;
      runGps = (cfg.sensorMask & SENS_GPS) != 0;
    }

    if (needTx) {
      if (evtFlags & (EVT_MOTION_START | EVT_SHOCK)) g_lastAlertTxMs = now;
      runTelemetryCycle(evtFlags, runGps);
    } else {
      // If we only woke on LIS3DH INT1/INT2 (no TX needed), LIS3DH is ALREADY settled in
      // 25Hz LP mode — re-arm its sense pins without resetting the HPF!
      if ((doMotion || doShock) && !doButton && (cfg.sensorMask & SENS_MOTION_IRQ)) {
        if (cfg.int1Ths > 0) armPinSenseHigh(PIN_ACCEL_INT1); else disarmPinSense(PIN_ACCEL_INT1);
        if (cfg.int2Ths > 0) armPinSenseHigh(PIN_ACCEL_INT2); else disarmPinSense(PIN_ACCEL_INT2);
      } else {
        accelArmForSleep();
      }
      ds18b20PowerDown();
      spiDisableForSleep();
      armButtonWake();
    }
  }
}
