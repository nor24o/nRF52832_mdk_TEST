// ==========================================================================
//  STAGED POWER BUILD-UP TEST  (build with: pio run -e stepwise_test -t upload)
// ==========================================================================
// Purpose: isolate exactly which module adds current, by building the real
// tracker back up one piece at a time from a known-good, verified-low floor,
// instead of guessing across the whole main.cpp at once. Flip ONE of the
// three flags below from 0 to 1, reflash, power-cycle, measure, repeat.
// The accelerometer is permanently excluded (already decided to drop it from
// the wake path) - its CS is just held deasserted so it can't interfere.
//
// Every stage wakes every WAKE_INTERVAL_MS from a real RTOS-blocking sleep
// (the same SoftwareTimer + delay() mechanism proven in main.cpp to let
// FreeRTOS tickless idle actually engage), does that stage's minimal action,
// and goes back to sleep. Test order: leave all three at 0 first (pure timer
// wake, nothing else) and confirm that floor, THEN:
//   1) STAGE_LORA = 1  (LoRa init + sleep, wake = one TX + sleep again)
//   2) STAGE_BLE  = 1  (SoftDevice enabled, DCDC explicitly disabled, TX
//                       power -8dBm - STAGE_BLE_ADV controls whether it
//                       actually advertises anything or just sits enabled)
//   3) STAGE_GPS  = 1  (GPS rail + UART powered for a few seconds each wake)
// Add them ONE AT A TIME on top of the previous stage, not in isolation -
// e.g. testing GPS last means LORA=1, BLE=1, GPS=1 together, matching what
// main.cpp actually does.
//
// STAGE_BLE_ADV (only matters when STAGE_BLE=1): confirmed LORA=1+BLE=1
// (advertising on) sits at a sustained ~50mA - far beyond anything a 3s
// non-connectable beacon should cost. Set STAGE_BLE_ADV=0 first to test
// "SoftDevice fully enabled, but never actually advertises" in isolation:
// if THAT alone is still ~50mA, the cost is SoftDevice enablement itself,
// not the beacon/advertising specifically.
#define STAGE_LORA 1
#define STAGE_BLE  0
#define STAGE_BLE_ADV 0   // sub-flag: 0 = SoftDevice on but never advertises; 1 = advertise the beacon
#define STAGE_GPS  0

#define WAKE_INTERVAL_MS  30000UL

#include <Arduino.h>
#include <SPI.h>
#if STAGE_LORA
#include <LoRa.h>
#endif
#if STAGE_BLE
#include <bluefruit.h>
#endif

#define PIN_GPS_NRF_RX   9
#define PIN_GPS_NRF_TX  10
#define PIN_GPS_ENABLE   6
#define GPS_ENABLE_ACTIVE  HIGH

#define PIN_BATDIV_EN   3

#define PIN_LORA_NSS    12
#define PIN_LORA_RST    13
#define PIN_LORA_SCK    14
#define PIN_LORA_MOSI   15
#define PIN_LORA_MISO   16
#define PIN_LORA_DIO0   17

#define PIN_ACCEL_CS    11   // held deasserted only - accelerometer otherwise unused

#if STAGE_LORA
SPIClass SPI_LoRa(NRF_SPIM1, PIN_LORA_MISO, PIN_LORA_SCK, PIN_LORA_MOSI);
#endif

SoftwareTimer wakeTimer;
static volatile bool wakeFlag = false;
static void wakeCb(TimerHandle_t) { wakeFlag = true; }

static void setGpsPower(bool on) {
  digitalWrite(PIN_GPS_ENABLE, on ? GPS_ENABLE_ACTIVE : (GPS_ENABLE_ACTIVE == HIGH ? LOW : HIGH));
}

#if STAGE_GPS
static void gpsBegin() {
  NRF_UART0->ENABLE        = 0;
  NRF_UART0->PSELTXD       = PIN_GPS_NRF_TX;
  NRF_UART0->PSELRXD       = PIN_GPS_NRF_RX;
  NRF_UART0->BAUDRATE      = 0x00275000;   // 9600
  NRF_UART0->CONFIG        = 0;
  NRF_UART0->EVENTS_RXDRDY = 0;
  NRF_UART0->ENABLE        = 4;
  NRF_UART0->TASKS_STARTRX = 1;
  NRF_UART0->TASKS_STARTTX = 1;
}
static void gpsEnd() {
  NRF_UART0->TASKS_STOPRX = 1;
  NRF_UART0->TASKS_STOPTX = 1;
  NRF_UART0->ENABLE       = 0;
}
#endif

void setup() {
  // Every connected pin explicitly parked in its OFF/deasserted state -
  // floating pins on this board measurably leak (proven earlier this
  // session), so this must happen even in the STAGE_LORA=0 STAGE_BLE=0
  // STAGE_GPS=0 baseline run.
  pinMode(PIN_GPS_ENABLE, OUTPUT); setGpsPower(false);
  pinMode(PIN_BATDIV_EN, OUTPUT);  digitalWrite(PIN_BATDIV_EN, LOW);
  pinMode(PIN_ACCEL_CS, OUTPUT);   digitalWrite(PIN_ACCEL_CS, HIGH);

#if STAGE_LORA
  SPI_LoRa.begin();
  LoRa.setSPI(SPI_LoRa);
  LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
  LoRa.begin(868.5E6);
  LoRa.sleep();
#endif

#if STAGE_BLE
  Bluefruit.begin();
  sd_power_dcdc_mode_set(NRF_POWER_DCDC_DISABLE);   // board has no DC/DC inductor - see main.cpp
  Bluefruit.setTxPower(-8);
  Bluefruit.autoConnLed(false);
#if STAGE_BLE_ADV
  Bluefruit.Advertising.setType(BLE_GAP_ADV_TYPE_NONCONNECTABLE_NONSCANNABLE_UNDIRECTED);
  Bluefruit.Advertising.setInterval(4800, 4800);    // 3000ms, in 0.625ms units
  uint8_t marker = 0xAA;
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addManufacturerData(&marker, 1);
  Bluefruit.Advertising.start(0);
#endif   // else: SoftDevice fully enabled but NEVER advertises anything - isolates SD-enable cost alone
#endif

  wakeTimer.begin(WAKE_INTERVAL_MS, wakeCb);
  wakeTimer.start();
}

void loop() {
  if (wakeFlag) {
    wakeFlag = false;

#if STAGE_LORA
    LoRa.beginPacket();
    LoRa.print("stepwise test");
    LoRa.endPacket();          // blocks until TX complete
    LoRa.sleep();
#endif

#if STAGE_GPS
    setGpsPower(true);
    gpsBegin();
    delay(3000);               // simulate a brief acquisition window
    gpsEnd();
    setGpsPower(false);
#endif
  }
  delay(50);   // RTOS-blocking - lets FreeRTOS tickless idle actually engage
}
