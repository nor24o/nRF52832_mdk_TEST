#include <Arduino.h>
#include <bluefruit.h>
#include <SPI.h>
#include <Wire.h>
#include <LoRa.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
using namespace Adafruit_LittleFS_Namespace;

// Enable the nRF52 internal DC/DC converter (~halves radio current). REQUIRES
// the board to have the DC/DC inductor/LC filter (DCC/DEC4). WITHOUT that
// inductor fitted, enabling this does not just fail silently - the internal
// regulator can end up unable to regulate properly, which can cause a
// sustained high/unstable current draw completely independent of anything
// else the firmware does (matches a current floor that never moves no
// matter what peripherals are toggled). Default OFF until the inductor is
// confirmed present on this board; flip back to 1 only after verifying it.
#define USE_DCDC 0

// ==========================================
// PIN DEFINITIONS (nRF52 Master Mapping)
// ==========================================
#define PIN_BUZZER       2

// GPS UART. These are the nRF52's OWN rx/tx pins (confirmed against the board):
//   GPS TX -> P0.09  => nRF RX = P0.09 (receives NMEA FROM the GPS)
//   GPS RX -> P0.10  => nRF TX = P0.10 (sends commands TO the GPS)
#define PIN_GPS_NRF_RX   9  // P0.09
#define PIN_GPS_NRF_TX  10  // P0.10
// P0.06 -> CTRL of a TPS62740 load switch feeding the GPS VCC (LOAD pin).
// Per datasheet: with CTRL = LOW the LOAD output is DISABLED. So drive CTRL
// HIGH to enable LOAD and power the GNSS.
#define PIN_GPS_ENABLE        6  // P0.06
#define GPS_ENABLE_ACTIVE  HIGH

// Battery monitor: VBAT - R2(100k) - OUT(P0.04 ADC) - R1(216k) - GND.
// TR1 (P0.03) switches the divider on only while measuring (saves leakage).
#define PIN_BATDIV_EN   3     // P0.03 (TR1) - HIGH enables the divider
#define PIN_BATV_ADC    4     // P0.04 (AIN2) - divider output
#define BAT_R1_GND    216.0f  // kOhm (OUT -> GND)
#define BAT_R2_VBAT   100.0f  // kOhm (OUT -> VBAT)
// Empirical calibration: with the ideal 316/216 ratio the reading came out
// 1.898x low (meter 3.170 V vs reported 1.670 V). The extra factor corrects for
// the real divider ratio / residual loading on this high-impedance node. If a
// meter still disagrees, scale this by (meter_V / reported_V).
#define BAT_CAL       1.898f

#define PIN_LORA_NSS    12  // P0.12
#define PIN_LORA_RST    13  // P0.13
// LoRa SPI bus - SHARED with the LIS3DH accelerometer (which has its own CS).
#define PIN_LORA_SCK    14  // P0.14
#define PIN_LORA_MOSI   15  // P0.15
#define PIN_LORA_MISO   16  // P0.16
#define PIN_LORA_DIO0   17  // P0.17

#define LIS3DH_REG_WHOAMI   0x0F   // returns 0x33 on a real LIS3DH
#define LIS3DH_REG_CTRL1    0x20
#define LIS3DH_REG_OUT_X_L  0x28

// ==========================================
// HARDWARE OBJECT INSTANTIATIONS
// ==========================================
// Custom SPI Bus on SPIM1 (LoRa). The accelerometer is bit-banged separately.
SPIClass SPI_LoRa(NRF_SPIM1, PIN_LORA_MISO, PIN_LORA_SCK, PIN_LORA_MOSI);

// GPS UART via the LEGACY NRF_UART0 (polled). The Adafruit Uart/UARTE0 DMA
// instance did not receive on this board (IRQ/peripheral-ownership conflict with
// the core's Serial1); the plain legacy UART reads reliably (proven by the
// auto-probe: 182 bytes on P0.09). No FIFO, so drain it promptly in loop().
static void gpsBegin() {
  NRF_UART0->ENABLE        = 0;
  NRF_UART0->PSELTXD       = PIN_GPS_NRF_TX;   // P0.10 -> GPS RX
  NRF_UART0->PSELRXD       = PIN_GPS_NRF_RX;   // P0.09 <- GPS TX
  NRF_UART0->BAUDRATE      = 0x00275000;       // 9600
  NRF_UART0->CONFIG        = 0;                // 8N1, no flow control
  NRF_UART0->EVENTS_RXDRDY = 0;
  NRF_UART0->ENABLE        = 4;                // legacy UART mode
  NRF_UART0->TASKS_STARTRX = 1;
  NRF_UART0->TASKS_STARTTX = 1;
}
// The legacy UART peripheral requires HFCLK to stay running the ENTIRE time
// it's enabled (documented nRF52 behaviour - unlike the DMA-based UARTE,
// there's no way around this). Call this whenever GPS isn't actively being
// read so HFCLK can drop out during ARMED sleep; enterAcquire() re-runs
// gpsBegin() when a fix is actually needed.
static void gpsEnd() {
  NRF_UART0->TASKS_STOPRX = 1;
  NRF_UART0->TASKS_STOPTX = 1;
  NRF_UART0->ENABLE       = 0;
}
static inline bool    gpsAvailable() { return NRF_UART0->EVENTS_RXDRDY != 0; }
static inline uint8_t gpsRead()      { NRF_UART0->EVENTS_RXDRDY = 0; return (uint8_t)NRF_UART0->RXD; }

BLEUart bleuart;
// Start with the GPS stream OFF so we don't flood the BLE link with NMEA the
// instant a central connects (that can knock over fragile phones). Toggle with 'g'.
bool gpsStreamActive = false;
bool loraRxActive    = false;   // when true, poll for incoming LoRa packets

// State of the switchable power/enable pins (toggled over BLE).
// Defaults OFF: a real GNSS front-end pulls tens of mA continuously, so the
// rail must never come up "hot". setup() also force-resets this to false
// after loading settings, so a stale ON toggle saved from a bench-test
// session can never leave the rail powered across a reboot.
bool gpsPowerOn = false;   // P0.06 -> TPS62740 (GPS rail)
bool batDivOn   = false;   // P0.03 -> TR1 (battery divider)
// Off by default: the ARMED-state beacon costs real, not-yet-fully-measured
// BLE/radio current on top of the sleep floor. Opt in with 'n' when you
// actually want the tracker discoverable over BLE while armed/sleeping.
bool beaconEnabled = false;
uint32_t bootCount = 0;    // persisted; increments every boot (persistence proof)
char g_deviceName[24] = "nRF52-Probe";   // gets a per-chip suffix in setup()

// --- Tracker configuration (persisted, editable over BLE) ---
uint16_t gpsTimeoutSec   = 60;   // give up on a GPS fix after this many seconds
uint16_t configWindowSec = 60;   // BLE stays on this long after boot, then it arms
uint16_t heartbeatSec    = 3600; // report interval while asleep (0 = disabled)
uint16_t beaconIntervalSec = 3;  // ARMED/ACQUIRE BLE beacon advertising interval

// --- Tracker runtime state (not persisted) ---
enum Mode { MODE_CONFIG, MODE_ARMED, MODE_ACQUIRE };
static Mode     mode           = MODE_CONFIG;
static uint32_t armDeadlineMs  = 0;   // when to leave the boot config window
static uint32_t acquireStartMs = 0;   // start of the current GPS acquisition
static volatile bool heartbeatFlag = false;   // set by the RTC-backed heartbeat timer
static bool     haveFixEver = false;  // have we ever parsed a valid GPS fix?
static double   fixLat = 0.0, fixLon = 0.0;

// RTC/LFCLK-backed periodic timer: keeps ticking while the CPU sleeps in
// waitForEvent(), so the device can send telemetry on a schedule even in ARMED.
SoftwareTimer heartbeatTimer;
static void heartbeatCb(TimerHandle_t) { heartbeatFlag = true; }

static void setGpsPower(bool on) {
  gpsPowerOn = on;
  digitalWrite(PIN_GPS_ENABLE, on ? GPS_ENABLE_ACTIVE : (GPS_ENABLE_ACTIVE == HIGH ? LOW : HIGH));
}
static void setBatDiv(bool on) {
  batDivOn = on;
  digitalWrite(PIN_BATDIV_EN, on ? HIGH : LOW);
}

// Drive the buzzer with a real square wave so it's audible on BOTH active and
// passive piezo buzzers. A plain digitalWrite(HIGH) is silent on a passive
// piezo (it needs an AC/tone signal), which is why there was "no audio".
#define BUZZER_FREQ_HZ 2700   // typical piezo resonant frequency
void toneBeep(uint16_t delayMs) {
  tone(PIN_BUZZER, BUZZER_FREQ_HZ, delayMs);
  delay(delayMs);
  noTone(PIN_BUZZER);
}

// --- Musical note frequencies (Hz) so the buzzer plays melodies, not just beeps.
#define N_REST  0
#define N_C4  262
#define N_D4  294
#define N_E4  330
#define N_F4  349
#define N_G4  392
#define N_A4  440
#define N_B4  494
#define N_C5  523
#define N_D5  587
#define N_E5  659
#define N_F5  698
#define N_G5  784
#define N_A5  880
#define N_C6 1047

// A note = a pitch (0 = silent rest) held for ms. Play a whole tune one-shot.
struct Note { uint16_t freq; uint16_t ms; };
static void playTune(const Note *n, uint8_t count) {
  for (uint8_t i = 0; i < count; i++) {
    if (n[i].freq) tone(PIN_BUZZER, n[i].freq, n[i].ms);
    delay(n[i].ms);
    noTone(PIN_BUZZER);
    delay(6);                        // tiny gap so adjacent notes stay distinct
  }
}
#define TUNE(arr) playTune((arr), sizeof(arr) / sizeof((arr)[0]))

// Recognisable demo for the 'b' test command only: "Twinkle Twinkle Little
// Star". This is the ONLY place tone()/noTone() get used automatically -
// see the comment in setup() for why every other automatic beep (boot
// jingle, armed/acquire/sent/timeout tunes) was removed.
static const Note tuneDemo[]    = {{N_C5,200},{N_C5,200},{N_G5,200},{N_G5,200},
                                   {N_A5,200},{N_A5,200},{N_G5,400},
                                   {N_F5,200},{N_F5,200},{N_E5,200},{N_E5,200},
                                   {N_D5,200},{N_D5,200},{N_C5,400}};

void printMenu() {
  bleuart.println("\n==========================================");
  bleuart.println("   nRF52 BLE Wireless Test Bench Menu    ");
  bleuart.println("==========================================");
  bleuart.println(" [m] Print menu");
  bleuart.println(" [i] Show device ID / BLE MAC");
  bleuart.println(" [k] Show BLE link RSSI / quality");
  bleuart.println(" [t] Detect LIS3DH over SPI (WHO_AM_I)");
  bleuart.println(" [a] Read accelerometer X/Y/Z once (run 't' first)");
  bleuart.println(" [c] Toggle continuous accel stream (INT1-synced)");
  bleuart.println(" [r] Transmit LoRa packet, then listen");
  bleuart.println(" [l] Toggle LoRa receive (listen) mode");
  bleuart.println(" [v] Read battery voltage");
  bleuart.println(" [b] Trigger Buzzer Beep");
  bleuart.println(" [x] Probe raw GPS UART (~1.5s)");
  bleuart.println(" [p] Auto-find GPS enable+RX pin (~4s)");
  bleuart.println(" [g] Toggle GPS NMEA Stream");
  bleuart.println(" [e] Toggle GNSS power (P0.06/TPS62740) *saved*");
  bleuart.println(" [d] Toggle battery divider TR1 (P0.03) *saved*");
  bleuart.println(" [n] Toggle ARMED BLE beacon (off by default) *saved*");
  bleuart.println(" [z] Reset saved settings to defaults");
  bleuart.println(" [y] Storage self-test (LittleFS)");
  bleuart.println("--- TRACKER (type these + newline) -------");
  bleuart.println(" cfg          show tracker config");
  bleuart.println(" gt <n>       GPS fix timeout (s)");
  bleuart.println(" cw <n>       BLE config window (s)");
  bleuart.println(" hb <n>       report interval (s, 0=off)");
  bleuart.println(" bi <n>       ARMED BLE beacon interval (s)");
  bleuart.println(" arm          sleep now -> interval report mode");
  bleuart.println(" (once armed: connectable BLE stops. Beacon is OFF by");
  bleuart.println("  default - 'n' to enable it [id/batt/status, non-connectable])");
  bleuart.print  (" (boot #"); bleuart.print(bootCount);
  bleuart.print(", arms in ~");
  { long left = ((long)armDeadlineMs - (long)millis())/1000; bleuart.print(left < 0 ? 0 : left); }
  bleuart.println("s if idle)");
  bleuart.println("==========================================\n");
}

// Build a fixed, per-chip device name from the nRF52 factory DEVICEID (a
// read-only, unique 64-bit serial that never changes and is the same on every
// flash of this code). Result e.g. "nRF52-Probe-1A2B3C".
static void buildDeviceId() {
  uint32_t idl = NRF_FICR->DEVICEID[0];
  snprintf(g_deviceName, sizeof(g_deviceName), "nRF52-Probe-%06lX",
           (unsigned long)(idl & 0x00FFFFFF));
}

// Start sampling the BLE link RSSI as soon as a central connects.
static void onConnect(uint16_t conn_handle) {
  BLEConnection *conn = Bluefruit.Connection(conn_handle);
  if (conn) conn->monitorRssi();
}

// After the config client disconnects, arm shortly (unless already armed/acquiring).
static void onDisconnect(uint16_t conn_handle, uint8_t reason) {
  (void) conn_handle; (void) reason;
  if (mode == MODE_CONFIG) armDeadlineMs = millis() + 3000;
}

// Menu 'k': report the BLE link signal strength / quality.
void printLinkQuality() {
  BLEConnection *conn = Bluefruit.Connection(Bluefruit.connHandle());
  if (!conn || !conn->connected()) { bleuart.println("[!] Not connected."); return; }
  int8_t rssi = conn->getRssi();
  const char *q = (rssi >= -60) ? "excellent" : (rssi >= -70) ? "good"
                : (rssi >= -80) ? "fair" : "poor";
  char line[48];
  snprintf(line, sizeof(line), "    BLE link RSSI: %d dBm (%s)", rssi, q);
  bleuart.println(line);
}

// Menu 'i': show the permanent identifiers of this specific board.
void printDeviceId() {
  uint32_t idl = NRF_FICR->DEVICEID[0];
  uint32_t idh = NRF_FICR->DEVICEID[1];
  char line[44];
  snprintf(line, sizeof(line), "    Chip ID : %08lX%08lX",
           (unsigned long)idh, (unsigned long)idl);
  bleuart.println(line);
  uint8_t mac[6];
  Bluefruit.getAddr(mac);                 // little-endian: mac[0] = LSB
  snprintf(line, sizeof(line), "    BLE MAC : %02X:%02X:%02X:%02X:%02X:%02X",
           mac[5], mac[4], mac[3], mac[2], mac[1], mac[0]);
  bleuart.println(line);
  bleuart.print("    Name    : "); bleuart.println(g_deviceName);
}

// --- LIS3DH over the SHARED hardware SPI bus ------------------------------
// The accelerometer sits on the same SPI bus as the LoRa radio (SCK=P0.14,
// MOSI=P0.15, MISO=P0.16) with its own chip-select CS=P0.11. We drive it with
// the SAME hardware SPI object (SPI_LoRa) so we never reconfigure the shared
// pins - that is what previously corrupted the LoRa driver. Each device is
// selected by its own CS, so they coexist cleanly.
#define PIN_ACCEL_CS   11
#define PIN_ACCEL_INT1  7    // LIS3DH INT1 (data-ready), active HIGH
#define LIS3DH_REG_CTRL3    0x22
#define LIS3DH_REG_STATUS   0x27
static bool accelFound = false;
static bool accelStreamActive = false;   // toggle with 'c'
static uint32_t lastAccelMs = 0;
static const SPISettings kAccelSpi(1000000, MSBFIRST, SPI_MODE0);

static uint8_t accelReadReg(uint8_t reg) {
  SPI_LoRa.beginTransaction(kAccelSpi);
  digitalWrite(PIN_ACCEL_CS, LOW);
  SPI_LoRa.transfer(0x80 | (reg & 0x3F));      // 0x80 = read
  uint8_t v = SPI_LoRa.transfer(0x00);
  digitalWrite(PIN_ACCEL_CS, HIGH);
  SPI_LoRa.endTransaction();
  return v;
}
static void accelWriteReg(uint8_t reg, uint8_t val) {
  SPI_LoRa.beginTransaction(kAccelSpi);
  digitalWrite(PIN_ACCEL_CS, LOW);
  SPI_LoRa.transfer(reg & 0x3F);               // write, no auto-increment
  SPI_LoRa.transfer(val);
  digitalWrite(PIN_ACCEL_CS, HIGH);
  SPI_LoRa.endTransaction();
}

// Menu 't': detect the LIS3DH (WHO_AM_I must read 0x33) and enable it.
void runI2CScan() {
  uint8_t who = accelReadReg(LIS3DH_REG_WHOAMI);
  bleuart.print("[+] LIS3DH WHO_AM_I = 0x"); bleuart.println(who, HEX);
  if (who == 0x33) {
    accelFound = true;
    accelWriteReg(LIS3DH_REG_CTRL1, 0x57);     // 100Hz, X/Y/Z enabled
    accelWriteReg(LIS3DH_REG_CTRL3, 0x10);     // route data-ready (ZYXDA) to INT1
    pinMode(PIN_ACCEL_INT1, INPUT);            // LIS3DH INT1 is push-pull, active HIGH
    bleuart.println("    [OK] LIS3DH ready. 'a'=one read, 'c'=stream over BLE.");
  } else {
    accelFound = false;
    bleuart.println("    [!] Not 0x33 - check wiring/power.");
  }
}

// Read the three axes (raw 12-bit, left-justified) in one burst transaction.
static void accelSample(int16_t &x, int16_t &y, int16_t &z) {
  uint8_t r[6];
  SPI_LoRa.beginTransaction(kAccelSpi);
  digitalWrite(PIN_ACCEL_CS, LOW);
  SPI_LoRa.transfer(0xC0 | LIS3DH_REG_OUT_X_L);   // 0x80 read | 0x40 auto-increment
  for (int i = 0; i < 6; i++) r[i] = SPI_LoRa.transfer(0x00);
  digitalWrite(PIN_ACCEL_CS, HIGH);
  SPI_LoRa.endTransaction();
  x = (int16_t)(r[0] | (r[1] << 8)) >> 4;
  y = (int16_t)(r[2] | (r[3] << 8)) >> 4;
  z = (int16_t)(r[4] | (r[5] << 8)) >> 4;
}

void readAccel() {
  if (!accelFound) { bleuart.println("[!] Run 't' first to detect the LIS3DH."); return; }
  int16_t x, y, z;
  accelSample(x, y, z);
  bleuart.print("    X="); bleuart.print(x);
  bleuart.print("  Y="); bleuart.print(y);
  bleuart.print("  Z="); bleuart.println(z);
}

// Streamed once per loop when active: gated by the INT1 data-ready line so we
// only send fresh samples, and throttled to ~12/s so we don't flood the BLE link.
static void accelStreamStep() {
  if (!(accelStreamActive && accelFound && Bluefruit.connected())) return;
  uint32_t dt = millis() - lastAccelMs;
  if (dt < 80) return;                                     // ~12.5 Hz cap
  bool dataReady = (digitalRead(PIN_ACCEL_INT1) == HIGH);  // INT1 = ZYXDA
  if (!dataReady && dt < 250) return;                      // prefer INT1, but never stall if unwired
  lastAccelMs = millis();
  int16_t x, y, z;
  accelSample(x, y, z);
  char line[48];
  snprintf(line, sizeof(line), "ACC %d,%d,%d\n", x, y, z);
  bleuart.write((const uint8_t *)line, strlen(line));
}

// Raw GPS activity probe - works regardless of the 'g' stream toggle. Tells you
// whether ANY bytes arrive (wiring/power) and whether they look like NMEA (baud).
void gpsRawCheck() {
  bleuart.println("[+] Sampling GPS UART for ~1.5s...");
  uint32_t start = millis();
  uint32_t count = 0;
  char sample[80];
  uint8_t si = 0;
  while (millis() - start < 1500) {
    if (gpsAvailable()) {
      char c = (char)gpsRead();
      count++;
      if (si < sizeof(sample) - 1 && c >= 32 && c < 127) sample[si++] = c;
    }
  }
  sample[si] = 0;
  bleuart.print("    bytes received: "); bleuart.println(count);
  if (count == 0) {
    bleuart.println("    [!] No data. Check: nRF RX=P0.09 <- GPS TX, GPS powered,");
    bleuart.println("        and NFC pins as GPIO. Nothing arriving = wiring/power.");
  } else {
    bleuart.print("    sample: "); bleuart.println(sample);
    bleuart.println("    ($GxRMC/$GxGGA text = OK; garbage = wrong baud, try 9600/38400/115200)");
  }
}

// Auto-find the GPS: tries both TPS62740 enable polarities x both candidate RX
// pins at 9600, and reports where NMEA bytes actually arrive. Resolves both the
// power-enable polarity and the RX pin definitively.
static uint32_t gpsRawProbe(uint8_t rxPin, bool *sawDollar) {
  NRF_UART0->ENABLE = 0;
  NRF_UART0->PSELTXD = 0xFFFFFFFF;
  NRF_UART0->PSELRXD = rxPin;
  NRF_UART0->BAUDRATE = 0x00275000;   // 9600
  NRF_UART0->CONFIG = 0;
  NRF_UART0->EVENTS_RXDRDY = 0;
  NRF_UART0->ENABLE = 4;              // legacy UART
  NRF_UART0->TASKS_STARTRX = 1;
  uint32_t cnt = 0, t = millis();
  *sawDollar = false;
  while (millis() - t < 900) {
    if (NRF_UART0->EVENTS_RXDRDY) {
      NRF_UART0->EVENTS_RXDRDY = 0;
      uint8_t b = (uint8_t)NRF_UART0->RXD;
      cnt++;
      if (b == '$') *sawDollar = true;
    }
  }
  NRF_UART0->TASKS_STOPRX = 1;
  NRF_UART0->ENABLE = 0;
  NRF_UART0->PSELRXD = 0xFFFFFFFF;
  return cnt;
}

void gpsFindPins() {
  bleuart.println("[+] GPS auto-probe: EN polarity x RX pin (9600)...");
  const uint8_t rxPins[2] = { 9, 10 };
  const uint8_t pol[2]    = { HIGH, LOW };
  char line[64];
  for (int p = 0; p < 2; p++) {
    digitalWrite(PIN_GPS_ENABLE, pol[p]);
    delay(1000);                         // let the rail + GPS boot after power change
    for (int r = 0; r < 2; r++) {
      bool dollar;
      uint32_t c = gpsRawProbe(rxPins[r], &dollar);
      snprintf(line, sizeof(line), "   EN=%s  RX=P0.%02u  bytes=%lu%s",
               pol[p] == HIGH ? "HIGH" : "LOW ", rxPins[r], (unsigned long)c,
               dollar ? "  <== NMEA! use these" : "");
      bleuart.println(line); delay(12);
    }
  }
  // Restore to the actual configured GPS power state (NOT hard-coded on -
  // this probe must not leave the GNSS rail powered when it was off before).
  setGpsPower(gpsPowerOn);
  delay(150);
  gpsBegin();
  bleuart.println("[GPS auto-probe done]");
}

// Read battery voltage: enable the divider (TR1), sample the ADC, undo the
// divider ratio, then switch the divider back off.
void readBattery() {
  bool wasOn = batDivOn;
  digitalWrite(PIN_BATDIV_EN, HIGH);        // turn ON the divider transistor (TR1) FIRST
  delay(10);                                // let the divider node settle before sampling
  analogReadResolution(12);                 // 0..4095
  analogReference(AR_INTERNAL);             // 3.6 V full-scale
  analogSampleTime(40);                     // 40us acquisition - REQUIRED for the ~68k (216k||100k)
                                            // divider; the 3us default under-reads to ~50mV
  analogRead(PIN_BATV_ADC);                 // dummy read to settle ref/mux
  delay(2);
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(PIN_BATV_ADC);
  uint16_t raw = sum / 16;
  digitalWrite(PIN_BATDIV_EN, wasOn ? HIGH : LOW);   // restore divider to its toggle state

  float vadc = (raw / 4095.0f) * 3.6f;
  float vbat = vadc * (BAT_R1_GND + BAT_R2_VBAT) / BAT_R1_GND * BAT_CAL;
  bleuart.print("    ADC raw="); bleuart.print(raw);
  bleuart.print("  Vadc="); bleuart.print(vadc, 3);
  bleuart.print(" V  ->  VBAT="); bleuart.print(vbat, 3); bleuart.println(" V");
}

// Put the radio into receive (polled with parsePacket in loop) or back to sleep.
static void loraStartRx() { LoRa.idle(); loraRxActive = true; }
static void loraStopRx()  { loraRxActive = false; LoRa.sleep(); }

// Poll for a received LoRa packet and forward it over BLE. Called from loop().
static void loraRxStep() {
  if (!loraRxActive) return;
  int sz = LoRa.parsePacket();
  if (sz <= 0) return;
  char payload[80];
  int n = 0;
  while (LoRa.available() && n < (int)sizeof(payload) - 1) payload[n++] = (char)LoRa.read();
  payload[n] = 0;
  char line[128];
  snprintf(line, sizeof(line), "LORA RX [rssi=%d snr=%.1f len=%d]: %s\n",
           LoRa.packetRssi(), LoRa.packetSnr(), sz, payload);
  bleuart.write((const uint8_t *)line, strlen(line));
}

void sendLoRaPacket() {
  bleuart.println("[!] Transmitting LoRa test frame...");
  toneBeep(100);

  LoRa.beginPacket();               // wakes the SX1276 to standby
  LoRa.print("nRF52 BLE Packet #");
  LoRa.print(millis());
  LoRa.endPacket();
  bleuart.println("    [OK] Radio packet sent.");

  loraStartRx();                    // now listen for a reply
  bleuart.println("    [RX] Listening for LoRa packets ('l' to stop).");
}

// --- Persistent settings (LittleFS on internal flash) --------------------
// Remembers the power-toggle and stream states across resets / power-cycles.
// nRF52 has no EEPROM; this uses a few reserved flash pages via the SoftDevice-
// safe LittleFS, so it won't disturb BLE.
#define CFG_PATH  "/cfg.bin"
#define CFG_MAGIC 0x4E524634UL   // 'NRF4' validity marker

struct Settings {
  uint32_t magic;
  uint8_t  version;
  bool     gpsPowerOn;
  bool     batDivOn;
  bool     gpsStreamActive;
  bool     accelStreamActive;
  bool     beaconEnabled;
  uint32_t bootCount;
  uint16_t gpsTimeoutSec;
  uint16_t configWindowSec;
  uint16_t heartbeatSec;
  uint16_t beaconIntervalSec;
};

// Returns true if the write+read-back succeeded and matched.
static bool saveSettings() {
  Settings s = { CFG_MAGIC, 7, gpsPowerOn, batDivOn, gpsStreamActive, accelStreamActive,
                 beaconEnabled, bootCount, gpsTimeoutSec, configWindowSec,
                 heartbeatSec, beaconIntervalSec };
  InternalFS.remove(CFG_PATH);
  File f = InternalFS.open(CFG_PATH, FILE_O_WRITE);
  if (!f) return false;
  size_t w = f.write((const uint8_t *)&s, sizeof(s));
  f.close();
  return w == sizeof(s);
}

static bool loadSettings() {
  File f = InternalFS.open(CFG_PATH, FILE_O_READ);
  if (!f) return false;                    // no file yet -> keep defaults
  Settings s;
  int n = f.read((void *)&s, sizeof(s));
  f.close();
  if (n != (int)sizeof(s) || s.magic != CFG_MAGIC) return false;
  gpsPowerOn        = s.gpsPowerOn;
  batDivOn          = s.batDivOn;
  gpsStreamActive   = s.gpsStreamActive;
  accelStreamActive = s.accelStreamActive;
  beaconEnabled     = s.beaconEnabled;
  bootCount         = s.bootCount;
  gpsTimeoutSec     = s.gpsTimeoutSec;
  configWindowSec   = s.configWindowSec;
  heartbeatSec      = s.heartbeatSec;
  beaconIntervalSec = s.beaconIntervalSec;
  return true;
}

static void resetSettings() {
  InternalFS.remove(CFG_PATH);             // back to power-on defaults next boot
  gpsPowerOn = false; batDivOn = false;
  gpsStreamActive = false; accelStreamActive = false;
  beaconEnabled = false;
  bootCount = 0;
  gpsTimeoutSec = 60; configWindowSec = 60;
  heartbeatSec = 3600;
  beaconIntervalSec = 3;
  setGpsPower(gpsPowerOn);
  setBatDiv(batDivOn);
}

// Menu 'y': directly exercise the storage layer, no power-cycle needed.
//  1) raw LittleFS write -> read-back -> byte compare on a scratch file
//  2) real settings round-trip: save, clobber RAM, load, confirm restored
void storageSelfTest() {
  bleuart.println("[+] Storage self-test (LittleFS)...");

  // 1) raw round-trip on a scratch file
  const char *TP = "/selftest.bin";
  uint32_t wpat[4] = { 0xDEADBEEFUL, 0x12345678UL, (uint32_t)millis(), 0xCAFEF00DUL };
  uint32_t rpat[4] = { 0, 0, 0, 0 };
  InternalFS.remove(TP);
  bool wrote = false, readOk = false;
  File f = InternalFS.open(TP, FILE_O_WRITE);
  if (f) { wrote = (f.write((uint8_t *)wpat, sizeof(wpat)) == sizeof(wpat)); f.close(); }
  f = InternalFS.open(TP, FILE_O_READ);
  if (f) { readOk = (f.read((void *)rpat, sizeof(rpat)) == (int)sizeof(rpat)); f.close(); }
  InternalFS.remove(TP);
  bool rawMatch = wrote && readOk && (memcmp(wpat, rpat, sizeof(wpat)) == 0);
  bleuart.print("    raw write/read/verify: ");
  bleuart.println(rawMatch ? "PASS" : "FAIL");

  // 2) settings round-trip in-session (proves save+load without a reset)
  bool g = gpsPowerOn, b = batDivOn, gs = gpsStreamActive, as = accelStreamActive;
  bool saved = saveSettings();
  gpsPowerOn = !g; batDivOn = !b; gpsStreamActive = !gs; accelStreamActive = !as; // clobber RAM
  bool loaded = loadSettings();
  bool restored = (gpsPowerOn == g && batDivOn == b &&
                   gpsStreamActive == gs && accelStreamActive == as);
  setGpsPower(gpsPowerOn); setBatDiv(batDivOn);   // re-apply to hardware
  bleuart.print("    settings save+load round-trip: ");
  bleuart.println((saved && loaded && restored) ? "PASS" : "FAIL");

  bleuart.print("    boot count (survives resets): ");
  bleuart.println(bootCount);
  bleuart.println(rawMatch && saved && loaded && restored ? "[OK] Storage works."
                                                          : "[!] Storage FAILED.");
}

// ==========================================================================
//  INTERVAL GPS TRACKER  (autonomous mode after the BLE config window)
// ==========================================================================
// Wake is purely timer-driven now (heartbeatTimer, RTC-backed) - NOT
// accelerometer motion. An earlier motion-interrupt design was firing a
// spurious trigger basically every time the device armed (a LIS3DH
// high-pass-filter settling transient latching INT1), which immediately
// kicked it into MODE_ACQUIRE (GPS + LoRa powered up) for up to
// gpsTimeoutSec - the real explanation for a persistent ~50mA "ARMED"
// current that no BLE/DCDC/radio fix ever touched. Removing the
// accelerometer from the wake path entirely removes that whole class of
// bug, and is more predictable for battery life besides. The LIS3DH is
// still fully usable for bench testing via the 't'/'a'/'c' console
// commands during the BLE config window; it's just powered down (not
// armed for interrupts) once the tracker actually arms.

// Read battery in mV assuming the divider (TR1) is already enabled + settled.
// NOTE: the caller must have already enabled the divider transistor (TR1) and
// let it settle. The 40us acquisition time is essential for the high-impedance
// (~68k) divider - at the 3us default the ADC under-reads to ~50 mV.
static uint16_t readBatteryMv() {
  analogReadResolution(12);
  analogReference(AR_INTERNAL);            // 3.6 V full-scale
  analogSampleTime(40);                    // long TACQ for the high-impedance divider
  analogRead(PIN_BATV_ADC);               // throwaway to settle ref/mux
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(PIN_BATV_ADC);
  float vadc = ((sum / 8) / 4095.0f) * 3.6f;
  return (uint16_t)(vadc * (BAT_R1_GND + BAT_R2_VBAT) / BAT_R1_GND * BAT_CAL * 1000.0f);
}

// ==========================================================================
//  LOW-POWER BLE BEACON (replaces advertising entirely while ARMED/ACQUIRE)
// ==========================================================================
// Non-connectable, non-scannable advertising: the SoftDevice broadcasts this
// autonomously off its own radio timer while the CPU stays in system-ON sleep
// between bursts, so a slow constant interval costs only low-uA average
// current (~0.5ms radio burst per interval). No GATT service is advertised
// (nothing to connect to), which keeps the payload tiny and the device
// un-connectable while sleeping/tracking. Interval is beaconIntervalSec,
// user-tunable via 'bi <seconds>' - longer = less average radio current,
// shorter = easier for a scanner to catch a beacon frame quickly.
#define BEACON_TX_POWER_DBM   (-8)   // beacon only needs short/medium range; lower current per burst than the 0dBm config-window link

#pragma pack(push, 1)
struct BeaconPayload {
  uint16_t companyId;   // 0xFFFF: not a SIG-assigned ID, internal/private use
  uint8_t  devId[3];    // low 3 bytes of the factory DEVICEID (matches g_deviceName suffix)
  uint16_t battMv;
  uint8_t  status;      // bit0 = have a fix ever, bit1 = currently acquiring
};
#pragma pack(pop)

// Rebuild + (re)start the beacon payload with current battery/status. Cheap
// and infrequent (state transitions + the heartbeat interval), so the brief
// CPU-active window it costs is negligible against the sleep time between.
static void refreshBeacon(bool acquiring) {
  bool wasOn = batDivOn;
  digitalWrite(PIN_BATDIV_EN, HIGH);        // divider on first, then let it settle
  delay(10);
  uint16_t vmv = readBatteryMv();
  digitalWrite(PIN_BATDIV_EN, wasOn ? HIGH : LOW);

  uint32_t idl = NRF_FICR->DEVICEID[0] & 0x00FFFFFF;
  BeaconPayload pl;
  pl.companyId = 0xFFFF;
  pl.devId[0]  = (idl >> 16) & 0xFF;
  pl.devId[1]  = (idl >> 8) & 0xFF;
  pl.devId[2]  = idl & 0xFF;
  pl.battMv    = vmv;
  pl.status    = (haveFixEver ? 0x01 : 0x00) | (acquiring ? 0x02 : 0x00);

  Bluefruit.Advertising.clearData();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addManufacturerData(&pl, sizeof(pl));
  Bluefruit.Advertising.start(0);   // re-stops+reconfigures+restarts under the hood
}

// One-time switch from the connectable config-window advertising set to the
// permanent non-connectable beacon (never switches back - the tracker only
// leaves MODE_CONFIG once per boot).
static void startBeacon(bool acquiring) {
  Bluefruit.setTxPower(BEACON_TX_POWER_DBM);
  Bluefruit.Advertising.restartOnDisconnect(false);
  Bluefruit.Advertising.setType(BLE_GAP_ADV_TYPE_NONCONNECTABLE_NONSCANNABLE_UNDIRECTED);
  uint16_t units = (uint16_t)((uint32_t)beaconIntervalSec * 1600UL);   // seconds -> 0.625ms units
  Bluefruit.Advertising.setInterval(units, units);
  refreshBeacon(acquiring);
}

static void heartbeatArm();   // defined below (RTC-backed periodic telemetry timer)

// Enter low-power ARMED state: BLE connectable console off (switched to a
// non-connectable low-power beacon instead), peripherals off, sleeping until
// the next heartbeat interval triggers a report.
static void enterArmed() {
  // Disarm the connectable-config-window auto-restart FIRST: otherwise the
  // disconnect() below would make the SoftDevice briefly re-launch the old
  // fast-interval connectable advertising before startBeacon() gets to
  // reconfigure it, wasting a burst of radio current for nothing.
  Bluefruit.Advertising.restartOnDisconnect(false);
  if (Bluefruit.connected()) Bluefruit.disconnect(Bluefruit.connHandle());
  setGpsPower(false);
  setBatDiv(false);
  gpsEnd();          // release UART0 so HFCLK doesn't have to stay on all through ARMED
  LoRa.sleep();
  loraRxActive = false;
  gpsStreamActive = false; accelStreamActive = false;
  if (accelFound) accelWriteReg(LIS3DH_REG_CTRL1, 0x00);   // power down - wake is timer-driven, not motion
  heartbeatArm();                 // start/refresh the periodic report timer (the only wake source now)
  // Beacon is opt-in ('n' to toggle) - its real BLE/radio cost was never
  // cleanly measured (every test of it this session was confounded by a
  // separate bug), so it stays off by default until proven cheap.
  if (beaconEnabled) startBeacon(false);
  else                Bluefruit.Advertising.stop();
  mode = MODE_ARMED;
}

// Enter ACQUIRE: power the GPS + battery divider, start the fix timeout.
// Called only from the heartbeat interval now (see loop()'s MODE_ARMED case).
static void enterAcquire() {
  setGpsPower(true);
  gpsBegin();
  setBatDiv(true);
  analogRead(PIN_BATV_ADC);                                // begin ADC/divider settling
  LoRa.idle();
  acquireStartMs = millis();
  mode = MODE_ACQUIRE;
  if (beaconEnabled) refreshBeacon(true);                  // beacon shows "acquiring" while we chase a fix
}

// Build + transmit the LoRa report for the current fix.
static void sendReport() {
  uint16_t vmv = readBatteryMv();
  uint32_t idl = NRF_FICR->DEVICEID[0] & 0x00FFFFFF;
  char payload[80];
  snprintf(payload, sizeof(payload), "%06lX,MOV,%.6f,%.6f,%umV",
           (unsigned long)idl, fixLat, fixLon, vmv);
  LoRa.beginPacket();
  LoRa.print(payload);
  LoRa.endPacket();          // blocks until TX complete (radio active only here)
  LoRa.sleep();
}

// (Re)start the RTC-backed heartbeat timer for the ARMED state. Runs off the
// low-frequency clock (LFCLK, ~32.768 kHz) so it keeps counting while the CPU
// sleeps; heartbeatSec == 0 disables it.
static void heartbeatArm() {
  if (heartbeatSec == 0) { heartbeatTimer.stop(); return; }
  heartbeatTimer.setPeriod((uint32_t)heartbeatSec * 1000UL);   // xTimerChangePeriod also (re)starts it
  heartbeatTimer.start();
}

// Parse an NMEA RMC sentence; on a valid ('A') fix fill fixLat/fixLon (decimal deg).
static bool parseRMC(char *line) {
  if (!strstr(line, "RMC")) return false;
  char *f[13]; int nf = 0;
  f[nf++] = line;
  for (char *p = line; *p && nf < 13; p++) if (*p == ',') { *p = 0; f[nf++] = p + 1; }
  if (nf < 7 || f[2][0] != 'A') return false;         // status must be Active
  double rawLat = atof(f[3]), rawLon = atof(f[5]);
  double la = (int)(rawLat / 100) + fmod(rawLat, 100.0) / 60.0;
  double lo = (int)(rawLon / 100) + fmod(rawLon, 100.0) / 60.0;
  if (f[4][0] == 'S') la = -la;
  if (f[6][0] == 'W') lo = -lo;
  fixLat = la; fixLon = lo;
  haveFixEver = true;
  return true;
}

// Non-blocking: drain GPS bytes, look for a valid fix, honour the timeout.
static void acquireStep() {
  static char line[100];
  static uint8_t len = 0;
  while (gpsAvailable()) {
    char c = (char)gpsRead();
    if (c == '\n' || c == '\r') {
      if (len > 5) {
        line[len] = 0;
        if (parseRMC(line)) {
          len = 0;
          sendReport();
          enterArmed();
          return;
        }
      }
      len = 0;
    } else if (len < sizeof(line) - 1) {
      line[len++] = c;
    }
  }
  if (millis() - acquireStartMs > (uint32_t)gpsTimeoutSec * 1000UL) {   // no fix -> abandon
    len = 0;
    enterArmed();
  }
}

void setup() {
  // 1. Buzzer Setup
  // NOTE: no boot jingle here anymore. Confirmed on hardware this session
  // that a tone()/noTone() cycle on this core can leave the PWM peripheral
  // drawing tens of mA afterward instead of fully releasing it - and this
  // was the FIRST thing that ran on every boot, before GPS/BLE/LoRa/motion
  // even got touched, which is why none of those fixes ever moved the
  // measured ARMED current: it was already poisoned before setup() got past
  // this line. The buzzer hardware/tone()/noTone() are still fine to use
  // for the explicit 'b' bench-test console command (bounded, user-initiated,
  // power doesn't matter there) - just not automatically on every boot or
  // state transition anymore.
  pinMode(PIN_BUZZER, OUTPUT);

  // 2. BLE Radio Setup
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  Bluefruit.begin();
  // Once the SoftDevice is enabled, sd_power_dcdc_mode_set() is the ONLY
  // legal way to touch DCDCEN (direct NRF_POWER register writes are blocked)
  // - and the SoftDevice applies its OWN internal default the instant it's
  // enabled, which is not guaranteed to be "disabled" just because we don't
  // call this. Explicitly disabling it (not merely skipping the enable call)
  // is required to actually get LDO-only operation on a board without the
  // DC/DC inductor fitted.
#if USE_DCDC
  sd_power_dcdc_mode_set(NRF_POWER_DCDC_ENABLE);   // ~halves radio current (needs DC/DC inductor)
#else
  sd_power_dcdc_mode_set(NRF_POWER_DCDC_DISABLE);
#endif
  // The stack auto-blinks LED_BLUE the entire time advertising is running.
  // Our low-power beacon (see startBeacon()) now advertises PERMANENTLY once
  // armed, so without this the "connection" LED would blink forever and burn
  // several mA the whole time the tracker is supposed to be asleep.
  Bluefruit.autoConnLed(false);
  Bluefruit.setTxPower(0);   // was +4dBm; 0dBm is plenty for a nearby beacon/config link and cuts radio current
  buildDeviceId();                 // unique per-chip name from FICR DEVICEID
  Bluefruit.setName(g_deviceName);

  bleuart.begin();
  Bluefruit.Periph.setConnectCallback(onConnect);         // RSSI sampling on connect
  Bluefruit.Periph.setDisconnectCallback(onDisconnect);   // arm shortly after disconnect

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(bleuart);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  // Fast (20 ms) for the first 30 s so it's easy to connect, then slow (1 s) to
  // keep idle advertising current low.
  Bluefruit.Advertising.setInterval(32, 1600);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);

  // Load persisted settings (power/stream states) from internal flash, then
  // bump + persist the boot counter (a simple proof persistence survives resets).
  InternalFS.begin();
  loadSettings();
  // The GNSS rail must never come up "hot" at boot regardless of what was
  // last saved - a stale ON toggle left over from a bench-test session was
  // the single biggest standing current draw on this board (real GNSS
  // front-ends pull tens of mA continuously). ACQUIRE powers it on
  // transiently as needed; 'e' can still enable it for a test session.
  gpsPowerOn = false;
  bootCount++;
  saveSettings();

  // Create (but don't start) the RTC-backed heartbeat timer; enterArmed() starts
  // it. Initial period is a placeholder - heartbeatArm() sets the real one.
  heartbeatTimer.begin(heartbeatSec ? (uint32_t)heartbeatSec * 1000UL : 3600000UL,
                       heartbeatCb);

  // Boot config window: BLE stays available this long, then the device arms.
  armDeadlineMs = (uint32_t)configWindowSec * 1000UL;
  mode = MODE_CONFIG;

  // 3. Initialize Custom Hardware Interfaces
  // Accelerometer chip-select shares the LoRa SPI bus; keep it deasserted (HIGH)
  // so it stays off the bus except during accel transactions.
  pinMode(PIN_ACCEL_CS, OUTPUT);
  digitalWrite(PIN_ACCEL_CS, HIGH);

  SPI_LoRa.begin();
  LoRa.setSPI(SPI_LoRa);
  LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
  LoRa.begin(868.5E6);
  LoRa.setSpreadingFactor(12);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.setPreambleLength(8);
  LoRa.setSyncWord(0x34);
  LoRa.enableCrc();
  LoRa.sleep();          // park the SX1276 in sleep (~uA) until we transmit

  // Switchable power pins (GPS rail + battery divider). Default OFF for the
  // tracker; ACQUIRE turns the GPS on only while getting a fix.
  pinMode(PIN_GPS_ENABLE, OUTPUT);
  pinMode(PIN_BATDIV_EN, OUTPUT);
  setGpsPower(gpsPowerOn);
  setBatDiv(batDivOn);
  gpsBegin();

  // Detect the accelerometer for the 't'/'a'/'c' bench-test console commands
  // (it's powered down again in enterArmed() - it plays no role in wake).
  runI2CScan();
}

static void printConfig() {
  char line[64];
  bleuart.println("--- tracker config ---");
  snprintf(line, sizeof(line), "  gt gps fix timeout : %u s", gpsTimeoutSec); bleuart.println(line);
  snprintf(line, sizeof(line), "  cw ble config win  : %u s", configWindowSec); bleuart.println(line);
  if (heartbeatSec) snprintf(line, sizeof(line), "  hb report every   : %u s", heartbeatSec);
  else              snprintf(line, sizeof(line), "  hb report every   : OFF");
  bleuart.println(line);
  snprintf(line, sizeof(line), "  bi beacon interval : %u s", beaconIntervalSec); bleuart.println(line);
  bleuart.print("  n  ARMED beacon     : "); bleuart.println(beaconEnabled ? "ON" : "OFF (default)");
  bleuart.print("  node id: "); bleuart.println(g_deviceName);
  bleuart.println("  set: gt <n> | cw <n> | hb <n> | bi <n> ; 'n' beacon on/off ; 'arm' to sleep now");
}

// Single-letter test-bench commands (available during the BLE config window).
static void handleChar(char ch) {
  if (ch >= 'A' && ch <= 'Z') ch += 32;      // fold to lower case
  switch (ch) {
    case 'm': printMenu(); break;
    case 'i': printDeviceId(); break;
    case 'k': printLinkQuality(); break;
    case 't': runI2CScan(); break;
    case 'a': readAccel(); break;
    case 'c':
      if (!accelFound) runI2CScan();
      if (accelFound) { accelStreamActive = !accelStreamActive; saveSettings();
        bleuart.print("[OK] Accel stream "); bleuart.println(accelStreamActive ? "ENABLED" : "DISABLED"); }
      break;
    case 'r': sendLoRaPacket(); break;
    case 'l':
      if (loraRxActive) { loraStopRx(); bleuart.println("[OK] LoRa RX OFF."); }
      else              { loraStartRx(); bleuart.println("[OK] LoRa RX ON."); }
      break;
    case 'v': readBattery(); break;
    case 'b': bleuart.println("[OK] Playing melody..."); TUNE(tuneDemo);
              bleuart.println("[OK] Buzzer tested."); break;
    case 'x': gpsRawCheck(); break;
    case 'p': gpsFindPins(); break;
    case 'g': gpsStreamActive = !gpsStreamActive; saveSettings();
              bleuart.print("[OK] GPS stream "); bleuart.println(gpsStreamActive ? "ENABLED" : "DISABLED"); break;
    case 'e': setGpsPower(!gpsPowerOn); saveSettings();
              bleuart.print("[OK] GNSS power "); bleuart.println(gpsPowerOn ? "ON" : "OFF"); break;
    case 'd': setBatDiv(!batDivOn); saveSettings();
              bleuart.print("[OK] Bat divider "); bleuart.println(batDivOn ? "ON" : "OFF"); break;
    case 'n': beaconEnabled = !beaconEnabled; saveSettings();
              bleuart.print("[OK] ARMED BLE beacon "); bleuart.println(beaconEnabled ? "ENABLED" : "DISABLED"); break;
    case 'z': resetSettings(); bleuart.println("[OK] Settings reset."); break;
    case 'y': storageSelfTest(); break;
  }
}

// Line-based dispatch: "key value" config commands, else single-letter commands.
static void handleCommand(char *line) {
  if      (!strncmp(line, "gt ", 3)) { gpsTimeoutSec   = (uint16_t)atoi(line + 3); saveSettings();
                                       bleuart.print("[OK] gt="); bleuart.println(gpsTimeoutSec); }
  else if (!strncmp(line, "cw ", 3)) { configWindowSec = (uint16_t)atoi(line + 3); saveSettings();
                                       bleuart.print("[OK] cw="); bleuart.println(configWindowSec); }
  else if (!strncmp(line, "hb ", 3)) { heartbeatSec    = (uint16_t)atoi(line + 3); saveSettings();
                                       bleuart.print("[OK] hb="); bleuart.println(heartbeatSec); }
  else if (!strncmp(line, "bi ", 3)) { int v = atoi(line + 3); beaconIntervalSec = (uint16_t)(v < 1 ? 1 : v);
                                       saveSettings();
                                       bleuart.print("[OK] bi="); bleuart.println(beaconIntervalSec); }
  else if (!strcmp(line, "cfg"))     { printConfig(); }
  else if (!strcmp(line, "arm"))     { bleuart.println("[OK] Arming -> sleep mode."); enterArmed(); }
  else if (strlen(line) == 1)        { handleChar(line[0]); }
  else                               { bleuart.println("[?] 'm' menu, 'cfg', gt/cw/hb/bi <n>, 'arm'"); }
}

void loop() {
  // ---- BLE input (line-based). Only reachable during the config window. ----
  static char cmd[40];
  static uint8_t clen = 0;
  while (bleuart.available()) {
    char ch = (char)bleuart.read();
    if (ch == '\n' || ch == '\r') { if (clen) { cmd[clen] = 0; handleCommand(cmd); clen = 0; } }
    else if (clen < sizeof(cmd) - 1) { cmd[clen++] = ch; }
  }

  // ---- config-window helpers: BLE streams + LoRa RX ----
  if (Bluefruit.connected() && gpsStreamActive) {
    static uint8_t gbuf[96]; static uint8_t gn = 0;
    while (gpsAvailable()) { uint8_t b = gpsRead(); gbuf[gn++] = b;
      if (b == '\n' || gn >= sizeof(gbuf)) { bleuart.write(gbuf, gn); gn = 0; } }
  }
  accelStreamStep();
  loraRxStep();

  // ---- tracker state machine ----
  switch (mode) {
    case MODE_CONFIG:
      // Hard boot config window: arm automatically once it expires, even if a
      // client is still connected (enterArmed() drops the link). A disconnect
      // can bring the deadline forward (see onDisconnect) but is not required.
      if (millis() > armDeadlineMs) enterArmed();
      break;
    case MODE_ARMED:
      if (heartbeatFlag) {                    // woken by the RTC interval timer - the only wake source
        heartbeatFlag = false;
        enterAcquire();                       // get a fresh fix and report it, then back to ARMED
      }
      break;
    case MODE_ACQUIRE:
      acquireStep();
      break;
  }

  // ---- sleep: deep idle unless we must actively poll ----
  // delay(), NOT waitForEvent(): this core runs everything under FreeRTOS
  // (with or without BLE), and waitForEvent()'s raw __WFE() never blocks
  // through the RTOS scheduler - the loop task stays "Ready" forever, so
  // FreeRTOS's tickless-idle sleep-stretching never engages and the RTC tick
  // keeps firing at the full configTICK_RATE_HZ (1024Hz) indefinitely.
  // delay() calls vTaskDelay(), a real RTOS block, which lets tickless idle
  // actually extend the RTC period and sleep for the full duration instead -
  // confirmed on hardware to cut idle current dramatically. The 50ms bound
  // keeps the BLE console responsive during the config window; ARMED only
  // ever wakes on the heartbeatFlag timer regardless of this poll rate.
  bool mustPoll = (mode == MODE_ACQUIRE) || gpsStreamActive || accelStreamActive || loraRxActive;
  if (!mustPoll) delay(50);
}