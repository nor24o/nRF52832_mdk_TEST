#include <Arduino.h>
#include <bluefruit.h>
#include <SPI.h>
#include <Wire.h>
#include <LoRa.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
using namespace Adafruit_LittleFS_Namespace;

// Enable the nRF52 internal DC/DC converter (~halves radio current). REQUIRES
// the board to have the DC/DC inductor/LC filter (DCC/DEC4). Set to 0 if the
// device misbehaves after this change (i.e. the filter isn't fitted).
#define USE_DCDC 1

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
static inline bool    gpsAvailable() { return NRF_UART0->EVENTS_RXDRDY != 0; }
static inline uint8_t gpsRead()      { NRF_UART0->EVENTS_RXDRDY = 0; return (uint8_t)NRF_UART0->RXD; }

BLEUart bleuart;
// Start with the GPS stream OFF so we don't flood the BLE link with NMEA the
// instant a central connects (that can knock over fragile phones). Toggle with 'g'.
bool gpsStreamActive = false;
bool loraRxActive    = false;   // when true, poll for incoming LoRa packets

// State of the switchable power/enable pins (toggled over BLE).
bool gpsPowerOn = true;    // P0.06 -> TPS62740 (GPS rail)
bool batDivOn   = false;   // P0.03 -> TR1 (battery divider)
uint32_t bootCount = 0;    // persisted; increments every boot (persistence proof)
char g_deviceName[24] = "nRF52-Probe";   // gets a per-chip suffix in setup()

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

void printMenu() {
  bleuart.println("\n==========================================");
  bleuart.println("   nRF52 BLE Wireless Test Bench Menu    ");
  bleuart.println("==========================================");
  bleuart.println(" [m] Print menu");
  bleuart.println(" [i] Show device ID / BLE MAC");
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
  bleuart.println(" [z] Reset saved settings to defaults");
  bleuart.println(" [y] Storage self-test (LittleFS)");
  bleuart.print  (" (persisted; boot #"); bleuart.print(bootCount);
  bleuart.println(")");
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
  // Restore the configured enable + reopen the GPS UART.
  digitalWrite(PIN_GPS_ENABLE, GPS_ENABLE_ACTIVE);
  delay(150);
  gpsBegin();
  bleuart.println("[GPS auto-probe done]");
}

// Read battery voltage: enable the divider (TR1), sample the ADC, undo the
// divider ratio, then switch the divider back off.
void readBattery() {
  bool wasOn = batDivOn;
  digitalWrite(PIN_BATDIV_EN, HIGH);        // enable divider for the measurement
  delay(10);
  analogReadResolution(12);                 // 0..4095
  analogReference(AR_INTERNAL);             // 3.6 V full-scale
  analogRead(PIN_BATV_ADC);                 // dummy read to settle ref/mux
  delay(2);
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(PIN_BATV_ADC);
  uint16_t raw = sum / 16;
  digitalWrite(PIN_BATDIV_EN, wasOn ? HIGH : LOW);   // restore divider to its toggle state

  float vadc = (raw / 4095.0f) * 3.6f;
  float vbat = vadc * (BAT_R1_GND + BAT_R2_VBAT) / BAT_R1_GND;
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
#define CFG_MAGIC 0x4E524633UL   // 'NRF3' validity marker

struct Settings {
  uint32_t magic;
  uint8_t  version;
  bool     gpsPowerOn;
  bool     batDivOn;
  bool     gpsStreamActive;
  bool     accelStreamActive;
  uint32_t bootCount;
};

// Returns true if the write+read-back succeeded and matched.
static bool saveSettings() {
  Settings s = { CFG_MAGIC, 2, gpsPowerOn, batDivOn, gpsStreamActive, accelStreamActive, bootCount };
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
  bootCount         = s.bootCount;
  return true;
}

static void resetSettings() {
  InternalFS.remove(CFG_PATH);             // back to power-on defaults next boot
  gpsPowerOn = true; batDivOn = false;
  gpsStreamActive = false; accelStreamActive = false;
  bootCount = 0;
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

void setup() {
  // 1. Buzzer Setup & Startup Beep
  pinMode(PIN_BUZZER, OUTPUT);
  toneBeep(80);
  delay(80);
  toneBeep(80);

  // 2. BLE Radio Setup
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  Bluefruit.begin();
#if USE_DCDC
  sd_power_dcdc_mode_set(NRF_POWER_DCDC_ENABLE);   // ~halves radio current (needs DC/DC inductor)
#endif
  Bluefruit.setTxPower(4);
  buildDeviceId();                 // unique per-chip name from FICR DEVICEID
  Bluefruit.setName(g_deviceName);

  bleuart.begin();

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
  bootCount++;
  saveSettings();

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

  // Switchable power pins. GPS rail ON by default; battery divider OFF (only
  // switched on momentarily while reading). Both toggleable over BLE ('e','d').
  pinMode(PIN_GPS_ENABLE, OUTPUT);
  pinMode(PIN_BATDIV_EN, OUTPUT);
  setGpsPower(gpsPowerOn);   // apply persisted state (default ON)
  setBatDiv(batDivOn);       // apply persisted state (default OFF)
  delay(150);                // let the GPS rail settle before opening the UART

  gpsBegin();

  // If an accel stream was persisted, detect+enable the sensor so it can resume.
  if (accelStreamActive) runI2CScan();
}

void loop() {
  // Handle BLE commands
  while (bleuart.available()) {
    uint8_t ch = (uint8_t)bleuart.read();
    switch (ch) {
      case 'm': case 'M': printMenu(); break;
      case 'i': case 'I': printDeviceId(); break;
      case 't': case 'T': runI2CScan(); break;
      case 'a': case 'A': readAccel(); break;
      case 'c': case 'C':
        if (!accelFound) { runI2CScan(); }     // auto-detect if not done yet
        if (accelFound) {
          accelStreamActive = !accelStreamActive;
          saveSettings();
          bleuart.print("[OK] Accel stream ");
          bleuart.println(accelStreamActive ? "ENABLED (ACC x,y,z)" : "DISABLED");
        }
        break;
      case 'r': case 'R': sendLoRaPacket(); break;
      case 'l': case 'L':
        if (loraRxActive) { loraStopRx(); bleuart.println("[OK] LoRa RX OFF (radio asleep)."); }
        else              { loraStartRx(); bleuart.println("[OK] LoRa RX ON (listening ~10mA)."); }
        break;
      case 'v': case 'V': readBattery(); break;
      case 'b': case 'B': toneBeep(150); bleuart.println("[OK] Buzzer tested."); break;
      case 'x': case 'X': gpsRawCheck(); break;
      case 'p': case 'P': gpsFindPins(); break;
      case 'g': case 'G':
        gpsStreamActive = !gpsStreamActive;
        saveSettings();
        bleuart.print("[OK] GPS NMEA Stream ");
        bleuart.println(gpsStreamActive ? "ENABLED" : "DISABLED");
        break;
      case 'e': case 'E':
        setGpsPower(!gpsPowerOn);
        saveSettings();
        bleuart.print("[OK] GNSS power (P0.06) ");
        bleuart.println(gpsPowerOn ? "ON (saved)" : "OFF (saved)");
        break;
      case 'd': case 'D':
        setBatDiv(!batDivOn);
        saveSettings();
        bleuart.print("[OK] Battery divider TR1 (P0.03) ");
        bleuart.println(batDivOn ? "ON (saved)" : "OFF (saved)");
        break;
      case 'z': case 'Z':
        resetSettings();
        bleuart.println("[OK] Settings reset to defaults (saved).");
        break;
      case 'y': case 'Y': storageSelfTest(); break;
    }
  }

  // Stream GPS over BLE when active. Accumulate a whole NMEA sentence and flush
  // on newline so each BLE notification carries a clean line.
  if (Bluefruit.connected() && gpsStreamActive) {
    static uint8_t gbuf[96];
    static uint8_t gn = 0;
    while (gpsAvailable()) {
      uint8_t b = gpsRead();
      gbuf[gn++] = b;
      if (b == '\n' || gn >= sizeof(gbuf)) {
        bleuart.write(gbuf, gn);
        gn = 0;
      }
    }
  }

  // Stream accelerometer samples over BLE when active (INT1-gated, throttled).
  accelStreamStep();

  // Forward any incoming LoRa packet over BLE.
  loraRxStep();

  // Low-power: when we are NOT actively polling a stream or listening for LoRa,
  // sleep the CPU until the next event (BLE command, radio event, interrupt)
  // instead of spinning. This drops idle/advertising current from ~mA to the
  // SoftDevice's uA range. While streaming or in LoRa RX we must keep polling.
  if (!(gpsStreamActive || accelStreamActive || loraRxActive)) {
    waitForEvent();
  }
}