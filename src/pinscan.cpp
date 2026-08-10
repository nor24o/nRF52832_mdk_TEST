// ============================================================================
//  PIN SCANNER  (separate firmware: `pio run -e pinscan`)
//
//  Finds the REAL pins for the GPS and the LIS3DH accelerometer empirically.
//
//  KEY FINDING (from the original firmware dump): P0.11 is driven HIGH and
//  P0.06 driven LOW as push-pull outputs at idle - these are POWER/ENABLE
//  lines, not I2C. Without them the GPS + accel are unpowered. So this scanner
//  asserts those enables first, then sweeps.
//
//   [u] UART/GPS sweep : listen on every GPIO at 9600/38400/115200; the pin
//                        that sees '$' is the GPS TX -> use as nRF RX.
//   [i] I2C sweep      : bit-bang address probe over every (SCL,SDA) pair;
//                        reports pairs the LIS3DH ACKs at 0x18/0x19.
//   [p] re-assert power-enable pins (P0.11=HIGH, P0.06=LOW)
//   [m] menu
//
//  Advertises as "nRF52-PINSCAN".
// ============================================================================
#include <Arduino.h>
#include <bluefruit.h>
#include "nrf_gpio.h"

BLEUart bleuart;

#define EN_HIGH_PIN 11   // original drives this HIGH  (likely main power enable)
#define EN_LOW_PIN   6   // original drives this LOW

static bool isReserved(uint8_t p) {
  // crystal, LoRa SPI/CS/RST/DIO, and the two enable pins
  if (p == 0 || p == 1) return true;
  if (p == 12 || p == 13 || p == 14 || p == 15 || p == 16 || p == 17 || p == 19 || p == 20) return true;
  if (p == EN_HIGH_PIN || p == EN_LOW_PIN) return true;
  return false;
}

// throttle BLE notifications so the report doesn't overflow the UART FIFO
static void say(const char *s) { bleuart.println(s); delay(12); }

static void assertEnables() {
  // Drive BOTH candidate control lines HIGH (active-high enable hypothesis).
  nrf_gpio_pin_set(EN_LOW_PIN);   nrf_gpio_cfg_output(EN_LOW_PIN);
  nrf_gpio_pin_set(EN_HIGH_PIN);  nrf_gpio_cfg_output(EN_HIGH_PIN);
  delay(400);   // let the peripheral power rail / GPS settle
}

// ---------------- UART / GPS sweep ----------------------------------------
struct Baud { uint32_t reg; const char *name; };
static const Baud kBauds[] = {
  { 0x00275000UL, "9600" }, { 0x009D5000UL, "38400" }, { 0x01D7E000UL, "115200" },
};

static uint32_t probeUart(uint8_t pin, uint32_t baudReg, uint32_t windowMs, bool *sawDollar, uint8_t *firstByte) {
  NRF_UART0->ENABLE = 0;
  NRF_UART0->PSELTXD = 0xFFFFFFFF;
  NRF_UART0->PSELRXD = pin;
  NRF_UART0->BAUDRATE = baudReg;
  NRF_UART0->CONFIG = 0;
  NRF_UART0->EVENTS_RXDRDY = 0;
  NRF_UART0->ENABLE = 4;
  NRF_UART0->TASKS_STARTRX = 1;
  *sawDollar = false; *firstByte = 0;
  uint32_t count = 0, t = millis();
  while (millis() - t < windowMs) {
    if (NRF_UART0->EVENTS_RXDRDY) {
      NRF_UART0->EVENTS_RXDRDY = 0;
      uint8_t b = (uint8_t)NRF_UART0->RXD;
      if (count == 0) *firstByte = b;
      count++;
      if (b == '$') *sawDollar = true;
    }
  }
  NRF_UART0->TASKS_STOPRX = 1;
  NRF_UART0->ENABLE = 0;
  NRF_UART0->PSELRXD = 0xFFFFFFFF;
  return count;
}

static void scanGPS() {
  say("");
  say("[UART/GPS SWEEP] listening 1.3s/pin @9600 (catches 1Hz NMEA bursts)");
  int hits = 0;
  char line[64];
  // Primary pass: 9600 with a long window so a once-per-second GPS burst can't
  // slip between pins.
  for (uint8_t pin = 2; pin <= 31; pin++) {
    if (isReserved(pin)) continue;
    bool dollar; uint8_t fb;
    uint32_t c = probeUart(pin, 0x00275000UL, 1300, &dollar, &fb);
    if (c > 0) {
      hits++;
      snprintf(line, sizeof(line), "  9600  P0.%02u  bytes=%lu  first=0x%02X%s",
               pin, (unsigned long)c, fb, dollar ? "  <== GPS TX (use as nRF RX)" : "");
      say(line);
    }
    yield();
  }
  // If nothing at 9600, try other common bauds quickly (garbage bytes still
  // prove a signal is present, just at the wrong rate).
  if (hits == 0) {
    for (uint8_t bi = 1; bi < 3; bi++) {
      for (uint8_t pin = 2; pin <= 31; pin++) {
        if (isReserved(pin)) continue;
        bool dollar; uint8_t fb;
        uint32_t c = probeUart(pin, kBauds[bi].reg, 700, &dollar, &fb);
        if (c > 0) {
          hits++;
          snprintf(line, sizeof(line), "  baud %s  P0.%02u  bytes=%lu  first=0x%02X (signal present)",
                   kBauds[bi].name, pin, (unsigned long)c, fb);
          say(line);
        }
        yield();
      }
    }
  }
  if (hits == 0) say("  No UART activity anywhere. GPS unpowered/absent, or TX not on a scanned pin.");
  say("[UART/GPS SWEEP] done.");
}

// ---------------- I2C bit-bang sweep (validated) --------------------------
static inline void ocRelease(uint8_t p) { nrf_gpio_cfg_input(p, NRF_GPIO_PIN_PULLUP); }
static inline void ocLow(uint8_t p)     { nrf_gpio_pin_clear(p); nrf_gpio_cfg_output(p); }
static inline uint32_t ocRead(uint8_t p){ return nrf_gpio_pin_read(p); }

#define I2C_H 12   // half-clock microseconds (~40 kHz)

static bool i2cAckOnce(uint8_t scl, uint8_t sda, uint8_t addr7) {
  ocRelease(scl); ocRelease(sda);
  delayMicroseconds(40);
  if (ocRead(scl) == 0 || ocRead(sda) == 0) return false;  // lines must idle HIGH

  ocLow(sda); delayMicroseconds(I2C_H);                     // START
  ocLow(scl); delayMicroseconds(I2C_H);
  uint8_t b = (uint8_t)(addr7 << 1);                        // write
  for (int i = 0; i < 8; i++) {
    if (b & 0x80) ocRelease(sda); else ocLow(sda);
    delayMicroseconds(I2C_H);
    ocRelease(scl); delayMicroseconds(I2C_H);
    ocLow(scl);     delayMicroseconds(I2C_H);
    b <<= 1;
  }
  ocRelease(sda); delayMicroseconds(I2C_H);                 // ACK slot
  ocRelease(scl); delayMicroseconds(I2C_H);
  bool ack = (ocRead(sda) == 0);
  ocLow(scl); delayMicroseconds(I2C_H);
  ocLow(sda); delayMicroseconds(I2C_H);                     // STOP
  ocRelease(scl); delayMicroseconds(I2C_H);
  ocRelease(sda); delayMicroseconds(I2C_H);
  return ack;
}

// Require two consecutive ACKs to reject noise/false positives.
static bool i2cAck(uint8_t scl, uint8_t sda, uint8_t addr7) {
  return i2cAckOnce(scl, sda, addr7) && i2cAckOnce(scl, sda, addr7);
}

static void scanI2C() {
  say("");
  say("[I2C SWEEP] probing pin pairs for LIS3DH @0x18/0x19...");
  int hits = 0;
  char line[64];
  for (uint8_t scl = 2; scl <= 31; scl++) {
    if (isReserved(scl)) continue;
    for (uint8_t sda = 2; sda <= 31; sda++) {
      if (sda == scl || isReserved(sda)) continue;
      for (uint8_t ai = 0; ai < 2; ai++) {
        uint8_t addr = (ai == 0) ? 0x18 : 0x19;
        if (i2cAck(scl, sda, addr)) {
          hits++;
          snprintf(line, sizeof(line), "  ACK  SCL=P0.%02u  SDA=P0.%02u  addr=0x%02X", scl, sda, addr);
          say(line);
        }
      }
      yield();
    }
  }
  for (uint8_t p = 2; p <= 31; p++) if (!isReserved(p)) ocRelease(p);
  if (hits == 0) say("  No ACK. Accel unpowered, different address, or wrong enable polarity.");
  say("[I2C SWEEP] done.");
}

// ---------------- BLE plumbing --------------------------------------------
static void printMenu() {
  say("");
  say("===== nRF52 PIN SCANNER =====");
  say(" [u] UART/GPS pin sweep");
  say(" [i] I2C pin-pair sweep");
  say(" [p] re-assert power enables");
  say(" [m] menu");
}

static void connectCb(uint16_t) {
  delay(200);
  say("Connected. Enables set. Send 'u' (GPS) then 'i' (I2C).");
}

void setup() {
  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  Bluefruit.setName("nRF52-PINSCAN");
  Bluefruit.Periph.setConnectCallback(connectCb);
  bleuart.begin();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(bleuart);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);

  assertEnables();
}

void loop() {
  while (bleuart.available()) {
    uint8_t ch = (uint8_t)bleuart.read();
    switch (ch) {
      case 'u': case 'U': scanGPS(); break;
      case 'i': case 'I': scanI2C(); break;
      case 'p': case 'P': assertEnables(); say("[enables re-asserted]"); break;
      case 'm': case 'M': printMenu(); break;
    }
  }
}
