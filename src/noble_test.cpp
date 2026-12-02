// ==========================================================================
//  NO-BLE POWER ISOLATION TEST  (build with: pio run -e noble_test)
// ==========================================================================
// Purpose: rule in/out the SoftDevice (BLE stack) as the source of a current
// floor that doesn't move regardless of GPS/LoRa/accel state. This firmware
// never calls Bluefruit.begin() and never links bluefruit.h - the SoftDevice
// is never enabled at all. Everything else (GPS rail forced off, LoRa put to
// sleep, accel CS deasserted) mirrors main.cpp's low-power setup so this is
// an apples-to-apples comparison of "same hardware init, minus BLE".
//
// Flash this, let it settle a couple seconds past setup(), and read the
// PPK2. If the floor drops a lot -> BLE/SoftDevice enablement was a real
// contributor. If it's still stuck at the same ~50mA+ -> BLE is cleared,
// look at GPS/LoRa/regulator wiring instead.
//
// Flash the normal env back afterward: `pio run -e adafruit_feather_nrf52832 -t upload`
// ==========================================================================
#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>

#define PIN_GPS_ENABLE        6   // P0.06 -> TPS62740 CTRL (GPS rail)
#define GPS_ENABLE_ACTIVE  HIGH

#define PIN_BATDIV_EN   3     // P0.03 (TR1) - battery divider enable
#define PIN_BATV_ADC    4     // P0.04 (AIN2)

#define PIN_LORA_NSS    12  // P0.12
#define PIN_LORA_RST    13  // P0.13
#define PIN_LORA_SCK    14  // P0.14
#define PIN_LORA_MOSI   15  // P0.15
#define PIN_LORA_MISO   16  // P0.16
#define PIN_LORA_DIO0   17  // P0.17

#define PIN_ACCEL_CS    11

SPIClass SPI_LoRa(NRF_SPIM1, PIN_LORA_MISO, PIN_LORA_SCK, PIN_LORA_MOSI);

void setup() {
  // GPS rail OFF.
  pinMode(PIN_GPS_ENABLE, OUTPUT);
  digitalWrite(PIN_GPS_ENABLE, GPS_ENABLE_ACTIVE == HIGH ? LOW : HIGH);

  // Battery divider OFF (idle current here is negligible either way, but
  // match main.cpp's default state for a fair comparison).
  pinMode(PIN_BATDIV_EN, OUTPUT);
  digitalWrite(PIN_BATDIV_EN, LOW);

  // Accel CS deasserted (bus idle, shared with LoRa below).
  pinMode(PIN_ACCEL_CS, OUTPUT);
  digitalWrite(PIN_ACCEL_CS, HIGH);

  // LoRa: init then sleep the SX1276, same as main.cpp.
  SPI_LoRa.begin();
  LoRa.setSPI(SPI_LoRa);
  LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
  LoRa.begin(868.5E6);
  LoRa.sleep();

  // No Bluefruit.begin() anywhere in this build - SoftDevice is never enabled.
}

void loop() {
  // waitForEvent()'s raw __WFE() never blocks through the FreeRTOS scheduler,
  // so tickless idle never engages (confirmed on hardware: this alone was
  // most of a ~9mA->2mA difference on the bare-sleep-loop test). delay()
  // calls vTaskDelay(), a real RTOS block that lets tickless idle work.
  delay(10000);
}
