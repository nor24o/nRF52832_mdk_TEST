// ==========================================================================
//  BARE SLEEP-FLOOR TEST  (build with: pio run -e bare_test -t upload)
// ==========================================================================
// Absolute minimum: no BLE, no SPI/LoRa, no GPIO writes, nothing but the
// sleep loop. If this alone still reads multiple mA on the PPK2, the floor
// isn't coming from our LoRa/GPS/accel init at all - it's either the debug
// probe holding the chip awake (disconnect it and re-measure) or something
// at the clock/power-mode level. If THIS drops to low-uA, add pieces back
// (LoRa init, UART, etc.) one at a time to find which one re-introduces it.
// ==========================================================================
#include <Arduino.h>

void setup() {
}

void loop() {
  // waitForEvent() (raw __WFE()) never blocks through the RTOS scheduler, so
  // FreeRTOS's tickless-idle logic never engages and the RTC tick keeps
  // firing at the full configTICK_RATE_HZ (1024Hz) forever. delay() calls
  // vTaskDelay(), a real RTOS block, which lets tickless idle stretch the
  // RTC period out and genuinely sleep for the full duration instead.
  delay(10000);   // 10x longer: if avg current drops with it, it's wake overhead; if not, it's a true continuous floor
}
