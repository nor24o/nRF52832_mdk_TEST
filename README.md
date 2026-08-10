# nRF52832 LoRa / GPS / Sensor Test Bench

Firmware for a custom **nRF52832** board that exposes every on-board peripheral
over a **BLE UART** menu: GPS (GNSS), LoRa (SX1276), a LIS3DH accelerometer, a
buzzer, and battery-voltage monitoring, plus software control of the switchable
power rails.

Built with **PlatformIO + Adafruit nRF52 Arduino (Bluefruit) + Nordic S132 6.1.1
SoftDevice**. Speaks the Nordic UART Service.

**Every board gets a unique, permanent ID.** The advertised name is
**`nRF52-Probe-XXXXXX`**, where `XXXXXX` is derived from the nRF52's factory
`DEVICEID` (a read-only 64-bit serial that never changes and is identical on
every re-flash of this code). Send **`i`** over BLE to print the full chip ID and
the BLE MAC. Tools match the `nRF52-Probe` prefix, so multiple boards can be told
apart in a scan.

---

## 1. Pin map

| Function | nRF pin | Notes |
|---|---|---|
| Buzzer | **P0.02** | driven with `tone()` (square wave) so passive *and* active buzzers sound |
| LF crystal | P0.00 / P0.01 | 32.768 kHz. Firmware uses the internal RC (`USE_LFRC`) so BLE works with or without it |
| **GPS** UART RX | **P0.09** | nRF receives here ← GPS **TX** |
| **GPS** UART TX | **P0.10** | nRF transmits here → GPS **RX** |
| **GPS** power enable | **P0.06** | → CTRL of a **TPS62740** load switch; **HIGH = GPS VCC on** |
| **LoRa** SCK | **P0.14** | SPI clock (shared with accelerometer) |
| **LoRa** MOSI | **P0.15** | (shared with accelerometer) |
| **LoRa** MISO | **P0.16** | (shared with accelerometer) |
| **LoRa** NSS/CS | **P0.12** | active-low chip select |
| **LoRa** RST | **P0.13** | hardware reset |
| **LoRa** DIO0 | **P0.17** | TX/RX-done IRQ (DIO1=P0.19, DIO2=P0.20 also wired) |
| **Accel** (LIS3DH) SCK/MOSI/MISO | P0.14 / P0.15 / P0.16 | **shares the LoRa SPI bus** |
| **Accel** CS | **P0.11** | its own chip-select (idles HIGH) |
| **Accel** INT1 | **P0.07** | data-ready interrupt |
| **Battery** ADC | **P0.04** | AIN2, reads the divider output |
| **Battery** divider enable | **P0.03** | TR1; **HIGH = divider connected** (only while measuring) |

### Power architecture
- **GPS rail:** `P0.06 → TPS62740 CTRL`. CTRL **LOW disables** the LOAD output;
  drive **HIGH** to pass VOS → LOAD → GPS VCC.
- **Battery sense:** `VBAT — R2(100 kΩ) — OUT(P0.04) — R1(216 kΩ) — GND`, gated by
  **TR1 (P0.03)** so it only draws current during a reading.
  `VBAT = Vadc × (R1+R2)/R1 = Vadc × 316/216 ≈ Vadc × 1.463`.

---

## 2. BLE command menu

Connect to **`nRF52-Probe`** (Nordic UART Service) and send single characters
(`\n` optional). Send `m` for the menu.

| Key | Action |
|---|---|
| `m` | print the menu |
| `i` | show this board's permanent **chip ID + BLE MAC + name** |
| `t` | detect the LIS3DH over SPI (reads `WHO_AM_I`, must be `0x33`) and enable it |
| `a` | read accelerometer X/Y/Z once |
| `c` | toggle continuous accel stream over BLE (`ACC x,y,z`, INT1-synced, ~12.5 Hz) |
| `r` | transmit a LoRa packet, then **switch to receive** and listen |
| `l` | toggle LoRa **receive/listen** mode (received packets are forwarded over BLE as `LORA RX [rssi,snr,len]: ...`) |
| `v` | read battery voltage (switches the divider on, samples, switches it off) |
| `b` | beep the buzzer |
| `x` | raw GPS probe (~1.5 s) — shows byte count + a sample of the NMEA |
| `p` | GPS auto-find: sweeps EN-polarity × RX-pin and reports where NMEA appears |
| `g` | toggle GPS NMEA stream over BLE (one sentence per notification) |
| `e` | toggle **GNSS power** (P0.06) — turn the GPS rail off to save battery *(saved)* |
| `d` | toggle the **battery divider** (TR1 / P0.03) *(saved)* |
| `z` | reset saved settings to power-on defaults |

### Persistence
The nRF52832 has **no EEPROM**, but the firmware keeps a tiny settings file in
internal flash via **LittleFS (`InternalFS`)** — SoftDevice-safe, so it doesn't
disturb BLE. The **`e`/`d`/`g`/`c` toggle states are saved automatically** and
restored on the next boot/power-cycle (e.g. leave the GPS rail off and it stays
off after a reset). `z` wipes the file back to defaults. Extend `struct Settings`
in `src/main.cpp` to persist more (LoRa params, battery calibration, etc.).

---

## 3. Building & flashing

### 3.1 The most important thing to know
The app is linked to run at **0x26000, on top of the S132 SoftDevice** (which
occupies 0x0–0x26000). The stock PlatformIO/J-Link uploader flashes **only the
app**, never the SoftDevice — so on a **blank board** the CPU HardFaults on reset
(no BLE, no beep, "does nothing"). This was the original "it doesn't work"
symptom.

This project fixes that: **`Upload` runs a custom flow (`tools/flash_full.py`)
that flashes the SoftDevice *and* the app.** The SoftDevice is compared and
**skipped if already present**, so repeat uploads stay fast.

### 3.1 REACOVER THE NRF52 Normal workflow (J-Link attached)
nrfjprog --recover

### 3.2 Normal workflow (J-Link attached)
```
pio run                 # build
pio run -t upload       # build + flash SoftDevice(if needed)+app, reset, run
```
`default_envs` is set so the Upload button only targets the test bench, never the
`pinscan` diagnostic env.

### 3.3 Provisioning a brand-new / previously-bootloadered board
If a board previously held the Adafruit DFU bootloader (or is otherwise in an odd
state), do a one-time **full wipe** first, then use the normal upload:
```
pio run
"C:\Program Files\SEGGER\JLink_V872\JLink.exe" -CommanderScript tools\provision.jlink
```
`provision.jlink` erases the chip (clearing any stale bootloader pointer in
UICR), flashes **MBR + S132 SoftDevice** (`tools/s132_6.1.1_mbr_only.hex`), then
the app. See [tools/README.md](tools/README.md) for verification `mem32` checks.

### 3.4 Verifying from J-Link
```
mem32 0x00003000, 4   ; SoftDevice: magic 51B1E5DB @0x3004, size 00026000 @0x3008
mem32 0x10001014, 1   ; UICR bootloader ptr: expect FFFFFFFF (no bootloader)
mem32 0x0000120C ...  ; (UICR 0x1000120C) NFCPINS: FFFFFFFE = P0.09/P0.10 are GPIO
mem32 0x00026000, 2   ; app vector: SP ~2001xxxx, reset ~0002xxxx
```

---

## 3.5 Low-power notes

The nRF52832 is capable of µA-level BLE, but a busy `loop()` keeps the CPU at
~mA. The firmware applies **quick wins that keep the test bench fully usable**:

- **CPU sleeps** (`waitForEvent()`) whenever no stream is active — idle/advertising
  drops from ~mA to the SoftDevice's µA range. While `g`/`c` streaming is on it
  stays awake (the legacy UART has no FIFO and must be polled).
- **Internal DC/DC** enabled (`USE_DCDC` in `main.cpp`) — roughly halves radio
  current. **Requires the board's DC/DC inductor**; set `USE_DCDC 0` if the
  device misbehaves after enabling it.
- **LoRa parked in `sleep()`** except during a TX (`r`).
- **Advertising** runs fast (20 ms) for 30 s then slow (1 s) to cut idle current.

The biggest lever is the **GPS**: an active GNSS draws ~20–40 mA and dwarfs
everything, so turn it off with **`e`** (persisted) when you don't need a fix.
For true µA-level operation you'd move to a deep-sleep duty-cycle (wake on the
accel INT1 motion interrupt or an RTC timer) — a larger rework, not included here.

---

## 4. Key design decisions / gotchas

- **BLE clock = internal RC (`USE_LFRC`).** A project-local board variant
  (`variants/feather_nrf52832/`) switches the SoftDevice LF clock off the 32.768
  kHz crystal to the internal RC oscillator, so BLE works whether or not the
  crystal is populated/healthy. (Being project-local, it survives framework
  reinstalls.) Set `USE_LFXO` there if every board has a good crystal.
- **GPS uses the legacy `NRF_UART0`, not the Adafruit `Uart`/UARTE0 driver.** The
  UARTE (DMA) instance received nothing on this board (IRQ/peripheral-ownership
  conflict with the core's `Serial1`); the plain legacy UART reads reliably.
- **NFC pins as GPIO.** P0.09/P0.10 are NFC pins; `-D CONFIG_NFCT_PINS_AS_GPIOS`
  makes the core write UICR->NFCPINS to GPIO on first boot (one auto-reset).
- **Accelerometer shares the LoRa SPI bus** and is driven through the *same*
  hardware SPI object with its own CS — bit-banging those shared pins corrupted
  the LoRa driver, so don't reconfigure them.
- **J-Link probe can wedge** if `JLink.exe` is killed mid-flash (it then hangs
  with no output). Recovery: kill all `JLink.exe` and wait ~12 s for USB to
  re-enumerate before retrying. Run build and flash as separate steps.

---

## 5. Project layout

```
platformio.ini                     build/flash config (default_envs, custom upload)
src/main.cpp                       the test-bench firmware
src/pinscan.cpp                    standalone pin-finder (env: pinscan) - diagnostic
variants/feather_nrf52832/         project-local board variant (USE_LFRC)
tools/flash_full.py                custom upload: SoftDevice + app
tools/provision.jlink              one-time full wipe + SoftDevice + app
tools/s132_6.1.1_mbr_only.hex      MBR + S132 SoftDevice image
tools/pinscan_console.py           PC-side console for the pinscan firmware
tools/README.md                    provisioning details
```

### The `pinscan` diagnostic firmware (optional)
`pio run -e pinscan -t upload` flashes a standalone tool that sweeps GPIOs to
find UART (GPS) activity and probes SPI/pin pairs — used during bring-up to
discover pins. Not needed for normal operation. Drive it with
`python tools/pinscan_console.py`.
