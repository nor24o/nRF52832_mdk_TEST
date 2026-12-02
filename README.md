# nRF52832 Ultra-Low-Power Multi-Mode LoRa + MTK GNSS + LIS3DH + DS18B20 + BLE Tracker

Firmware for the custom **nRF52832** tracker board (`nRF52-<8-hex-MAC-ID>`, e.g. `nRF52-96B840EB`), built with **PlatformIO + Adafruit nRF52 Arduino (Bluefruit) + Nordic S132 6.1.1 SoftDevice**.

---

## 1. Selectable Telemetry Modes (Ultra-Low-Power)

Switch modes anytime via the **physical button (`P0.21` hold 1.5 s)** or **LoRa downlink (`0x10 <mode>` / CSV `mode,<0..3>`)**, or fine-tune individual sensors with **`0x11 <sensorMask>`**:

| Mode | Name | Active Sensors | Sleep Floor (net / w/ J-Link) | Best For |
|---|---|---|---|---|
| **`0`** | `ALL` *(default)* | Batt + Accel + Temp + GPS + `INT1`/`INT2` | `~6.8 µA` / `~27.8 µA` | Full dynamic start/stop + shock asset tracker |
| **`1`** | `GPS_ONLY` | Batt + Temp + Interval GPS *(LIS3DH off)* | **`~2.6 µA`** / `~23.6 µA` | Pure periodic GPS tracker (no motion wake) |
| **`2`** | `TEMP_ULP` | **Batt + Temp ONLY** *(no GPS, no Accel)* | **`~2.6 µA`** / `~23.6 µA` | Multi-year ultra-low-power DS18B20 / temp sensor (~205 ms SF9 TX!) |
| **`3`** | `SENSORS_ULP` | Batt + Temp + Accel + `INT1`/`INT2` *(no GPS)* | `~6.8 µA` / `~27.8 µA` | Indoor/fixed temp + tilt + motion/shock monitor |

**Custom Sensor Bitmask (`cfg.sensorMask`, opcode `0x11`):**
- `0x01` Battery (Ch 1) · `0x02` Accel X/Y/Z (Ch 2) · `0x04` Temperature DS18B20/Die (Ch 3/10..13) · `0x08` GPS (Ch 4) · `0x10` LIS3DH `INT1`/`INT2` Wake · `0x20` Passive BLE Scan (Ch 14/15).
- Disabled channels are omitted from the Cayenne LPP payload automatically to minimize LoRa airtime.

---

## 2. Physical Push-Button (`P0.21`) & On-Demand BLE Config Terminal

Uses `0 nA` `GPIOTE PORT SENSE_LOW` with the board's existing `~44 kΩ` external pull-up:
- **Hold button while plugging in power:** Plays a rising 2-tone chime and **boots directly into the BLE UART Configuration Terminal** (`nRF52-<8-hex-ID>` or custom BLE alias, Nordic UART Service)!
  - Connect with **nRF Connect**, **Bluefruit Connect**, **Serial Bluetooth Terminal**, or `python tools/test.py` (auto-matches by NUS UUID even with a custom BLE alias).
  - Prints full Node ID / Chip Serial / Group Magic / BLE MAC / live readings (including DS18B20 pin polarity & 64-bit probe ROMs) / active config panel automatically on connect.
  - **All commands are strictly validated against predefined choices / safe ranges** (typing any command alone shows its current value & valid choices):
    - Identity: `id <8hex|auto>`, `magic <4hex>`, `name <1..15chars|auto>`
    - Mode & Radio: `mode <0..3>`, `mask <01..3F>`, `chplan <0..6>` (EU868 legal hop/fixed presets), `sf <7..12>`, `bw <125|250|500>`, `cr <5..8>`, `pow <2..20>`, `sw <12|34>`, `rxw <0|500..5000>`, `rxf <0|1>`, `rxiq <0|1>`
    - Timing & Sensors: `tx <10..86400>`, `mov <0|10..3600>`, `gt <0|5..180>`, `gpsm <0|1>`, `int1/int2 <0..127>`, `stop <0|15..3600>`, `ds <auto|19|20>`, `bcal <0.8..1.5>`, `calbatt <mV>`, `lowbat <2400..3600>`, `toff <-10..10>`, `btnlock <0|1>`, `beacon <0|1>`, `scan <0..10>`, `buzz <0|1>`
    - Actions: `s` (status), `m` (help), `read` (live read), `send` (exit & send LoRa), `beep`, `reset`, `reboot`, `q` (exit to deep sleep).
  - Auto-exits after `120 s` of inactivity or a button press, shutting down connectable BLE advertising completely (**`0 nA`** sleep overhead).
- **While running — Short press (`< 1.2 s`):** Wakes immediately, chirps once, and transmits a fresh telemetry packet.
- **While running — Medium hold (`1.2–5.0 s`, chirp at 1.2 s):** Cycles Telemetry Mode (`0 → 1 → 2 → 3 → 0`), saves to LittleFS, plays **1, 2, 3, or 4 confirmation beeps**, and transmits an uplink in the new mode.
- **While running — Long hold (`>= 5.0 s`):** Plays descending chirp and reboots (`NVIC_SystemReset`) — keeping the button held through reboot also enters the BLE Configuration Terminal.

> [!NOTE]
> If a board previously had `UICR->PSELRESET = 21` programmed (hardware reset enabled), run a one-time chip/UICR erase (`tools/provision.jlink` or `nrfjprog --eraseuicr`) so `P0.21` operates as a smart GPIO button instead of hard-resetting.

---

## 3. Switched-Power Multi-DS18B20 1-Wire Wiring (`P0.19` & `P0.20`)

With the PCB traces from `P0.19` (`DIO1`) and `P0.20` (`DIO2`) disconnected from the SX1276:

```text
  nRF52832 P0.19 (DS18B20_PWR) ──┬── DS18B20 VDD (Red)
                                 │
                               [4.7 kΩ]
                                 │
  nRF52832 P0.20 (DS18B20_DQ)  ──┴── DS18B20 DQ  (Yellow/White)
  Board GND                    ───── DS18B20 GND (Black)
```

- **Auto-Polarity (`P0.19` ↔ `P0.20`):** As long as `GND` goes to `GND` and the `4.7 kΩ` pull-up is between DS18B20 `VDD` and `DQ`, you can wire `VDD` & `DQ` to `P0.19`/`P0.20` in **either order** — the firmware safely probes both polarities (CRC-8 verified) and saves the detected pin order in flash!
- Supports **1 to 4 DS18B20 probes in parallel** (auto-discovered via 1-Wire ROM search with CRC-8 verification, 11-bit `0.125 °C` / `375 ms` simultaneous conversion; 64-bit ROM IDs shown in BLE panel).
- In sleep, both `P0.19` and `P0.20` are driven firmly `LOW` → **`0 nA` leakage**.
- If no probe is connected, the bus powers off in `< 1 ms` and seamlessly reports the nRF52 die temperature on Ch 3.

---

## 4. LoRa Cayenne LPP Packet Layout (`CA FE <MAC4> <LPP...>`)

| Channel | Type | Field | When Included |
|---|---|---|---|
| **Ch 1** | `0x02` Analog In | Battery Voltage (`0.01 V`) | `SENS_BATT` (`100 kΩ / 220 kΩ`, `100 ms` settle, `BAT_CAL = 1.138`) |
| **Ch 2** | `0x71` Accel | LIS3DH X, Y, Z (`0.001 G`) | `SENS_ACCEL` (settled `400 Hz` 12-bit read) |
| **Ch 3** | `0x67` Temp | Primary Temp (`0.1 °C`: DS18B20 #1, else Die Temp) | `SENS_TEMP` |
| **Ch 4** | `0x88` GPS | Lat (`0.0001°`), Lon (`0.0001°`), Alt (`0.01 m`) | `SENS_GPS` (MTK `PMTK353` multi-constellation + `GGA`) |
| **Ch 5** | `0x00` Digital In | State Bitmask (`Boot/Fix/Cached/Accel/Motion/PinRst/Beacon/LowBatt`) | Always |
| **Ch 6** | `0x00` Digital In | Rolling Sequence Counter (`0..255`) | Always |
| **Ch 7** | `0x01` Digital Out | Remote Output (`0` = OFF, `1` = ON) | Always |
| **Ch 8** | `0x00` Digital In | Event Mask (`0x01` Timer, `0x02` MoveStart, `0x04` MoveStop, `0x08` Shock, `0x10` Btn/Trig, `0x20` Moving, `0x40` WDT, `0x80` DS18B20 OK) | Always |
| **Ch 9** | `0x00` Digital In | Active Telemetry Mode (`0=ALL, 1=GPS, 2=TEMP_ULP, 3=SENS_ULP`) | Always |
| **Ch 10** | `0x67` Temp | Internal nRF52 Die Temp (`0.1 °C`) | `SENS_TEMP` + DS18B20 present |
| **Ch 11–13** | `0x67` Temp | Extra DS18B20 Probes #2, #3, #4 (`0.1 °C`) | `SENS_TEMP` + multiple DS18B20s |
| **Ch 14–15** | `0x00` / `0x02` | Passive BLE Scan unique count + best RSSI (dBm) | `SENS_BLE_SCAN` & `bleScanSec > 0` |

### Binary Downlink Opcodes (`CAFE <MAC4> [ctrl] <opcodes...>`)

| Opcode | Args | CSV Equivalent | Action |
|---|---|---|---|
| `01` | `vv` | — | Output OFF (`00`) / ON (`01`) + chirp |
| `02` | `hh ll` | `tx,<ms>` | Stationary/interval TX period (`uint16` s, min 10 s) |
| `03` | — | `b` | Beep buzzer |
| `04` | — | `trig` | Trigger immediate telemetry uplink |
| `05` | `vv` | `beacon,<0\|1>` | BLE telemetry beacon OFF/ON |
| `06` | `vv` | `gt,<sec>` | GPS timeout in seconds (`0` = off) |
| `07` | `vv` | — | RX invert IQ OFF/ON |
| `08` | `vv` | `sf,<7..12>` | LoRa Spreading Factor (`9` default) |
| `09` | `vv` | `pow,<2..20>` | LoRa TX power in dBm (`14` default) |
| `0A` | `vv` | `int1,<0..127>` | LIS3DH `INT1` movement threshold (`32 mg`/LSB) |
| `0B` | `vv` | `int2,<0..127>` | LIS3DH `INT2` shock threshold (`32 mg`/LSB) |
| `0C` | `hh ll` | `mov,<ms>` | Moving TX interval (`uint16` s; `0` = fixed) |
| `0D` | `vv` | `scan,<0..10>` | Passive BLE scan duration in seconds |
| `0E` | `vv` | `gpsm,<0\|1>` | Motion-only GPS in `MODE_ALL` |
| `0F` | — | `z` | Reset all settings to factory defaults |
| **`10`** | `vv` | **`mode,<0..3>`** | **Select Telemetry Mode (`0=ALL, 1=GPS, 2=TEMP_ULP, 3=SENS_ULP`)** |
| **`11`** | `vv` | **`mask,<val>`** | **Set custom `sensorMask` bitmask (`0x01..0x3F`)** |

---

## 5. Power Profiler Kit II (PPK2) Daemon

```powershell
python -u tools/ppk_daemon.py          # Hold COM13 open with 3300 mV VOUT ON
python tools/ppk_measure.py measure 3.0
python tools/ppk_measure.py por 3.0
```
