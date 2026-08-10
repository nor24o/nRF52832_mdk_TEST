# Provisioning a new nRF52832 board

## The problem this solves
The Arduino/Bluefruit firmware runs **on top of the Nordic S132 SoftDevice**.
The app is linked to start at flash address **0x26000**; the SoftDevice occupies
**0x0–0x26000**. `pio run -t upload` (J-Link) only writes the **app**, never the
SoftDevice.

- Board that already has the SoftDevice  → works.
- **Blank / repurposed board (no SoftDevice)** → CPU HardFaults on reset:
  no startup beep, **not visible over BLE**, "does nothing".

That is why BLE worked on some boards and not others.

## Why no bootloader
We install **MBR + S132 SoftDevice only** and let it forward straight to the app.
We do **not** flash the Adafruit DFU bootloader. When it was flashed, the chip
booted into the bootloader (UICR `0x10001014` = `0x00074000`) and sat there in
DFU mode because its app-validity gate rejected the J-Link-flashed image — so
the app never ran (still no beep / no BLE). With a J-Link you don't need the
bootloader at all. `s132_6.1.1_mbr_only.hex` is the combined Adafruit
bootloader hex cropped down to just MBR+SoftDevice (0x0–0x25FFF).

## Fix: provision once per board
1. Build the app so `firmware.bin` exists:
   ```
   pio run
   ```
2. With the J-Link attached to the target, run:
   ```
   "C:\Program Files\SEGGER\JLink_V872\JLink.exe" -CommanderScript tools\provision.jlink
   ```
   This erases the chip (clearing any stale firmware and the UICR bootloader
   pointer), flashes **MBR + S132 6.1.1 SoftDevice**, then the **app** at
   0x26000, and resets.

The board should beep twice and advertise as **`nRF52-Probe`**.

3. For later firmware changes on an **already-provisioned** board, the normal
   flow is enough (SoftDevice stays put):
   ```
   pio run -t upload
   ```

## Verifying from J-Link
```
mem32 0x00003000, 4     ; expect magic 51B1E5DB @0x3004, size 00026000 @0x3008
mem32 0x10001014, 1     ; expect FFFFFFFF (no bootloader pointer)
mem32 0x00026000, 2     ; app vector: SP ~2001xxxx, reset ~0002xxxx
```
If `0x3004` is not `51B1E5DB`, the SoftDevice is missing — re-run provisioning.
If `0x10001014` is `00074000`, a bootloader pointer is set and the app may not
launch — re-run provisioning (the `erase` clears it).

## Files
- `s132_6.1.1_mbr_only.hex` — MBR + S132 6.1.1 SoftDevice (what provisioning flashes).
- `feather_nrf52832_bootloader-0.9.1_s132_6.1.1.hex` — original Adafruit combo
  (MBR+SD+bootloader), kept only for provenance; **not** used by provisioning.
- `provision.jlink` — the J-Link CommanderScript above.

## Notes
- The BLE low-frequency clock is set to the internal RC oscillator (`USE_LFRC`)
  in `variants/feather_nrf52832/variant.h`, so BLE works whether or not the
  32.768 kHz crystal is populated/healthy. If every board definitely has a good
  crystal you may switch back to `USE_LFXO` (slightly lower power).
- The buzzer is driven with `tone()` (a real square wave) so it's audible on
  both active and passive piezo buzzers; a plain `digitalWrite(HIGH)` is silent
  on a passive piezo.
