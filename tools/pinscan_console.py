#!/usr/bin/env python3
# Connects to the nRF52-PINSCAN firmware and runs the GPS + I2C pin sweeps,
# printing the device's report. Make sure the GPS and accelerometer are POWERED.
#
#   pip install bleak
#   python tools/pinscan_console.py
import asyncio, sys
from bleak import BleakScanner, BleakClient

NAME = "nRF52-PINSCAN"
TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  # notify (device -> PC)
RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"  # write  (PC -> device)

def on_rx(_, data):
    sys.stdout.write(data.decode("utf-8", "replace"))
    sys.stdout.flush()

async def main():
    print(f"Scanning for {NAME} ...")
    dev = await BleakScanner.find_device_by_name(NAME, timeout=8.0)
    if not dev:
        print("[-] Not found. Is the board powered and running the pinscan build?")
        return
    print(f"[+] Found {dev.address}, connecting...")
    async with BleakClient(dev) as c:
        await c.start_notify(TX, on_rx)
        await asyncio.sleep(1.0)

        print("\n>>> Requesting GPS/UART sweep (up to ~60s, GPS must be powered)...")
        await c.write_gatt_char(RX, b"u\n", response=False)
        await asyncio.sleep(62.0)

        print("\n>>> Requesting I2C sweep (accelerometer must be powered)...")
        await c.write_gatt_char(RX, b"i\n", response=False)
        await asyncio.sleep(10.0)

        print("\n[done] You can close this window.")

asyncio.run(main())
