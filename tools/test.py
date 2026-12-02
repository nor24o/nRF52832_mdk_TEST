import asyncio
import sys
from bleak import BleakScanner, BleakClient

UART_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
UART_TX_CHAR_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
UART_RX_CHAR_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"

def stream_from_nrf(sender, data):
    """Direct, unbuffered output stream to terminal."""
    sys.stdout.write(data.decode('utf-8', errors='replace'))
    sys.stdout.flush()

async def get_stdin_line():
    """Reads stdin in a separate thread worker."""
    loop = asyncio.get_running_loop()
    return await loop.run_in_executor(None, sys.stdin.readline)

async def stream_to_nrf(client):
    """Non-blocking input loop with disconnect detection and MTU chunking."""
    while client.is_connected:
        read_task = asyncio.create_task(get_stdin_line())
        
        # Poll connection state while waiting for terminal input
        while client.is_connected and not read_task.done():
            await asyncio.sleep(0.05)

        # Handle disconnect clean-up
        if not client.is_connected:
            read_task.cancel()
            break

        line = read_task.result()
        if line and client.is_connected:
            # Chunk long input strings to fit within standard BLE ATT MTU (20 payload bytes)
            raw_bytes = line.encode('utf-8')
            chunk_size = 20
            for i in range(0, len(raw_bytes), chunk_size):
                chunk = raw_bytes[i:i + chunk_size]
                await client.write_gatt_char(
                    UART_RX_CHAR_UUID,
                    chunk,
                    response=False
                )

async def main():
    while True:
        try:
            # Each board advertises a unique per-chip name "nRF52-Sensor-XXXXXX",
            # so match by prefix and connect to the first (or strongest) one.
            print("Searching for tracker over Bluetooth (hold P0.21 button while plugging in power)...")
            discovered = await BleakScanner.discover(timeout=5.0, return_adv=True)
            matches = []
            for d, adv in discovered.values():
                name = d.name or adv.local_name or ""
                uuids = [u.lower() for u in (adv.service_uuids or [])]
                if name.startswith("nRF52-") or UART_SERVICE_UUID in uuids:
                    matches.append(d)

            if not matches:
                print("[-] Device not found. Retrying in 2 seconds...")
                await asyncio.sleep(2.0)
                continue

            device = matches[0]
            if len(matches) > 1:
                print("[*] Multiple boards found:",
                      ", ".join(f"{d.name}" for d in matches))
            print(f"[+] Found {device.name} ({device.address})! Connecting...")

            async with BleakClient(device) as client:
                print("[+] Connected! Subscribing to notifications...")
                
                # Enable CCCD notifications
                await client.start_notify(UART_TX_CHAR_UUID, stream_from_nrf)
                
                # Give the GATT layer and connection parameter updates time to settle
                await asyncio.sleep(1.0)
                
                print("[+] Line stable. Requesting menu...")
                await client.write_gatt_char(UART_RX_CHAR_UUID, b"m\n", response=False)

                # Enter active input stream
                await stream_to_nrf(client)

        except Exception as e:
            print(f"\n[-] Connection dropped/failed: {e}")
            print("[*] Reconnecting in 2 seconds...\n")
            await asyncio.sleep(2.0)

if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n[Terminal Closed]")
        sys.exit(0)