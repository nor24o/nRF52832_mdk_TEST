import socket
import struct
import time
import json
import serial
from ppk2_api.ppk2_api import PPK2_API

HOST = "127.0.0.1"
PORT = 19876


def init_ppk2(voltage_mv=3300):
    ports = PPK2_API.list_devices()
    if not ports:
        raise RuntimeError("No PPK2 device found on USB!")
    com_port = ports[0]
    ser = serial.Serial(com_port, 9600, timeout=1, write_timeout=1)
    ser.write(struct.pack("B", 0x07))  # AVERAGE_STOP
    time.sleep(0.1)
    ser.reset_input_buffer()
    ser.close()

    ppk2 = PPK2_API(com_port, timeout=1, write_timeout=1)
    ppk2.get_modifiers()
    ppk2.use_source_meter()
    ppk2.set_source_voltage(voltage_mv)
    ppk2.toggle_DUT_power("ON")
    print(f"[PPK2 Daemon] Connected on {com_port}, VOUT={voltage_mv}mV, Power=ON (held open permanently)", flush=True)
    return ppk2


def do_measure(ppk2, duration_s=2.0):
    ppk2.ser.reset_input_buffer()
    ppk2.remainder = {"sequence": b"", "len": 0}
    ppk2.rolling_avg = None
    ppk2.rolling_avg4 = None
    ppk2.prev_range = None
    ppk2.start_measuring()
    samples = []
    t0 = time.time()
    while time.time() - t0 < duration_s:
        data = ppk2.get_data()
        if data:
            s, _ = ppk2.get_samples(data)
            samples.extend(s)
        time.sleep(0.005)
    ppk2.stop_measuring()
    time.sleep(0.05)
    ppk2.ser.reset_input_buffer()
    ppk2.toggle_DUT_power("ON")
    if not samples:
        return {"error": "No samples"}
    sorted_s = sorted(samples)
    n = len(samples)
    return {
        "samples": n,
        "duration_s": duration_s,
        "avg_ua": round(sum(samples) / n, 2),
        "med_ua": round(sorted_s[n // 2], 2),
        "p10_ua": round(sorted_s[int(n * 0.10)], 2),
        "p90_ua": round(sorted_s[int(n * 0.90)], 2),
        "min_ua": round(sorted_s[0], 2),
        "max_ua": round(sorted_s[-1], 2),
    }


def main():
    ppk2 = init_ppk2(3300)
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((HOST, PORT))
    srv.listen(5)
    print(f"[PPK2 Daemon] Listening on {HOST}:{PORT}", flush=True)
    while True:
        conn, _ = srv.accept()
        try:
            cmd = conn.recv(1024).decode("utf-8").strip()
            parts = cmd.split()
            action = parts[0] if parts else "status"
            if action == "on":
                ppk2.toggle_DUT_power("ON")
                conn.sendall(b'{"status":"ON"}\n')
            elif action == "por":
                wait_s = float(parts[1]) if len(parts) > 1 else 0.4
                ppk2.toggle_DUT_power("OFF")
                time.sleep(wait_s)
                ppk2.toggle_DUT_power("ON")
                conn.sendall(b'{"status":"POR_DONE_ON"}\n')
            elif action == "measure":
                dur = float(parts[1]) if len(parts) > 1 else 2.0
                res = do_measure(ppk2, dur)
                conn.sendall((json.dumps(res) + "\n").encode("utf-8"))
            else:
                ppk2.toggle_DUT_power("ON")
                conn.sendall(b'{"status":"ALIVE_ON"}\n')
        except Exception as e:
            conn.sendall((json.dumps({"error": str(e)}) + "\n").encode("utf-8"))
        finally:
            conn.close()


if __name__ == "__main__":
    main()
