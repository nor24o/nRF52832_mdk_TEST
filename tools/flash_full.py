# Custom PlatformIO upload for nRF52832 + S132.
#
# WHY THIS EXISTS:
# The stock J-Link uploader only writes the application at 0x26000 and never the
# Nordic S132 SoftDevice that must live at 0x0-0x26000. On a BLANK board that
# leaves it dead (HardFault on reset - no BLE, no beep). This replaces the upload
# command so every `Upload` flashes the SoftDevice AND the app.
#
# `loadfile` compares first and SKIPS the SoftDevice if it already matches, so
# re-uploads on an already-provisioned board stay fast (only the app is written).
#
# For a truly fresh/odd board (e.g. one that previously held a DFU bootloader),
# do a one-time full wipe first: tools/provision.jlink (it erases, then flashes).

Import("env")
import os
import glob


def _find_jlink():
    for pat in (r"C:\Program Files\SEGGER\JLink*\JLink.exe",
                r"C:\Program Files (x86)\SEGGER\JLink*\JLink.exe"):
        hits = sorted(glob.glob(pat))
        if hits:
            return hits[-1]
    return "JLink.exe"  # fall back to PATH


JLINK  = _find_jlink()
SD_HEX = os.path.join(env["PROJECT_DIR"], "tools", "s132_6.1.1_mbr_only.hex")
SCRIPT = env.subst(os.path.join("$BUILD_DIR", "flash_full.jlink"))


def _enable_ppk2_power():
    try:
        import socket
        import time
        s = socket.create_connection(("127.0.0.1", 19876), timeout=2.0)
        s.sendall(b"on\n")
        resp = s.recv(256).decode("utf-8", errors="ignore").strip()
        s.close()
        time.sleep(0.2)
        print("[PPK2] Daemon confirmed power ON: %s" % resp)
    except Exception as e:
        print("[PPK2] Daemon not reachable (%s) - ensure ppk_daemon.py is running" % e)


def _write_script(source, target, env):
    _enable_ppk2_power()
    app_bin = env.subst("$BUILD_DIR/firmware.bin")
    with open(SCRIPT, "w") as f:
        f.write("si SWD\n")
        f.write("speed 4000\n")
        f.write("device NRF52832_XXAA\n")
        f.write("connect\n")
        f.write('loadfile "%s"\n' % SD_HEX)            # MBR + S132 (skipped if present)
        f.write('loadbin "%s", 0x26000\n' % app_bin)   # application
        f.write("r\n")
        f.write("g\n")
        f.write("q\n")


env.AddPreAction("upload", _write_script)
env.Replace(UPLOADCMD='"%s" -ExitOnError 1 -CommanderScript "%s"' % (JLINK, SCRIPT))
