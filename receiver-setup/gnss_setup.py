#!/usr/bin/env python3
"""GNSS Tracker receiver setup.

Finds u-blox F9/X20 receivers on USB, identifies them (UBX-MON-VER), and writes the
settings the GNSS Tracker app needs on UART1 (the port the ESP32 BLE bridge is
wired to). Settings are saved to RAM, battery-backed RAM and flash, then read
back to verify. Only settings that differ are written, so re-running it on an
already-configured receiver changes nothing.

Usage:
    gnss_setup              Install the background watcher (same as `install`)
    gnss_setup list         Detect and identify receivers (read-only)
    gnss_setup configure    Configure every receiver plugged in right now
    gnss_setup watch        Configure receivers as they are plugged in
    gnss_setup ignore ID    Never configure this chip (e.g. an RTK base)
    gnss_setup install      Start `watch` automatically at login (macOS/Windows)
    gnss_setup uninstall    Remove the login item

Requires pyserial (pip install pyserial).
"""

import argparse
import logging
import os
import platform
import socket
import struct
import subprocess
import sys
import time

try:
    from serial import Serial, SerialException
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is required: pip install pyserial")

APP_NAME = "GNSS Receiver Setup"
LABEL = "com.gnsstracker.receiver-setup"

UBLOX_VID = 0x1546
# USB-to-serial chips used on third-party F9P boards that wire USB to a UART
# instead of the receiver's own USB port. These are probed at several baud rates.
BRIDGE_VIDS = {
    0x0403: "FTDI",
    0x10C4: "Silicon Labs CP210x",
    0x1A86: "WCH CH340",
    0x067B: "Prolific",
}
# Most likely rates first: factory default, our target, then the rest.
PROBE_BAUDS = [38400, 460800, 115200, 9600, 230400, 921600]

# Single-instance guard for the watcher (a bound localhost port).
WATCH_LOCK_PORT = 47851

UART1_BAUD_KEY = 0x40520001
UART2_BAUD_KEY = 0x40530001
# Baud-rate changes can move the speed of the link we're talking over (if the
# receiver is reached through a USB-serial bridge on that UART), so they're
# applied last and followed by a reconnect check.
BAUD_KEYS = (UART1_BAUD_KEY, UART2_BAUD_KEY)

# Receivers this tool configures (MON-VER "MOD=" prefix). The X20 (protocol
# 50.x) uses the same key IDs for every setting below as the F9 (27.x) - checked
# against the u-blox X20 HPG 2.11 interface description and a ZED-X20P running
# HPG 2.02.
SUPPORTED_MODELS = ("ZED-F9", "NEO-F9", "ZED-X20")

# (key, value, description). Mirrors the working NEO-F9P setup.
SETTINGS = [
    (0x10730001, 1, "UART1 input UBX"),
    (0x10730004, 1, "UART1 input RTCM3"),
    (0x10740001, 1, "UART1 output UBX"),
    (0x10740002, 0, "UART1 output NMEA"),
    (0x10740004, 0, "UART1 output RTCM3"),
    (0x30210001, 100, "Measurement rate (ms)"),
    (0x20910007, 1, "NAV-PVT on UART1 (every epoch)"),
    (0x20910016, 10, "NAV-SAT on UART1 (every 10th epoch)"),
    (0x20910346, 10, "NAV-SIG on UART1 (every 10th epoch)"),
    # MON-* output rates count seconds, not navigation epochs (unlike NAV-*):
    # 1 = a spectrum every second. (It was 50 - every 50 s, not the 5 s meant.)
    (0x2091038C, 1, "MON-SPAN on UART1 (every second)"),
    # UART2 receives the RTK corrections from the rover bridge (ESP32 GPIO 4).
    (0x10750004, 1, "UART2 input RTCM3"),
    # Applied last (see BAUD_KEYS).
    (UART1_BAUD_KEY, 460800, "UART1 baud rate"),
    (UART2_BAUD_KEY, 115200, "UART2 baud rate"),
]
DESCRIPTIONS = {k: d for k, _, d in SETTINGS}

# Per-model differences from SETTINGS (MON-VER "MOD=" prefix -> {key: value}).
# The X20 runs at 20 Hz (verified 2026-12-17: steady 50 ms epochs, RTK FIXED,
# ~4.8 KB/s through the bridge), so NAV-SAT/NAV-SIG go to every 20th epoch to
# stay at once a second. F9 receivers keep 10 Hz.
MODEL_OVERRIDES = {
    "ZED-X20": {0x30210001: 50, 0x20910016: 20, 0x20910346: 20},
}


def settings_for(model):
    """SETTINGS as (key, value) targets for this receiver model."""
    targets = {k: v for k, v, _ in SETTINGS}
    for prefix, overrides in MODEL_OVERRIDES.items():
        if model.startswith(prefix):
            targets.update(overrides)
    return targets

# Base-station markers. A base must never get the rover setup (it would switch
# off its RTCM output), so any receiver in survey-in/fixed time mode, or sending
# RTCM 1005 (station position) or 1077 (GPS MSM7) on any port, is left alone.
TMODE_MODE_KEY = 0x20030001
BASE_RTCM_KEYS = [
    0x209102BD, 0x209102BE, 0x209102BF, 0x209102C0, 0x209102C1,  # 1005 I2C/UART1/UART2/USB/SPI
    0x209102CC, 0x209102CD, 0x209102CE, 0x209102CF, 0x209102D0,  # 1077 I2C/UART1/UART2/USB/SPI
]

LAYER_RAM, LAYER_BBR, LAYER_FLASH = 0x01, 0x02, 0x04
# VALGET takes a layer *index*, not a bitmask.
GET_RAM, GET_FLASH = 0, 2

log = logging.getLogger("gnss_setup")


# MARK: - UBX framing

def ubx_frame(cls, msg_id, payload=b""):
    body = bytes([cls, msg_id]) + struct.pack("<H", len(payload)) + payload
    ck_a = ck_b = 0
    for byte in body:
        ck_a = (ck_a + byte) & 0xFF
        ck_b = (ck_b + ck_a) & 0xFF
    return b"\xb5\x62" + body + bytes([ck_a, ck_b])


def value_size(key):
    """Byte size of a config value, from the size bits in its key ID."""
    return {1: 1, 2: 1, 3: 2, 4: 4, 5: 8}[(key >> 28) & 0x7]


class Receiver:
    """A UBX conversation over one open serial port."""

    def __init__(self, port, baud):
        self.port = port
        self.baud = baud
        self.ser = Serial(port, baud, timeout=0.05)
        self.buf = bytearray()
        self.ser.reset_input_buffer()

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def send(self, cls, msg_id, payload=b""):
        self.ser.write(ubx_frame(cls, msg_id, payload))

    def _frames(self):
        """Yields complete, checksum-valid UBX frames from the buffer. Non-UBX
        bytes (NMEA, RTCM, line noise at a wrong baud) are discarded."""
        while True:
            start = self.buf.find(b"\xb5\x62")
            if start < 0:
                del self.buf[:-1]
                return
            del self.buf[:start]
            if len(self.buf) < 6:
                return
            length = struct.unpack_from("<H", self.buf, 4)[0]
            if length > 8192:
                del self.buf[:2]
                continue
            total = 6 + length + 2
            if len(self.buf) < total:
                return
            frame = bytes(self.buf[:total])
            ck_a = ck_b = 0
            for byte in frame[2:-2]:
                ck_a = (ck_a + byte) & 0xFF
                ck_b = (ck_b + ck_a) & 0xFF
            if frame[-2:] != bytes([ck_a, ck_b]):
                del self.buf[:2]
                continue
            del self.buf[:total]
            yield frame[2], frame[3], frame[6:-2]

    def wait_for(self, match, timeout):
        """Reads until match(cls, id, payload) returns something other than None."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.buf += self.ser.read(4096)
            for cls, msg_id, payload in self._frames():
                result = match(cls, msg_id, payload)
                if result is not None:
                    return result
        return None

    def _ack_match(self, cls, msg_id):
        def match(c, i, p):
            if c == 0x05 and len(p) >= 2 and p[0] == cls and p[1] == msg_id:
                return "ack" if i == 0x01 else "nak"
            return None
        return match

    # MARK: Queries

    def version(self, timeout=1.0):
        """UBX-MON-VER as a dict (model, firmware, protocol), or None."""
        self.send(0x0A, 0x04)

        def match(c, i, p):
            if c != 0x0A or i != 0x04 or len(p) < 40:
                return None
            info = {"sw": p[:30].rstrip(b"\0").decode(errors="replace"),
                    "model": "unknown", "firmware": "unknown", "protocol": "unknown"}
            for off in range(40, len(p) - 29, 30):
                ext = p[off:off + 30].rstrip(b"\0").decode(errors="replace")
                if ext.startswith("MOD="):
                    info["model"] = ext[4:]
                elif ext.startswith("FWVER="):
                    info["firmware"] = ext[6:]
                elif ext.startswith("PROTVER="):
                    info["protocol"] = ext[8:]
            return info
        return self.wait_for(match, timeout)

    def unique_id(self, timeout=1.0):
        """Chip serial (UBX-SEC-UNIQID) as hex, used to avoid configuring the
        same receiver twice when it shows up on several ports."""
        self.send(0x27, 0x03)

        def match(c, i, p):
            if c == 0x27 and i == 0x03 and len(p) >= 9:
                return p[4:].hex()
            return None
        return self.wait_for(match, timeout)

    def valget(self, keys, layer, timeout=1.5):
        """UBX-CFG-VALGET. Returns {key: value}, or None on NAK/timeout. A NAK
        on the flash layer means one of the keys isn't stored there."""
        payload = bytes([0, layer, 0, 0]) + b"".join(struct.pack("<I", k) for k in keys)
        self.send(0x06, 0x8B, payload)
        ack = self._ack_match(0x06, 0x8B)

        def match(c, i, p):
            if c == 0x06 and i == 0x8B and len(p) >= 4:
                values, data = {}, p[4:]
                while len(data) >= 4:
                    key = struct.unpack_from("<I", data)[0]
                    size = value_size(key)
                    values[key] = int.from_bytes(data[4:4 + size], "little")
                    data = data[4 + size:]
                return values
            if ack(c, i, p) == "nak":
                return False
            return None
        result = self.wait_for(match, timeout)
        return result or None

    def valget_each(self, keys, layer):
        """VALGET that falls back to one key at a time when the batch NAKs, so
        keys missing from a layer don't hide the ones that are present."""
        values = self.valget(keys, layer)
        if values is not None:
            return values
        values = {}
        for key in keys:
            single = self.valget([key], layer, timeout=0.8)
            if single:
                values.update(single)
        return values

    def valset(self, items, layers, timeout=2.0):
        """UBX-CFG-VALSET. Returns 'ack', 'nak' or None (no reply)."""
        payload = bytes([0, layers, 0, 0])
        for key, value in items:
            payload += struct.pack("<I", key) + int(value).to_bytes(value_size(key), "little")
        self.send(0x06, 0x8A, payload)
        return self.wait_for(self._ack_match(0x06, 0x8A), timeout)


# MARK: - Discovery

def candidate_ports():
    """Serial ports that could be a u-blox receiver. Other USB devices
    (ESP32s, phones, drives) are never opened."""
    found = []
    for p in list_ports.comports():
        if p.vid == UBLOX_VID:
            found.append((p.device, "u-blox USB"))
        elif p.vid in BRIDGE_VIDS:
            found.append((p.device, f"{BRIDGE_VIDS[p.vid]} USB-serial"))
    return found


def open_receiver(port, attempts=3):
    """Opens a port and finds a baud rate the receiver answers at. A receiver's
    own USB port ignores baud, so it answers on the first try. Returns
    (Receiver, version info) or (None, None)."""
    for attempt in range(attempts):
        for baud in PROBE_BAUDS:
            try:
                rx = Receiver(port, baud)
            except (SerialException, OSError) as e:
                if os.path.exists(port) or platform.system() == "Windows":
                    log.warning("%s: can't open (%s). Is u-center or another app using it?", port, e)
                else:
                    log.warning("%s: port disappeared (unplugged?).", port)
                return None, None
            info = rx.version(timeout=0.8)
            if info:
                return rx, info
            rx.close()
        # A receiver that was just plugged in can take a second to boot.
        time.sleep(1.0)
    return None, None


def find_receivers():
    receivers = []
    for port, kind in candidate_ports():
        rx, info = open_receiver(port)
        if rx:
            receivers.append((rx, info, kind))
    return receivers


# MARK: - Configuration

def describe(info):
    return f"{info['model']} (firmware {info['firmware']}, protocol {info['protocol']})"


def base_station_reason(rx):
    """Why this receiver looks like an RTK base, or None if it doesn't."""
    values = rx.valget_each([TMODE_MODE_KEY] + BASE_RTCM_KEYS, GET_RAM)
    mode = values.get(TMODE_MODE_KEY, 0)
    if mode:
        return "time mode is " + {1: "survey-in", 2: "fixed position"}.get(mode, f"mode {mode}")
    if any(values.get(k, 0) for k in BASE_RTCM_KEYS):
        return "it is sending RTCM base messages"
    return None


def configure(rx, info, dry_run=False):
    """Brings one receiver to SETTINGS. Returns (ok, summary message)."""
    keys = [k for k, _, _ in SETTINGS]
    targets = settings_for(info["model"])

    ram = rx.valget_each(keys, GET_RAM)
    flash = rx.valget_each(keys, GET_FLASH)
    if not ram:
        return False, "Receiver did not answer the settings query."

    changes = [k for k in keys if ram.get(k) != targets[k] or flash.get(k) != targets[k]]
    if not changes:
        return True, "Already configured. Nothing changed."

    for k in changes:
        now = ram.get(k, "?")
        saved = "saved" if flash.get(k) == targets[k] else "not saved"
        log.info("  %-38s %s -> %s (%s)", DESCRIPTIONS[k], now, targets[k], saved)
    if dry_run:
        return True, f"Dry run: {len(changes)} setting(s) would change."

    layers = LAYER_RAM | LAYER_BBR | LAYER_FLASH
    unsupported = []

    normal = [(k, targets[k]) for k in changes if k not in BAUD_KEYS]
    if normal and rx.valset(normal, layers) != "ack":
        # Retry one at a time so a single unsupported key doesn't block the rest.
        for item in normal:
            if rx.valset([item], layers) != "ack":
                unsupported.append(item[0])

    baud_changes = [(k, targets[k]) for k in changes if k in BAUD_KEYS]
    if baud_changes:
        # No reply is expected if our own link is one of these UARTs: the receiver
        # switches speed before (or while) answering. Verification below settles it.
        reply = rx.valset(baud_changes, layers)
        if reply == "nak":
            for item in baud_changes:
                if rx.valset([item], layers) == "nak":
                    unsupported.append(item[0])
        if rx.version(timeout=1.0) is None:
            # We were on one of the UARTs just changed; find it at its new speed.
            port = rx.port
            rx.close()
            rx = None
            for _, baud in baud_changes:
                log.info("  Link moved; reconnecting at %d baud.", baud)
                candidate = Receiver(port, baud)
                if candidate.version(timeout=2.0) is not None:
                    rx = candidate
                    break
                candidate.close()
            if rx is None:
                return False, "Lost contact after changing the baud rate. Unplug and re-run to verify."

    # Verify from the receiver itself, both live (RAM) and saved (flash).
    ram = rx.valget_each(keys, GET_RAM)
    flash = rx.valget_each(keys, GET_FLASH)
    rx.close()
    bad = [k for k in keys if k not in unsupported
           and (ram.get(k) != targets[k] or flash.get(k) != targets[k])]

    if unsupported:
        names = ", ".join(DESCRIPTIONS[k] for k in unsupported)
        log.warning("  Not supported by this firmware: %s", names)
    if bad:
        names = ", ".join(DESCRIPTIONS[k] for k in bad)
        return False, f"Verification failed for: {names}"
    msg = f"Configured and saved {len(changes)} setting(s)."
    if unsupported:
        msg += f" {len(unsupported)} not supported by this firmware."
    return True, msg


def handle(rx, info, kind, dry_run=False, seen_ids=None, force=False):
    """Identifies, de-duplicates, configures and reports one receiver."""
    uid = rx.unique_id()
    log.info("%s: %s via %s at %d baud%s", rx.port, describe(info), kind, rx.baud,
             f", chip {uid}" if uid else "")
    if uid and uid in load_ignored():
        log.info("  Chip %s is on the ignore list; leaving it alone.", uid)
        rx.close()
        return
    if seen_ids is not None and uid and uid in seen_ids:
        log.info("  Same receiver as %s; skipping.", seen_ids[uid])
        rx.close()
        return
    if not info["model"].startswith(SUPPORTED_MODELS):
        log.warning("  %s isn't a receiver this tool knows; skipping.", info["model"])
        rx.close()
        return
    if not force:
        reason = base_station_reason(rx)
        if reason:
            log.info("  Looks like a base station (%s); leaving it alone. Use --force to override.", reason)
            rx.close()
            return
    if seen_ids is not None and uid:
        seen_ids[uid] = rx.port
    port = rx.port
    try:
        ok, msg = configure(rx, info, dry_run)
    except (SerialException, OSError) as e:
        ok, msg = False, f"Connection lost ({e})."
    (log.info if ok else log.error)("  %s", msg)
    if not dry_run:
        notify(f"{info['model']} {'ready' if ok else 'setup failed'}", msg)
    log.debug("done with %s", port)


# MARK: - Ignore list

def ignore_path():
    return os.path.join(os.path.dirname(log_path()), "GNSSReceiverSetup-ignore.txt")


def load_ignored():
    """Chip IDs (UBX-SEC-UNIQID hex) that are never configured, e.g. a base."""
    try:
        with open(ignore_path()) as f:
            return {line.split("#")[0].strip().lower() for line in f} - {""}
    except FileNotFoundError:
        return set()


def cmd_ignore(args):
    chip = args.chip.strip().lower()
    if chip not in load_ignored():
        with open(ignore_path(), "a") as f:
            f.write(f"{chip}  # {args.note or 'ignored'}\n")
    print(f"Chip {chip} will never be configured. List: {ignore_path()}")


# MARK: - Notifications

def notify(title, message):
    """Best-effort desktop notification; the log file always has the details."""
    system = platform.system()
    try:
        if system == "Darwin":
            esc = lambda s: s.replace("\\", "\\\\").replace('"', '\\"')
            subprocess.Popen(["osascript", "-e",
                              f'display notification "{esc(message)}" with title "{esc(APP_NAME)}" subtitle "{esc(title)}"'])
        elif system == "Windows":
            esc = lambda s: s.replace("'", "''")
            script = (
                "Add-Type -AssemblyName System.Windows.Forms;"
                "$n=New-Object System.Windows.Forms.NotifyIcon;"
                "$n.Icon=[System.Drawing.SystemIcons]::Information;$n.Visible=$true;"
                f"$n.ShowBalloonTip(8000,'{esc(title)}','{esc(message)}','Info');"
                "Start-Sleep 9;$n.Dispose()"
            )
            subprocess.Popen(["powershell", "-NoProfile", "-WindowStyle", "Hidden", "-Command", script],
                             creationflags=0x08000000)  # CREATE_NO_WINDOW
    except Exception:
        pass


# MARK: - Commands

def cmd_list(_args):
    receivers = find_receivers()
    if not receivers:
        print("No u-blox receivers found.")
    for rx, info, kind in receivers:
        uid = rx.unique_id()
        print(f"{rx.port}: {describe(info)} via {kind} at {rx.baud} baud"
              + (f", chip {uid}" if uid else ""))
        rx.close()


def cmd_configure(args):
    if args.port:
        rx, info = open_receiver(args.port)
        if not rx:
            sys.exit(f"No u-blox receiver answered on {args.port}.")
        handle(rx, info, "selected port", args.dry_run, force=args.force)
        return
    receivers = find_receivers()
    if not receivers:
        print("No u-blox receivers found.")
    seen = {}
    for rx, info, kind in receivers:
        handle(rx, info, kind, args.dry_run, seen, force=args.force)


def cmd_watch(_args):
    try:
        lock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        lock.bind(("127.0.0.1", WATCH_LOCK_PORT))
    except OSError:
        log.info("Watcher is already running.")
        return
    log.info("Watching for u-blox receivers. Plug one in to configure it.")
    known = set()
    while True:
        current = dict(candidate_ports())
        for port in sorted(set(current) - known):
            log.info("%s connected.", port)
            rx, info = open_receiver(port)
            if rx:
                # Fresh de-dup set per plug event: a receiver exposing several
                # ports is caught by the idempotent check instead.
                handle(rx, info, current[port])
            else:
                log.info("%s: no u-blox receiver answered.", port)
        for port in known - set(current):
            log.info("%s disconnected.", port)
        known = set(current)
        time.sleep(2.0)


def launch_command():
    """How to start the watcher: the packaged executable, or Python + this script."""
    if getattr(sys, "frozen", False):
        return [sys.executable, "watch"]
    python = sys.executable
    if platform.system() == "Windows":
        pythonw = os.path.join(os.path.dirname(python), "pythonw.exe")
        if os.path.exists(pythonw):
            python = pythonw
    return [python, os.path.abspath(__file__), "watch"]


def mac_plist_path():
    return os.path.expanduser(f"~/Library/LaunchAgents/{LABEL}.plist")


def cmd_install(_args):
    cmd = launch_command()
    system = platform.system()
    if system == "Darwin":
        from xml.sax.saxutils import escape
        args_xml = "".join(f"\n        <string>{escape(a)}</string>" for a in cmd)
        plist = f"""<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>Label</key>
    <string>{LABEL}</string>
    <key>ProgramArguments</key>
    <array>{args_xml}
    </array>
    <key>RunAtLoad</key>
    <true/>
    <key>KeepAlive</key>
    <true/>
</dict>
</plist>
"""
        path = mac_plist_path()
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write(plist)
        domain = f"gui/{os.getuid()}"
        subprocess.run(["launchctl", "bootout", f"{domain}/{LABEL}"], capture_output=True)
        subprocess.run(["launchctl", "bootstrap", domain, path], check=True)
    elif system == "Windows":
        import winreg
        value = subprocess.list2cmdline(cmd)
        with winreg.OpenKey(winreg.HKEY_CURRENT_USER,
                            r"Software\Microsoft\Windows\CurrentVersion\Run", 0,
                            winreg.KEY_SET_VALUE) as key:
            winreg.SetValueEx(key, APP_NAME, 0, winreg.REG_SZ, value)
        # DETACHED_PROCESS | CREATE_NEW_PROCESS_GROUP | CREATE_NO_WINDOW
        subprocess.Popen(cmd, creationflags=0x00000008 | 0x00000200 | 0x08000000, close_fds=True)
    else:
        sys.exit("Automatic start is only set up on macOS and Windows. Run `watch` instead.")
    print(f"{APP_NAME} is installed and running.")
    print("Plug in a u-blox receiver and it will be configured automatically.")
    print(f"Log: {log_path()}")


def cmd_uninstall(_args):
    system = platform.system()
    if system == "Darwin":
        subprocess.run(["launchctl", "bootout", f"gui/{os.getuid()}/{LABEL}"], capture_output=True)
        if os.path.exists(mac_plist_path()):
            os.remove(mac_plist_path())
    elif system == "Windows":
        import winreg
        try:
            with winreg.OpenKey(winreg.HKEY_CURRENT_USER,
                                r"Software\Microsoft\Windows\CurrentVersion\Run", 0,
                                winreg.KEY_SET_VALUE) as key:
                winreg.DeleteValue(key, APP_NAME)
        except FileNotFoundError:
            pass
        print("Removed from login items. A running watcher stops at next sign-out.")
    print(f"{APP_NAME} uninstalled.")


# MARK: - Entry point

def log_path():
    if platform.system() == "Windows":
        base = os.path.join(os.environ.get("LOCALAPPDATA", os.path.expanduser("~")), "GNSSReceiverSetup")
    elif platform.system() == "Darwin":
        base = os.path.expanduser("~/Library/Logs")
    else:
        base = os.path.expanduser("~/.local/state")
    os.makedirs(base, exist_ok=True)
    return os.path.join(base, "GNSSReceiverSetup.log")


def main():
    parser = argparse.ArgumentParser(prog="gnss_setup", description=APP_NAME)
    sub = parser.add_subparsers(dest="command")
    sub.add_parser("list", help="detect and identify receivers (read-only)")
    p = sub.add_parser("configure", help="configure receivers plugged in now")
    p.add_argument("--port", help="only this serial port")
    p.add_argument("--dry-run", action="store_true", help="show changes without writing")
    p.add_argument("--force", action="store_true", help="configure even if it looks like a base station")
    sub.add_parser("watch", help="configure receivers as they are plugged in")
    p = sub.add_parser("ignore", help="never configure this chip (ID from `list`)")
    p.add_argument("chip")
    p.add_argument("--note", help="label stored with the ID, e.g. 'my base'")
    sub.add_parser("install", help="run the watcher automatically at login")
    sub.add_parser("uninstall", help="remove the login item")
    args = parser.parse_args()

    handlers = [logging.FileHandler(log_path())]
    if sys.stdout is not None:
        handlers.append(logging.StreamHandler(sys.stdout))
    logging.basicConfig(level=logging.INFO, handlers=handlers,
                        format="%(asctime)s %(message)s", datefmt="%Y-%m-%d %H:%M:%S")

    commands = {"list": cmd_list, "configure": cmd_configure, "watch": cmd_watch, "ignore": cmd_ignore,
                "install": cmd_install, "uninstall": cmd_uninstall}
    commands.get(args.command or "install")(args)


if __name__ == "__main__":
    main()
