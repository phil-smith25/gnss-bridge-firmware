"""
Flashes (or monitors) an ESP32-C6 with the GNSS bridge firmware, asking which
board, which role - rover bridge or base station - and, for a base, its
Wi-Fi and caster settings. One firmware image serves both roles; the role and
settings go into the small `bridgecfg` flash partition (format: see
include/RoleConfig.h), written in the same esptool run as the firmware. No
passwords are ever compiled in or committed.

Every ESP32-C6 in USB-Serial/JTAG mode enumerates with the same generic
VID/PID, so boards are told apart by their USB serial number (unique per chip,
derived from its MAC, readable without resetting the board). A registry
remembers each board's role:

  rover  - rover bridge (BLE <-> F9P; the app runs the NTRIP client)
  base   - base station (F9P RTCM -> Wi-Fi -> NTRIP caster)
  other  - anything else; never flashed or monitored

On upload (plain builds never prompt):

  * A board it hasn't seen before -> popup: what is it?
  * Several rover/base boards      -> popup: which one?
  * Always                         -> popup: flash it as Rover or Base?
                                      (defaults to its remembered role)
  * Base                           -> popup: use the saved settings, or enter
                                      Wi-Fi SSID/password, caster, mountpoint,
                                      source password, receiver baud
  * Cancel at any point            -> nothing is touched.

Base settings are remembered per board: passwords in the macOS Keychain
(service "GNSS_Bridge"), everything else in ~/.gnss_bridge_base_settings.json.
Registry: ~/.gnss_bridge_boards.json

PlatformIO's built-in serial monitor never runs project scripts and would
auto-pick the first ESP32-C6 it sees, so platformio.ini disables it. Use
`python3 tools/flash_bridge.py --monitor` (VS Code: Terminal > Run Task >
"Monitor bridge").

Command line:
    python3 tools/flash_bridge.py --list        show connected serial devices + roles (no device touched)
    python3 tools/flash_bridge.py --boards      show the registry
    python3 tools/flash_bridge.py --forget SERIAL   remove a board from the registry
    python3 tools/flash_bridge.py --resolve     run the board selection, print the port
    python3 tools/flash_bridge.py --monitor     choose a board, open the serial monitor on it
    python3 tools/flash_bridge.py --configure   change a board's role/settings WITHOUT reflashing
                                                the firmware (writes only `bridgecfg`, then resets it)
"""

import json
import os
import struct
import subprocess
import sys
import tempfile
import zlib

ESPRESSIF_VID = 0x303A
USB_SERIAL_JTAG_PID = 0x1001

REGISTRY_PATH = os.path.expanduser("~/.gnss_bridge_boards.json")
BASE_SETTINGS_PATH = os.path.expanduser("~/.gnss_bridge_base_settings.json")
KEYCHAIN_SERVICE = "GNSS_Bridge"

ROLE_LABELS = {"rover": "Rover bridge", "base": "Base station", "other": "Other"}
FLASHABLE = ("rover", "base")

# A path that can't exist, so nothing can silently resolve to another device.
NO_PORT = "/dev/bridge-board-not-selected"

# bridgecfg partition image format (must match include/RoleConfig.h).
CONFIG_MAGIC = b"GBCF"
CONFIG_VERSION = 1
CONFIG_PARTITION = "bridgecfg"

# Base settings: (key, prompt, default, secret)
BASE_FIELDS = [
    ("wifi_ssid", "Wi-Fi network name (SSID) the base station joins:", "", False),
    ("wifi_password", "Wi-Fi password (leave blank for an open network):", "", True),
    ("caster_host", "NTRIP caster host:", "rtk2go.com", False),
    ("caster_port", "NTRIP caster port:", "2101", False),
    ("mountpoint", "Mountpoint to upload to (without the leading /):", "", False),
    ("source_password", "Caster upload (SOURCE) password for this mountpoint:", "", True),
    ("gnss_baud", "Baud rate of the base receiver's UART (ESP32 pins 16/17):", "115200", False),
]
# Byte limits, matching the buffers in RoleConfig.h.
FIELD_LIMITS = {"wifi_ssid": 32, "wifi_password": 64, "caster_host": 64, "mountpoint": 64,
                "source_password": 64}

PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) if "__file__" in globals() else os.getcwd()


# MARK: - Registry and saved settings

def load_registry():
    try:
        with open(REGISTRY_PATH) as f:
            data = json.load(f)
        return {k.upper(): v for k, v in data.items() if v in ROLE_LABELS}
    except FileNotFoundError:
        return {}  # first run: every board gets the "what is this?" popup
    except (OSError, ValueError):
        # Unreadable registry: treat every board as unknown (so the user is
        # asked) rather than guessing.
        return {}


def _save_json(path, data):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(data, f, indent=2, sort_keys=True)
    os.replace(tmp, path)


def save_registry(registry):
    _save_json(REGISTRY_PATH, registry)


def _keychain_account(serial, key):
    return f"{serial} {key}"


def keychain_get(serial, key):
    if sys.platform != "darwin":
        return None
    out = subprocess.run(["security", "find-generic-password", "-s", KEYCHAIN_SERVICE,
                          "-a", _keychain_account(serial, key), "-w"],
                         capture_output=True, text=True)
    return out.stdout.rstrip("\n") if out.returncode == 0 else None


def keychain_set(serial, key, value):
    if sys.platform != "darwin":
        return False
    out = subprocess.run(["security", "add-generic-password", "-U", "-s", KEYCHAIN_SERVICE,
                          "-a", _keychain_account(serial, key), "-w", value],
                         capture_output=True, text=True)
    return out.returncode == 0


def load_base_settings(serial):
    """Saved settings for this board (passwords from the Keychain), or {}."""
    try:
        with open(BASE_SETTINGS_PATH) as f:
            settings = dict(json.load(f).get(serial, {}))
    except (OSError, ValueError):
        settings = {}
    for key, _prompt, _default, secret in BASE_FIELDS:
        if secret:
            settings.pop(key, None)  # passwords only ever come from the Keychain
            value = keychain_get(serial, key)
            if value is not None:
                settings[key] = value
    return settings


def save_base_settings(serial, settings):
    try:
        with open(BASE_SETTINGS_PATH) as f:
            everything = json.load(f)
    except (OSError, ValueError):
        everything = {}
    plain = {}
    for key, _prompt, _default, secret in BASE_FIELDS:
        if secret:
            if not keychain_set(serial, key, settings[key]):
                print(f"[flash_bridge] Note: couldn't save {key} to the Keychain; you'll be asked again.")
        else:
            plain[key] = settings[key]
    everything[serial] = plain
    _save_json(BASE_SETTINGS_PATH, everything)


# MARK: - Devices

def esp32_boards():
    """Connected ESP32-C6 boards as [(device, SERIAL)], by passive enumeration."""
    import serial.tools.list_ports as lp

    boards = []
    for p in lp.comports():
        if p.vid == ESPRESSIF_VID and p.pid == USB_SERIAL_JTAG_PID and p.serial_number:
            boards.append((p.device, p.serial_number.upper()))
    return sorted(boards)


# MARK: - Popups

class PopupError(Exception):
    """The popup couldn't be shown at all (as opposed to the user cancelling)."""


def _osascript(script):
    """Runs AppleScript; returns its output, or None if the user cancelled.
    Raises PopupError if the dialog couldn't be shown."""
    try:
        out = subprocess.run(["osascript", "-e", script], capture_output=True, text=True, timeout=600)
    except subprocess.TimeoutExpired:
        raise PopupError("no answer within 10 minutes")
    except OSError as e:
        raise PopupError(str(e))
    if out.returncode != 0:
        err = out.stderr.strip()
        if "-128" in err or "User canceled" in err:
            return None
        raise PopupError(err or f"osascript exited {out.returncode}")
    return out.stdout.rstrip("\n")


def _as_string(s):
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def choose(title, prompt, options, default=None):
    """Asks the user to pick one of `options` (strings). Returns it, or None."""
    default = default if default in options else options[0]
    if sys.platform == "darwin":
        items = "{" + ", ".join(_as_string(o) for o in options) + "}"
        answer = _osascript(
            f"choose from list {items} with title {_as_string(title)} "
            f"with prompt {_as_string(prompt)} default items {{{_as_string(default)}}}"
        )
        return None if answer in (None, "false") else answer
    try:
        import tkinter as tk
        from tkinter import simpledialog

        root = tk.Tk()
        root.withdraw()
        lines = "\n".join(f"{i + 1}. {o}" for i, o in enumerate(options))
        answer = simpledialog.askinteger(title, f"{prompt}\n\n{lines}\n\nEnter a number:",
                                         minvalue=1, maxvalue=len(options), parent=root,
                                         initialvalue=options.index(default) + 1)
        root.destroy()
        return options[answer - 1] if answer else None
    except Exception:
        pass
    if sys.stdin and sys.stdin.isatty():
        print(f"\n{title}\n{prompt}")
        for i, o in enumerate(options):
            print(f"  {i + 1}. {o}")
        try:
            answer = int(input("Enter a number (blank to cancel): ") or 0)
        except (ValueError, EOFError):
            return None
        return options[answer - 1] if 1 <= answer <= len(options) else None
    return None  # no way to ask: refuse rather than guess


def ask_text(title, prompt, default="", secret=False):
    """Asks for a line of text. Returns it (possibly empty), or None if cancelled."""
    if sys.platform == "darwin":
        script = (f"text returned of (display dialog {_as_string(prompt)} with title {_as_string(title)} "
                  f"default answer {_as_string(default)}" + (" with hidden answer" if secret else "") + ")")
        return _osascript(script)
    try:
        import tkinter as tk
        from tkinter import simpledialog

        root = tk.Tk()
        root.withdraw()
        answer = simpledialog.askstring(title, prompt, initialvalue=default, show="*" if secret else None,
                                        parent=root)
        root.destroy()
        return answer
    except Exception:
        pass
    if sys.stdin and sys.stdin.isatty():
        import getpass

        try:
            if secret:
                return getpass.getpass(f"{prompt} (blank = keep saved) ") or default
            return input(f"{prompt} [{default}] ") or default
        except EOFError:
            return None
    return None


def ask_role(serial):
    options = ["Rover bridge", "Base station", "Other (never flash it)"]
    answer = choose("New ESP32 connected",
                    f"An ESP32 this project hasn't seen before is connected (serial {serial}).\n"
                    "What is it? Your answer is remembered (you can change it when flashing).",
                    options)
    if answer is None:
        return None
    return ["rover", "base", "other"][options.index(answer)]


# MARK: - Selection

def select_board(action):
    """Returns (device, serial, message). device is None when nothing should be touched."""
    boards = esp32_boards()
    if not boards:
        return None, None, "No ESP32 board is connected."

    registry = load_registry()
    for device, serial in boards:
        if serial not in registry:
            role = ask_role(serial)
            if role is None:
                return None, None, f"Cancelled: the new board on {device} wasn't identified, so nothing was touched."
            registry[serial] = role
            save_registry(registry)

    usable = [(d, s) for d, s in boards if registry.get(s) in FLASHABLE]
    skipped = [f"{ROLE_LABELS[registry[s]]} {s} on {d}" for d, s in boards if registry.get(s) not in FLASHABLE]
    note = f" (left alone: {'; '.join(skipped)})" if skipped else ""

    if not usable:
        return None, None, "No rover or base board is connected" + note + ", so nothing was touched."
    if len(usable) == 1:
        device, serial = usable[0]
        return device, serial, f"{ROLE_LABELS[registry[serial]]} {serial} on {device}" + note

    options = [f"{ROLE_LABELS[registry[s]]} {s}  ({d})" for d, s in usable]
    answer = choose("Choose a board", f"Several bridge boards are connected. Which one should be {action}ed?",
                    options)
    if answer is None:
        return None, None, "Cancelled, so nothing was touched."
    device, serial = usable[options.index(answer)]
    return device, serial, f"{ROLE_LABELS[registry[serial]]} {serial} on {device} (chosen)" + note


def ask_flash_role(serial):
    """Asks which role to flash; remembers it. Returns 'rover', 'base' or None."""
    registry = load_registry()
    current = registry.get(serial, "rover")
    options = ["Rover bridge  (BLE to the app; the app runs NTRIP)",
               "Base station  (Wi-Fi; uploads corrections to the caster)"]
    answer = choose(f"Flash ESP32 {serial}",
                    f"Set up ESP32 {serial} as which role?\n(Remembered role: {ROLE_LABELS[current]}.)",
                    options, default=options[1] if current == "base" else options[0])
    if answer is None:
        return None
    role = "base" if answer == options[1] else "rover"
    if role != current:
        registry[serial] = role
        save_registry(registry)
    return role


def validate_base_settings(settings):
    """Normalizes settings in place; returns a problem description or None."""
    for key, *_ in BASE_FIELDS:
        if "\n" in settings.get(key, "") or "\r" in settings.get(key, ""):
            return f"{key} can't contain a line break"
    for key, limit in FIELD_LIMITS.items():
        if len(settings.get(key, "").encode("utf-8")) > limit:
            return f"{key} is longer than {limit} bytes"
    settings["mountpoint"] = settings.get("mountpoint", "").lstrip("/")
    if not settings.get("wifi_ssid"):
        return "the Wi-Fi network name is required"
    if not settings.get("caster_host") or not settings.get("mountpoint"):
        return "the caster host and mountpoint are required"
    if not settings.get("source_password"):
        return "the caster upload password is required"
    for key, low, high in (("caster_port", 1, 65535), ("gnss_baud", 9600, 921600)):
        try:
            value = int(settings.get(key, ""))
        except ValueError:
            return f"{key} must be a number"
        if not low <= value <= high:
            return f"{key} must be between {low} and {high}"
        settings[key] = str(value)
    return None


def ask_base_settings(serial):
    """Returns the base settings dict (saved for next time), or None if cancelled."""
    saved = load_base_settings(serial)
    if all(k in saved for k, *_ in BASE_FIELDS) and validate_base_settings(saved) is None:
        summary = (f"Wi-Fi: {saved['wifi_ssid']}\n"
                   f"Caster: {saved['caster_host']}:{saved['caster_port']}/{saved['mountpoint']}\n"
                   f"Receiver baud: {saved['gnss_baud']}\n"
                   "(Passwords are saved in your Keychain.)")
        options = ["Use these settings", "Change settings…"]
        answer = choose("Base station settings", f"Saved settings for base {serial}:\n\n{summary}", options)
        if answer is None:
            return None
        if answer == options[0]:
            return saved

    values = {key: saved.get(key, default) for key, _prompt, default, _secret in BASE_FIELDS}
    while True:
        for key, prompt, _default, secret in BASE_FIELDS:
            answer = ask_text(f"Base station {serial}", prompt, values[key], secret)
            if answer is None:
                return None
            values[key] = answer if secret else answer.strip()
        problem = validate_base_settings(values)
        if problem is None:
            break
        if choose("Invalid base settings", f"That won't work: {problem}.", ["Edit again"]) is None:
            return None
    save_base_settings(serial, values)
    return values


# MARK: - bridgecfg image

def build_config_image(role, settings=None):
    lines = [f"role={role}"]
    if role == "base":
        lines += [f"{key}={settings[key]}" for key, *_ in BASE_FIELDS]
    payload = ("\n".join(lines) + "\n").encode("utf-8")
    header = CONFIG_MAGIC + struct.pack("<HH", CONFIG_VERSION, len(payload))
    return header + payload + struct.pack("<I", zlib.crc32(payload) & 0xFFFFFFFF)


def config_partition_offset(csv_path=None):
    csv_path = csv_path or os.path.join(PROJECT_DIR, "partitions.csv")
    with open(csv_path) as f:
        for line in f:
            fields = [x.strip() for x in line.split("#", 1)[0].split(",")]
            if fields and fields[0] == CONFIG_PARTITION:
                return fields[3]
    raise RuntimeError(f"no {CONFIG_PARTITION} partition in {csv_path}")


def write_config_file(image, directory):
    """Writes the image to a private temp file (it may hold passwords)."""
    fd, path = tempfile.mkstemp(prefix="bridgecfg-", suffix=".bin", dir=directory)
    with os.fdopen(fd, "wb") as f:
        f.write(image)
    os.chmod(path, 0o600)
    return path


def prepare_config(serial):
    """Asks role (+ base settings); returns (role, image) or (None, message)."""
    role = ask_flash_role(serial)
    if role is None:
        return None, "Cancelled, so nothing was touched."
    settings = None
    if role == "base":
        settings = ask_base_settings(serial)
        if settings is None:
            return None, "Base settings cancelled, so nothing was touched."
    return role, build_config_image(role, settings)


# MARK: - CLI-only actions

def list_ports():
    import serial.tools.list_ports as lp

    registry = load_registry()
    for p in lp.comports():
        vid = f"{p.vid:#06x}" if p.vid else "-"
        pid = f"{p.pid:#06x}" if p.pid else "-"
        role = ""
        if p.vid == ESPRESSIF_VID and p.serial_number:
            role = "  role=" + ROLE_LABELS.get(registry.get(p.serial_number.upper(), ""), "unknown")
        print(f"{p.device}\tvid={vid} pid={pid} serial={p.serial_number} product={p.product}{role}")


def configure_only():
    """Writes just the bridgecfg partition (role/settings) to a chosen board, then resets it."""
    device, serial, message = select_board("configur")
    print(message, file=sys.stderr)
    if not device:
        return 1
    role, image = prepare_config(serial)
    if role is None:
        print(image, file=sys.stderr)
        return 1
    penv_python = os.path.expanduser("~/.platformio/penv/bin/python")
    python = penv_python if os.path.exists(penv_python) else sys.executable
    # Run PlatformIO's esptool through its wrapper script, which puts the
    # bundled dependencies (_contrib: intelhex etc.) on the path; `-m esptool`
    # fails without them.
    esptool = os.path.expanduser("~/.platformio/packages/tool-esptoolpy/esptool.py")
    with tempfile.TemporaryDirectory() as directory:
        path = write_config_file(image, directory)
        result = subprocess.run([python, esptool, "--chip", "esp32c6", "--port", device,
                                 "write_flash", config_partition_offset(), path])
    if result.returncode == 0:
        print(f"Board {serial} is now configured as {ROLE_LABELS[role]} (it has been reset).")
    return result.returncode


# MARK: - Entry points

# The only reliable signal for "am I running as a PlatformIO extra_script"
# (vs. a plain `python3 flash_bridge.py` invocation) is whether PlatformIO
# injected `Import` into our globals.
try:
    Import("env")  # noqa: F821 - only defined when PlatformIO execs this file
except NameError:
    if __name__ == "__main__":
        try:
            if "--list" in sys.argv:
                list_ports()
            elif "--boards" in sys.argv:
                for serial, role in sorted(load_registry().items()):
                    print(f"{serial}\t{ROLE_LABELS[role]}")
            elif "--forget" in sys.argv:
                serial = sys.argv[sys.argv.index("--forget") + 1].upper()
                registry = load_registry()
                print("forgot" if registry.pop(serial, None) else "not in registry", serial)
                save_registry(registry)
            elif "--configure" in sys.argv:
                sys.exit(configure_only())
            elif "--monitor" in sys.argv:
                port, _serial, message = select_board("monitor")
                print(message, file=sys.stderr)
                if not port:
                    sys.exit(1)
                import shutil

                pio = shutil.which("pio") or os.path.expanduser("~/.platformio/penv/bin/pio")
                os.execv(pio, [pio, "device", "monitor", "--port", port, "--baud", "115200"])
            else:  # --resolve (default)
                port, _serial, message = select_board("flash")
                print(message, file=sys.stderr)
                if port:
                    print(port)
                sys.exit(0 if port else 1)
        except PopupError as e:
            print(f"Couldn't show a popup ({e}), so nothing was touched.", file=sys.stderr)
            sys.exit(1)
else:
    from SCons.Script import COMMAND_LINE_TARGETS  # noqa: E402 - PlatformIO/SCons only

    port, refusal = None, None
    if "upload" in COMMAND_LINE_TARGETS:
        try:
            port, serial, message = select_board("flash")
            print(f"[flash_bridge] {message}")
            refusal = message
            if port:
                role, image = prepare_config(serial)
                if role is None:
                    port, refusal = None, image
                else:
                    build_dir = env.subst("$BUILD_DIR")  # noqa: F821
                    os.makedirs(build_dir, exist_ok=True)
                    config_path = write_config_file(image, build_dir)
                    offset = config_partition_offset(env.subst("$PROJECT_DIR/partitions.csv"))  # noqa: F821
                    env.Append(FLASH_EXTRA_IMAGES=[(offset, config_path)])  # noqa: F821
                    print(f"[flash_bridge] Flashing {serial} as {ROLE_LABELS[role]} "
                          f"(settings -> {CONFIG_PARTITION} partition @ {offset})")

                    def _remove_config(*_args, **_kwargs):
                        try:
                            os.remove(config_path)
                        except OSError:
                            pass

                    # The image may hold passwords; don't leave it lying around.
                    env.AddPostAction("upload", _remove_config)  # noqa: F821
        except PopupError as e:
            port, refusal = None, f"Couldn't show a popup ({e}), so nothing was touched."

    if port:
        env.Replace(UPLOAD_PORT=port, MONITOR_PORT=port)  # noqa: F821
    else:
        refusal = refusal or "No board selected."

        def _refuse(*_args, **_kwargs):
            print(f"[flash_bridge] {refusal}")
            env.Exit(1)  # noqa: F821

        # Nothing can silently resolve to another device: point the ports at a
        # path that can't exist and abort the board-touching targets.
        env.Replace(UPLOAD_PORT=NO_PORT, MONITOR_PORT=NO_PORT)  # noqa: F821
        for target in ("upload", "uploadfs"):
            env.AddPreAction(target, _refuse)  # noqa: F821
