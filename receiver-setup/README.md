# GNSS Receiver Setup

Plug-in-and-go setup for u-blox ZED-F9P / NEO-F9P / ZED-X20P receivers used with the GNSS Tracker app.

Tested on the u-blox **EVK-F9P-16** (NEO-F9P, HPG L1L5 1.40), **EVK-F9P-00** (ZED-F9P,
HPG 1.32) and **EVK-X20P-00** (ZED-X20P, HPG 2.02). Tried it on another receiver? Please
tell us how it went: [gnsstracker.support@icloud.com](mailto:gnsstracker.support@icloud.com).
It finds the receiver on USB (no port or baud needed), writes the UART1 settings the app's
ESP32 BLE bridge expects, saves them to flash, and reads them back to verify.

## Settings applied

UART1 (live data to/from the ESP32 bridge):

| Setting | Value |
|---|---|
| Baud rate | 460800 |
| Input protocols | UBX + RTCM3 |
| Output protocols | UBX only (NMEA and RTCM3 off) |
| Measurement rate | 100 ms (10 Hz) on F9 receivers; 50 ms (20 Hz) on the X20 |
| NAV-PVT | every epoch |
| NAV-SAT, NAV-SIG | once a second (every 10th epoch on F9, every 20th on X20) |
| MON-SPAN | once a second |

UART2 (RTK corrections from the bridge, ESP32 GPIO 4):

| Setting | Value |
|---|---|
| Baud rate | 115200 |
| Input protocols | RTCM3 on |

Only settings that differ are written, so plugging in an already-configured receiver changes nothing.

## Use

| Command | What it does |
|---|---|
| `gnss_setup` | Install the background watcher (same as `install`) |
| `gnss_setup list` | Detect and identify receivers (read-only) |
| `gnss_setup configure [--port P] [--dry-run]` | Configure receivers plugged in now |
| `gnss_setup watch` | Configure receivers as they are plugged in |
| `gnss_setup ignore <chip> [--note N]` | Never configure this chip (ID shown by `list`) |
| `gnss_setup install` / `uninstall` | Start the watcher at login (macOS LaunchAgent / Windows Run key) |

After `install`, the user just plugs the receiver in and gets a notification when it's ready.
Log: `~/Library/Logs/GNSSReceiverSetup.log` (macOS), `%LOCALAPPDATA%\GNSSReceiverSetup\GNSSReceiverSetup.log` (Windows).

## Base stations are left alone

The rover setup turns off RTCM output, which would break an RTK base. A receiver is skipped if
its time mode is survey-in or fixed, if it's sending RTCM 1005/1077 on any port, or if its chip
is on the ignore list. If a base is only set up in RAM at power-up (for example by its ESP32),
it can look like a fresh receiver when plugged in alone, so add it with `ignore`.
`configure --force` overrides the automatic checks, but not the ignore list.

## How detection works

- Lists serial ports and opens only u-blox ones (USB vendor ID 0x1546) and common USB-serial
  bridge chips (FTDI, CP210x, CH340, Prolific). ESP32s and other devices are never touched.
- Confirms each with UBX-MON-VER. The receiver's own USB port ignores baud rate; bridge
  ports are probed at 38400, 460800, 115200, 9600, 230400 and 921600.
- UBX-SEC-UNIQID identifies the chip, so a receiver showing up on several ports is configured once.
- Close u-center first: a port can only be open in one app.

## Build

- macOS: `./build_mac.sh` → `dist/gnss_setup` (needs Python 3; downloads pyserial and PyInstaller into a local `.venv`)
- Windows (on a Windows PC): `build_windows.bat` → `dist\gnss_setup.exe`

Unsigned builds trigger Gatekeeper / SmartScreen warnings. Right-click → Open on macOS, or
"More info → Run anyway" on Windows.
