# GNSS Tracker Bridge firmware

Firmware for the small ESP32-C6 board that links a u-blox GNSS receiver (F9P or X20) to
the **GNSS Tracker** iPhone/iPad app. One firmware image serves two roles. You choose the
role when you flash the board:

- **Rover bridge.** It connects to the app over Bluetooth LE. It sends the receiver's
  position, satellite and spectrum data (UBX) to the app, and passes the app's RTK
  corrections (RTCM) and configuration commands back to the receiver.
- **Base station.** It reads RTCM corrections from a fixed receiver and uploads them over
  Wi-Fi to an NTRIP caster (for example RTK2go) as a SOURCE.

Version 1.2.1. Built with PlatformIO and ESP-IDF for the SparkFun Qwiic Dev ESP32-C6.

The full setup guide, including the wiring diagram, is in the
[GNSS Tracker User Manual](https://phil-smith25.github.io/gnss-tracker-site/GNSS-Tracker-User-Manual.epub).
Support: [gnsstracker.support@icloud.com](mailto:gnsstracker.support@icloud.com)

## Receivers tested

| Receiver board | Module | Bands | Firmware tested | Result |
|---|---|---|---|---|
| u-blox **EVK-F9P-16** | NEO-F9P | L1 / L5 | HPG L1L5 1.40 | Works fully, including RTK FIXED (rover and base) |
| u-blox **EVK-F9P-00** | ZED-F9P | L1 / L2 | HPG 1.32 | Works. RTK needs an L1/L2 or all-band correction source |
| u-blox **EVK-X20P-00** | ZED-X20P | L1 / L2 / L5 (and E6) | HPG 2.02 | Works fully, including RTK FIXED at 20 Hz |

Bridge board tested: **SparkFun Qwiic Dev ESP32-C6**.

Other boards built on these modules should work but haven't been tested. If you try one,
please e-mail [gnsstracker.support@icloud.com](mailto:gnsstracker.support@icloud.com) with
the board, module and firmware version and how well it worked. Receivers users report working
well are listed on the [support page](https://phil-smith25.github.io/gnss-tracker-site/support.html#reported-by-users).

## Receiver Setup tool

[`receiver-setup/`](receiver-setup/) has **GNSS Receiver Setup**, a small Mac/Windows
tool. It sets a new u-blox F9P or X20 to the serial speeds and messages the bridge expects
(UART1 at 460800 for data, UART2 at 115200 for corrections), as soon as you plug the
receiver into the computer. Base stations are detected and left alone. See its
[README](receiver-setup/README.md).

## Wiring (rover)

| Receiver (EVK label) | ESP32-C6 pad | Signal | Speed |
|---|---|---|---|
| UART1 TX (TXD / MISO) | 17 | UBX data to the app | 460800 baud |
| UART1 RX (RXD / MOSI) | 16 | Configuration commands from the app | 460800 baud |
| UART2 RX (RXD 2) | 4 | RTK corrections (RTCM) | 115200 baud |
| GND | GND | Common ground | — |

Power each board from its own USB cable. Only ground is shared.

A base station reads RTCM from the receiver's UART2 at 115200 baud: **TXD 2** to pad 17,
**RXD 2** to pad 16, and GND to GND.

## Build and flash

1. Install [Visual Studio Code](https://code.visualstudio.com/) and its **PlatformIO IDE**
   extension. Python 3 is included with PlatformIO.
2. Download this repository: click **Code → Download ZIP** and unzip it, or run
   `git clone https://github.com/phil-smith25/gnss-bridge-firmware.git`.
3. In VS Code, choose **File → Open Folder…** and open the firmware folder. PlatformIO
   detects the project. The first build downloads the ESP-IDF toolchain, which takes
   several minutes and needs a few GB of disk space.
4. Connect the ESP32-C6 to the computer with a USB-C cable.
5. Click **PlatformIO: Upload** (the → arrow in the status bar), or run `pio run -t upload`.
   `tools/flash_bridge.py` then asks you:
   - **What is this board?** (first time only). Answer **Rover** or **Base**. Boards
     marked **Other** are never flashed.
   - **Which board?** if more than one is connected.
   - **Flash as Rover or Base?** The default is the board's remembered role.
   - **For a base only:** Wi-Fi network and password, caster host and port, mountpoint,
     the caster upload (SOURCE) password, and the receiver's baud rate (default 115200).

   On a Mac these questions appear as popups. On Windows and Linux they appear as small
   dialog windows, or as terminal prompts. Cancel at any point and nothing is written.
6. Check the result in the serial monitor: **Terminal → Run Task… → Monitor bridge**, or
   `python3 tools/flash_bridge.py --monitor`. You should see
   `GNSS ELK-F9P Bridge [rover] v1.2.1 starting...` and then a `[Stats]` line every
   3 seconds with byte counts for each data path.

To change a board's role or base settings **without reflashing**, use
**Run Task… → Configure bridge**, or `python3 tools/flash_bridge.py --configure`.

### If the upload can't connect

If you see `No serial data received` or `Failed to connect`, put the board into download
mode:

1. Hold **BOOT**.
2. Tap **RST**.
3. Release **BOOT**.

Then upload again. A different USB cable or port also often helps, because some cables
carry power only.

## Privacy

No passwords, network names or caster logins are ever compiled into the firmware or
stored in this repository. The base settings are written to a small configuration
partition on the board when you flash it.

On a Mac, the flashing tool remembers them per board:
- passwords in your Keychain (service `GNSS_Bridge`)
- everything else in `~/.gnss_bridge_base_settings.json`

## Tests

The desktop unit tests need only a C++17 compiler (no ESP32):

```
c++ -std=c++17 -O1 -Wall -Wextra -I include src/UplinkRouter.cpp \
    host_tests/test_uplink_router.cpp -o /tmp/test_uplink_router && /tmp/test_uplink_router

python3 host_tests/make_role_config_fixtures.py /tmp/gbcf
c++ -std=c++17 -I include src/RoleConfig.cpp host_tests/test_role_config.cpp -o /tmp/trc && /tmp/trc /tmp/gbcf
```

## License

MIT. See [LICENSE](LICENSE). This covers the firmware and the Receiver Setup tool.
