# Carvera Firmware

Firmware for the Makera Carvera CNC (LPC1768 / ARM Cortex-M3, FreeRTOS).

## Features

- `G64 P<tol>` / `G61` path control with collinear chord merging and C2 cubic B-spline corner blending
- Canned drilling cycles (`G80–G83`), keepout zones (`G22/G23`), grid auto-leveling (`M495`, `M370–M375`), 4th-axis rotary support
- Automatic tool changer (`M6`, `M490–M494`) with tool-length probing
- Live feed (`M220`, up to 500% in WebUI) and spindle (`M223`) overrides
- O-word subroutines, control flow, breakpoints, and EEPROM persistence
- Compatible with Carvera controllers over USB and Wi-Fi, USB keyboard/numpad jog pendants, and a built-in WebUI served from flash

## WebUI

Once the machine is on your Wi-Fi network (or via its AP at `192.168.4.1`), open `http://<carvera-ip>/` in a browser. The HTTP port defaults to `80` (`webserver.port` in `config.txt`). Run `M482.5` over USB/console to print the Wi-Fi IP address (`M483.4` for the AP IP), or `wlan <ssid> <password>` to connect.

![Carvera WebUI running a 3D finishing job](docs/screenshots/01-program-running.png)

| File Preview | SD Card Files |
| :---: | :---: |
| ![File preview modal](docs/screenshots/02-preview.png) | ![SD card file browser](docs/screenshots/03-files.png) |

| Control | Setup |
| :---: | :---: |
| ![Control and I/O diagnostics](docs/screenshots/04-control.png) | ![Workpiece setup and auto-level](docs/screenshots/05-setup.png) |

## USB Keyboard Pendant

Plug a USB keyboard or numpad into the host port with `usb_host.enable true` in `config.txt`.

![USB keyboard and numpad keymap](docs/keymap.svg)

## Flashing

Prebuilt `dev` binaries are published on the [Releases](https://github.com/lost-tty/CarveraFirmware/releases) page (`dev-latest`).

1. Download `firmware-*.bin` from Releases.
2. Rename it to `firmware.bin`.
3. Copy `firmware.bin` to the root of the SD card (or upload it via your controller or WebUI) and reset the machine.

## Building

### Prerequisites

- `arm-none-eabi-gcc` (CI uses `15.2.rel1`)
- `make` and `cpio`
- Node.js 22+ (for `webui/`)

### Clone

```sh
git clone --recursive https://github.com/lost-tty/CarveraFirmware.git
cd CarveraFirmware
```

### WebUI

Build the WebUI before the firmware so `webui/dist/web.cpio` is generated for flash embedding:

```sh
npm --prefix webui install
npm --prefix webui run build
npm --prefix webui test
```

### Firmware

```sh
make all AXIS=5 PAXIS=3 CNC=1
```

This outputs `LPC1768/main.bin`. Rename it to `firmware.bin` to flash.

Clean rebuild:

```sh
make clean
make all AXIS=5 PAXIS=3 CNC=1
```

## License

GPLv3. See [COPYING](COPYING). Originally derived from Makera's Carvera firmware and Smoothieware.
