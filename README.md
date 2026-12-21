# DashKit Firmware

[![Discord](https://img.shields.io/badge/Discord-Join%20the%20community-5865F2?logo=discord&logoColor=white)](https://discord.gg/naTZgwVqvA)
![Version](https://img.shields.io/badge/version-0.3.1-brightgreen)
![ESP32-S3](https://img.shields.io/badge/ESP32--S3-ESP--IDF%205.4-E7352C?logo=espressif&logoColor=white)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue)](LICENSE)

Firmware for **DashKit**, an ESP32-S3 controller for Tesla vehicles. DashKit plugs into the car's CAN buses so you can **control the car**, run **automations** on the device, and feed **live vehicle data** to the [DashPilot](https://github.com/softwiredtech/dashpilot) app.

- 🎛️ **[Vehicle controls](#vehicle-controls)**: open the frunk or glovebox, fold the mirrors, preheat the battery and more, from your phone or a gesture on the center screen
- ⚡ **[Automations](#automations)**: behaviours that run on DashKit itself, even with no phone connected
- 📊 **[Live data for DashPilot](#live-data-for-dashpilot)**: real-time CAN data streamed to the app over Bluetooth

## Vehicle controls

DashPilot sends these commands to DashKit, and DashKit turns them into CAN frames on the vehicle bus. You can also bind any of them to a [multi-finger gesture](#automations).

- 🚗 Frunk / trunk
- 🪞 Mirror fold / unfold
- ↩️ Mirror dip on reverse
- 🔌 Charge port open / close
- 🧤 Glovebox
- 🌬️ Rear AC fan
- 🔄 AC swing
- 🔋 Battery preheat
- ⚡ Regen limit: 0 %, 25 %, 50 % or 75 % of the car's regen, or the car default. Works in R, N and D. Resets in P, when the drive system sleeps, and on reboot.

## Automations

> [!TIP]
> Automations run on DashKit itself, so they keep working when the phone isn't connected. Their settings are saved on the device.

- ✋ **Multi-finger gestures**: bind a 3-, 4- or 5-finger tap on the center screen to any [vehicle control](#vehicle-controls).
- 🌧️ **Auto wiper-off**: turns the wipers fully off when they go from OFF to AUTO. Only acts while lane assist is engaged.
- 🏁 **Sport kick-down**: switches the pedal map to Sport while the accelerator is past a set threshold in Drive.
- ❄️ **Keep climate on**: keeps the cabin conditioned for a set time (1–60 min) after the driver leaves the car.

## Live data for DashPilot

- Two CAN buses (chassis + vehicle), each on its own MCP2518FD controller.
- Both buses are received in full, in chunks. The firmware's own features act on the messages listed in `dbc/used_messages.txt`; the app gets the messages it asked for (or, if it hasn't asked, the listed ones).
- An on-device DBC signal layer decodes and caches the latest value of every message it tracks. Automations read signals by name rather than by raw bytes.
- Frames are streamed to the phone over an encrypted, bonded BLE link.

## Scan My Tesla

> [!NOTE]
> Experimental and not in the default build yet: DashPilot has no switch for it. See [Building with Scan My Tesla support](#building-with-scan-my-tesla-support).

DashKit can stream to [Scan My Tesla](https://www.scanmytesla.com) over its own WiFi network, as a "WiFi CANserver". The stream is read-only and carries both buses in full. Confirmed working with Scan My Tesla on iOS.

WiFi and BLE don't fit in the chip's RAM together, so WiFi is a separate mode: DashKit reboots into it with BLE off (no DashPilot, no Tesla BLE key; automations and gestures keep running), and reboots back into normal BLE mode once no WiFi client has been connected for 5 minutes.

1. Switch DashKit to WiFi mode over the app channel (`APP_CMD_WIFI_AP`, see `main/ble/ble_appchan.h`), which also sets the WiFi password. Until DashPilot can do this, set `CONFIG_DASHKIT_WIFI_DEFAULT_PASSWORD` at build time: the device then starts in WiFi mode whenever it is powered on.
2. Join the `DashKit-XXXX` network on the phone.
3. In Scan My Tesla's settings, pick **CanServer/S3XY**, and on the CanServer tab enter the IP `192.168.4.1`.

DashKit speaks CANserver's Panda UDP protocol on port 1338 (`main/wifi/smt_protocol.h`): the vehicle bus is bus 0 and the chassis bus is bus 1, as on a CANserver.

### Building with Scan My Tesla support

Pick a WiFi password (8 to 63 characters), then build with the `sdkconfig.wifi` overlay into its own build directory:

```bash
mkdir -p build-wifi
echo 'CONFIG_DASHKIT_WIFI_DEFAULT_PASSWORD="choose-a-password"' > build-wifi/password.defaults
idf.py -B build-wifi -D SDKCONFIG=build-wifi/sdkconfig \
  -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.wifi;build-wifi/password.defaults" \
  build flash monitor
```

The device then starts in WiFi mode at power-on; the log shows `wifi_ap: AP "DashKit-XXXX" up`. After the 5-minute idle timeout it is back in BLE mode until the next power cycle. Leave the password file out to build a device that stays in BLE mode until the app asks for WiFi. To change either later, delete `build-wifi/sdkconfig` before rebuilding.

## Interior ambient lighting

Vehicle CAN (bus 1) ID **0x679**, `UI_ambientLightingCtrls`, is forwarded
unchanged over the CAN BLE stream. The message is filter-only in
`dbc/used_messages.txt`; the app decodes it. Apps installing a nonempty CAN
filter must include bus 1 / 0x679 alongside their other entries.

The supplied newer Tesla database layout uses zero-based byte offsets:

| Field | Location |
| --- | --- |
| Enable/effect, raw | Byte 0 |
| Red, green, blue | Bytes 1, 2, 3 |
| Brightness, 0-100% | Byte 4, lower seven bits |
| Target sections, raw | Bits 43-48 |

The section mask is `((data[5] >> 3) | (data[6] << 5)) & 0x3f`.
The DBC assumes a nominal eight-byte payload; forwarding preserves the actual
received length and all bytes. RGB forwarding to a Rive dashboard has been
confirmed working on a user's vehicle. Effect subdivisions, section labels,
and compatibility with other vehicle/software variants remain unverified.

## More features

- 🔑 **Tesla BLE key**: DashKit can enroll as a Tesla BLE key, with the car provisioned and paired from DashPilot. It reports presence, lock, sleep, charging and climate state to the app.
- ⬆️ **OTA updates** from DashPilot. If a new image crash-loops, the device rolls back to the previous one.
- 🔒 **Secure pairing**: only an already-paired phone can open a pairing window. Up to 3 phones can be bonded, with one active connection at a time.
- 🧹 **Factory reset**: hold 5 fingers on the center screen to clear all bonds and reboot.
- 🔘 **BTHome buttons** (experimental): use a Shelly BLU button as a physical trigger, e.g. to open the glovebox.

## Using DashKit with DashPilot

1. Plug in DashKit. The LED turns blue while it boots and green when it's ready (red means a CAN or BLE init failure).
2. In DashPilot, scan for and pair with **DashKit**.
3. DashPilot displays live vehicle data. From its settings you can trigger controls, bind gestures, turn automations on or off, and install firmware updates.
4. Optional: add DashKit as a Tesla BLE key from DashPilot. Tap your key card on the console when prompted, then confirm on the touchscreen (the LED turns cyan while it waits).

## Community Projects

Projects people have built on top of DashKit:

- 🕶️ **[Tesla LilyGO Head-Up Display](https://github.com/philoh-dev/tesla-lilygo-head-up-display)**: a head-up display on a LILYGO T-Display-S3 AMOLED that reads live data from DashKit over BLE. It has a compact HUD layout (speed and essentials) and a "road scene" layout with lane markings, turn signals and blind-spot warnings.

> [!NOTE]
> Built something with DashKit? Open a PR to add it here, or share it on [Discord](https://discord.gg/naTZgwVqvA).

## Building

### Prerequisites

- macOS with [Homebrew](https://brew.sh)
- USB cable for flashing

### Setup

```bash
brew install cmake ninja dfu-util
git submodule update --init --recursive
./esp-idf/install.sh esp32s3
```

Activate ESP-IDF in every new terminal session (or add it to your `~/.zshrc`):

```bash
. ./esp-idf/export.sh
```

### Build & flash

```bash
idf.py set-target esp32s3
idf.py build
idf.py flash monitor
```

Press `Ctrl+]` to exit the serial monitor.

### Configuration

Options under `idf.py menuconfig` → **DashKit**:

| Option | Default | |
|--------|---------|---|
| `CONFIG_DASHKIT_TESLA_BLE` | n | Tesla BLE vehicle-command client (build with the `sdkconfig.tesla` overlay) |
| `CONFIG_DASHKIT_BTHOME` | n | BTHome / Shelly BLU button listener |
| `CONFIG_DASHKIT_BTHOME_ALLOWED` | "" | Comma-separated button addresses allowed to trigger controls (from the "BTHome device … seen" log line) |
| `CONFIG_DASHKIT_WIFI` | n | WiFi mode with the Scan My Tesla stream (replaces BLE while on; entered from the app) |
| `CONFIG_DASHKIT_WIFI_DEFAULT_PASSWORD` | "" | For builds with no app support: AP password, and WiFi mode at every power-on |
| `CONFIG_DASHKIT_LISTEN_ONLY` | n | Listen-only build: the CAN controllers never transmit, ACK or send error frames; vehicle controls and automations are disabled |

Run `idf.py fullclean && idf.py build` after changing options.

To build the listen-only variant without touching your normal build:

```bash
idf.py -B build-listen-only -D SDKCONFIG=build-listen-only/sdkconfig \
  -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.listen-only" build
```

The WiFi build is described under [Building with Scan My Tesla support](#building-with-scan-my-tesla-support).

### Regen limit and the 0x334 layout

Car firmware 2022.45.15 and later uses bits 16–20 of `UI_powertrainControl` for `UI_regenTorqueMax`. Each step is 5% (raw values 0–20). Older firmware uses those bits for the speed limit. Bits 24–31 now contain `UI_motorOnMode` and `UI_stoppingMode`. The field ranges overlap. One frame cannot prove the layout.

Regen limits are off by default. An enabled build also checks the frame length, field ranges and the unset speed limit code (511). The final frame sets the maximum permitted regen value.

Enable `CONFIG_DASHKIT_REGEN_LAYOUT_2022_45` only for a vehicle with an independently checked layout. For a development build, specify a compatible project version, for example `idf.py -DPROJECT_VER=0.3.3-rc10 build`.

DashPilot requires version 0.3.3 or a prerelease and the SET opcode `0x56` in status byte 2. Disabled builds report zero. SET and CYCLE (`0x55`) require fresh R, N or D data and a compatible frame. The firmware rejects requests in Park and does not accept `0x54` for regen.

## Web installer

`web-flasher/` is a static page (Chrome/Edge on desktop, Web Serial) that erases a DashKit over USB and installs the latest published firmware. It reads the same OTA manifest as DashPilot (the default `dashkit/` track), so a new release shows up without redeploying the page.

- Host the folder as-is on any HTTPS origin.
- The release bucket must allow cross-origin `GET`, otherwise browsers can't download the manifest and firmware.
- `bootloader.bin` and `partition-table.bin` are committed copies from `build/`. Copy them again if the bootloader config or `partitions.csv` changes.
- Local test: serve the folder on `localhost` and open `index.html?manifests=<dir>`, with the manifest at `<dir>/dashkit/manifest.json`.

## Project Layout

| Path | Contents |
|------|----------|
| `main/can/` | MCP251xFD driver, CAN manager, app CAN filter, DBC signal layer |
| `main/ble/` | NimBLE GATT server, OTA service, app channel |
| `main/wifi/` | WiFi access point, Scan My Tesla (Panda UDP) server |
| `main/controls/` | Vehicle control commands, battery preheat |
| `main/automation/` | One file per automation, plus the registry |
| `main/tesla/` | Tesla BLE key enrollment and vehicle-command client |
| `main/bthome/` | BTHome button listener |
| `components/tesla-protocol/` | Tesla vehicle-command crypto, session, protobufs |
| `dbc/` | Vehicle DBC and the `used_messages.txt` manifest |
| `tools/` | DBC/proto codegen, host tests, OTA publishing |
| `web-flasher/` | Browser installer: erases a DashKit over USB and flashes the latest published release |

The DBC tables (`main/can/dbc/dbc_generated.{c,h}`) are generated from `dbc/used_messages.txt` and committed. If `tools/.venv` exists, `idf.py build` regenerates them automatically:

```bash
python3 -m venv tools/.venv && tools/.venv/bin/pip install -r tools/requirements.txt
```

## Hardware

| Function | GPIO |
|----------|------|
| SPI MOSI | 11 |
| SPI SCLK | 12 |
| SPI MISO | 13 |
| CAN0 CS / INT | 10 / 9 |
| CAN1 CS / INT | 7 / 8 |
| LED Red / Green / Blue | 39 / 40 / 41 |

Both CAN controllers are MCP2518FD with 40 MHz crystals and share the SPI2 bus at 10 MHz.

## License

MIT. See [LICENSE](LICENSE).
