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

## Pull request firmware downloads

Each pull request runs the **PR firmware / Downloadable firmware** check when
opened, updated, or reopened. It builds the PR's head commit with the pinned
ESP-IDF toolchain. Host regression tests continue running in the existing CI.

1. Open the pull request's **Checks** tab.
2. Open **PR firmware**, then follow **Details** to the workflow run.
3. Use **Download firmware ZIP** in the run summary, or select the
   `dashkit-pr-<number>-<commit>` artifact under **Artifacts**.
4. Extract the ZIP and select **`dashkit-firmware.bin`** in the app's firmware
   file picker. The **`dashkit-firmware-usb.bin`** image is for USB flashing at
   address `0x0`.

The ZIP also contains checksums and `build-info.json` with the PR number and
source commit. The firmware reports version `pr-<number>-<commit>`. Downloads
require signing in to GitHub and expire after 30 days. Each new PR commit gets
its own artifact; use the latest successful run for the current code.

## GitHub releases

Pushing a new tag (for example, `git push origin v0.3.2`) runs
`.github/workflows/release.yml`. It builds the tagged source with the pinned
ESP-IDF submodule and publishes the firmware to a GitHub release:

- `dashkit-firmware.bin`: application binary for OTA updates.
- `dashkit-firmware-usb.bin`: complete flash image including the bootloader
  and partition table; flash this image
  at address `0x0` over USB.
- `SHA256SUMS.txt`: binary checksums.

The release is published only after the build succeeds. Build artifacts are also
available on the workflow run for 14 days; release assets remain available
until the release or assets are deleted. Re-running the workflow replaces the
assets on an existing release for that tag.

Release notes list commit subjects and short hashes since the nearest previous
tag in the release commit's ancestry, oldest first. The first release includes
the full commit history. Re-running the workflow also refreshes these notes.


### Configuration

Options under `idf.py menuconfig` → **DashKit**:

| Option | Default | |
|--------|---------|---|
| `CONFIG_DASHKIT_TESLA_BLE` | y | Tesla BLE vehicle-command client |
| `CONFIG_DASHKIT_BTHOME` | n | BTHome / Shelly BLU button listener |
| `CONFIG_DASHKIT_BTHOME_ALLOWED` | "" | Comma-separated button addresses allowed to trigger controls (from the "BTHome device … seen" log line) |
| `CONFIG_DASHKIT_LISTEN_ONLY` | n | Listen-only build: the CAN controllers never transmit, ACK or send error frames; vehicle controls and automations are disabled |

Run `idf.py fullclean && idf.py build` after changing options.

To build the listen-only variant without touching your normal build:

```bash
idf.py -B build-listen-only -D SDKCONFIG=build-listen-only/sdkconfig \
  -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.listen-only" build
```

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
