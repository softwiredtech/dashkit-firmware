# DashKit firmware

This is the ESP32-S3 firmware, not the DashPilot apps. See [README.md](README.md) for setup, hardware and the installer. Start at `app_main` in `main/main.c` for boot order and the CAN-to-phone bridge.

- Changing CAN data, vehicle commands, gestures or automations? Follow [can-feature](.claude/skills/can-feature/SKILL.md), including the DashPilot handoff.
- Reviewing firmware or checking a change before merge? Use [firmware-review](.claude/skills/firmware-review/SKILL.md) for the affected paths and hardware checks.

## Build and test

Run from the repo root. Use the pinned `esp-idf` submodule. On a fresh checkout run `git submodule update --init --recursive` and `./esp-idf/install.sh esp32s3` once. In each new shell:

```sh
. ./esp-idf/export.sh
idf.py build
```

`idf.py menuconfig` → DashKit changes the local `sdkconfig`. Shared defaults are in `sdkconfig.defaults`. Feature options are in `main/Kconfig.projbuild`. The default build includes USB capture and Wi-Fi support. It disables Tesla BLE, BTHome and listen-only mode.

- For Tesla BLE, use the separate build command in [sdkconfig.tesla](sdkconfig.tesla).
- For [Scan My Tesla](README.md#scan-my-tesla), use the default build. DashKit starts in BLE mode until the app requests Wi-Fi.
- Add each new `.c` file to the `CMakeLists.txt` for its component.
- If an optional feature changes, check the build with the feature on and off.

Build listen-only separately. Reusing the normal `sdkconfig` can silently override the defaults:

```sh
idf.py -B build-listen-only -D SDKCONFIG=build-listen-only/sdkconfig \
  -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.listen-only" build
grep '^CONFIG_DASHKIT_LISTEN_ONLY=y$' build-listen-only/sdkconfig
```

[CI](.github/workflows/build.yml) builds the default image and runs these independent host checks. Run the relevant scripts individually; they don't need ESP-IDF. There's no separate lint job.

```sh
bash tools/test/run_can_host_test.sh          # DBC, MCP251xFD chip model, app filter
bash tools/test/run_usb_protocol_test.sh      # USB wire format
bash tools/test/run_smt_protocol_test.sh      # Scan My Tesla wire format
bash tools/test/run_tesla_crypto_test.sh      # known-answer vectors
bash tools/test/run_tesla_session_test.sh     # session and protocol round trips
bash tools/test/run_tesla_enrollment_test.sh  # key generation and enrollment message
```

The Tesla runners share a pinned mbedTLS build; run them sequentially on Linux/WSL (`make`, `curl`, `sha256sum`, `nproc`).

`bash tools/check_proto_sync.sh` checks the upstream pin and binding drift. **It rewrites tracked bindings before comparing them with the index.** Run it in a clean or disposable checkout, not during a read-only review. It fetches upstream and needs GNU tools and `nanopb==0.4.9.1` plus `grpcio-tools` in the active Python environment. Without nanopb it can exit successfully **without** checking the bindings.

## CAN and vehicle controls

- Bus **0** is chassis, **1** is vehicle. Both MCP2518FDs receive the full bus and share SPI2. Keep pins, clocks and bitrate in `main/board.h`, ESP-IDF glue in `mcp251xfd.c` and the host-testable FIFO logic in `mcp251xfd_stream.c`.
- Preserve `on_frame_received` in `main/can/can_manager.c`: USB gets first look; for listed standard IDs, update the DBC cache **before** automation and control hooks; only then apply the phone filter and enqueue for BLE. An empty phone filter uses `dbc/used_messages.txt`. A nonempty one **replaces** that default, not the firmware's inputs.
- Edit the DBC and manifest, not `dbc_generated.c` or `.h`. Include regenerated output. CMake only wires up regeneration if it finds `tools/.venv/bin/python3` at configure time. CI can build stale tables.
- Cached values never expire, and `can_get` doesn't validate DLC. Require fresh, validated frame data for safety decisions. Keep safety checks in firmware so a gesture or button can't skip them. Use the DBC send helpers and test against the car's cadence, not an independent transmit timer.
- BLE controls, taps and BTHome buttons go through `vehicle_control_submit`. A successful write isn't confirmation that the car acted. Keep opcodes, gesture numbers, NVS keys and wire formats compatible with deployed devices and both apps.
- Keep CAN RX, shared `esp_timer` and NimBLE callbacks short. Filter early, don't sleep or wait for a worker, and log transitions rather than every frame. Use a task for blocking sequences. Keep comments focused on why a timing or hardware constraint exists.
- **USB capture is read-only; the normal firmware is not.** `CONFIG_DASHKIT_LISTEN_ONLY` also skips external loopback, puts both controllers in listen-only mode (no TX, ACK or error frames), refuses sends in the driver and disables automations and vehicle settings. Keep pairing and reboot available.

## Bluetooth and updates

- `main/ble/ble_server.c` is the phone peripheral. Multiple links can exist; the most recent encrypted CAN subscriber is active. Keep control, filter and app-channel writes active-only, except per-link pings. Handle `0` is valid; use `BLE_HS_CONN_HANDLE_NONE`.
- The phone initiates MTU exchange. Use `ble_server_notify_max()` and split only between complete frames. Use `build_ble_packet` for the actual wire layout, including its 32-bit timestamp. USB has a separate protocol and 64-bit capture clock.
- `main/tesla/` is the car central, not another phone slot. The app stages the car and explicitly starts enrollment via `ble_appchan.c`. Pairing disconnects after enrollment; the status client opens its own link and starts a fresh session. Keep protocol logic in [tesla-protocol](components/tesla-protocol/README.md), separate from NimBLE and NVS. Don't hand-edit vendored nanopb or generated bindings.
- `version.txt` sets the running version. Keep OTA rollback enabled and confirm a new image only after stable startup. `tools/publish_ota.sh` publishes **both** normal and listen-only releases; it isn't a build check. The Web Serial installer erases the device. Don't flash, reset, operate a car or publish without explicit approval.

In the PR, distinguish host tests, firmware builds and real-device results. Give the build variant, phone/app and car model/software where relevant, and say what wasn't tested. Host shims don't exercise FreeRTOS scheduling, BLE or the car.
