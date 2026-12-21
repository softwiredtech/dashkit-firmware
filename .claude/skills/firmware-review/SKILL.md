---
name: firmware-review
description: Use for a DashKit firmware review, repo audit, pre-merge check or release-readiness check. Trace correctness and compatibility across CAN, BLE, USB, Tesla, OTA and the web installer.
---

# Firmware review

For a diff, trace changed behavior from producer to consumers, including the feature-off build. For a repo audit, cover every section. See [AGENTS.md](../../../AGENTS.md) for build and test commands. Review only unless fixes are requested. A review doesn't authorize flashing, erasing, pairing, sending vehicle commands or publishing.

## 1. Build and boot

- Compare `main/Kconfig.projbuild`, `sdkconfig.defaults`, `sdkconfig.listen-only`, CMake source lists and guarded call sites. Use separate configs for variants. Check the resulting `sdkconfig`, not just defaults. CI builds only the default firmware.
- In `app_main`, check that queues, filters, DBC and automation state are ready before RX starts. CAN may arrive before BLE. Check task creation, queue capacity, stack use and early returns before the OTA confirmation timer.
- For listen-only, follow boot and send paths in `mcp251xfd.c` as well as `automation_manager.c` and `vehicle_control.c`. Internal loopback is distinct from external loopback, which drives the bus. Both controllers must remain passive. Vehicle commands are accepted and dropped without saving settings; device pairing and reboot still work.

## 2. CAN reception, timing and actions

- Check both controllers under load. The ISR wakes the RX task; it doesn't drain frames. `mcpfd_stream_step` reads at most one chunk from one lane, copies it, unlocks, then delivers. Preserve per-ID order and give the other lanes and TX a turn.
- Use the constants in [mcp251xfd_stream.h](../../../main/can/mcp251xfd_stream.h) to check the 2 KiB RAM budget, not old layout comments. Timestamped RX and TX objects have different sizes. Retain the second FIFO count read for the MCP2518FD head-index erratum and deliver only successfully released frames. Exercise wrap, overflow, SPI failure and a full TX FIFO in `test_can_stream.c`.
- Follow a frame through `can_manager.c` with no phone, a custom phone filter and full output queues. USB and local features must work independently. `can_manager_inject` queues for the BLE bridge; it doesn't exercise the driver, cache, automation hooks or USB.
- Use the [CAN feature checklist](../can-feature/SKILL.md) for signal layout, dispatch, timing and NVS changes. Check cold boot, stale or short frames, wrong mux, NVS save failure and retry, disable during an action and manual override. Look for two features modifying the same frame (e.g. rear fan and climate keep both use `UI_hvacRequest`).
- Check state shared across RX, timer, BLE and worker tasks. A flag alone doesn't protect a frame plus its timestamp. Host shims make locks no-ops. Look for waits, per-frame allocations or logging that could stall reception.

## 3. Phone BLE, USB and Wi-Fi

- In `ble_server.c`, follow first pairing, bonded reconnect, a second phone, subscription changes and disconnect. iOS can restore encryption and subscriptions **before** CONNECT. Preserve `pending_connect`, the one-new-peer pairing window, NVS bond persistence and `update_active` selection.
- Check active-link handling for the filter (`CADA0002`), controls (`CADA0004`) and app-channel commands (`CADA0201`). Pings are per connection and bypass the queue. Verify advertising resumes when a slot frees up and the default filter returns when the last slot is freed. Check both normal disconnect and stale-slot cleanup: only normal disconnect currently clears the filter.
- Trace `can_to_ble_task` → `build_ble_packet` → `ble_server_notify`. Hold CAN at the default MTU; check a smaller negotiated MTU as well as 512. Each packet must fit `ATT_MTU - 3` and count only whole `[timestamp_us LE32, bus, id LE32, length, data]` records. Classic CAN payloads are at most eight bytes.
- In `main/usb/`, check idle text logs → START/READY → framed CAN and logs → STOP or keepalive timeout → text. Preserve the session generation, nonblocking queue, per-bus sequence **before** enqueue, and separate queue-drop and hardware-overflow counts. An overflow event isn't an exact lost-frame count.
- USB uses controller RX time mapped to uptime (`mcp251xfd_rx_clock.h`) with an ESP timer fallback. Check clock wrap, COBS delimiters, CRC and bounds against `test_usb_protocol.c` and `test_can_stream.c`. USB input controls capture only. Also build with USB streaming off when changing the shared driver.
- Check that the default build sets `CONFIG_DASHKIT_WIFI=y` and starts in BLE mode. Check the restart into Wi-Fi mode on request. Check the return to BLE after five minutes without a Wi-Fi client.
- Check that vehicle bus `1` maps to Panda bus `0` and chassis bus `0` maps to Panda bus `1`. Check that the stream stays read-only.

## 4. Car BLE, buttons and protocol

- Keep central GAP events out of the phone slot table. Check handle `0`, late callbacks after reconnect and the adapter's generation checks. Never block the NimBLE host awaiting one of its own events: use `tesla_ble_request_disconnect` there, not `tesla_ble_disconnect`.
- The phone discovers the car. Check [ble_appchan.h](../../../main/ble/ble_appchan.h) against the parser, seven-byte status read/notification and both apps. Provision stages the car; only START begins enrollment. Cancel requests a return to staged. Check Cancel while the final reply is pending: enrollment can currently finish and persist the key in that race. Tesla reset, phone bond reset/address rotation and a full flash erase have different effects.
- Follow `tesla_pairing.c` → `tesla_ble_client.c`: pairing disconnects, and the status client opens a new link. Check RX callback ownership, stale queue draining, and that VIN and car address are saved before the key marks enrollment complete. Check a fresh session on reconnect, `tesla_recv_for_route` for routed replies, and matching `TESLA_RX_FRAME_MAX` limits across reassembly and queues.
- BTHome is optional and off by default. Check allowlisting (empty means no actions), duplicate suppression and scan pause/resume around Tesla connection attempts, including failure. Test disabled stubs as well as the enabled configuration.
- In `components/tesla-protocol/`, keep upstream schemas paired with `protos/VERSION`. Edit `protos/vehicle-command.options`, not the copy under `generated/`. For a new schema, check the explicit lists in `tools/gen_proto.py` and the component CMake file. Keep nanopb runtime and CI generator pins aligned. `bash tools/check_proto_sync.sh` regenerates **in place** and compares tracked output with the index; account for existing edits and check for new files too.

## 5. OTA, publishing and Web Serial

- In `ble_ota.c`, follow BEGIN, chunk accounting, abort, disconnect, image validation, partition selection and delayed reboot. During OTA, CAN notifications pause and the active phone is exempt from the normal ping timeout. `main.c` should only mark the image valid after the stable boot window (10 seconds).
- Check that the app fits both slots in `partitions.csv`. If the bootloader config or partition layout changes, the installer needs fresh copies of `build/bootloader/bootloader.bin` and `build/partition_table/partition-table.bin` under `web-flasher/`. Compare `flasher.js` offsets with `build/flasher_args.json` and the start of `ota_0`.
- [publish_ota.sh](../../../tools/publish_ota.sh) takes a **prebuilt normal image**, builds listen-only and publishes to `dashkit/` and `dashkit-readonly/` in the same bucket. Check that version, source revision, build config, URL and SHA-256 refer to the correct binary for each track. The script writes `ota/manifest.json` and `ota/readonly/manifest.json` and uploads both. It has no dry run.
- `web-flasher/` is static and reads the normal track. On localhost use `index.html?manifests=<dir>` with `<dir>/dashkit/manifest.json` for a fixture. Check download errors, checksum mismatch, unsupported browser, port cancellation and wrong chip **before erase**. Preserve the erase warning, reset sequence and serial cleanup. Use mocks for destructive steps.

## 6. Verify and report

Run the relevant host suites and builds from [AGENTS.md](../../../AGENTS.md). For an authorized bench or vehicle check, record the exact variant, firmware, hardware, phone/app and car software. For timing changes, include bus load, observed timing relative to the car's frames, overflows and refused sends. For listen-only, check both bus startup logs, continued dashboard data and absence of bus activity from DashKit.

Report findings in priority order with `file:line`, triggering conditions, consequence and a concrete check or fix. Separate confirmed behavior from questions that need captures or a device. List commands run, failures and unverified paths even if there are no findings.
