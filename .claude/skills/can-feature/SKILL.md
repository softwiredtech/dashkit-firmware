---
name: can-feature
description: Use when changing a DashKit CAN signal, DBC entry, forwarded frame, vehicle command, gesture or automation. Covers generation, dispatch, persistence, send timing and coordination with DashPilot.
---

# CAN data, controls and automations

Use the sections that apply. Examples: `a350686` (ambient lighting, forwarding only), `458c749` (Signal Off setting) and `645a529` (current send timing). When following an older example, use today's timing helpers.

## 1. Who needs the frame?

Check bus, ID, actual DLC, mux page, byte order, scale and unit against a capture for the intended car and software. The filename `dbc/bus_1_tesla_vehicle.dbc` doesn't select the bus. [used_messages.txt](../../../dbc/used_messages.txt) does: `NAME BUS ROLE [PERIOD_MS]`, bus `0` chassis or `1` vehicle.

- **Explicit phone subscription only:** this may need no firmware change. Both controllers receive every ID. Check the DashPilot mapper and its `(bus, id)` subscription. Adding a manifest row won't add the ID to a nonempty phone filter.
- **Forward a standard ID by default:** add a `filter` row. The name must exist in the DBC, but no signal table is emitted. Leave app-only decoding to DashPilot. The generated default list keeps only the low 11 bits; an extended ID can alias a standard ID. An explicit phone filter can match IDs above `0x7FF`, but the wire format cannot distinguish standard and extended frames with the same numeric ID.
- **Firmware reads or sends it:** add or promote the row to `decode`. This emits every signal in the message. Use one decode bus per message name: the last `decode` row sets the bus, and two rows do not create independent caches. If a feature needs the same name on both buses, change the generator and cache lookups to key on both. Check Intel byte order, mux selector and the exact `<Message>Counter` and `<Message>Checksum` names where applicable. The generator doesn't infer a checksum from an arbitrary CRC field.
- **Firmware sends it:** check the generated `period_ms`. Override `GenMsgCycleTime` in the manifest when absent or contradicted by a capture. Add the message to `sent[]` in `tools/test/test_dbc.c` and test the timing at the measured cadence. The list only checks for a nonzero period. With a zero period, `can_follow_due` always returns false and `can_msg_clear` always returns true.

Regenerate from the repo root after changing either input or `tools/gen_dbc.py`. The first two commands are one-time setup:

```sh
python3 -m venv tools/.venv
tools/.venv/bin/pip install -r tools/requirements.txt
tools/.venv/bin/python3 tools/gen_dbc.py \
  --dbc dbc/bus_1_tesla_vehicle.dbc --whitelist dbc/used_messages.txt \
  --out-c main/can/dbc/dbc_generated.c --out-h main/can/dbc/dbc_generated.h
git diff -- dbc main/can/dbc/dbc_generated.c main/can/dbc/dbc_generated.h
```

Review the emitted per-bus IDs, lengths and periods. Include changed outputs with the inputs. Despite the name, `g_dbc_hw_filters` is now a software list. Don't allocate a chip filter per ID.

## 2. Route a command or setting

1. Define the stable `VC_CMD_*` number and payload in [vehicle_control.h](../../../main/controls/vehicle_control.h). Respect retired and reserved numbers, including `0x4B` and `0x4F`. `gatt_control_access` accepts `[opcode][lo]` or `[opcode][lo][hi]` on `CADA0004`. Keep CAN logic out of that callback.
2. In `vehicle_control.c`, use `s_commands` for a burst or hold/release. A special command needs both acceptance in `vehicle_control_submit` and handling in `vehicle_control_task`. Keep the queue nonblocking and the listen-only drop before dispatch.
3. For a setting, extend `is_config_opcode`. The worker calls `automation_manager_config`, which broadcasts to **every** `on_config`. Ignore unrelated opcodes. A new enum value alone won't reach the module.
4. For a gesture, extend `multi_finger_action_t` in `main/automation/multi_finger.h` and `fire_action` in `multi_finger.c`. Keep `0` unbound, `10..13` for doors and the binding `(fingers << 8) | action`. Use `vehicle_control_submit` on release. Preserve the five-finger reset hold and refire lockout.

## 3. Implement an automation

1. Define one `automation_t` in `main/automation/<feature>.c`. Add its `extern` and pointer to `g_automations` in [automation_manager.c](../../../main/automation/automation_manager.c), check `AM_MAX_AUTOMATIONS` and add the source to `main/CMakeLists.txt`. Battery preheat also uses this registry despite living in `main/controls/`.
2. Load settings in `init` with safe defaults. Validate ranges before narrowing values and commit changed settings to the module's NVS namespace. Skip a repeated write only if the value is already persisted. If a save fails after updating RAM, keep the setting marked dirty so the phone's reconnect re-sync can retry it. Keep transient actions transient: AC swing saves side and intensity, not whether it's running.
3. `on_frame` runs in the CAN RX tasks. Match bus and ID before name lookups. Check DLC and mux before unpacking. Resolve and validate handles once for hot paths; see `auto_high_beam.c`. `on_tick` runs on the shared timer task. For a blocking sequence, use a worker and prevent overlapping runs (`wiper_off.c`).
4. Define stop conditions as well as the trigger: disable, stale input, gear change, manual override, timeout and release. Protect shared snapshots across tasks. `ac_swing.c` keeps only the correct mux page and copies it under a short lock. Don't hold a critical section over I/O.

## 4. Read and send safely

- `can_get(..., false)` reads raw values; `true` applies scale and offset. The cache holds the latest frame per decoded message, not per mux page. The bus is matched on arrival, not by the `can_get` bus argument. `can_get` rejects a missing frame or wrong mux but doesn't check DLC: a short frame can still decode as zero.
- For safety decisions, validate freshness, DLC and mux on the same snapshot you decode. Keep the gear/speed gate in `door_unlatch`. Its fallback checks both caliper values but currently doesn't check their age. Don't copy that gap: require fresh PARK readings from both calipers before relying on the fallback. Treat stale or missing data as unknown and recheck conditions while an override runs.
- Preserve unrelated bits in live-frame edits. For a multiplexed message, patch only a fresh snapshot of the intended page, or construct that page explicitly. `can_send_live` changes the selector without clearing the old page's payload; `dbc_pack` alone leaves the selector unchanged. Keep the edit on the snapshot you validated. Let `dbc.c` finalize the counter and checksum.
- Defer one-shots while `can_msg_clear` is false, but bound the wait. For repeats, reset a `can_follow_t` per sender on start and poll `can_follow_due`. Both helpers use a guard of at least 20 ms, so a live message with a configured period of 20 ms or less has no send window. Test the actual cadence. A send can still be due before the first frame or after the car goes silent; timing isn't a freshness check.

## 5. Verify and hand off

- Run `bash tools/test/run_can_host_test.sh` and the relevant builds in [AGENTS.md](../../../AGENTS.md). Add captured-byte checks to `test_dbc.c`; its `set_live` helper uses bus 1. Use `g_fake_time_us` for timing and stale inputs. Check default versus explicit subscriptions in `test_can_filter.c`.
- To run only the DBC test and see each assertion:
  ```sh
  mkdir -p .cache
  cc -std=gnu11 -Itools/test/shim -Imain/can -Imain/can/dbc -Imain \
    tools/test/test_dbc.c main/can/dbc/dbc.c main/can/dbc/dbc_generated.c \
    -lm -o .cache/test_dbc && .cache/test_dbc
  ```
- Link any companion DashPilot PR. For data, give the bus, ID and signal names. DashPilot derives subscriptions by probing `TeslaDashKitMapper`; check that the read is reached and both apps have the DBC update.
- For commands, hand off the opcode and payload for `VehicleControl.kt` and `VehicleControl.swift`, any matching `gestureValue`, and the first supported version for `FirmwareFeature`. Specify the setting's range, default and persistence. Re-sync settings on reconnect, never one-shot commands.
- On approved hardware, check trigger, refusal and stop paths, reboot/reconnect, operation without a phone, and streaming without acting in listen-only. Report untested paths. A packed-frame assertion doesn't test an automation or confirm vehicle behavior.
