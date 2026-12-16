# Tesla BLE vehicle-command client (central connect + VCSEC handshake +
# persistent GET_STATUS). Gated by DASHKIT_TESLA_BLE so a feature-off build
# drops the tesla/ modules and the BLE central role. tesla_ble_adapter depends
# on NimBLE's central API; tesla_ble_storage uses NVS; tesla_ble_client uses
# the tesla-protocol session/protobuf layers.
set(TESLA_SRCS "")
if(CONFIG_DASHKIT_TESLA_BLE)
    list(APPEND TESLA_SRCS
        "tesla/tesla_ble_adapter.c"
        "tesla/tesla_ble_storage.c"
        "tesla/tesla_ble_client.c"
        "tesla/tesla_pairing.c"
    )
endif()

# BTHome listener (Shelly BLU), gated by DASHKIT_BTHOME (WIP, default off).
set(BTHOME_SRCS "")
if(CONFIG_DASHKIT_BTHOME)
    list(APPEND BTHOME_SRCS "bthome/bthome.c")
endif()

set(USB_SRCS "")
if(CONFIG_DASHKIT_USB_STREAM)
    list(APPEND USB_SRCS "usb/usb_serial.c")
endif()

set(WIFI_SRCS "")
if(CONFIG_DASHKIT_WIFI)
    list(APPEND WIFI_SRCS "wifi/wifi_ap.c" "wifi/smt_server.c")
endif()

idf_component_register(
    SRCS
        "main.c"
        "led.c"
        "can/mcp251xfd.c"
        "can/mcp251xfd_stream.c"
        "can/can_manager.c"
        "can/can_filter.c"
        "can/dbc/dbc.c"
        "can/dbc/dbc_generated.c"
        "controls/vehicle_control.c"
        "controls/battery_preheat.c"
        "automation/automation_manager.c"
        "automation/wiper_off.c"
        "automation/auto_high_beam.c"
        "automation/multi_finger.c"
        "automation/climate_keep.c"
        "automation/sport_kickdown.c"
        "automation/signal_off.c"
        "automation/ap_reengage.c"
        "automation/ac_swing.c"
        "ble/ble_server.c"
        "ble/ble_ota.c"
        "ble/ble_appchan.c"
        ${USB_SRCS}
        ${WIFI_SRCS}
        ${TESLA_SRCS}
        ${BTHOME_SRCS}
    INCLUDE_DIRS
        "."
        "can"
        "can/dbc"
        "usb"
        "wifi"
        "controls"
        "automation"
        "ble"
        "bthome"
        "tesla"
    REQUIRES
        driver
        esp_adc
        nvs_flash
        bt
        esp_timer
        app_update
        esp_wifi
        esp_netif
        esp_event
        lwip
        # Tesla vehicle-command protocol component (committed nanopb bindings +
        # crypto/session/protobuf-build). mbedtls is an explicit dependency of
        # the main component because the Tesla client drives the crypto layer.
        mbedtls
        tesla-protocol
)

# DBC codegen: regenerate the committed dbc_generated.{c,h} from the vendored
# .dbc + whitelist when a python venv with cantools is available. The generated
# files are committed, so a clean (python-less) checkout still builds without
# this step. OUTPUT paths match the committed paths so an in-tree rebuild simply
# refreshes them in place.
set(DBC_DIR        "${CMAKE_CURRENT_SOURCE_DIR}/../dbc")
set(DBC_TOOLS_DIR  "${CMAKE_CURRENT_SOURCE_DIR}/../tools")
set(DBC_GEN_C      "${CMAKE_CURRENT_SOURCE_DIR}/can/dbc/dbc_generated.c")
set(DBC_GEN_H      "${CMAKE_CURRENT_SOURCE_DIR}/can/dbc/dbc_generated.h")
find_program(DBC_PY python3 PATHS "${DBC_TOOLS_DIR}/.venv/bin" NO_DEFAULT_PATH)
if(DBC_PY)
    add_custom_command(
        OUTPUT  "${DBC_GEN_C}" "${DBC_GEN_H}"
        COMMAND "${DBC_PY}" "${DBC_TOOLS_DIR}/gen_dbc.py"
                --dbc       "${DBC_DIR}/bus_1_tesla_vehicle.dbc"
                --whitelist "${DBC_DIR}/used_messages.txt"
                --out-c     "${DBC_GEN_C}"
                --out-h     "${DBC_GEN_H}"
        DEPENDS "${DBC_DIR}/bus_1_tesla_vehicle.dbc"
                "${DBC_DIR}/used_messages.txt"
                "${DBC_TOOLS_DIR}/gen_dbc.py"
        COMMENT "Regenerating DBC tables (dbc_generated.{c,h})"
        VERBATIM
    )
    add_custom_target(gen_dbc DEPENDS "${DBC_GEN_C}" "${DBC_GEN_H}")
    add_dependencies(${COMPONENT_LIB} gen_dbc)
endif()
