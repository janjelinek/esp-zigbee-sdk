| Supported Targets | ESP32-H2 | ESP32-C6 | ESP32-C5 |
| ----------------- | -------- | -------- | -------- |

# Mouse Trap Sensor Example

This example demonstrates how to configure a Zigbee End Device that monitors a mouse trap switch and reports its state via the Binary Input cluster. The device appears as a `binary_sensor` in Home Assistant.

## Hardware Required

* One 802.15.4 enabled development board (e.g., ESP32-H2 or ESP32-C6) running this example.
* A Zigbee coordinator or router (e.g., Home Assistant with Zigbee integration) to form/join a network.
* A microswitch connected to GPIO pin 9 (pulled up, active LOW when trap is triggered).

## Configure the project

Before project configuration and build, make sure to:
1. Set the correct chip target using `idf.py set-target TARGET` command.
2. Configure the device as an End Device: `idf.py menuconfig` → `Component config` → `Zigbee` → Select `ZB_ED_ROLE` (End Device role).

## Erase the NVRAM 

Before flash it to the board, it is recommended to erase NVRAM if user doesn't want to keep the previous examples or other projects stored info 
using `idf.py -p PORT erase-flash`

## Build and Flash

Build the project, flash it to the board, and start the monitor tool to view the serial output by running `idf.py -p PORT flash monitor`.

(To exit the serial monitor, type ``Ctrl-]``.)

## Application Functions

- When the program starts, the board will attempt to join an existing Zigbee network. It acts as a Zigbee End Device with the `Home Automation Simple Sensor` function, using the Binary Input cluster to report trap state.
```
I (420) main_task: Calling app_main()
I (450) ESP_ZB_MOUSE_TRAP: ZDO signal: ZDO Config Ready (0x17), status: ESP_FAIL
I (450) ESP_ZB_MOUSE_TRAP: Initialize Zigbee stack
I (600) ESP_ZB_MOUSE_TRAP: Device started up in factory-reset mode
I (600) ESP_ZB_MOUSE_TRAP: Factory new device, starting network steering
I (3720) ESP_ZB_MOUSE_TRAP: Network steering started
I (8730) ESP_ZB_MOUSE_TRAP: Joined network successfully (Extended PAN ID: 74:4d:bd:ff:fe:60:2d:57, PAN ID: 0xbcc7, Channel:13, Short Address: 0xe6d0)
I (8730) ESP_ZB_MOUSE_TRAP: Trap state changed: READY
```

- The device continuously monitors GPIO pin 9 (polled every 100ms). When the trap state changes (switch pressed/released), it reports the new state via the Binary Input cluster's `PresentValue` attribute.
```
I (15000) ESP_ZB_MOUSE_TRAP: Trap state changed: TRIGGERED
I (25000) ESP_ZB_MOUSE_TRAP: Trap state changed: READY
I (35000) ESP_ZB_MOUSE_TRAP: Trap state changed: TRIGGERED
```

- The device uses the Binary Input cluster (cluster ID 0x000F) with the `PresentValue` attribute to report state:
  - `false` (0) = Trap is ready (GPIO HIGH)
  - `true` (1) = Trap is triggered (GPIO LOW)

- In Home Assistant, the device will appear as a `binary_sensor` entity that can be used in automations and dashboards.

## Configuration

- **GPIO Pin**: GPIO 9 (configurable via `TRAP_GPIO` in `esp_zb_switch.c`)
- **Poll Interval**: 100ms (configurable via `TRAP_POLL_MS` in `esp_zb_switch.c`)
- **Endpoint**: 1 (configurable via `TRAP_ENDPOINT` in `esp_zb_switch.c`)
- **Device Type**: Simple Sensor (0x000C)
- **Cluster**: Binary Input (0x000F) - Server role only

## Troubleshooting

For any technical queries, please open an [issue](https://github.com/espressif/esp-zigbee-sdk/issues) on GitHub. We will get back to you soon.
