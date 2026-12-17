# ESP32-C6 Mitsubishi CN105 ↔ Zigbee 3.0 bridge

[![Build firmware](../../actions/workflows/build.yml/badge.svg)](../../actions/workflows/build.yml)

*[Leer en español](README.es.md)*

ESP-IDF firmware (C, [`esp-zigbee-lib`](https://github.com/espressif/esp-zigbee-sdk)) that turns an **ESP32-C6 SuperMini** into a mains-powered **Zigbee 3.0 router** connected to the **CN105** service port of a Mitsubishi Electric air conditioner. It exposes a native thermostat in **Zigbee2MQTT** / **Home Assistant**, with diagnostic sensors and over-the-air (Zigbee OTA) updates.

Tested on a **Mitsubishi Electric PEAD-SM35JA** ducted unit with a PAR-41 wired remote. Other units with a CN105 connector that speak the same protocol should work, but are untested.

An alternative **ESPHome (Wi-Fi)** configuration for the same hardware lives in [`esphome/`](esphome/README.md).

> [!CAUTION]
> Opening the indoor unit and connecting to the CN105 port is done at your own risk and may void your warranty. Disconnect mains power before touching the control board.

---

## Features

- Mode (`off`, `auto`, `cool`, `heat`, `dry`, `fan_only`), setpoint (16–31 °C, 0.5 °C steps on compatible units, whole degrees on legacy units) and fan speed (`auto`, `low`, `medium`, `high`).
- Room and outdoor temperature, running state, compressor frequency, error code, possible filter reminder and runtime hours.
- Full CN105 fan speeds, vane positions, external room sensor, input power and cumulative energy on supported units.
- On-demand read and write of internal function codes using the installer handshake.
- Two-way sync: changes made with the physical remote are detected by polling the unit and reported immediately via ZCL attribute reports.
- CN105 link diagnostics (connected, RX packets/bytes, checksum errors…) to debug wiring.
- Zigbee OTA firmware updates through Zigbee2MQTT.
- Acts as a Zigbee router, extending your mesh.

## 1. Hardware

### Parts

- ESP32-C6 SuperMini (4 MB flash).
- JST **PA** 5-pin connector/cable for CN105.
- A way to adapt the 5 V CN105 TX line to 3.3 V on the ESP32 RX pin: a bidirectional **level shifter** (recommended) or a resistor **voltage divider**.

> [!WARNING]
> CN105 uses **5 V TTL** logic and the ESP32-C6 is **3.3 V only**. Never connect CN105 pin 4 (TX) directly to an ESP32 GPIO.

![Wiring diagram: CN105 to ESP32-C6 SuperMini through a level shifter](docs/wiring.svg)

### CN105 pinout (JST PA, 5 pins)

| Pin | Signal | Notes |
| :-: | :----- | :---- |
| 1 | 12 V | Optional supply through a 12 V → 5 V step-down converter |
| 2 | GND | Common ground |
| 3 | 5 V | Limited current; can power the SuperMini through its 5V pin |
| 4 | TX (5 V) | Unit → ESP32 RX (through level shifter/divider) |
| 5 | RX (5 V) | ESP32 TX → unit |

### ESP32-C6 SuperMini wiring

| ESP32-C6 | Connects to |
| :------- | :---------- |
| `GPIO16` (UART TX) | CN105 pin 5 (RX), via the level shifter (LV1 → HV1) |
| `GPIO17` (UART RX) | CN105 pin 4 (TX), via the level shifter (HV2 → LV2) or divider |
| `GND` | CN105 pin 2 |
| `5V` | CN105 pin 3, or the output of a step-down fed from pin 1 |
| `3V3` | LV side of the level shifter |
| `GPIO9` | On-board BOOT button (active low) |
| `GPIO15` | On-board blue status LED (active low) |

Do **not** power the board from USB and from CN105 at the same time.

If TX and RX end up swapped, they can be swapped at runtime from Zigbee2MQTT with the `cn105_uart_pins` setting (see below).

## 2. Build and flash

Requirements: **ESP-IDF v6.0** (developed with v6.0.1) and a USB-C cable.

```bash
idf.py set-target esp32c6
idf.py build                  # the component manager fetches esp-zigbee-lib
idf.py -p <PORT> flash monitor
```

On Windows you can also use `flash.bat COM10`, which guides you through entering bootloader mode, flashes and opens the monitor.

Every push to `main` is built by GitHub Actions; the binaries and the Zigbee OTA image are available as workflow artifacts.

## 3. Zigbee2MQTT integration

1. Copy [`mitsubishi_c6.js`](mitsubishi_c6.js) into the Zigbee2MQTT data directory (the one containing `configuration.yaml`).
2. Register it in `configuration.yaml` (in Zigbee2MQTT ≥ 2.0 you can instead drop it in `data/external_converters/`, which is loaded automatically):
   ```yaml
   external_converters:
     - mitsubishi_c6.js
   ```
3. Restart Zigbee2MQTT and click **Permit join**. A factory-new device starts pairing automatically on boot.

### Exposed entities

| Entity | Description |
| :----- | :---------- |
| `climate` | Mode, setpoint, fan mode, local temperature, running state |
| `outdoor_temperature` | Outdoor unit temperature (°C), when reported by the unit |
| `compressor_frequency` | Compressor frequency (Hz) |
| `operating` | Compressor running (thermo-on) |
| `error_code` / `error_status` | Mitsubishi diagnostic code (`OK` when 0) |
| `filter_clean` | Possible filter reminder from the `0x09` sub-mode bit 0; meaning is model-dependent, unknown until a valid response |
| `runtime_hours` | Indoor unit cumulative runtime |
| `cn105_*` | Link diagnostics: connected, RX count/bytes, headers, checksum errors, settings count, raw mode |
| `cn105_sub_mode` / `cn105_auto_sub_mode` | Raw sub-mode and AUTO direction bytes from `0x09`, when supported |
| `cn105_sub_mode_name` / `cn105_auto_sub_mode_name` | Interpretation of those bytes using the reference profile |
| `cn105_stage` | Operating stage reported by `0x09` |
| `cn105_fan_speed` | Full CN105 fan control: auto, quiet and speeds 1–4 |
| `vane_vertical` / `vane_horizontal` | Vane positions, when the unit has those vanes |
| `power` / `energy` | Reported input power (W) and cumulative energy (kWh) |
| `remote_temperature` | External room sensor (9–40 °C); 0 restores the internal sensor |
| `cn105_function_command` | `read` or `code=value` |
| `cn105_functions` | Table of function codes and values read from the unit |
| `cn105_function_status` / `cn105_installer_ack` | Operation result and last installer handshake acknowledgement |
| `cn105_uart_pins` | `tx16_rx17` (default) or `tx17_rx16`. Applied immediately without reboot; the firmware reverts to `tx16_rx17` on every boot |
| `ota_check` / `trigger_ota` | Press `check` or write a value to request an OTA check (since 0.0.1.11) |
| `firmware_version` | Installed firmware version |
| `ota_last_check_age` / `ota_query_status` | Seconds since the latest OTA response and check result |

The device also exposes an On/Off cluster that only drives the blue test LED, and supports **Identify** (the LED blinks fast).

The firmware detects the setpoint encoding from settings responses. In AUTO, it uses the reported heating/cooling direction when recognized and estimates direction from temperatures otherwise. The `0x09` filter bit and AUTO direction interpretation [vary by model](https://github.com/MitsubishiCN105ESPHome/MitsubishiCN105ESPHome/issues/768) and need to be verified against the wired controller on the PEAD-SM35JA.

### External room sensor and installer functions

Send updates from a Home Assistant sensor to `remote_temperature`. The bridge resends the last temperature every 20 seconds and reverts to the internal sensor after 30 minutes without an update. Write 0 to restore the internal sensor immediately.

Turn the unit off before accessing internal functions, as reads `0x20` and `0x22` can stop some units. Write `read` to `cn105_function_command` to get the supported function table. To change a setting, consult the unit's installation manual for the function code (101–128) and value (1–3), then write `code=value` (for example `125=2`). The bridge attempts the `0x5B` installer handshake, reads the table, changes only the requested code, reads the resulting table back and reconnects in standard mode. Check `cn105_function_status` for the outcome. These operations need physical validation on the PEAD-SM35JA.

Some models report zero power and energy during operation. The entities use the standard profile's reported watts and tenths of a kWh.

## 4. Zigbee OTA updates

Starting with 0.0.1.11, the OTA client queries the coordinator about one minute after joining and every 15 minutes thereafter. The `ota_check` button requests an additional check (the SDK may take up to a minute to send it). Use `ota_query_status` and `ota_last_check_age` to see whether the coordinator responds. A Zigbee2MQTT scheduled update can start on the next query even when the server's automatic check interval is 24 hours.

1. Increase `OTA_FILE_VERSION` in [`main/main.c`](main/main.c) (and `PROJECT_VER` in [`CMakeLists.txt`](CMakeLists.txt)). The device only accepts images with a higher version.
2. Build: `idf.py build`.
3. Create the OTA image and register it in a local Zigbee2MQTT OTA index:
   ```bash
   python create_ota.py --out /path/to/zigbee2mqtt/data \
                        --index /path/to/zigbee2mqtt/data/ota_index.json
   ```
   The script reads the manufacturer code, image type and version from `main/main.c`.
4. Point Zigbee2MQTT at the index in `configuration.yaml`:
   ```yaml
   ota:
     zigbee_ota_override_index_location: ota_index.json
   ```
5. Restart Zigbee2MQTT, then use **Check for update** → **Update** in the OTA page (or write to `trigger_ota`).

> [!NOTE]
> The OTA manufacturer code is `0x131B`, Espressif's Zigbee manufacturer ID (the chip vendor). This is a DIY device; change `OTA_MANUFACTURER_CODE` in both `main/main.c` and `mitsubishi_c6.js` if you need a different one.

## 5. Button and LED

**BOOT button (GPIO9)**

| Action | Result |
| :----- | :----- |
| Press 1–4 s and release | Starts network steering (re-pairing) without erasing anything |
| Hold ≥ 5 s | Zigbee factory reset: erases NVS (network credentials) and reboots into pairing mode |

**Blue LED (GPIO15)**

| Pattern | Meaning |
| :------ | :------ |
| Solid on | Joined to a Zigbee network |
| Two quick flashes per second | Pairing / searching for a network |
| Short blink every 2 s | Running, not joined and not pairing |
| Fast blinking | Identify requested from Zigbee2MQTT |

## 6. How it works

- The CN105 UART runs at 2400 baud, 8E1. After the connect handshake, the firmware periodically polls settings (`0x42 0x02`), room temperature (`0x42 0x03`), errors (`0x42 0x04`), operating status (`0x42 0x06`) and sub-mode (`0x42 0x09`).
- Changes from Zigbee (mode, setpoint, fan) are turned into a *set* packet (`0x41 0x01 0x30 0x10 …`) and sent to the unit.
- Changes detected while polling (e.g. from the wired remote) update the ZCL attributes and are reported immediately with `esp_zb_zcl_report_attr_cmd_req`.

## Credits

The CN105 protocol was reverse-engineered by the community. This project builds on the knowledge shared by:

- [SwiCago/HeatPump](https://github.com/SwiCago/HeatPump)
- [echavet/MitsubishiCN105ESPHome](https://github.com/echavet/MitsubishiCN105ESPHome) (also used by the ESPHome variant)

## License

[MIT](LICENSE)
