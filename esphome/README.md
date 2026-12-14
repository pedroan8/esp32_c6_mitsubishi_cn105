# ESPHome variant (Wi-Fi)

Alternative firmware for the same ESP32-C6 SuperMini hardware that uses **ESPHome over Wi-Fi** instead of Zigbee, based on the [`echavet/MitsubishiCN105ESPHome`](https://github.com/echavet/MitsubishiCN105ESPHome) component. It integrates natively with Home Assistant through the ESPHome API and supports OTA over Wi-Fi.

*Variante alternativa con ESPHome y Wi-Fi en lugar de Zigbee, para el mismo hardware.*

## Wiring

Same as the Zigbee firmware (see the [main README](../README.md#1-hardware)):

![Wiring diagram](../docs/wiring.svg)

- CN105 pin 5 (unit RX) ← `GPIO16` (ESP TX).
- CN105 pin 4 (unit TX) → `GPIO17` (ESP RX) **through a level shifter or voltage divider** (5 V → 3.3 V).
- CN105 pin 3 → ESP `5V`; pin 2 → `GND`; pin 1 not connected.

Do not power the board from USB and from CN105 pin 3 at the same time.

## Setup

1. Copy `secrets.example.yaml` to `secrets.yaml` (it is git-ignored) and fill in your Wi-Fi credentials and passwords.
2. Compile and flash:
   ```bash
   esphome run mitsubishi_cn105_c6.yaml
   ```

If the device cannot join your Wi-Fi it starts a recovery access point named `Mitsubishi-CN105-Recovery`, protected with `recovery_ap_password`, with a captive portal to reconfigure it.
