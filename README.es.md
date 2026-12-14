# Puente ESP32-C6 Mitsubishi CN105 ↔ Zigbee 3.0

*[Read in English](README.md)*

Firmware ESP-IDF (C, [`esp-zigbee-lib`](https://github.com/espressif/esp-zigbee-sdk)) que convierte un **ESP32-C6 SuperMini** en un **router Zigbee 3.0** alimentado permanentemente y conectado al puerto de servicio **CN105** de un aire acondicionado Mitsubishi Electric. Expone un termostato nativo en **Zigbee2MQTT** / **Home Assistant**, con sensores de diagnóstico y actualizaciones OTA por Zigbee.

Probado en una unidad de conductos **Mitsubishi Electric PEAD-SM35JA** con mando cableado PAR-41. Otras máquinas con conector CN105 y el mismo protocolo deberían funcionar, pero no están probadas.

En [`esphome/`](esphome/README.md) hay una configuración alternativa **ESPHome (Wi-Fi)** para el mismo hardware.

> [!CAUTION]
> Abrir la unidad interior y conectarse al CN105 es bajo tu responsabilidad y puede anular la garantía. Desconecta la alimentación antes de tocar la placa de control.

---

## Funciones

- Modo (`off`, `auto`, `cool`, `heat`, `dry`, `fan_only`), consigna (16–31 °C, pasos de 0,5 °C) y velocidad de ventilador (`auto`, `low`, `medium`, `high`).
- Temperatura ambiente y exterior, estado de funcionamiento, frecuencia del compresor, código de error, aviso de filtro y horas de funcionamiento.
- Sincronización bidireccional: los cambios hechos con el mando físico se detectan por sondeo y se reportan al instante mediante reportes de atributos ZCL.
- Diagnóstico del enlace CN105 (conectado, paquetes/bytes recibidos, errores de checksum…) para depurar el cableado.
- Actualización de firmware OTA por Zigbee desde Zigbee2MQTT.
- Funciona como router Zigbee y amplía la malla.

## 1. Hardware

### Material

- ESP32-C6 SuperMini (4 MB de flash).
- Conector/cable JST **PA** de 5 pines para el CN105.
- Adaptación de la línea TX de 5 V del CN105 a 3,3 V en el RX del ESP32: **conversor de nivel** bidireccional (recomendado) o **divisor resistivo**.

> [!WARNING]
> El CN105 usa lógica **5 V TTL** y el ESP32-C6 **solo admite 3,3 V**. Nunca conectes el pin 4 (TX) del CN105 directamente a un GPIO del ESP32.

![Esquema de conexiones: CN105 a ESP32-C6 SuperMini mediante conversor de nivel](docs/wiring.svg)

### Pinout del CN105 (JST PA, 5 pines)

| Pin | Señal | Notas |
| :-: | :---- | :---- |
| 1 | 12 V | Alimentación opcional mediante un step-down 12 V → 5 V |
| 2 | GND | Masa común |
| 3 | 5 V | Corriente limitada; puede alimentar la SuperMini por su pin 5V |
| 4 | TX (5 V) | Máquina → RX del ESP32 (a través del conversor/divisor) |
| 5 | RX (5 V) | TX del ESP32 → máquina |

### Conexiones del ESP32-C6 SuperMini

| ESP32-C6 | Conectar a |
| :------- | :--------- |
| `GPIO16` (UART TX) | Pin 5 (RX) del CN105, vía conversor de nivel (LV1 → HV1) |
| `GPIO17` (UART RX) | Pin 4 (TX) del CN105, vía conversor (HV2 → LV2) o divisor |
| `GND` | Pin 2 del CN105 |
| `5V` | Pin 3 del CN105, o la salida de un step-down alimentado desde el pin 1 |
| `3V3` | Lado LV del conversor de nivel |
| `GPIO9` | Botón BOOT integrado (activo a nivel bajo) |
| `GPIO15` | LED azul de estado integrado (activo a nivel bajo) |

**No** alimentes la placa por USB y por el CN105 a la vez.

Si TX y RX quedan cruzados, se pueden intercambiar en caliente desde Zigbee2MQTT con `cn105_uart_pins` (ver abajo).

## 2. Compilación y flasheo

Requisitos: **ESP-IDF v6.0** (desarrollado con v6.0.1) y un cable USB-C.

```bash
idf.py set-target esp32c6
idf.py build                  # el gestor de componentes descarga esp-zigbee-lib
idf.py -p <PUERTO> flash monitor
```

En Windows también puedes usar `flash.bat COM10`, que te guía para entrar en modo bootloader, flashea y abre el monitor.

GitHub Actions compila cada push a `main`; los binarios y la imagen OTA Zigbee quedan como artefactos del workflow.

## 3. Integración en Zigbee2MQTT

1. Copia [`mitsubishi_c6.js`](mitsubishi_c6.js) al directorio de datos de Zigbee2MQTT (el que contiene `configuration.yaml`).
2. Regístralo en `configuration.yaml` (en Zigbee2MQTT ≥ 2.0 también puedes dejarlo en `data/external_converters/`, que se carga automáticamente):
   ```yaml
   external_converters:
     - mitsubishi_c6.js
   ```
3. Reinicia Zigbee2MQTT y pulsa **Permitir unión**. Un dispositivo sin red entra en emparejamiento automáticamente al arrancar.

### Entidades expuestas

| Entidad | Descripción |
| :------ | :---------- |
| `climate` | Modo, consigna, ventilador, temperatura ambiente, estado |
| `outdoor_temperature` | Temperatura de la unidad exterior (°C), si la máquina la reporta |
| `compressor_frequency` | Frecuencia del compresor (Hz) |
| `operating` | Compresor en marcha (thermo-on) |
| `error_code` / `error_status` | Código de diagnóstico Mitsubishi (`OK` si es 0) |
| `filter_clean` | Limpieza de filtro necesaria |
| `runtime_hours` | Horas acumuladas de la unidad interior |
| `cn105_*` | Diagnóstico del enlace: conectado, paquetes/bytes RX, cabeceras, errores de checksum, lecturas de ajustes, modo en bruto |
| `cn105_uart_pins` | `tx16_rx17` (por defecto) o `tx17_rx16`. Se aplica al instante sin reiniciar; el firmware vuelve a `tx16_rx17` en cada arranque |
| `trigger_ota` | Escribe cualquier valor para que el dispositivo busque una actualización OTA en ese momento |

El dispositivo también expone un clúster On/Off que solo controla el LED azul de prueba, y admite **Identify** (el LED parpadea rápido).

## 4. Actualizaciones OTA por Zigbee

1. Incrementa `OTA_FILE_VERSION` en [`main/main.c`](main/main.c) (y `PROJECT_VER` en [`CMakeLists.txt`](CMakeLists.txt)). El dispositivo solo acepta imágenes con versión superior.
2. Compila: `idf.py build`.
3. Genera la imagen OTA y regístrala en un índice OTA local de Zigbee2MQTT:
   ```bash
   python create_ota.py --out /ruta/a/zigbee2mqtt/data \
                        --index /ruta/a/zigbee2mqtt/data/ota_index.json
   ```
   El script lee el código de fabricante, el tipo de imagen y la versión de `main/main.c`.
4. Indica el índice a Zigbee2MQTT en `configuration.yaml`:
   ```yaml
   ota:
     zigbee_ota_override_index_location: ota_index.json
   ```
5. Reinicia Zigbee2MQTT y usa **Buscar actualización** → **Actualizar** en la página OTA (o escribe en `trigger_ota`).

> [!NOTE]
> El código de fabricante OTA es `0x131B`, el identificador Zigbee de Espressif (fabricante del chip). Es un dispositivo DIY; si necesitas otro, cambia `OTA_MANUFACTURER_CODE` en `main/main.c` y en `mitsubishi_c6.js`.

## 5. Botón y LED

**Botón BOOT (GPIO9)**

| Acción | Resultado |
| :----- | :-------- |
| Pulsar 1–4 s y soltar | Inicia la búsqueda de red (re-emparejamiento) sin borrar nada |
| Mantener ≥ 5 s | Reset de fábrica Zigbee: borra la NVS (credenciales de red) y reinicia en modo emparejamiento |

**LED azul (GPIO15)**

| Patrón | Significado |
| :----- | :---------- |
| Fijo encendido | Unido a una red Zigbee |
| Dos destellos rápidos por segundo | Emparejando / buscando red |
| Destello corto cada 2 s | En marcha, sin red y sin emparejar |
| Parpadeo rápido | Identify solicitado desde Zigbee2MQTT |

## 6. Funcionamiento

- La UART del CN105 trabaja a 2400 baudios, 8E1. Tras el handshake de conexión, el firmware sondea periódicamente los ajustes (`0x42 0x02`), la temperatura ambiente (`0x42 0x03`), los errores (`0x42 0x04`) y el estado de funcionamiento (`0x42 0x06`).
- Las órdenes que llegan por Zigbee (modo, consigna, ventilador) se convierten en un paquete *set* (`0x41 0x01 0x30 0x10 …`) y se envían a la máquina.
- Los cambios detectados en el sondeo (por ejemplo, desde el mando cableado) actualizan los atributos ZCL y se reportan al momento con `esp_zb_zcl_report_attr_cmd_req`.

## Créditos

El protocolo CN105 lo ha descifrado la comunidad. Este proyecto se apoya en lo publicado por:

- [SwiCago/HeatPump](https://github.com/SwiCago/HeatPump)
- [echavet/MitsubishiCN105ESPHome](https://github.com/echavet/MitsubishiCN105ESPHome) (usado también por la variante ESPHome)

## Licencia

[MIT](LICENSE)
