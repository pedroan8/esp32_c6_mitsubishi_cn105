/**
 * @file main.c
 * @brief Mitsubishi CN105 to Zigbee 3.0 Router Bridge for ESP32-C6 SuperMini
 *
 * Microcontroller: ESP32-C6 (SuperMini)
 * Framework: ESP-IDF v5.1+
 * Zigbee Library: esp-zigbee-lib
 * Hardware:
 *   - UART1: TX GPIO16, RX GPIO17 (via Level Shifter 3.3V <-> 5V to CN105)
 *   - BOOT Button: GPIO9 (Active LOW; 1-4s starts pairing, >5s factory reset)
 *   - Blue status LED: GPIO15 (double flash = pairing, solid = connected)
 *   - RGB LED: GPIO8 (direccionable; no se usa como LED digital)
 *
 * Target HVAC: Mitsubishi Electric PEAD-SM35JA / Standard CN105 protocol
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "esp_err.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_ota_ops.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"

/* Zigbee Headers */
#include "esp_zigbee_core.h"
#include "ha/esp_zigbee_ha_standard.h"
#include "esp_zigbee_ota.h"
#include "zcl/esp_zigbee_zcl_ota.h"
#include "zcl/esp_zigbee_zcl_identify.h"

/* ========================================================================= */
/*                              CONFIGURACIÓN                                */
/* ========================================================================= */

#define TAG "CN105_ZB"

/* Hardware Pins (ESP32-C6 SuperMini) */
#define CN105_UART_PORT         UART_NUM_1
#define CN105_PINOUT_TX16_RX17  0
#define CN105_PINOUT_TX17_RX16  1
#define BUTTON_BOOT_PIN         GPIO_NUM_9
#define LED_STATUS_PIN          GPIO_NUM_15

/* UART Config */
#define CN105_BAUD_RATE         2400
#define CN105_UART_BUF_SIZE     256

/* Zigbee Constants */
#define HA_THERMOSTAT_ENDPOINT  1
#define ESP_ZB_PRIMARY_CHANNEL_MASK ESP_ZB_TRANSCEIVER_ALL_CHANNELS_MASK

/* Identidad de las imágenes OTA publicadas en Zigbee2MQTT. Increméntese
 * OTA_FILE_VERSION para cada firmware que se distribuya por Zigbee. */
#define OTA_MANUFACTURER_CODE  0x131B
#define OTA_IMAGE_TYPE         0x0001
#define OTA_FILE_VERSION       0x0001000FUL
#define OTA_SERVER_ADDRESS     0x0000
#define OTA_SERVER_ENDPOINT    1
#define OTA_QUERY_INTERVAL_MIN 15U
#define OTA_QUERY_TIMEOUT_US   (120LL * 1000000LL)
#define OTA_DIAGNOSTIC_INTERVAL_MS 30000U
#define OTA_ELEMENT_HEADER_LEN 6U

/* Fallback Cluster & Attribute Definitions */
#ifndef ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT
#define ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT 0x0201
#endif
#ifndef ESP_ZB_ZCL_ATTR_THERMOSTAT_LOCAL_TEMPERATURE_ID
#define ESP_ZB_ZCL_ATTR_THERMOSTAT_LOCAL_TEMPERATURE_ID 0x0000
#endif
#ifndef ESP_ZB_ZCL_ATTR_THERMOSTAT_OUTDOOR_TEMPERATURE_ID
#define ESP_ZB_ZCL_ATTR_THERMOSTAT_OUTDOOR_TEMPERATURE_ID 0x0001
#endif
#ifndef ESP_ZB_ZCL_ATTR_THERMOSTAT_PI_COOLING_DEMAND_ID
#define ESP_ZB_ZCL_ATTR_THERMOSTAT_PI_COOLING_DEMAND_ID 0x0007
#endif
#ifndef ESP_ZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_COOLING_SETPOINT_ID
#define ESP_ZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_COOLING_SETPOINT_ID 0x0011
#endif
#ifndef ESP_ZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_HEATING_SETPOINT_ID
#define ESP_ZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_HEATING_SETPOINT_ID 0x0012
#endif
#ifndef ESP_ZB_ZCL_ATTR_THERMOSTAT_CONTROL_SEQUENCE_OF_OPERATION_ID
#define ESP_ZB_ZCL_ATTR_THERMOSTAT_CONTROL_SEQUENCE_OF_OPERATION_ID 0x001B
#endif
#ifndef ESP_ZB_ZCL_ATTR_THERMOSTAT_SYSTEM_MODE_ID
#define ESP_ZB_ZCL_ATTR_THERMOSTAT_SYSTEM_MODE_ID 0x001C
#endif
#ifndef ESP_ZB_ZCL_ATTR_THERMOSTAT_THERMOSTAT_RUNNING_STATE_ID
#define ESP_ZB_ZCL_ATTR_THERMOSTAT_THERMOSTAT_RUNNING_STATE_ID 0x0029
#endif
#ifndef ESP_ZB_ZCL_ATTR_THERMOSTAT_AC_ERROR_CODE_ID
#define ESP_ZB_ZCL_ATTR_THERMOSTAT_AC_ERROR_CODE_ID 0x0044
#endif

/* Atributos adicionales en clúster Thermostat (0x0201) */
#define ATTR_THERMOSTAT_CUSTOM_COMP_FREQ_ID     0x0050
#define ATTR_THERMOSTAT_CUSTOM_FILTER_CLEAN_ID   0x0051
#define ATTR_THERMOSTAT_CUSTOM_RUNTIME_HOURS_ID  0x0052
#define ATTR_THERMOSTAT_CN105_CONNECTED_ID       0x0053
#define ATTR_THERMOSTAT_CN105_RX_COUNT_ID        0x0054
#define ATTR_THERMOSTAT_CN105_SETTINGS_COUNT_ID  0x0055
#define ATTR_THERMOSTAT_CN105_RAW_MODE_ID        0x0056
#define ATTR_THERMOSTAT_CN105_PINOUT_ID          0x0057
#define ATTR_THERMOSTAT_CN105_RX_BYTES_ID        0x0058
#define ATTR_THERMOSTAT_CN105_HEADERS_ID         0x0059
#define ATTR_THERMOSTAT_CN105_CHECKSUM_ERRORS_ID 0x005A

#ifndef ESP_ZB_ZCL_CLUSTER_ID_FAN_CONTROL
#define ESP_ZB_ZCL_CLUSTER_ID_FAN_CONTROL 0x0202
#endif
#ifndef ESP_ZB_ZCL_ATTR_FAN_CONTROL_FAN_MODE_ID
#define ESP_ZB_ZCL_ATTR_FAN_CONTROL_FAN_MODE_ID 0x0000
#endif
#ifndef ESP_ZB_ZCL_ATTR_FAN_CONTROL_FAN_MODE_SEQUENCE_ID
#define ESP_ZB_ZCL_ATTR_FAN_CONTROL_FAN_MODE_SEQUENCE_ID 0x0001
#endif

/* ZCL Values */
#define ZCL_THERMOSTAT_MODE_OFF      0x00
#define ZCL_THERMOSTAT_MODE_AUTO     0x01
#define ZCL_THERMOSTAT_MODE_COOL     0x03
#define ZCL_THERMOSTAT_MODE_HEAT     0x04
#define ZCL_THERMOSTAT_MODE_FAN_ONLY 0x07
#define ZCL_THERMOSTAT_MODE_DRY      0x08

#define ZCL_FAN_MODE_OFF             0x00
#define ZCL_FAN_MODE_LOW             0x01
#define ZCL_FAN_MODE_MED             0x02
#define ZCL_FAN_MODE_HIGH            0x03
#define ZCL_FAN_MODE_AUTO            0x05

/* CN105 Packet Protocol Definitions */
#define CN105_HEADER_BYTE            0xFC
#define CN105_PACKET_LEN             22
#define CN105_CONNECT_LEN            8

#define CN105_CMD_CONTROL            0x41
#define CN105_CMD_QUERY              0x42
#define CN105_CMD_CONTROL_ACK        0x61
#define CN105_CMD_STATUS_RESP        0x62
#define CN105_CMD_CONNECT_ACK        0x7A

#define CN105_INFO_SETTINGS          0x02
#define CN105_INFO_ROOM_TEMP         0x03
#define CN105_INFO_ERROR             0x04
#define CN105_INFO_STATUS            0x06

/* CN105 Modes */
#define CN105_MODE_HEAT              0x01
#define CN105_MODE_DRY               0x02
#define CN105_MODE_COOL              0x03
#define CN105_MODE_FAN               0x07
#define CN105_MODE_AUTO              0x08

/* CN105 Fan Speeds */
#define CN105_FAN_AUTO               0x00
#define CN105_FAN_QUIET              0x01
#define CN105_FAN_SPEED_1            0x02 // Low
#define CN105_FAN_SPEED_2            0x03 // Medium
#define CN105_FAN_SPEED_3            0x05 // High
#define CN105_FAN_SPEED_4            0x06 // Max

/* CN105 Set Packet Flags (Byte 6) */
#define CN105_FLAG_POWER             0x01
#define CN105_FLAG_MODE              0x02
#define CN105_FLAG_TEMP              0x04
#define CN105_FLAG_FAN               0x08
#define CN105_FLAG_VANE              0x10

/* ========================================================================= */
/*                              ESTRUCTURAS                                  */
/* ========================================================================= */

typedef struct {
    bool power;              // true = ON, false = OFF
    uint8_t mode;            // CN105_MODE_*
    float target_temp;       // 16.0 .. 31.0 °C
    float room_temp;         // Medida °C (retorno máquina)
    float outdoor_temp;      // Medida °C exterior (NAN si no disponible)
    uint8_t fan_speed;       // CN105_FAN_*
    bool connected;          // True tras handshake con éxito
    uint8_t compressor_freq; // Hz (0..120)
    bool operating;          // true si compresor activo / demanda térmica
    uint16_t input_power;    // Potencia activa en W
    uint16_t error_code;     // Código error 16-bit: (err_code << 8) | err_sub
    uint8_t error_sub;       // Subcódigo de error
    uint32_t runtime_minutes;// Minutos acumulados de funcionamiento
    bool filter_clean;       // Flag aviso de limpieza de filtros
} ac_state_t;

typedef enum {
    CMD_CHANGE_POWER = (1 << 0),
    CMD_CHANGE_MODE  = (1 << 1),
    CMD_CHANGE_TEMP  = (1 << 2),
    CMD_CHANGE_FAN   = (1 << 3),
} ac_cmd_type_t;

typedef struct {
    uint8_t change_mask;     // ac_cmd_type_t bitmask
    bool power;
    uint8_t mode;
    float target_temp;
    uint8_t fan_speed;
} ac_command_t;

/* ========================================================================= */
/*                          VARIABLES GLOBALES                               */
/* ========================================================================= */

static ac_state_t s_ac_state = {
    .power = false,
    .mode = CN105_MODE_COOL,
    .target_temp = NAN,
    .room_temp = NAN,
    .outdoor_temp = NAN,
    .fan_speed = CN105_FAN_AUTO,
    .connected = false,
    .compressor_freq = 0,
    .operating = false,
    .input_power = 0,
    .error_code = 0,
    .error_sub = 0,
    .runtime_minutes = 0,
    .filter_clean = false,
};

static SemaphoreHandle_t s_state_mutex = NULL;
static QueueHandle_t s_cn105_cmd_queue = NULL;

static volatile bool s_zb_connected = false;
static volatile uint8_t s_cn105_pinout = CN105_PINOUT_TX16_RX17;
static uint32_t s_cn105_rx_count = 0;
static uint32_t s_cn105_rx_bytes = 0;
static uint32_t s_cn105_headers = 0;
static uint32_t s_cn105_checksum_errors = 0;
static uint32_t s_cn105_settings_count = 0;
static uint8_t s_cn105_raw_mode = 0xFF;
static volatile bool s_zb_commissioning = false;
/* Conserva la indicación de unión aunque el stack emita señales posteriores. */
static volatile bool s_zb_joined_once = false;
/* El clúster On/Off permite probar visualmente órdenes recibidas por Zigbee. */
static volatile bool s_led_remote_override = false;
static volatile bool s_led_remote_on = false;
static volatile int64_t s_identify_until_us = 0;

/* Estado del receptor OTA. Los bloques Zigbee contienen un contenedor OTA:
 * se descartan su cabecera y la cabecera del elemento, y solo se graba el
 * binario ESP (elemento 0x0000) en la partición inactiva. */
static const esp_partition_t *s_ota_partition = NULL;
static esp_ota_handle_t s_ota_handle = 0;
static bool s_ota_active = false;
static bool s_ota_ready_to_reboot = false;

/* Estado de consultas, utilizado únicamente en el contexto del stack Zigbee. */
typedef enum {
    OTA_QUERY_NEVER_CHECKED,
    OTA_QUERY_WAITING,
    OTA_QUERY_NO_UPDATE,
    OTA_QUERY_UPDATE_AVAILABLE,
    OTA_QUERY_ERROR,
} ota_query_status_t;
static ota_query_status_t s_ota_query_status = OTA_QUERY_NEVER_CHECKED;
static int64_t s_ota_requested_us = -1;
static int64_t s_ota_last_reply_us = -1;
static bool s_ota_queries_started = false;
static bool s_ota_diagnostics_started = false;
static uint8_t s_ota_element_header[OTA_ELEMENT_HEADER_LEN];
static uint8_t s_ota_element_header_len = 0;
static uint32_t s_ota_image_remaining = 0;
static uint32_t s_ota_image_written = 0;

/* ========================================================================= */
/*                    FUNCIONES AUXILIARES CN105                             */
/* ========================================================================= */

/**
 * @brief Calcula el checksum oficial Mitsubishi: (0xFC - suma) & 0xFF
 */
static uint8_t cn105_calc_checksum(const uint8_t *data, size_t len)
{
    uint8_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum += data[i];
    }
    return (uint8_t)((CN105_HEADER_BYTE - sum) & 0xFF);
}

/**
 * @brief Envía el paquete de conexión inicial (Handshake)
 */
static esp_err_t cn105_send_connect(void)
{
    const uint8_t connect_packet[CN105_CONNECT_LEN] = {
        0xFC, 0x5A, 0x01, 0x30, 0x02, 0xCA, 0x01, 0xA8
    };
    int written = uart_write_bytes(CN105_UART_PORT, (const char *)connect_packet, CN105_CONNECT_LEN);
    uart_wait_tx_done(CN105_UART_PORT, pdMS_TO_TICKS(100));
    ESP_LOGI(TAG, "TX Connect Packet sent (%d bytes)", written);
    return (written == CN105_CONNECT_LEN) ? ESP_OK : ESP_FAIL;
}

/**
 * @brief Envía paquete de consulta de información (Settings o Room Temp)
 */
static esp_err_t cn105_send_info_request(uint8_t request_type)
{
    uint8_t packet[CN105_PACKET_LEN] = {0};
    packet[0] = CN105_HEADER_BYTE;
    packet[1] = CN105_CMD_QUERY;
    packet[2] = 0x01;
    packet[3] = 0x30;
    packet[4] = 0x10;
    packet[5] = request_type; // 0x02 para Settings, 0x03 para Room Temp

    packet[21] = cn105_calc_checksum(packet, 21);

    int written = uart_write_bytes(CN105_UART_PORT, (const char *)packet, CN105_PACKET_LEN);
    uart_wait_tx_done(CN105_UART_PORT, pdMS_TO_TICKS(100));
    return (written == CN105_PACKET_LEN) ? ESP_OK : ESP_FAIL;
}

/**
 * @brief Envía paquete de comando (Set Control)
 */
static esp_err_t cn105_send_set_packet(const ac_command_t *cmd)
{
    uint8_t packet[CN105_PACKET_LEN] = {0};
    packet[0] = CN105_HEADER_BYTE;
    packet[1] = CN105_CMD_CONTROL;
    packet[2] = 0x01;
    packet[3] = 0x30;
    packet[4] = 0x10;
    packet[5] = 0x01;

    uint8_t flags = 0;

    /* Obtener estado actual base */
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    bool pwr = s_ac_state.power;
    uint8_t md = s_ac_state.mode;
    float temp = s_ac_state.target_temp;
    uint8_t fan = s_ac_state.fan_speed;
    xSemaphoreGive(s_state_mutex);

    /* Aplicar modificaciones solicitadas */
    if (cmd->change_mask & CMD_CHANGE_POWER) {
        flags |= CN105_FLAG_POWER;
        pwr = cmd->power;
    }
    if (cmd->change_mask & CMD_CHANGE_MODE) {
        flags |= CN105_FLAG_MODE;
        md = cmd->mode;
    }
    if (cmd->change_mask & CMD_CHANGE_TEMP) {
        flags |= CN105_FLAG_TEMP;
        temp = cmd->target_temp;
    }
    if (cmd->change_mask & CMD_CHANGE_FAN) {
        flags |= CN105_FLAG_FAN;
        fan = cmd->fan_speed;
    }

    packet[6] = flags;
    packet[7] = 0x00; // Wide vane flag (0x00)
    packet[8] = pwr ? 0x01 : 0x00;
    packet[9] = md;

    /* Codificación de temperatura entera estándar (16-31°C) */
    int t_int = (int)(temp + 0.5f);
    if (t_int < 16) t_int = 16;
    if (t_int > 31) t_int = 31;
    packet[10] = (uint8_t)(31 - t_int);

    packet[11] = fan;
    packet[12] = 0x00; // Vane Auto

    /* Codificación extendida con resolución de 0.5°C en byte 19 */
    packet[19] = (uint8_t)((temp * 2.0f) + 128.0f);

    packet[21] = cn105_calc_checksum(packet, 21);

    int written = uart_write_bytes(CN105_UART_PORT, (const char *)packet, CN105_PACKET_LEN);
    uart_wait_tx_done(CN105_UART_PORT, pdMS_TO_TICKS(100));
    ESP_LOGI(TAG, "TX Set Packet: Pwr=%d, Mode=0x%02X, Temp=%.1f, Fan=0x%02X (Flags=0x%02X)",
             pwr, md, temp, fan, flags);
    return (written == CN105_PACKET_LEN) ? ESP_OK : ESP_FAIL;
}

/**
 * @brief Lee un paquete completo desde la UART con timeout
 */
static int cn105_read_packet(uint8_t *out_buf, size_t max_len, uint32_t timeout_ms)
{
    TickType_t start_tick = xTaskGetTickCount();
    size_t rx_idx = 0;
    bool found_header = false;
    uint8_t payload_len = 0;
    size_t expected_len = 0;

    while ((xTaskGetTickCount() - start_tick) < pdMS_TO_TICKS(timeout_ms)) {
        uint8_t b = 0;
        int len = uart_read_bytes(CN105_UART_PORT, &b, 1, pdMS_TO_TICKS(10));
        if (len <= 0) {
            continue;
        }
        s_cn105_rx_bytes++;
        ESP_LOGI(TAG, "UART RAW BYTE: 0x%02X", b);

        if (!found_header) {
            if (b == CN105_HEADER_BYTE) {
                s_cn105_headers++;
                found_header = true;
                out_buf[0] = b;
                rx_idx = 1;
            }
            continue;
        }

        out_buf[rx_idx++] = b;

        /* Determinar longitud esperada a partir del encabezado */
        if (rx_idx == 5) {
            payload_len = out_buf[4];
            expected_len = 5 + payload_len + 1; // Cabecera(5) + Datos(payload_len) + Checksum(1)
            if (expected_len > max_len) {
                ESP_LOGE(TAG, "Longitud de paquete (%u) supera buffer (%u)", expected_len, max_len);
                return -1;
            }
        }

        if (expected_len > 0 && rx_idx >= expected_len) {
            /* Validar Checksum */
            uint8_t calc_cs = cn105_calc_checksum(out_buf, expected_len - 1);
            if (out_buf[expected_len - 1] == calc_cs) {
                s_cn105_rx_count++;
                return (int)expected_len;
            } else {
                s_cn105_checksum_errors++;
                ESP_LOGW(TAG, "Checksum mismatch! Calc: 0x%02X, Recv: 0x%02X",
                         calc_cs, out_buf[expected_len - 1]);
                return -1;
            }
        }
    }

    return (found_header && rx_idx > 0) ? -2 : 0; // Timeout
}

/* ========================================================================= */
/*                       DECLARACIONES ZIGBEE                                */
/* ========================================================================= */

static void report_thermostat_attribute(uint16_t attr_id);
static void report_fan_attribute(uint16_t attr_id);
static void update_all_zcl_attributes_from_ac(bool force_report);
static void update_cn105_diagnostics(bool report_link, bool report_mode);

/* ========================================================================= */
/*                  PROCESAMIENTO DE TRAMAS CN105                            */
/* ========================================================================= */

static void cn105_parse_packet(const uint8_t *packet, size_t len)
{
    uint8_t cmd = packet[1];

    if (cmd == CN105_CMD_CONNECT_ACK) {
        ESP_LOGI(TAG, ">>> CN105 Handshake ACK recibido. Conexión establecida con la máquina!");
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        s_ac_state.connected = true;
        xSemaphoreGive(s_state_mutex);
        update_cn105_diagnostics(true, false);
        return;
    }

    if (cmd == CN105_CMD_CONTROL_ACK) {
        ESP_LOGD(TAG, ">>> CN105 Control ACK recibido (Comando aceptado)");
        return;
    }

    if (cmd == CN105_CMD_STATUS_RESP) {
        uint8_t sub_type = packet[5];

        if (sub_type == CN105_INFO_SETTINGS) {
            /* Bytes de payload: packet[5..20] */
            bool new_power = (packet[8] == 0x01);
            uint8_t raw_mode = packet[9];
            uint8_t new_mode = (raw_mode > 0x08) ? (raw_mode - 0x08) : raw_mode;
            bool raw_mode_changed = s_cn105_raw_mode != raw_mode;
            s_cn105_raw_mode = raw_mode;
            s_cn105_settings_count++;

            float new_temp = 0.0f;
            if (packet[16] != 0x00) { // Byte extendido temperatura
                new_temp = ((float)(packet[16] - 128)) / 2.0f;
            } else {
                new_temp = (float)(31 - packet[10]);
            }

            uint8_t new_fan = packet[11];

            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            bool changed = (s_ac_state.power != new_power) ||
                           (s_ac_state.mode != new_mode) ||
                           (fabsf(s_ac_state.target_temp - new_temp) >= 0.2f) ||
                           (s_ac_state.fan_speed != new_fan);

            s_ac_state.power = new_power;
            s_ac_state.mode = new_mode;
            s_ac_state.target_temp = new_temp;
            s_ac_state.fan_speed = new_fan;
            s_ac_state.connected = true;
            xSemaphoreGive(s_state_mutex);
            update_cn105_diagnostics(false, raw_mode_changed);

            if (changed) {
                ESP_LOGI(TAG, "Actualización desde máquina (p. ej. mando PAR-41): Pwr=%d, Modo=0x%02X, Temp=%.1f, Fan=0x%02X",
                         new_power, new_mode, new_temp, new_fan);
                update_all_zcl_attributes_from_ac(true);
            }
        }
        else if (sub_type == CN105_INFO_ROOM_TEMP) {
            float new_room_temp = 0.0f;
            if (packet[11] != 0x00) { // Byte extendido temp ambiente
                new_room_temp = ((float)(packet[11] - 128)) / 2.0f;
            } else {
                new_room_temp = (float)(10 + packet[8]);
            }

            float new_outdoor_temp = NAN;
            if (packet[10] > 1) { // Sonda temperatura exterior
                new_outdoor_temp = ((float)(packet[10] - 128)) / 2.0f;
            }

            uint32_t runtime_min = ((uint32_t)packet[16] << 16) | ((uint32_t)packet[17] << 8) | (uint32_t)packet[18];
            // Aviso de filtro sucio si el ciclo supera las 2500 horas o flag activo
            bool filter_dirty = (runtime_min > 0 && (runtime_min % 150000) > 140000);

            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            bool temp_changed = (fabsf(s_ac_state.room_temp - new_room_temp) >= 0.3f) ||
                                (s_ac_state.runtime_minutes != runtime_min) ||
                                (s_ac_state.filter_clean != filter_dirty);
            s_ac_state.room_temp = new_room_temp;
            s_ac_state.outdoor_temp = new_outdoor_temp;
            s_ac_state.runtime_minutes = runtime_min;
            s_ac_state.filter_clean = filter_dirty;
            xSemaphoreGive(s_state_mutex);

            if (temp_changed) {
                ESP_LOGI(TAG, "Temperatura Retorno: %.1f °C, Horas Operación: %lu h, Filtro: %s",
                         new_room_temp, (unsigned long)(runtime_min / 60), filter_dirty ? "LIMPIAR" : "OK");
                update_all_zcl_attributes_from_ac(true);
            }
        }
        else if (sub_type == CN105_INFO_STATUS) {
            bool new_operating = (packet[9] == 0x01);
            uint8_t new_freq = new_operating ? packet[8] : 0;
            uint16_t new_power = ((uint16_t)packet[10] << 8) | packet[11];

            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            bool status_changed = (s_ac_state.operating != new_operating) ||
                                  (s_ac_state.compressor_freq != new_freq) ||
                                  (s_ac_state.input_power != new_power);
            s_ac_state.operating = new_operating;
            s_ac_state.compressor_freq = new_freq;
            s_ac_state.input_power = new_power;
            xSemaphoreGive(s_state_mutex);

            if (status_changed) {
                ESP_LOGI(TAG, "Telemetría CN105 (0x06): Compresor=%u Hz, Operando=%s, Potencia=%u W",
                         new_freq, new_operating ? "ACTIVO" : "REPOSO", new_power);
                update_all_zcl_attributes_from_ac(true);
            }
        }
        else if (sub_type == CN105_INFO_ERROR) {
            uint8_t err_raw = packet[9];
            uint8_t err_sub = packet[10];
            uint8_t err_code = err_raw & 0x7F; // Bit 7 (0x80) es flag de reporte activo
            uint16_t full_error = (err_code == 0 && err_sub == 0) ? 0 : (((uint16_t)err_code << 8) | err_sub);

            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            bool err_changed = (s_ac_state.error_code != full_error);
            s_ac_state.error_code = full_error;
            s_ac_state.error_sub = err_sub;
            xSemaphoreGive(s_state_mutex);

            if (err_changed) {
                if (full_error == 0) {
                    ESP_LOGI(TAG, "Diagnóstico CN105 (0x04): Sistema OK (Sin anomalías)");
                } else {
                    ESP_LOGW(TAG, "Diagnóstico CN105 (0x04): ¡AVISO/ERROR! Código=0x%02X Sub=0x%02X",
                             err_code, err_sub);
                }
                update_all_zcl_attributes_from_ac(true);
            }
        }
    }
}

/* ========================================================================= */
/*                          TAREA UART CN105                                 */
/* ========================================================================= */

static void uart_cn105_task(void *pvParameters)
{
    uint8_t applied_pinout = s_cn105_pinout;
    gpio_num_t tx_pin = applied_pinout == CN105_PINOUT_TX16_RX17 ? GPIO_NUM_16 : GPIO_NUM_17;
    gpio_num_t rx_pin = applied_pinout == CN105_PINOUT_TX16_RX17 ? GPIO_NUM_17 : GPIO_NUM_16;
    /* Configuración UART1 */
    const uart_config_t uart_config = {
        .baud_rate = CN105_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_EVEN,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_param_config(CN105_UART_PORT, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(CN105_UART_PORT, tx_pin, rx_pin,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(CN105_UART_PORT, CN105_UART_BUF_SIZE * 2, 0, 0, NULL, 0));
    gpio_set_pull_mode(rx_pin, GPIO_PULLUP_ONLY);

    ESP_LOGI(TAG, "UART1 inicializada a 2400 bps 8E1 (TX: GPIO%d, RX: GPIO%d, Pull-Up habilitado)",
             tx_pin, rx_pin);

    vTaskDelay(pdMS_TO_TICKS(1500));

    uint8_t rx_buf[64] = {0};
    uint8_t poll_phase = 0;
    int consecutive_timeouts = 0;
    TickType_t last_poll_time = xTaskGetTickCount();

    while (1) {
        if (applied_pinout != s_cn105_pinout) {
            uart_wait_tx_done(CN105_UART_PORT, pdMS_TO_TICKS(100));
            uart_flush_input(CN105_UART_PORT);
            gpio_reset_pin(GPIO_NUM_16);
            gpio_reset_pin(GPIO_NUM_17);
            applied_pinout = s_cn105_pinout;
            tx_pin = applied_pinout == CN105_PINOUT_TX16_RX17 ? GPIO_NUM_16 : GPIO_NUM_17;
            rx_pin = applied_pinout == CN105_PINOUT_TX16_RX17 ? GPIO_NUM_17 : GPIO_NUM_16;
            ESP_ERROR_CHECK(uart_set_pin(CN105_UART_PORT, tx_pin, rx_pin,
                                         UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
            gpio_set_pull_mode(rx_pin, GPIO_PULLUP_ONLY);
            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            s_ac_state.connected = false;
            xSemaphoreGive(s_state_mutex);
            consecutive_timeouts = 0;
            poll_phase = 0;
            s_cn105_rx_count = 0;
            s_cn105_rx_bytes = 0;
            s_cn105_headers = 0;
            s_cn105_checksum_errors = 0;
            s_cn105_settings_count = 0;
            s_cn105_raw_mode = 0xFF;
            update_cn105_diagnostics(true, true);
            report_thermostat_attribute(ATTR_THERMOSTAT_CN105_PINOUT_ID);
            ESP_LOGI(TAG, "CN105 pinout aplicado: TX GPIO%d, RX GPIO%d", tx_pin, rx_pin);
        }
        /* 1. Atender comandos pendientes desde Zigbee (Prioridad máxima) */
        ac_command_t cmd;
        if (xQueueReceive(s_cn105_cmd_queue, &cmd, 0) == pdTRUE) {
            vTaskDelay(pdMS_TO_TICKS(100)); // Margen de separación entre tramas
            cn105_send_set_packet(&cmd);

            /* Esperar ACK */
            int ack_len = cn105_read_packet(rx_buf, sizeof(rx_buf), 600);
            update_cn105_diagnostics(false, false);
            if (ack_len > 0) {
                cn105_parse_packet(rx_buf, (size_t)ack_len);
            }

            /* Forzar sincronización inmediata para confirmar cambios */
            vTaskDelay(pdMS_TO_TICKS(200));
            cn105_send_info_request(CN105_INFO_SETTINGS);
            int resp_len = cn105_read_packet(rx_buf, sizeof(rx_buf), 800);
            update_cn105_diagnostics(false, false);
            if (resp_len > 0) {
                cn105_parse_packet(rx_buf, (size_t)resp_len);
            }
            last_poll_time = xTaskGetTickCount();
            continue;
        }

        /* 2. Si la conexión con la máquina no está establecida, reintentar handshake continuamente */
        if (!s_ac_state.connected) {
            ESP_LOGI(TAG, "Handshake CN105 no establecido. Enviando paquete Connect...");
            cn105_send_connect();
            int len = cn105_read_packet(rx_buf, sizeof(rx_buf), 1000);
            update_cn105_diagnostics(false, false);
            if (len > 0) {
                cn105_parse_packet(rx_buf, (size_t)len);
            }
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        /* 3. Polling periódico de estado y telemetría (cada 1.2 segundos, priorizando ajustes) */
        TickType_t now = xTaskGetTickCount();
        if ((now - last_poll_time) >= pdMS_TO_TICKS(1200)) {
            last_poll_time = now;

            switch (poll_phase) {
                case 0:
                    cn105_send_info_request(CN105_INFO_SETTINGS);
                    poll_phase = 1;
                    break;
                case 1:
                    cn105_send_info_request(CN105_INFO_ROOM_TEMP);
                    poll_phase = 2;
                    break;
                case 2:
                    cn105_send_info_request(CN105_INFO_SETTINGS);
                    poll_phase = 3;
                    break;
                case 3:
                    cn105_send_info_request(CN105_INFO_STATUS); // 0x06: Compresor, Estado y Potencia
                    poll_phase = 4;
                    break;
                case 4:
                    cn105_send_info_request(CN105_INFO_SETTINGS);
                    poll_phase = 5;
                    break;
                case 5:
                default:
                    cn105_send_info_request(CN105_INFO_ERROR);  // 0x04: Diagnóstico de fallos
                    poll_phase = 0;
                    break;
            }

            int rlen = cn105_read_packet(rx_buf, sizeof(rx_buf), 800);
            update_cn105_diagnostics(false, false);
            if (rlen > 0) {
                consecutive_timeouts = 0;
                cn105_parse_packet(rx_buf, (size_t)rlen);
            } else {
                consecutive_timeouts++;
                if (consecutive_timeouts >= 16) { // ~20s sin recibir respuesta de la máquina
                    ESP_LOGW(TAG, "Pérdida de enlace CN105 (%d timeouts). Reiniciando handshake...", consecutive_timeouts);
                    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                    s_ac_state.connected = false;
                    xSemaphoreGive(s_state_mutex);
                    update_cn105_diagnostics(true, false);
                    consecutive_timeouts = 0;
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/* ========================================================================= */
/*                     INTEGRACIÓN CON ZIGBEE 3.0                            */
/* ========================================================================= */

static void report_thermostat_attribute(uint16_t attr_id)
{
    if (!s_zb_connected) return;

    esp_zb_zcl_report_attr_cmd_t cmd = {0};
    cmd.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    cmd.zcl_basic_cmd.dst_addr_u.addr_short = 0x0000;
    cmd.zcl_basic_cmd.dst_endpoint = 1;
    cmd.clusterID = ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT;
    cmd.attributeID = attr_id;
    cmd.direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI;
    cmd.zcl_basic_cmd.src_endpoint = HA_THERMOSTAT_ENDPOINT;

    esp_zb_lock_acquire(portMAX_DELAY);
    esp_err_t err = esp_zb_zcl_report_attr_cmd_req(&cmd);
    esp_zb_lock_release();

    if (err != ESP_OK) {
        ESP_LOGD(TAG, "Report Thermostat attr 0x%04X status: 0x%x", attr_id, err);
    }
}

static void report_fan_attribute(uint16_t attr_id)
{
    if (!s_zb_connected) return;

    esp_zb_zcl_report_attr_cmd_t cmd = {0};
    cmd.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    cmd.zcl_basic_cmd.dst_addr_u.addr_short = 0x0000;
    cmd.zcl_basic_cmd.dst_endpoint = 1;
    cmd.clusterID = ESP_ZB_ZCL_CLUSTER_ID_FAN_CONTROL;
    cmd.attributeID = attr_id;
    cmd.direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI;
    cmd.zcl_basic_cmd.src_endpoint = HA_THERMOSTAT_ENDPOINT;

    esp_zb_lock_acquire(portMAX_DELAY);
    esp_err_t err = esp_zb_zcl_report_attr_cmd_req(&cmd);
    esp_zb_lock_release();

    if (err != ESP_OK) {
        ESP_LOGD(TAG, "Report Fan attr 0x%04X status: 0x%x", attr_id, err);
    }
}

static void update_cn105_diagnostics(bool report_link, bool report_mode)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    uint8_t connected = s_ac_state.connected ? 1 : 0;
    xSemaphoreGive(s_state_mutex);
    uint32_t rx_count = s_cn105_rx_count;
    uint32_t rx_bytes = s_cn105_rx_bytes;
    uint32_t headers = s_cn105_headers;
    uint32_t checksum_errors = s_cn105_checksum_errors;
    uint32_t settings_count = s_cn105_settings_count;
    uint8_t raw_mode = s_cn105_raw_mode;

    esp_zb_lock_acquire(portMAX_DELAY);
    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
            ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ATTR_THERMOSTAT_CN105_CONNECTED_ID, &connected, false);
    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
            ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ATTR_THERMOSTAT_CN105_RX_COUNT_ID, &rx_count, false);
    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
            ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ATTR_THERMOSTAT_CN105_RX_BYTES_ID, &rx_bytes, false);
    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
            ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ATTR_THERMOSTAT_CN105_HEADERS_ID, &headers, false);
    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
            ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ATTR_THERMOSTAT_CN105_CHECKSUM_ERRORS_ID, &checksum_errors, false);
    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
            ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ATTR_THERMOSTAT_CN105_SETTINGS_COUNT_ID, &settings_count, false);
    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
            ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ATTR_THERMOSTAT_CN105_RAW_MODE_ID, &raw_mode, false);
    esp_zb_lock_release();

    if (report_link) report_thermostat_attribute(ATTR_THERMOSTAT_CN105_CONNECTED_ID);
    if (report_mode) report_thermostat_attribute(ATTR_THERMOSTAT_CN105_RAW_MODE_ID);
}

/**
 * @brief Actualiza todos los atributos ZCL locales a partir del estado de la máquina
 */
static void update_all_zcl_attributes_from_ac(bool force_report)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    bool pwr = s_ac_state.power;
    uint8_t md = s_ac_state.mode;
    float t_target = s_ac_state.target_temp;
    float t_room = s_ac_state.room_temp;
    float t_outdoor = s_ac_state.outdoor_temp;
    uint8_t fan = s_ac_state.fan_speed;
    uint8_t comp_freq = s_ac_state.compressor_freq;
    bool is_operating = s_ac_state.operating;
    uint16_t err_code = s_ac_state.error_code;
    uint32_t runtime_min = s_ac_state.runtime_minutes;
    bool filter_clean = s_ac_state.filter_clean;
    xSemaphoreGive(s_state_mutex);

    /* Conversión de unidades (grados centígrados a centésimas; 0x8000 = Invalid/Unmeasured en ZCL) */
    int16_t zcl_local_temp = isnan(t_room) ? (int16_t)0x8000 : (int16_t)(t_room * 100.0f);
    int16_t zcl_outdoor_temp = isnan(t_outdoor) ? (int16_t)0x7FFF : (int16_t)(t_outdoor * 100.0f);
    int16_t zcl_setpoint = isnan(t_target) ? (int16_t)0x8000 : (int16_t)(t_target * 100.0f);

    /* Conversión de Modo */
    uint8_t zcl_system_mode = ZCL_THERMOSTAT_MODE_OFF;
    if (pwr) {
        switch (md) {
            case CN105_MODE_HEAT: zcl_system_mode = ZCL_THERMOSTAT_MODE_HEAT; break;
            case CN105_MODE_COOL: zcl_system_mode = ZCL_THERMOSTAT_MODE_COOL; break;
            case CN105_MODE_DRY:  zcl_system_mode = ZCL_THERMOSTAT_MODE_DRY; break;
            case CN105_MODE_FAN:  zcl_system_mode = ZCL_THERMOSTAT_MODE_FAN_ONLY; break;
            case CN105_MODE_AUTO:
            default:              zcl_system_mode = ZCL_THERMOSTAT_MODE_AUTO; break;
        }
    }

    /* Conversión de Ventilador */
    uint8_t zcl_fan_mode = ZCL_FAN_MODE_AUTO;
    switch (fan) {
        case CN105_FAN_QUIET:
        case CN105_FAN_SPEED_1: zcl_fan_mode = ZCL_FAN_MODE_LOW; break;
        case CN105_FAN_SPEED_2: zcl_fan_mode = ZCL_FAN_MODE_MED; break;
        case CN105_FAN_SPEED_3:
        case CN105_FAN_SPEED_4: zcl_fan_mode = ZCL_FAN_MODE_HIGH; break;
        case CN105_FAN_AUTO:
        default:                zcl_fan_mode = ZCL_FAN_MODE_AUTO; break;
    }

    /* Running state ZCL bitmask (0x0000 = idle, 0x0001 = heat, 0x0002 = cool, 0x0004 = fan) */
    uint16_t zcl_running_state = 0x0000;
    if (pwr && is_operating) {
        switch (md) {
            case CN105_MODE_HEAT: zcl_running_state = 0x0001; break;
            case CN105_MODE_COOL: zcl_running_state = 0x0002; break;
            case CN105_MODE_DRY:  zcl_running_state = 0x0002; break;
            case CN105_MODE_FAN:  zcl_running_state = 0x0004; break;
            case CN105_MODE_AUTO:
            default:
                zcl_running_state = (t_target > t_room) ? 0x0001 : 0x0002;
                break;
        }
    }

    uint8_t zcl_pi_demand = comp_freq;
    uint32_t zcl_error_code = (uint32_t)err_code;
    uint16_t zcl_comp_freq = (uint16_t)comp_freq;
    uint8_t zcl_filter_clean = filter_clean ? 1 : 0;
    uint32_t zcl_runtime_hours = runtime_min / 60;

    esp_zb_lock_acquire(portMAX_DELAY);

    /* Actualizar Atributos Thermostat */
    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT,
                                 ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                 ESP_ZB_ZCL_ATTR_THERMOSTAT_LOCAL_TEMPERATURE_ID,
                                 &zcl_local_temp, false);

    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT,
                                 ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                 ESP_ZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_COOLING_SETPOINT_ID,
                                 &zcl_setpoint, false);

    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT,
                                 ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                 ESP_ZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_HEATING_SETPOINT_ID,
                                 &zcl_setpoint, false);

    /* Al bajar, la de frío solo se acepta después de bajar la de calor. */
    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT,
                                 ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                 ESP_ZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_COOLING_SETPOINT_ID,
                                 &zcl_setpoint, false);

    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT,
                                 ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                 ESP_ZB_ZCL_ATTR_THERMOSTAT_SYSTEM_MODE_ID,
                                 &zcl_system_mode, false);

    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT,
                                 ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                 ESP_ZB_ZCL_ATTR_THERMOSTAT_THERMOSTAT_RUNNING_STATE_ID,
                                 &zcl_running_state, false);

    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT,
                                 ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                 ESP_ZB_ZCL_ATTR_THERMOSTAT_PI_COOLING_DEMAND_ID,
                                 &zcl_pi_demand, false);

    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT,
                                 ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                 ESP_ZB_ZCL_ATTR_THERMOSTAT_OUTDOOR_TEMPERATURE_ID,
                                 &zcl_outdoor_temp, false);

    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT,
                                 ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                 ESP_ZB_ZCL_ATTR_THERMOSTAT_AC_ERROR_CODE_ID,
                                 &zcl_error_code, false);

    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT,
                                 ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                 ATTR_THERMOSTAT_CUSTOM_COMP_FREQ_ID,
                                 &zcl_comp_freq, false);

    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT,
                                 ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                 ATTR_THERMOSTAT_CUSTOM_FILTER_CLEAN_ID,
                                 &zcl_filter_clean, false);

    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT,
                                 ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                 ATTR_THERMOSTAT_CUSTOM_RUNTIME_HOURS_ID,
                                 &zcl_runtime_hours, false);

    /* Actualizar Atributos Fan Control */
    esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT,
                                 ESP_ZB_ZCL_CLUSTER_ID_FAN_CONTROL,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                 ESP_ZB_ZCL_ATTR_FAN_CONTROL_FAN_MODE_ID,
                                 &zcl_fan_mode, false);

    esp_zb_lock_release();

    if (force_report) {
        if (!isnan(t_room)) {
            report_thermostat_attribute(ESP_ZB_ZCL_ATTR_THERMOSTAT_LOCAL_TEMPERATURE_ID);
        }
        if (!isnan(t_target)) {
            report_thermostat_attribute(ESP_ZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_COOLING_SETPOINT_ID);
            report_thermostat_attribute(ESP_ZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_HEATING_SETPOINT_ID);
        }
        report_thermostat_attribute(ESP_ZB_ZCL_ATTR_THERMOSTAT_SYSTEM_MODE_ID);
        report_thermostat_attribute(ESP_ZB_ZCL_ATTR_THERMOSTAT_THERMOSTAT_RUNNING_STATE_ID);
        report_thermostat_attribute(ESP_ZB_ZCL_ATTR_THERMOSTAT_PI_COOLING_DEMAND_ID);
        if (!isnan(t_outdoor)) {
            report_thermostat_attribute(ESP_ZB_ZCL_ATTR_THERMOSTAT_OUTDOOR_TEMPERATURE_ID);
        }
        report_thermostat_attribute(ESP_ZB_ZCL_ATTR_THERMOSTAT_AC_ERROR_CODE_ID);
        report_thermostat_attribute(ATTR_THERMOSTAT_CUSTOM_COMP_FREQ_ID);
        report_thermostat_attribute(ATTR_THERMOSTAT_CUSTOM_FILTER_CLEAN_ID);
        report_thermostat_attribute(ATTR_THERMOSTAT_CUSTOM_RUNTIME_HOURS_ID);
        report_fan_attribute(ESP_ZB_ZCL_ATTR_FAN_CONTROL_FAN_MODE_ID);
    }
}

/**
 * @brief Manejador de atributos escritos desde Zigbee (ZCL Write Attributes)
 */
static esp_err_t zb_attribute_handler(const esp_zb_zcl_set_attr_value_message_t *message)
{
    ESP_RETURN_ON_FALSE(message, ESP_FAIL, TAG, "Empty message");
    ESP_RETURN_ON_FALSE(message->info.status == ESP_ZB_ZCL_STATUS_SUCCESS,
                        ESP_ERR_INVALID_ARG, TAG, "Attr status error: %d", message->info.status);

    uint16_t cluster_id = message->info.cluster;
    uint16_t attr_id = message->attribute.id;

    ESP_LOGI(TAG, "ZCL Write Attr recibido: Cluster 0x%04X, Attr 0x%04X, Tipo 0x%02X",
             cluster_id, attr_id, message->attribute.data.type);

    if (cluster_id == ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT &&
        attr_id == ATTR_THERMOSTAT_CN105_PINOUT_ID) {
        uint8_t pinout = *(uint8_t *)message->attribute.data.value;
        if (pinout > CN105_PINOUT_TX17_RX16) {
            ESP_LOGW(TAG, "Pinout CN105 inválido: %u", pinout);
            return ESP_ERR_INVALID_ARG;
        }
        nvs_handle_t handle;
        esp_err_t err = nvs_open("cn105", NVS_READWRITE, &handle);
        if (err == ESP_OK) {
            err = nvs_set_u8(handle, "uart_pins", pinout);
            if (err == ESP_OK) err = nvs_commit(handle);
            nvs_close(handle);
        }
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "No se pudo guardar pinout CN105: %s", esp_err_to_name(err));
            return err;
        }
        s_cn105_pinout = pinout;
        ESP_LOGI(TAG, "Zigbee -> pinout CN105 %u (TX GPIO%d, RX GPIO%d)",
                 pinout, pinout == 0 ? 16 : 17, pinout == 0 ? 17 : 16);
        return ESP_OK;
    }

    ac_command_t cmd = {0};

    if (cluster_id == ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT) {
        if (attr_id == ESP_ZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_COOLING_SETPOINT_ID ||
            attr_id == ESP_ZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_HEATING_SETPOINT_ID) {
            int16_t val = *(int16_t *)message->attribute.data.value;
            float new_temp = (float)val / 100.0f;
            cmd.change_mask |= CMD_CHANGE_TEMP;
            cmd.target_temp = new_temp;
            ESP_LOGI(TAG, "ZCL -> Consigna Temperatura: %.1f °C", new_temp);
            xQueueSend(s_cn105_cmd_queue, &cmd, 0);
        }
        else if (attr_id == ESP_ZB_ZCL_ATTR_THERMOSTAT_SYSTEM_MODE_ID) {
            uint8_t mode_val = *(uint8_t *)message->attribute.data.value;
            cmd.change_mask |= (CMD_CHANGE_POWER | CMD_CHANGE_MODE);

            switch (mode_val) {
                case ZCL_THERMOSTAT_MODE_OFF:
                    cmd.power = false;
                    cmd.change_mask = CMD_CHANGE_POWER;
                    ESP_LOGI(TAG, "ZCL -> Modo: OFF");
                    break;
                case ZCL_THERMOSTAT_MODE_COOL:
                    cmd.power = true;
                    cmd.mode = CN105_MODE_COOL;
                    ESP_LOGI(TAG, "ZCL -> Modo: COOL");
                    break;
                case ZCL_THERMOSTAT_MODE_HEAT:
                    cmd.power = true;
                    cmd.mode = CN105_MODE_HEAT;
                    ESP_LOGI(TAG, "ZCL -> Modo: HEAT");
                    break;
                case ZCL_THERMOSTAT_MODE_DRY:
                    cmd.power = true;
                    cmd.mode = CN105_MODE_DRY;
                    ESP_LOGI(TAG, "ZCL -> Modo: DRY");
                    break;
                case ZCL_THERMOSTAT_MODE_FAN_ONLY:
                    cmd.power = true;
                    cmd.mode = CN105_MODE_FAN;
                    ESP_LOGI(TAG, "ZCL -> Modo: FAN ONLY");
                    break;
                case ZCL_THERMOSTAT_MODE_AUTO:
                default:
                    cmd.power = true;
                    cmd.mode = CN105_MODE_AUTO;
                    ESP_LOGI(TAG, "ZCL -> Modo: AUTO");
                    break;
            }
            xQueueSend(s_cn105_cmd_queue, &cmd, 0);
        }
    }
    else if (cluster_id == ESP_ZB_ZCL_CLUSTER_ID_FAN_CONTROL) {
        if (attr_id == ESP_ZB_ZCL_ATTR_FAN_CONTROL_FAN_MODE_ID) {
            uint8_t fan_val = *(uint8_t *)message->attribute.data.value;
            cmd.change_mask |= CMD_CHANGE_FAN;

            switch (fan_val) {
                case ZCL_FAN_MODE_LOW:
                    cmd.fan_speed = CN105_FAN_SPEED_1;
                    ESP_LOGI(TAG, "ZCL -> Ventilador: LOW");
                    break;
                case ZCL_FAN_MODE_MED:
                    cmd.fan_speed = CN105_FAN_SPEED_2;
                    ESP_LOGI(TAG, "ZCL -> Ventilador: MEDIUM");
                    break;
                case ZCL_FAN_MODE_HIGH:
                    cmd.fan_speed = CN105_FAN_SPEED_3;
                    ESP_LOGI(TAG, "ZCL -> Ventilador: HIGH");
                    break;
                case ZCL_FAN_MODE_AUTO:
                default:
                    cmd.fan_speed = CN105_FAN_AUTO;
                    ESP_LOGI(TAG, "ZCL -> Ventilador: AUTO");
                    break;
            }
            xQueueSend(s_cn105_cmd_queue, &cmd, 0);
        }
    }
    else if (cluster_id == ESP_ZB_ZCL_CLUSTER_ID_ON_OFF &&
             attr_id == ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID) {
        s_led_remote_override = true;
        s_led_remote_on = (*(uint8_t *)message->attribute.data.value) != 0;
        ESP_LOGI(TAG, "Zigbee -> LED de prueba: %s", s_led_remote_on ? "ON" : "OFF");
    }
    else if (cluster_id == ESP_ZB_ZCL_CLUSTER_ID_IDENTIFY &&
             attr_id == ESP_ZB_ZCL_ATTR_IDENTIFY_IDENTIFY_TIME_ID) {
        uint16_t seconds = *(uint16_t *)message->attribute.data.value;
        s_identify_until_us = esp_timer_get_time() + ((int64_t)seconds * 1000000LL);
        ESP_LOGI(TAG, "Zigbee -> Identify: LED parpadeará %u s", seconds);
    }

    return ESP_OK;
}

static esp_err_t zb_identify_effect_handler(const esp_zb_zcl_identify_effect_message_t *message)
{
    ESP_RETURN_ON_FALSE(message, ESP_ERR_INVALID_ARG, TAG, "Identify effect vacío");
    /* Trigger Effect no lleva duración; tres segundos dan una confirmación
     * visual inequívoca sin modificar el estado normal del LED. */
    s_identify_until_us = esp_timer_get_time() + 3000000LL;
    ESP_LOGI(TAG, "Zigbee -> Identify effect: LED parpadeará 3 s");
    return ESP_OK;
}

static void ota_set_query_status(ota_query_status_t status)
{
    s_ota_query_status = status;
}

static esp_err_t ota_request_query(void)
{
    if (!s_zb_connected || s_ota_active || s_ota_ready_to_reboot) {
        return ESP_ERR_INVALID_STATE;
    }

    int64_t now = esp_timer_get_time();
    if (s_ota_query_status == OTA_QUERY_WAITING &&
        now - s_ota_requested_us < OTA_QUERY_TIMEOUT_US) {
        return ESP_OK;
    }

    /* El SDK envía la primera consulta al cabo de un minuto y las siguientes
     * con el intervalo configurado para el cliente. */
    /* Cada petición programa su propia alarma: cancelar la anterior. */
    (void)esp_zb_ota_upgrade_client_query_image_stop();
    esp_err_t err = esp_zb_ota_upgrade_client_query_image_req(OTA_SERVER_ADDRESS, OTA_SERVER_ENDPOINT);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "OTA: no se pudo iniciar consulta: %s", esp_err_to_name(err));
        ota_set_query_status(OTA_QUERY_ERROR);
        return err;
    }
    s_ota_queries_started = true;
    s_ota_requested_us = now;
    ota_set_query_status(OTA_QUERY_WAITING);
    err = esp_zb_ota_upgrade_client_query_interval_set(HA_THERMOSTAT_ENDPOINT, OTA_QUERY_INTERVAL_MIN);
    if (err != ESP_OK) {
        /* El intervalo también se inicializa al registrar el clúster. */
        ESP_LOGW(TAG, "OTA: no se pudo ajustar intervalo: %s", esp_err_to_name(err));
    }
    ESP_LOGI(TAG, "OTA: consulta solicitada; intervalo %u min", OTA_QUERY_INTERVAL_MIN);
    return ESP_OK;
}

static void ota_refresh_diagnostics(uint8_t param)
{
    (void)param;
    int64_t now = esp_timer_get_time();
    uint32_t age = s_ota_last_reply_us < 0 ? UINT32_MAX :
                   (uint32_t)((now - s_ota_last_reply_us) / 1000000LL);
    if (s_ota_query_status == OTA_QUERY_WAITING &&
        now - s_ota_requested_us >= OTA_QUERY_TIMEOUT_US) {
        ESP_LOGW(TAG, "OTA: no se recibió respuesta a la consulta");
        ota_set_query_status(OTA_QUERY_ERROR);
    }
    if (s_ota_last_reply_us >= 0 && !s_ota_active && !s_ota_ready_to_reboot &&
        age > OTA_QUERY_INTERVAL_MIN * 60U + OTA_QUERY_TIMEOUT_US / 1000000LL &&
        s_ota_query_status != OTA_QUERY_ERROR) {
        ESP_LOGW(TAG, "OTA: la última respuesta está fuera del intervalo esperado");
        ota_set_query_status(OTA_QUERY_ERROR);
    }
    if (!s_ota_queries_started && s_zb_connected) {
        (void)ota_request_query();
    }
    esp_zb_scheduler_alarm(ota_refresh_diagnostics, 0, OTA_DIAGNOSTIC_INTERVAL_MS);
}

static uint16_t ota_read_u16_le(const uint8_t *value)
{
    return (uint16_t)value[0] | ((uint16_t)value[1] << 8);
}

static uint32_t ota_read_u32_le(const uint8_t *value)
{
    return (uint32_t)value[0] | ((uint32_t)value[1] << 8) |
           ((uint32_t)value[2] << 16) | ((uint32_t)value[3] << 24);
}

static void ota_reset_state(void)
{
    s_ota_partition = NULL;
    s_ota_handle = 0;
    s_ota_active = false;
    s_ota_ready_to_reboot = false;
    s_ota_element_header_len = 0;
    s_ota_image_remaining = 0;
    s_ota_image_written = 0;
}

static esp_err_t ota_start_download(const esp_zb_zcl_ota_upgrade_value_message_t *message)
{
    if (s_ota_active || s_ota_ready_to_reboot) {
        ESP_LOGW(TAG, "OTA rechazada: ya hay una descarga en curso");
        return ESP_ERR_INVALID_STATE;
    }

    s_ota_partition = esp_ota_get_next_update_partition(NULL);
    if (!s_ota_partition) {
        ESP_LOGE(TAG, "OTA: no hay una partición de actualización disponible");
        return ESP_ERR_NOT_FOUND;
    }
    esp_err_t err = esp_ota_begin(s_ota_partition, OTA_SIZE_UNKNOWN, &s_ota_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "OTA: no se pudo abrir la partición: %s", esp_err_to_name(err));
        ota_reset_state();
        return err;
    }

    s_ota_active = true;
    /* En START el SDK aún no ha recibido la cabecera Zigbee: ota_header llega a
     * cero. El tamaño se valida al leer el elemento de imagen. */
    ESP_LOGI(TAG, "OTA iniciada: destino=%s", s_ota_partition->label);
    return ESP_OK;
}

static esp_err_t ota_process_block(const uint8_t *data, uint16_t length)
{
    if (!s_ota_active || !data || !length) {
        return ESP_ERR_INVALID_STATE;
    }

    size_t offset = 0;
    while (offset < length) {
        /* El SDK consume la cabecera Zigbee y solo entrega lo que va detrás:
         * elemento (tipo + longitud) seguido de la imagen ESP. */
        if (s_ota_element_header_len < OTA_ELEMENT_HEADER_LEN) {
            s_ota_element_header[s_ota_element_header_len++] = data[offset++];
            if (s_ota_element_header_len == OTA_ELEMENT_HEADER_LEN) {
                uint16_t element_type = ota_read_u16_le(s_ota_element_header);
                s_ota_image_remaining = ota_read_u32_le(&s_ota_element_header[2]);
                if (element_type != 0x0000 || s_ota_image_remaining == 0 || s_ota_image_remaining > s_ota_partition->size) {
                    ESP_LOGE(TAG, "OTA: elemento inválido tipo=0x%04X tamaño=%lu", element_type,
                             (unsigned long)s_ota_image_remaining);
                    return ESP_ERR_INVALID_RESPONSE;
                }
                ESP_LOGI(TAG, "OTA: recibiendo imagen ESP de %lu bytes", (unsigned long)s_ota_image_remaining);
            }
            continue;
        }

        if (s_ota_image_remaining == 0) {
            return ESP_ERR_INVALID_SIZE;
        }
        size_t to_write = s_ota_image_remaining;
        if (to_write > length - offset) {
            to_write = length - offset;
        }
        esp_err_t err = esp_ota_write(s_ota_handle, data + offset, to_write);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "OTA: error al escribir: %s", esp_err_to_name(err));
            return err;
        }
        offset += to_write;
        s_ota_image_remaining -= to_write;
        s_ota_image_written += to_write;
    }
    return ESP_OK;
}

static esp_err_t zb_ota_handler(esp_zb_zcl_ota_upgrade_value_message_t *message)
{
    esp_err_t err = ESP_OK;
    switch (message->upgrade_status) {
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_START:
            err = ota_start_download(message);
            break;
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_RECEIVE:
            err = ota_process_block(message->payload, message->payload_size);
            break;
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_CHECK:
            if (!s_ota_active || s_ota_image_remaining != 0 || s_ota_image_written == 0) {
                ESP_LOGE(TAG, "OTA: comprobación fallida (restan=%lu, escritos=%lu)",
                         (unsigned long)s_ota_image_remaining, (unsigned long)s_ota_image_written);
                err = ESP_FAIL;
            }
            break;
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_APPLY:
            if (!s_ota_active || s_ota_image_remaining != 0) {
                err = ESP_ERR_INVALID_STATE;
                break;
            }
            err = esp_ota_end(s_ota_handle);
            if (err == ESP_OK) {
                err = esp_ota_set_boot_partition(s_ota_partition);
            }
            if (err == ESP_OK) {
                ESP_LOGI(TAG, "OTA preparada: se arrancará la nueva imagen al finalizar");
                s_ota_active = false;
                s_ota_ready_to_reboot = true;
            } else {
                /* El SDK no envía ABORT si falla APPLY; permitir otro intento. */
                ESP_LOGE(TAG, "OTA: no se pudo aplicar la imagen: %s", esp_err_to_name(err));
                ota_reset_state();
            }
            break;
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_FINISH:
            ESP_LOGI(TAG, "OTA terminada; reiniciando en la nueva imagen");
            esp_restart();
            break;
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_ABORT:
            if (s_ota_active) {
                (void)esp_ota_abort(s_ota_handle);
            }
            ota_reset_state();
            ESP_LOGW(TAG, "OTA cancelada");
            break;
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_SERVER_NOT_FOUND:
            ESP_LOGD(TAG, "OTA: el servidor no tiene una imagen nueva");
            break;
        default:
            ESP_LOGW(TAG, "OTA: estado no esperado: %d", message->upgrade_status);
            err = ESP_ERR_NOT_SUPPORTED;
            break;
    }
    message->upgrade_status = (err == ESP_OK) ? ESP_ZB_ZCL_OTA_UPGRADE_STATUS_OK : ESP_ZB_ZCL_OTA_UPGRADE_STATUS_ERROR;
    return err;
}

static esp_err_t ota_query_response_handler(const esp_zb_zcl_ota_upgrade_query_image_resp_message_t *message)
{
    if (!message) return ESP_ERR_INVALID_ARG;
    if (message->info.status != ESP_ZB_ZCL_STATUS_SUCCESS &&
        message->info.status != ESP_ZB_ZCL_STATUS_NO_IMAGE_AVAILABLE) {
        ota_set_query_status(OTA_QUERY_ERROR);
        ESP_LOGW(TAG, "OTA: error de consulta ZCL 0x%02X", message->info.status);
        return ESP_FAIL;
    }

    s_ota_last_reply_us = esp_timer_get_time();
    if (message->info.status == ESP_ZB_ZCL_STATUS_NO_IMAGE_AVAILABLE ||
        message->query_status == ESP_ZB_ZCL_STATUS_NO_IMAGE_AVAILABLE) {
        ota_set_query_status(OTA_QUERY_NO_UPDATE);
        ESP_LOGI(TAG, "OTA: consulta respondida, sin imagen nueva");
        return ESP_OK;
    }
    if (message->query_status != ESP_ZB_ZCL_STATUS_SUCCESS ||
        message->manufacturer_code != OTA_MANUFACTURER_CODE ||
        message->image_type != OTA_IMAGE_TYPE || message->file_version <= OTA_FILE_VERSION) {
        ota_set_query_status(OTA_QUERY_ERROR);
        ESP_LOGW(TAG, "OTA: imagen o respuesta incompatible (estado 0x%02X)", message->query_status);
        return ESP_ERR_INVALID_ARG;
    }
    ota_set_query_status(OTA_QUERY_UPDATE_AVAILABLE);
    ESP_LOGI(TAG, "OTA: imagen disponible 0x%08lX", (unsigned long)message->file_version);
    return ESP_OK;
}

static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id, const void *message)
{
    esp_err_t ret = ESP_OK;
    switch (callback_id) {
        case ESP_ZB_CORE_SET_ATTR_VALUE_CB_ID:
            ret = zb_attribute_handler((const esp_zb_zcl_set_attr_value_message_t *)message);
            break;
        case ESP_ZB_CORE_OTA_UPGRADE_VALUE_CB_ID:
            ret = zb_ota_handler((esp_zb_zcl_ota_upgrade_value_message_t *)message);
            break;
        case ESP_ZB_CORE_OTA_UPGRADE_QUERY_IMAGE_RESP_CB_ID:
            ret = ota_query_response_handler((const esp_zb_zcl_ota_upgrade_query_image_resp_message_t *)message);
            break;
        case ESP_ZB_CORE_IDENTIFY_EFFECT_CB_ID:
            ret = zb_identify_effect_handler((const esp_zb_zcl_identify_effect_message_t *)message);
            break;
        default:
            ESP_LOGD(TAG, "Acción ZCL no manejada (0x%x)", callback_id);
            break;
    }
    return ret;
}

static void bdb_start_steering(uint8_t param)
{
    esp_zb_bdb_start_top_level_commissioning(param);
}

static void ota_bind_callback(esp_zb_zdp_status_t status, void *ctx)
{
    ESP_LOGI(TAG, "OTA binding al coordinador: status=0x%x", status);
}

static void configure_ota_server(void)
{
    /* Las consultas usan la dirección corta del coordinador y su endpoint OTA.
     * El IEEE y el binding permiten recibir además notificaciones del servidor. */
    esp_zb_ieee_addr_t coordinator_ieee;
    esp_err_t err = esp_zb_ieee_address_by_short(OTA_SERVER_ADDRESS, coordinator_ieee);
    if (err == ESP_OK) {
        err = esp_zb_zcl_set_attribute_val(HA_THERMOSTAT_ENDPOINT,
                ESP_ZB_ZCL_CLUSTER_ID_OTA_UPGRADE, ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE,
                ESP_ZB_ZCL_ATTR_OTA_UPGRADE_SERVER_ID, coordinator_ieee, false);
        if (err == ESP_OK) {
            esp_zb_zdo_bind_req_param_t bind_req = {0};
            esp_zb_get_long_address(bind_req.src_address);
            bind_req.src_endp = HA_THERMOSTAT_ENDPOINT;
            bind_req.cluster_id = ESP_ZB_ZCL_CLUSTER_ID_OTA_UPGRADE;
            bind_req.dst_addr_mode = ESP_ZB_ZDO_BIND_DST_ADDR_MODE_64_BIT_EXTENDED;
            memcpy(bind_req.dst_address_u.addr_long, coordinator_ieee, sizeof(coordinator_ieee));
            bind_req.dst_endp = OTA_SERVER_ENDPOINT;
            bind_req.req_dst_addr = esp_zb_get_short_address();
            esp_zb_zdo_device_bind_req(&bind_req, ota_bind_callback, NULL);
        }
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "OTA: no se pudo configurar IEEE del servidor: %s", esp_err_to_name(err));
    }

    s_ota_queries_started = false;
    ota_set_query_status(OTA_QUERY_NEVER_CHECKED);
    (void)ota_request_query();
    if (!s_ota_diagnostics_started) {
        s_ota_diagnostics_started = true;
        esp_zb_scheduler_alarm(ota_refresh_diagnostics, 0, OTA_DIAGNOSTIC_INTERVAL_MS);
    }
}

/**
 * @brief Manejador de señales BDB (Base Device Behavior) del stack Zigbee
 */
void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_s)
{
    uint32_t *p_sg_p = signal_s->p_app_signal;
    esp_err_t err_status = signal_s->esp_err_status;
    esp_zb_app_signal_type_t sig_type = (esp_zb_app_signal_type_t)*p_sg_p;

    switch (sig_type) {
        case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
            ESP_LOGI(TAG, "Iniciando comisionamiento Zigbee BDB...");
            esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
            break;

        case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
        case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
            if (err_status == ESP_OK) {
                if (esp_zb_bdb_is_factory_new()) {
                    ESP_LOGI(TAG, "Dispositivo nuevo. Iniciando Network Steering (Pairing)...");
                    s_zb_connected = false;
                    s_zb_joined_once = false;
                    s_zb_commissioning = true;
                    esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
                } else {
                    ESP_LOGI(TAG, "Red Zigbee guardada; reiniciando como dispositivo asociado.");
                    s_zb_connected = true;
                    s_zb_joined_once = true;
                    s_zb_commissioning = false;
                    configure_ota_server();
                }
            } else {
                ESP_LOGW(TAG, "No se pudo inicializar el stack Zigbee (Status: 0x%x).", err_status);
                s_zb_connected = false;
                s_zb_commissioning = false;
            }
            break;

        case ESP_ZB_BDB_SIGNAL_STEERING:
            if (err_status == ESP_OK) {
                esp_zb_ieee_addr_t extended_pan_id;
                esp_zb_get_extended_pan_id(extended_pan_id);
                ESP_LOGI(TAG, "Unido a la red PAN ID: %02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x",
                         extended_pan_id[7], extended_pan_id[6], extended_pan_id[5], extended_pan_id[4],
                         extended_pan_id[3], extended_pan_id[2], extended_pan_id[1], extended_pan_id[0]);
                s_zb_connected = true;
                s_zb_joined_once = true;
                s_zb_commissioning = false;
                configure_ota_server();
            } else {
                ESP_LOGW(TAG, "Búsqueda de red sin éxito (Status: 0x%x). Reintentando en 3s...", err_status);
                s_zb_connected = false;
                s_zb_commissioning = true;
                esp_zb_scheduler_alarm(bdb_start_steering, ESP_ZB_BDB_MODE_NETWORK_STEERING, 3000);
            }
            break;

        default:
            ESP_LOGD(TAG, "Señal Zigbee recibida: 0x%x (Status: 0x%x)", sig_type, err_status);
            break;
    }
}

/**
 * @brief Registra los clusters ZCL y el Endpoint 1
 */
static void register_zigbee_clusters(void)
{
    esp_zb_cluster_list_t *cluster_list = esp_zb_zcl_cluster_list_create();

    /* 1. Basic Cluster */
    esp_zb_basic_cluster_cfg_t basic_cfg = {
        .power_source = 0x01, // Mains (alimentado por red eléctrica)
    };
    esp_zb_attribute_list_t *basic_cluster = esp_zb_basic_cluster_create(&basic_cfg);

    /* Fabricante y Modelo (formato ZCL Pascal String: byte 0 = longitud) */
    static char s_manufacturer[] = "\x09" "DIY_ESP32";
    static char s_model_id[]     = "\x13" "Mitsubishi_CN105_C6";
    esp_zb_basic_cluster_add_attr(basic_cluster, ESP_ZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID, s_manufacturer);
    esp_zb_basic_cluster_add_attr(basic_cluster, ESP_ZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID, s_model_id);
    esp_zb_cluster_list_add_basic_cluster(cluster_list, basic_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    /* 2. Identify Cluster */
    esp_zb_identify_cluster_cfg_t identify_cfg = {
        .identify_time = 0,
    };
    esp_zb_attribute_list_t *identify_cluster = esp_zb_identify_cluster_create(&identify_cfg);
    esp_zb_cluster_list_add_identify_cluster(cluster_list, identify_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    /* 3. Thermostat Cluster (0x0201) */
    esp_zb_thermostat_cluster_cfg_t thermostat_cfg = {
        .local_temperature = (int16_t)0x8000,             // 0x8000 = Unmeasured/Invalid en ZCL
        .occupied_cooling_setpoint = (int16_t)0x8000,     // Sin consigna por defecto
        .occupied_heating_setpoint = (int16_t)0x8000,     // Sin consigna por defecto
        .control_sequence_of_operation = 0x04, // Cooling and Heating
        .system_mode = ZCL_THERMOSTAT_MODE_OFF,
    };
    esp_zb_attribute_list_t *thermostat_cluster = esp_zb_thermostat_cluster_create(&thermostat_cfg);

    /* El puente usa una sola consigna para frío y calor. Sin este atributo la pila
     * aplica una separación mínima de 1 °C y rechaza una de las dos. */
    int8_t setpoint_dead_band = 0;
    ESP_ERROR_CHECK(esp_zb_thermostat_cluster_add_attr(thermostat_cluster,
            ESP_ZB_ZCL_ATTR_THERMOSTAT_MIN_SETPOINT_DEAD_BAND_ID, &setpoint_dead_band));

    int16_t outdoor_temp_init = 0x7FFF;
    esp_zb_cluster_add_attr(thermostat_cluster,
                            ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                            ESP_ZB_ZCL_ATTR_THERMOSTAT_OUTDOOR_TEMPERATURE_ID,
                            ESP_ZB_ZCL_ATTR_TYPE_S16,
                            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY | ESP_ZB_ZCL_ATTR_ACCESS_REPORTING,
                            &outdoor_temp_init);

    uint16_t running_state_init = 0x0000;
    esp_zb_cluster_add_attr(thermostat_cluster,
                            ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                            ESP_ZB_ZCL_ATTR_THERMOSTAT_THERMOSTAT_RUNNING_STATE_ID,
                            ESP_ZB_ZCL_ATTR_TYPE_16BITMAP,
                            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY | ESP_ZB_ZCL_ATTR_ACCESS_REPORTING,
                            &running_state_init);

    uint8_t pi_cooling_demand_init = 0;
    esp_zb_cluster_add_attr(thermostat_cluster,
                            ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                            ESP_ZB_ZCL_ATTR_THERMOSTAT_PI_COOLING_DEMAND_ID,
                            ESP_ZB_ZCL_ATTR_TYPE_U8,
                            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY | ESP_ZB_ZCL_ATTR_ACCESS_REPORTING,
                            &pi_cooling_demand_init);

    uint32_t error_code_init = 0;
    esp_zb_cluster_add_attr(thermostat_cluster,
                            ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                            ESP_ZB_ZCL_ATTR_THERMOSTAT_AC_ERROR_CODE_ID,
                            ESP_ZB_ZCL_ATTR_TYPE_32BITMAP,
                            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY | ESP_ZB_ZCL_ATTR_ACCESS_REPORTING,
                            &error_code_init);

    uint16_t comp_freq_init = 0;
    esp_zb_cluster_add_attr(thermostat_cluster,
                            ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                            ATTR_THERMOSTAT_CUSTOM_COMP_FREQ_ID,
                            ESP_ZB_ZCL_ATTR_TYPE_U16,
                            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY | ESP_ZB_ZCL_ATTR_ACCESS_REPORTING,
                            &comp_freq_init);

    uint8_t filter_clean_init = 0;
    esp_zb_cluster_add_attr(thermostat_cluster,
                            ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                            ATTR_THERMOSTAT_CUSTOM_FILTER_CLEAN_ID,
                            ESP_ZB_ZCL_ATTR_TYPE_U8,
                            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY | ESP_ZB_ZCL_ATTR_ACCESS_REPORTING,
                            &filter_clean_init);

    uint32_t runtime_hours_init = 0;
    esp_zb_cluster_add_attr(thermostat_cluster,
                            ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
                            ATTR_THERMOSTAT_CUSTOM_RUNTIME_HOURS_ID,
                            ESP_ZB_ZCL_ATTR_TYPE_U32,
                            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY | ESP_ZB_ZCL_ATTR_ACCESS_REPORTING,
                            &runtime_hours_init);

    uint8_t cn105_connected_init = 0;
    uint32_t cn105_rx_count_init = 0;
    uint32_t cn105_rx_bytes_init = 0;
    uint32_t cn105_headers_init = 0;
    uint32_t cn105_checksum_errors_init = 0;
    uint32_t cn105_settings_count_init = 0;
    uint8_t cn105_raw_mode_init = 0xFF;
    uint8_t cn105_pinout_init = s_cn105_pinout;
    esp_zb_cluster_add_attr(thermostat_cluster, ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
            ATTR_THERMOSTAT_CN105_CONNECTED_ID, ESP_ZB_ZCL_ATTR_TYPE_U8,
            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY | ESP_ZB_ZCL_ATTR_ACCESS_REPORTING, &cn105_connected_init);
    esp_zb_cluster_add_attr(thermostat_cluster, ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
            ATTR_THERMOSTAT_CN105_RX_COUNT_ID, ESP_ZB_ZCL_ATTR_TYPE_U32,
            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &cn105_rx_count_init);
    esp_zb_cluster_add_attr(thermostat_cluster, ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
            ATTR_THERMOSTAT_CN105_RX_BYTES_ID, ESP_ZB_ZCL_ATTR_TYPE_U32,
            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &cn105_rx_bytes_init);
    esp_zb_cluster_add_attr(thermostat_cluster, ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
            ATTR_THERMOSTAT_CN105_HEADERS_ID, ESP_ZB_ZCL_ATTR_TYPE_U32,
            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &cn105_headers_init);
    esp_zb_cluster_add_attr(thermostat_cluster, ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
            ATTR_THERMOSTAT_CN105_CHECKSUM_ERRORS_ID, ESP_ZB_ZCL_ATTR_TYPE_U32,
            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &cn105_checksum_errors_init);
    esp_zb_cluster_add_attr(thermostat_cluster, ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
            ATTR_THERMOSTAT_CN105_SETTINGS_COUNT_ID, ESP_ZB_ZCL_ATTR_TYPE_U32,
            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &cn105_settings_count_init);
    esp_zb_cluster_add_attr(thermostat_cluster, ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
            ATTR_THERMOSTAT_CN105_RAW_MODE_ID, ESP_ZB_ZCL_ATTR_TYPE_U8,
            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY | ESP_ZB_ZCL_ATTR_ACCESS_REPORTING, &cn105_raw_mode_init);
    esp_zb_cluster_add_attr(thermostat_cluster, ESP_ZB_ZCL_CLUSTER_ID_THERMOSTAT,
            ATTR_THERMOSTAT_CN105_PINOUT_ID, ESP_ZB_ZCL_ATTR_TYPE_8BIT_ENUM,
            ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE | ESP_ZB_ZCL_ATTR_ACCESS_REPORTING, &cn105_pinout_init);

    esp_zb_cluster_list_add_thermostat_cluster(cluster_list, thermostat_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    /* 4. Fan Control Cluster (0x0202) */
    esp_zb_fan_control_cluster_cfg_t fan_cfg = {
        .fan_mode = ZCL_FAN_MODE_AUTO,
        .fan_mode_sequence = 0x02, // Low/Med/High/Auto
    };
    esp_zb_attribute_list_t *fan_cluster = esp_zb_fan_control_cluster_create(&fan_cfg);
    esp_zb_cluster_list_add_fan_control_cluster(cluster_list, fan_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    /* 5. On/Off independiente: controla únicamente el LED azul de prueba,
     * para confirmar órdenes Zigbee sin afectar a la climatización. */
    esp_zb_on_off_cluster_cfg_t led_test_cfg = {
        .on_off = false,
    };
    esp_zb_attribute_list_t *led_test_cluster = esp_zb_on_off_cluster_create(&led_test_cfg);
    esp_zb_cluster_list_add_on_off_cluster(cluster_list, led_test_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    /* 6. OTA Upgrade Client Cluster (0x0019) */
    esp_zb_ota_cluster_cfg_t ota_cluster_cfg = {
        .ota_upgrade_file_version = OTA_FILE_VERSION,
        .ota_upgrade_downloaded_file_ver = ESP_ZB_ZCL_OTA_UPGRADE_DOWNLOADED_FILE_VERSION_DEF_VALUE,
        .ota_upgrade_manufacturer = OTA_MANUFACTURER_CODE,
        .ota_upgrade_image_type = OTA_IMAGE_TYPE,
    };
    esp_zb_attribute_list_t *ota_cluster = esp_zb_ota_cluster_create(&ota_cluster_cfg);
    esp_zb_zcl_ota_upgrade_client_variable_t ota_client = {
        .timer_query = OTA_QUERY_INTERVAL_MIN,
        .hw_version = 0x0001,
        .max_data_size = 50,
    };
    uint16_t ota_server_address = OTA_SERVER_ADDRESS;
    uint8_t ota_server_endpoint = OTA_SERVER_ENDPOINT;
    ESP_ERROR_CHECK(esp_zb_ota_cluster_add_attr(ota_cluster, ESP_ZB_ZCL_ATTR_OTA_UPGRADE_CLIENT_DATA_ID, &ota_client));
    ESP_ERROR_CHECK(esp_zb_ota_cluster_add_attr(ota_cluster, ESP_ZB_ZCL_ATTR_OTA_UPGRADE_SERVER_ADDR_ID, &ota_server_address));
    ESP_ERROR_CHECK(esp_zb_ota_cluster_add_attr(ota_cluster, ESP_ZB_ZCL_ATTR_OTA_UPGRADE_SERVER_ENDPOINT_ID, &ota_server_endpoint));
    esp_zb_cluster_list_add_ota_cluster(cluster_list, ota_cluster, ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE);

    /* 7. Crear y registrar Endpoint 1 */
    esp_zb_ep_list_t *ep_list = esp_zb_ep_list_create();
    esp_zb_endpoint_config_t ep_config = {
        .endpoint = HA_THERMOSTAT_ENDPOINT,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id = ESP_ZB_HA_THERMOSTAT_DEVICE_ID,
        .app_device_version = 0,
    };
    esp_zb_ep_list_add_ep(ep_list, cluster_list, ep_config);
    esp_zb_device_register(ep_list);
}

/**
 * @brief Tarea principal del Stack Zigbee
 */
static void zigbee_task(void *pvParameters)
{
    /* Configuración de la plataforma Zigbee */
    esp_zb_cfg_t zb_nwk_cfg = {
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_ROUTER,
        .install_code_policy = false,
        .nwk_cfg.zczr_cfg = {
            .max_children = 16,
        },
    };
    esp_zb_init(&zb_nwk_cfg);

    /* Registrar Clusters y Endpoints */
    register_zigbee_clusters();

    /* Registrar manejador de acciones ZCL */
    esp_zb_core_action_handler_register(zb_action_handler);

    /* Configurar canales primarios */
    esp_zb_set_primary_network_channel_set(ESP_ZB_PRIMARY_CHANNEL_MASK);

    /* Iniciar stack */
    ESP_ERROR_CHECK(esp_zb_start(false));
    ESP_LOGI(TAG, "Stack Zigbee 3.0 iniciado como Router.");
    esp_ota_mark_app_valid_cancel_rollback();

    /* Bucle de eventos principal de Zigbee */
    esp_zb_stack_main_loop();
}

/* ========================================================================= */
/*                      TAREA DE BOTÓN Y LED DE ESTADO                       */
/* ========================================================================= */

static void button_led_task(void *pvParameters)
{
    /* Configurar LED */
    gpio_config_t io_conf_led = {
        .pin_bit_mask = (1ULL << LED_STATUS_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf_led);
    gpio_set_level(LED_STATUS_PIN, 1); // Apagado inicial (activo en nivel bajo)

    /* Configurar Botón BOOT */
    gpio_config_t io_conf_btn = {
        .pin_bit_mask = (1ULL << BUTTON_BOOT_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf_btn);

    uint32_t press_duration_ms = 0;
    uint32_t led_pattern_ms = 0;

    while (1) {
        /* Leer botón (activo en nivel bajo) */
        int btn_val = gpio_get_level(BUTTON_BOOT_PIN);
        if (btn_val == 0) {
            press_duration_ms += 50;
            if (press_duration_ms >= 5000) {
                ESP_LOGW(TAG, "Pulsación >5s detectada! Realizando Factory Reset Zigbee...");
                s_zb_connected = false;
                s_zb_joined_once = false;
                s_zb_commissioning = true;
                s_led_remote_override = false;
                for (int i = 0; i < 10; i++) {
                    gpio_set_level(LED_STATUS_PIN, i % 2);
                    vTaskDelay(pdMS_TO_TICKS(100));
                }

                esp_zb_lock_acquire(portMAX_DELAY);
                esp_zb_factory_reset();
                esp_zb_lock_release();

                nvs_flash_erase();
                ESP_LOGW(TAG, "Credenciales borradas. Reiniciando...");
                vTaskDelay(pdMS_TO_TICKS(500));
                esp_restart();
            }
        } else {
            /* Una pulsación de 1 a 4 segundos solicita un nuevo Network
             * Steering sin borrar configuración. Esto ofrece una forma
             * física y visible de reintentar el emparejamiento. */
            if (press_duration_ms >= 1000) {
                ESP_LOGI(TAG, "BOTÓN: solicitando Pairing Zigbee (Network Steering)");
                s_zb_connected = false;
                s_zb_joined_once = false;
                s_zb_commissioning = true;
                s_led_remote_override = false;
                esp_zb_lock_acquire(portMAX_DELAY);
                esp_err_t err = esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
                esp_zb_lock_release();
                if (err != ESP_OK) {
                    ESP_LOGW(TAG, "No se pudo iniciar Pairing: %s", esp_err_to_name(err));
                }
            }
            press_duration_ms = 0;
        }

        /* Control de LED */
        led_pattern_ms = (led_pattern_ms + 50) % 2000;
        int64_t now_us = esp_timer_get_time();
        if (now_us < s_identify_until_us) {
            /* Identify visible desde Zigbee2MQTT: 5 destellos por segundo. */
            bool led_on = ((now_us / 100000LL) % 2) == 0;
            gpio_set_level(LED_STATUS_PIN, led_on ? 0 : 1);
        } else if (s_led_remote_override) {
            gpio_set_level(LED_STATUS_PIN, s_led_remote_on ? 0 : 1);
        } else if (s_zb_connected || s_zb_joined_once) {
            /* Fijo encendido al estar conectado */
            gpio_set_level(LED_STATUS_PIN, 0); // 0 = ON
        } else if (s_zb_commissioning) {
            /* Dos destellos rápidos cada segundo = Pairing activo. */
            uint32_t pairing_phase = led_pattern_ms % 1000;
            bool led_on = (pairing_phase < 100) ||
                          (pairing_phase >= 200 && pairing_phase < 300);
            gpio_set_level(LED_STATUS_PIN, led_on ? 0 : 1);
        } else {
            /* Un destello corto cada dos segundos = firmware vivo, aún sin red. */
            gpio_set_level(LED_STATUS_PIN, led_pattern_ms < 60 ? 0 : 1);
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/* ========================================================================= */
/*                               APP_MAIN                                    */
/* ========================================================================= */

void app_main(void)
{
    /* Inicializar almacenamiento NVS (imprescindible para el stack Zigbee) */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* Forzar pinout estándar hardware: TX=GPIO16, RX=GPIO17 */
    s_cn105_pinout = CN105_PINOUT_TX16_RX17;
    nvs_handle_t cn105_nvs;
    if (nvs_open("cn105", NVS_READWRITE, &cn105_nvs) == ESP_OK) {
        nvs_set_u8(cn105_nvs, "uart_pins", CN105_PINOUT_TX16_RX17);
        nvs_commit(cn105_nvs);
        nvs_close(cn105_nvs);
    }

    /* Inicializar sincronización FreeRTOS */
    s_state_mutex = xSemaphoreCreateMutex();
    assert(s_state_mutex != NULL);

    s_cn105_cmd_queue = xQueueCreate(8, sizeof(ac_command_t));
    assert(s_cn105_cmd_queue != NULL);

    /* Configurar plataforma Zigbee para ESP32-C6 */
    esp_zb_platform_config_t config = {
        .radio_config = {
            .radio_mode = ZB_RADIO_MODE_NATIVE,
        },
        .host_config = {
            .host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE,
        },
    };
    ESP_ERROR_CHECK(esp_zb_platform_config(&config));

    ESP_LOGI(TAG, "=================================================");
    ESP_LOGI(TAG, " Mitsubishi CN105 <-> Zigbee 3.0 Router Bridge");
    ESP_LOGI(TAG, " Hardware: ESP32-C6 SuperMini");
    ESP_LOGI(TAG, "=================================================");

    /* Crear tareas FreeRTOS */
    xTaskCreate(button_led_task, "btn_led_task", 2048, NULL, 2, NULL);
    xTaskCreate(uart_cn105_task, "uart_cn105_task", 8192, NULL, 5, NULL);
    xTaskCreate(zigbee_task,     "zigbee_task",     6144, NULL, 4, NULL);
}
