#include "crsf.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "CRSF";

// ============================================================
//  Internal State
// ============================================================

static int s_uart_port = UART_NUM_1;

static crsf_rc_data_t    s_rc_data;
static crsf_link_stats_t s_link_stats;
static crsf_battery_t    s_battery;

static SemaphoreHandle_t s_rc_mutex;
static SemaphoreHandle_t s_link_mutex;
static SemaphoreHandle_t s_bat_mutex;

// ============================================================
//  CRC8 DVB-S2
// ============================================================

static uint8_t crc8_dvb_s2(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
            crc = (crc & 0x80) ? ((crc << 1) ^ 0xD5) : (crc << 1);
        }
    }
    return crc;
}

// ============================================================
//  Frame Decoders
// ============================================================

static void decode_rc_channels(const uint8_t *payload)
{
    // 16 channels, each 11 bits, packed into 22 bytes
    uint16_t ch[CRSF_CHANNEL_COUNT];

    ch[0]  = ((uint16_t)payload[0]         | ((uint16_t)payload[1]  << 8))  & 0x7FF;
    ch[1]  = ((uint16_t)payload[1]  >> 3   | ((uint16_t)payload[2]  << 5))  & 0x7FF;
    ch[2]  = ((uint16_t)payload[2]  >> 6   | ((uint16_t)payload[3]  << 2)
                                            | ((uint16_t)payload[4]  << 10)) & 0x7FF;
    ch[3]  = ((uint16_t)payload[4]  >> 1   | ((uint16_t)payload[5]  << 7))  & 0x7FF;
    ch[4]  = ((uint16_t)payload[5]  >> 4   | ((uint16_t)payload[6]  << 4))  & 0x7FF;
    ch[5]  = ((uint16_t)payload[6]  >> 7   | ((uint16_t)payload[7]  << 1)
                                            | ((uint16_t)payload[8]  << 9))  & 0x7FF;
    ch[6]  = ((uint16_t)payload[8]  >> 2   | ((uint16_t)payload[9]  << 6))  & 0x7FF;
    ch[7]  = ((uint16_t)payload[9]  >> 5   | ((uint16_t)payload[10] << 3))  & 0x7FF;
    ch[8]  = ((uint16_t)payload[11]         | ((uint16_t)payload[12] << 8))  & 0x7FF;
    ch[9]  = ((uint16_t)payload[12] >> 3   | ((uint16_t)payload[13] << 5))  & 0x7FF;
    ch[10] = ((uint16_t)payload[13] >> 6   | ((uint16_t)payload[14] << 2)
                                            | ((uint16_t)payload[15] << 10)) & 0x7FF;
    ch[11] = ((uint16_t)payload[15] >> 1   | ((uint16_t)payload[16] << 7))  & 0x7FF;
    ch[12] = ((uint16_t)payload[16] >> 4   | ((uint16_t)payload[17] << 4))  & 0x7FF;
    ch[13] = ((uint16_t)payload[17] >> 7   | ((uint16_t)payload[18] << 1)
                                            | ((uint16_t)payload[19] << 9))  & 0x7FF;
    ch[14] = ((uint16_t)payload[19] >> 2   | ((uint16_t)payload[20] << 6))  & 0x7FF;
    ch[15] = ((uint16_t)payload[20] >> 5   | ((uint16_t)payload[21] << 3))  & 0x7FF;

    xSemaphoreTake(s_rc_mutex, portMAX_DELAY);
    memcpy(s_rc_data.channels, ch, sizeof(ch));
    s_rc_data.last_update_ms = (uint32_t)(esp_timer_get_time() / 1000);
    s_rc_data.valid = true;
    xSemaphoreGive(s_rc_mutex);
}

static void decode_link_stats(const uint8_t *payload)
{
    xSemaphoreTake(s_link_mutex, portMAX_DELAY);
    s_link_stats.uplink_rssi_ant1    = payload[0];
    s_link_stats.uplink_rssi_ant2    = payload[1];
    s_link_stats.uplink_link_quality = payload[2];
    s_link_stats.uplink_snr          = (int8_t)payload[3];
    s_link_stats.active_antenna      = payload[4];
    s_link_stats.rf_mode             = payload[5];
    s_link_stats.uplink_tx_power     = payload[6];
    s_link_stats.downlink_rssi       = payload[7];
    s_link_stats.downlink_link_quality = payload[8];
    s_link_stats.downlink_snr        = (int8_t)payload[9];
    s_link_stats.last_update_ms      = (uint32_t)(esp_timer_get_time() / 1000);
    s_link_stats.valid               = true;
    xSemaphoreGive(s_link_mutex);
}

static void decode_battery(const uint8_t *payload)
{
    xSemaphoreTake(s_bat_mutex, portMAX_DELAY);
    s_battery.voltage   = ((uint16_t)payload[0] << 8 | payload[1]) / 10.0f;
    s_battery.current   = ((uint16_t)payload[2] << 8 | payload[3]) / 10.0f;
    s_battery.capacity  = ((uint32_t)payload[4] << 16 | (uint32_t)payload[5] << 8 | payload[6]);
    s_battery.remaining = payload[7];
    s_battery.last_update_ms = (uint32_t)(esp_timer_get_time() / 1000);
    s_battery.valid     = true;
    xSemaphoreGive(s_bat_mutex);
}

// ============================================================
//  Frame Parser (State Machine)
// ============================================================

typedef enum {
    PARSE_SYNC = 0,
    PARSE_LEN,
    PARSE_TYPE,
    PARSE_PAYLOAD,
    PARSE_CRC,
} parse_state_t;

static void process_frame(uint8_t frame_type, const uint8_t *payload, uint8_t payload_len)
{
    switch (frame_type) {
        case CRSF_FRAMETYPE_RC_CHANNELS:
            if (payload_len >= 22) {
                decode_rc_channels(payload);
            }
            break;

        case CRSF_FRAMETYPE_LINK_STATS:
            if (payload_len >= 10) {
                decode_link_stats(payload);
            }
            break;

        case CRSF_FRAMETYPE_BATTERY:
            if (payload_len >= 8) {
                decode_battery(payload);
            }
            break;

        default:
            // Other frame types ignored (GPS, attitude, etc.)
            break;
    }
}

// ============================================================
//  CRSF Background Task
// ============================================================

static void crsf_task(void *arg)
{
    uint8_t raw_buf[CRSF_MAX_PACKET_SIZE];
    uint8_t payload[CRSF_MAX_PACKET_SIZE];
    parse_state_t state = PARSE_SYNC;

    uint8_t frame_len  = 0;
    uint8_t frame_type = 0;
    uint8_t byte_idx   = 0;

    ESP_LOGI(TAG, "CRSF task started on UART%d", s_uart_port);

    while (1) {
        uint8_t byte;
        int rx_len = uart_read_bytes(s_uart_port, &byte, 1, pdMS_TO_TICKS(20));

        if (rx_len <= 0) {
            // Timeout — reset parser
            state = PARSE_SYNC;
            continue;
        }

        switch (state) {
            case PARSE_SYNC:
                if (byte == CRSF_SYNC_BYTE) {
                    state = PARSE_LEN;
                }
                break;

            case PARSE_LEN:
                // len = number of remaining bytes (type + payload + crc)
                if (byte >= 2 && byte <= (CRSF_MAX_PACKET_SIZE - 2)) {
                    frame_len = byte;
                    byte_idx  = 0;
                    state     = PARSE_TYPE;
                } else {
                    state = PARSE_SYNC;  // Invalid length
                }
                break;

            case PARSE_TYPE:
                frame_type = byte;
                raw_buf[0] = byte;  // Store type in raw_buf[0] for CRC
                byte_idx   = 1;
                state      = PARSE_PAYLOAD;
                break;

            case PARSE_PAYLOAD:
                raw_buf[byte_idx++] = byte;
                if (byte_idx >= frame_len - 1) {
                    state = PARSE_CRC;
                }
                break;

            case PARSE_CRC: {
                // raw_buf[0]          = frame_type
                // raw_buf[1..len-2]   = payload
                // byte                = received CRC
                uint8_t crc = crc8_dvb_s2(raw_buf, frame_len - 1);
                if (crc == byte) {
                    // Copy payload (skip type byte at index 0)
                    uint8_t payload_len = frame_len - 2;  // exclude type + crc
                    memcpy(payload, &raw_buf[1], payload_len);
                    process_frame(frame_type, payload, payload_len);
                } else {
                    ESP_LOGW(TAG, "CRC error: got 0x%02X expected 0x%02X", byte, crc);
                }
                state = PARSE_SYNC;
                break;
            }

            default:
                state = PARSE_SYNC;
                break;
        }
    }
}

// ============================================================
//  Public API Implementation
// ============================================================

void crsf_init(int uart_port, int rx_pin, int tx_pin)
{
    s_uart_port = uart_port;

    s_rc_mutex   = xSemaphoreCreateMutex();
    s_link_mutex = xSemaphoreCreateMutex();
    s_bat_mutex  = xSemaphoreCreateMutex();

    memset(&s_rc_data,    0, sizeof(s_rc_data));
    memset(&s_link_stats, 0, sizeof(s_link_stats));
    memset(&s_battery,    0, sizeof(s_battery));

    uart_config_t uart_cfg = {
        .baud_rate  = CRSF_BAUDRATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(uart_port, 512, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(uart_port, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(uart_port, tx_pin, rx_pin,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    ESP_LOGI(TAG, "UART%d initialized: RX=GPIO%d TX=GPIO%d @ %d baud",
             uart_port, rx_pin, tx_pin, CRSF_BAUDRATE);
}

void crsf_start_task(int task_priority, int core_id)
{
    if (core_id >= 0) {
        xTaskCreatePinnedToCore(crsf_task, "crsf_task", 4096, NULL,
                                task_priority, NULL, core_id);
    } else {
        xTaskCreate(crsf_task, "crsf_task", 4096, NULL, task_priority, NULL);
    }
}

bool crsf_get_rc(crsf_rc_data_t *out)
{
    xSemaphoreTake(s_rc_mutex, portMAX_DELAY);
    memcpy(out, &s_rc_data, sizeof(crsf_rc_data_t));
    xSemaphoreGive(s_rc_mutex);
    return out->valid;
}

bool crsf_get_link_stats(crsf_link_stats_t *out)
{
    xSemaphoreTake(s_link_mutex, portMAX_DELAY);
    memcpy(out, &s_link_stats, sizeof(crsf_link_stats_t));
    xSemaphoreGive(s_link_mutex);
    return out->valid;
}

bool crsf_get_battery(crsf_battery_t *out)
{
    xSemaphoreTake(s_bat_mutex, portMAX_DELAY);
    memcpy(out, &s_battery, sizeof(crsf_battery_t));
    xSemaphoreGive(s_bat_mutex);
    return out->valid;
}

uint16_t crsf_to_us(uint16_t val)
{
    // Linear map: 172->1000, 1811->2000
    if (val < CRSF_VALUE_MIN) val = CRSF_VALUE_MIN;
    if (val > CRSF_VALUE_MAX) val = CRSF_VALUE_MAX;
    return (uint16_t)(((uint32_t)(val - CRSF_VALUE_MIN) * 1000) /
                      (CRSF_VALUE_MAX - CRSF_VALUE_MIN) + RC_US_MIN);
}

float crsf_to_float(uint16_t val)
{
    // Map center(992)=0.0, min(172)=-1.0, max(1811)=+1.0
    if (val < CRSF_VALUE_MIN) val = CRSF_VALUE_MIN;
    if (val > CRSF_VALUE_MAX) val = CRSF_VALUE_MAX;
    return ((float)(val - CRSF_VALUE_CENTER) /
            (float)((CRSF_VALUE_MAX - CRSF_VALUE_MIN) / 2));
}

bool crsf_is_connected(uint32_t threshold_ms)
{
    xSemaphoreTake(s_rc_mutex, portMAX_DELAY);
    uint32_t last = s_rc_data.last_update_ms;
    bool valid    = s_rc_data.valid;
    xSemaphoreGive(s_rc_mutex);

    if (!valid) return false;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    return (now - last) < threshold_ms;
}

bool crsf_failsafe(void)
{
    return !crsf_is_connected(500);  // Failsafe if no packet for 500ms
}
