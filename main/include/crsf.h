#pragma once

#include <stdint.h>
#include <stdbool.h>

// ============================================================
//  CRSF Protocol Constants
// ============================================================
#define CRSF_BAUDRATE               420000
#define CRSF_SYNC_BYTE              0xC8
#define CRSF_MAX_PACKET_SIZE        64
#define CRSF_CHANNEL_COUNT          16

// CRSF Frame Types
#define CRSF_FRAMETYPE_GPS          0x02
#define CRSF_FRAMETYPE_BATTERY      0x08
#define CRSF_FRAMETYPE_LINK_STATS   0x14
#define CRSF_FRAMETYPE_RC_CHANNELS  0x16
#define CRSF_FRAMETYPE_ATTITUDE     0x1E
#define CRSF_FRAMETYPE_FLIGHT_MODE  0x21
#define CRSF_FRAMETYPE_PING         0x28
#define CRSF_FRAMETYPE_DEVICE_INFO  0x29

// Channel value range
#define CRSF_VALUE_MIN              172
#define CRSF_VALUE_CENTER           992
#define CRSF_VALUE_MAX              1811

// Microsecond range
#define RC_US_MIN                   1000
#define RC_US_CENTER                1500
#define RC_US_MAX                   2000

// ============================================================
//  Data Structures
// ============================================================

typedef struct {
    uint16_t channels[CRSF_CHANNEL_COUNT];  // Raw CRSF values (172-1811)
    uint32_t last_update_ms;
    bool valid;
} crsf_rc_data_t;

typedef struct {
    uint8_t  uplink_rssi_ant1;   // dBm
    uint8_t  uplink_rssi_ant2;   // dBm
    uint8_t  uplink_link_quality; // %
    int8_t   uplink_snr;
    uint8_t  active_antenna;
    uint8_t  rf_mode;
    uint8_t  uplink_tx_power;
    uint8_t  downlink_rssi;
    uint8_t  downlink_link_quality;
    int8_t   downlink_snr;
    uint32_t last_update_ms;
    bool     valid;
} crsf_link_stats_t;

typedef struct {
    float    voltage;   // V
    float    current;   // A
    uint32_t capacity;  // mAh
    uint8_t  remaining; // %
    uint32_t last_update_ms;
    bool     valid;
} crsf_battery_t;

// ============================================================
//  Public API
// ============================================================

/**
 * @brief Initialize CRSF UART driver
 * @param uart_port  UART port (UART_NUM_1 recommended)
 * @param rx_pin     GPIO pin for UART RX
 * @param tx_pin     GPIO pin for UART TX (-1 if telemetry not needed)
 */
void crsf_init(int uart_port, int rx_pin, int tx_pin);

/**
 * @brief Start CRSF background parsing task
 * @param task_priority  FreeRTOS priority (suggest 10)
 * @param core_id        Core to pin task (-1 = no affinity)
 */
void crsf_start_task(int task_priority, int core_id);

/**
 * @brief Get latest RC channel data (thread-safe)
 * @param out  Pointer to output struct
 * @return true if data is fresh (updated within 500ms)
 */
bool crsf_get_rc(crsf_rc_data_t *out);

/**
 * @brief Get latest link statistics (thread-safe)
 * @param out  Pointer to output struct
 */
bool crsf_get_link_stats(crsf_link_stats_t *out);

/**
 * @brief Get latest battery data (thread-safe)
 * @param out  Pointer to output struct
 */
bool crsf_get_battery(crsf_battery_t *out);

/**
 * @brief Convert raw CRSF value to microseconds
 * @param val  Raw value (172-1811)
 * @return     Microseconds (1000-2000)
 */
uint16_t crsf_to_us(uint16_t val);

/**
 * @brief Convert raw CRSF value to float (-1.0 to +1.0)
 * @param val  Raw value (172-1811)
 * @return     Normalized float
 */
float crsf_to_float(uint16_t val);

/**
 * @brief Check if RC signal is alive (updated within threshold_ms)
 */
bool crsf_is_connected(uint32_t threshold_ms);

/**
 * @brief Get failsafe state (true = signal lost)
 */
bool crsf_failsafe(void);
