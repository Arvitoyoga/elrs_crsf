#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/uart.h"
#include "driver/ledc.h"

#include "esp_log.h"
#include "esp_timer.h"

#include "crsf.h"

static const char *TAG = "MAIN";

// ============================================================
// Pin Configuration
// ============================================================

// CRSF UART
#define CRSF_UART_PORT    UART_NUM_1
#define CRSF_RX_PIN       8
#define CRSF_TX_PIN       7

// PWM OUTPUT
#define SERVO_PIN         5
#define ESC_PWM_PIN       3

// ============================================================
// LEDC CONFIG
// ============================================================

// Servo PWM
#define SERVO_TIMER       LEDC_TIMER_0
#define SERVO_MODE        LEDC_LOW_SPEED_MODE
#define SERVO_CHANNEL     LEDC_CHANNEL_0

// ESC PWM
#define ESC_TIMER         LEDC_TIMER_1
#define ESC_MODE          LEDC_LOW_SPEED_MODE
#define ESC_CHANNEL       LEDC_CHANNEL_1

// ============================================================
// Channel Mapping (ELRS default)
// ============================================================

#define CH_ROLL       0
#define CH_PITCH      1
#define CH_THROTTLE   2
#define CH_YAW        3
#define CH_ARM        4
#define CH_FLTMODE    5

// ============================================================
// ARM
// ============================================================

#define ARM_THRESHOLD_US   1700

// ============================================================
// Helper Functions
// ============================================================

// Map RC 1000-2000us -> Servo 500-2500us
static uint32_t map_servo_us(uint16_t rc_us)
{
    if (rc_us < 1000) rc_us = 1000;
    if (rc_us > 2000) rc_us = 2000;

    return 500 + ((rc_us - 1000) * 2000) / 1000;
}

// ============================================================
// Servo Output
// ============================================================

static void servo_write_us(uint32_t pulse_us)
{
    // 50Hz = 20ms period
    // 14-bit resolution = 16384

    uint32_t duty = (pulse_us * 16384) / 20000;

    ledc_set_duty(SERVO_MODE, SERVO_CHANNEL, duty);
    ledc_update_duty(SERVO_MODE, SERVO_CHANNEL);
}

// ============================================================
// ESC Brushed Output
// throttle 1000-2000us -> duty 0-100%
// ============================================================

static void esc_write(uint16_t thr_us)
{
    if (thr_us < 1000) thr_us = 1000;
    if (thr_us > 2000) thr_us = 2000;

    // 10-bit resolution = 0-1023
    uint32_t duty = ((thr_us - 1000) * 1023) / 1000;

    ledc_set_duty(ESC_MODE, ESC_CHANNEL, duty);
    ledc_update_duty(ESC_MODE, ESC_CHANNEL);
}

// ============================================================
// Monitor Task
// ============================================================

static void monitor_task(void *arg)
{
    crsf_rc_data_t    rc;
    crsf_link_stats_t link;
    crsf_battery_t    bat;

    while (1) {

        vTaskDelay(pdMS_TO_TICKS(20));

        bool rc_ok   = crsf_get_rc(&rc);
        bool link_ok = crsf_get_link_stats(&link);
        bool bat_ok  = crsf_get_battery(&bat);

        if (!rc_ok || crsf_failsafe()) {

            ESP_LOGW(TAG, "⚠ FAILSAFE — RC signal lost!");

            // Safe state
            servo_write_us(1500);
            esc_write(1000);

            continue;
        }

        // Convert to microseconds
        uint16_t roll     = crsf_to_us(rc.channels[CH_ROLL]);
        uint16_t pitch    = crsf_to_us(rc.channels[CH_PITCH]);
        uint16_t throttle = crsf_to_us(rc.channels[CH_THROTTLE]);
        uint16_t yaw      = crsf_to_us(rc.channels[CH_YAW]);
        uint16_t arm_us   = crsf_to_us(rc.channels[CH_ARM]);
        uint16_t mode_us  = crsf_to_us(rc.channels[CH_FLTMODE]);

        bool armed = (arm_us > ARM_THRESHOLD_US);

        // ====================================================
        // OUTPUT CONTROL
        // ====================================================

        if (armed) {

            // Servo from roll
            uint32_t servo_us = map_servo_us(roll);
            servo_write_us(servo_us);

            // ESC brushed from throttle
            esc_write(throttle);

        } else {

            // Disarmed state
            servo_write_us(1500);
            esc_write(1000);
        }

        // ====================================================
        // Debug Print
        // ====================================================

        ESP_LOGI(TAG,
                 "ROL:%4d  PIT:%4d  THR:%4d  YAW:%4d  ARM:%s",
                 roll,
                 pitch,
                 throttle,
                 yaw,
                 armed ? "ON " : "OFF");

        // Float values
        float roll_f  = crsf_to_float(rc.channels[CH_ROLL]);
        float pitch_f = crsf_to_float(rc.channels[CH_PITCH]);
        float yaw_f   = crsf_to_float(rc.channels[CH_YAW]);
        float thr_f   = crsf_to_float(rc.channels[CH_THROTTLE]);

        ESP_LOGD(TAG,
                 "roll:%.2f pitch:%.2f yaw:%.2f thr:%.2f",
                 roll_f,
                 pitch_f,
                 yaw_f,
                 thr_f);

        // Link stats
        if (link_ok) {

            ESP_LOGI(TAG,
                     "LQ:%d%% RSSI1:-%ddBm RSSI2:-%ddBm SNR:%ddB",
                     link.uplink_link_quality,
                     link.uplink_rssi_ant1,
                     link.uplink_rssi_ant2,
                     link.uplink_snr);
        }

        // Battery
        if (bat_ok) {

            ESP_LOGI(TAG,
                     "BAT %.2fV %.2fA %dmAh %d%%",
                     bat.voltage,
                     bat.current,
                     bat.capacity,
                     bat.remaining);
        }

        printf("\n");
    }
}

// ============================================================
// app_main
// ============================================================

void app_main(void)
{
    ESP_LOGI(TAG, "==================================");
    ESP_LOGI(TAG, " ELRS CRSF Reader — ESP32-C3");
    ESP_LOGI(TAG, "==================================");

    ESP_LOGI(TAG,
             "UART%d | RX=GPIO%d TX=GPIO%d",
             CRSF_UART_PORT,
             CRSF_RX_PIN,
             CRSF_TX_PIN);

    // ========================================================
    // CRSF INIT
    // ========================================================

    crsf_init(CRSF_UART_PORT, CRSF_RX_PIN, CRSF_TX_PIN);

    crsf_start_task(10, -1);

    // ========================================================
    // SERVO PWM CONFIG
    // ========================================================

    ledc_timer_config_t servo_timer = {
        .speed_mode       = SERVO_MODE,
        .timer_num        = SERVO_TIMER,
        .duty_resolution  = LEDC_TIMER_14_BIT,
        .freq_hz          = 50,
        .clk_cfg          = LEDC_AUTO_CLK
    };

    ledc_timer_config(&servo_timer);

    ledc_channel_config_t servo_channel = {
        .gpio_num   = SERVO_PIN,
        .speed_mode = SERVO_MODE,
        .channel    = SERVO_CHANNEL,
        .timer_sel  = SERVO_TIMER,
        .duty       = 0,
        .hpoint     = 0
    };

    ledc_channel_config(&servo_channel);

    // ========================================================
    // ESC PWM CONFIG
    // ========================================================

    ledc_timer_config_t esc_timer = {
        .speed_mode       = ESC_MODE,
        .timer_num        = ESC_TIMER,
        .duty_resolution  = LEDC_TIMER_10_BIT,
        .freq_hz          = 50,
        .clk_cfg          = LEDC_AUTO_CLK
    };

    ledc_timer_config(&esc_timer);

    ledc_channel_config_t esc_channel = {
        .gpio_num   = ESC_PWM_PIN,
        .speed_mode = ESC_MODE,
        .channel    = ESC_CHANNEL,
        .timer_sel  = ESC_TIMER,
        .duty       = 0,
        .hpoint     = 0
    };

    ledc_channel_config(&esc_channel);

    // ========================================================
    // Initial Safe State
    // ========================================================

    servo_write_us(1500);
    esc_write(1000);

    // ========================================================
    // Start Task
    // ========================================================

    xTaskCreate(
        monitor_task,
        "monitor",
        4096,
        NULL,
        5,
        NULL
    );

    ESP_LOGI(TAG, "Ready — waiting for ELRS receiver...");
}