/**
 * @file    sensor_transient_task.c
 * @brief   Temperature Transient Detection Task Implementation
 *
 * Task 2: sensor_transient_Task (Priority: 8 - High)
 *
 * Distinguishes real temperature threshold violations from
 * sensor drift/noise.
 *
 * Temperature-specific considerations:
 *   - Thermal systems have inherent inertia → large sudden changes
 *     are almost always real faults or events, not drift
 *   - Slow drift can indicate sensor aging, not process change
 *   - Rate-of-change threshold catches rapid thermal events
 */

#include "tasks/sensor_transient_task.h"
#include "protocol/gateway_protocol.h"
#include "main.h"
#include <math.h>

static const char *TAG = "sensor_transient";

static TickType_t g_last_alarm_tick = 0;

static bool alarm_cooldown_elapsed(void)
{
    return (xTaskGetTickCount() - g_last_alarm_tick) > pdMS_TO_TICKS(ALARM_COOLDOWN_MS);
}

/* Temperature drift: very slow change < 0.1°C/sample at 10Hz = <1°C/s */
#define TEMP_DRIFT_MAX_RATE     0.1f    /* °C/sample considered drift */

static bool is_genuine_temp_event(const temp_sensor_data_t *data,
                                   float threshold, bool is_high)
{
    /* Temperature has inertia - rapid change is ALWAYS real */
    float abs_rate = fabsf(data->temperature_rate);

    /* Rate exceeds rate threshold → definitely real */
    if (abs_rate > gateway_get_temp_rate_threshold()) {
        ESP_LOGD(TAG, "Rapid temp change: %.2f°C/s → REAL", data->temperature_rate);
        return true;
    }

    /* Very slow change → might be drift
     * But temperature drifts are usually small (<0.5°C total) */
    float delta = is_high ?
        (data->temperature_c - threshold) :
        (threshold - data->temperature_c);

    if (delta < TEMP_CHANGE_DELTA_MIN) {
        /* Within noise band, don't alarm */
        ESP_LOGD(TAG, "Delta too small: %.2f°C < %.2f°C min", delta, TEMP_CHANGE_DELTA_MIN);
        return false;
    }

    /* Check if temperature is in valid operating range */
    if (data->temperature_c < -200.0f || data->temperature_c > 850.0f) {
        ESP_LOGW(TAG, "Temperature out of PT100 range: %.2f°C", data->temperature_c);
        return false;
    }

    /* Default: report real alarms for clear threshold crossings */
    return true;
}

static void sensor_transient_task(void *arg)
{
    ESP_LOGI(TAG, "Temperature Transient Detection Task started");

    temp_sensor_data_t data;

    while (1) {
        if (xQueueReceive(g_sensor_data_queue, &data, pdMS_TO_TICKS(200)) != pdTRUE) {
            continue;
        }

        /* Check for sensor faults first */
        if (data.fault_status != 0) {
            ESP_LOGW(TAG, "Sensor fault detected: 0x%02X", data.fault_status);

            if (alarm_cooldown_elapsed()) {
                temp_alarm_data_t alarm = {
                    .alarm_type = ALARM_TYPE_SENSOR_FAULT,
                    .current_temp = data.temperature_c,
                    .threshold_temp = 0,
                    .delta = 0,
                    .rate = 0,
                    .timestamp_ms = data.timestamp_ms,
                };

                gateway_protocol_send_alarm(&alarm);
                xEventGroupSetBits(g_event_group, EVENT_ALARM_ACTIVE);
                g_last_alarm_tick = xTaskGetTickCount();
            }

            /* Fault → request sleep to save power while sensor is bad */
            xEventGroupSetBits(g_event_group, EVENT_DEEP_SLEEP_REQ);
            continue;
        }

        float high_th = gateway_get_temp_high_threshold();
        float low_th = gateway_get_temp_low_threshold();

        /* Check high temperature threshold */
        if (data.temperature_c > high_th) {
            ESP_LOGI(TAG, "HIGH TEMP: %.2f°C > %.2f°C", data.temperature_c, high_th);

            if (is_genuine_temp_event(&data, high_th, true)) {
                xEventGroupSetBits(g_event_group, EVENT_TEMP_HIGH);

                if (alarm_cooldown_elapsed()) {
                    temp_alarm_data_t alarm = {
                        .alarm_type = ALARM_TYPE_TEMP_HIGH,
                        .current_temp = data.temperature_c,
                        .threshold_temp = high_th,
                        .delta = data.temperature_c - high_th,
                        .rate = data.temperature_rate,
                        .timestamp_ms = data.timestamp_ms,
                    };

                    esp_err_t ret = gateway_protocol_send_alarm(&alarm);
                    if (ret == ESP_OK) {
                        ESP_LOGW(TAG, "!!! HIGH TEMP ALARM SENT: %.2f°C !!!",
                                 data.temperature_c);
                        g_last_alarm_tick = xTaskGetTickCount();
                        xEventGroupSetBits(g_event_group, EVENT_ALARM_ACTIVE);

                        gpio_set_level(STATUS_LED_GPIO, 1);
                        vTaskDelay(pdMS_TO_TICKS(200));
                        gpio_set_level(STATUS_LED_GPIO, 0);
                    }
                }
            } else {
                /* Drift - request sleep */
                xEventGroupSetBits(g_event_group, EVENT_DEEP_SLEEP_REQ);
            }
        }
        /* Check low temperature threshold */
        else if (data.temperature_c < low_th) {
            ESP_LOGI(TAG, "LOW TEMP: %.2f°C < %.2f°C", data.temperature_c, low_th);

            if (is_genuine_temp_event(&data, low_th, false)) {
                xEventGroupSetBits(g_event_group, EVENT_TEMP_LOW);

                if (alarm_cooldown_elapsed()) {
                    temp_alarm_data_t alarm = {
                        .alarm_type = ALARM_TYPE_TEMP_LOW,
                        .current_temp = data.temperature_c,
                        .threshold_temp = low_th,
                        .delta = low_th - data.temperature_c,
                        .rate = data.temperature_rate,
                        .timestamp_ms = data.timestamp_ms,
                    };

                    gateway_protocol_send_alarm(&alarm);
                    g_last_alarm_tick = xTaskGetTickCount();
                    xEventGroupSetBits(g_event_group, EVENT_ALARM_ACTIVE);
                }
            } else {
                xEventGroupSetBits(g_event_group, EVENT_DEEP_SLEEP_REQ);
            }
        }
        /* Rate of change check */
        else if (fabsf(data.temperature_rate) > gateway_get_temp_rate_threshold()) {
            ESP_LOGI(TAG, "TEMP RATE: %.2f°C/s > %.2f°C/s",
                     data.temperature_rate, gateway_get_temp_rate_threshold());

            if (alarm_cooldown_elapsed()) {
                temp_alarm_data_t alarm = {
                    .alarm_type = ALARM_TYPE_TEMP_RATE,
                    .current_temp = data.temperature_c,
                    .threshold_temp = gateway_get_temp_rate_threshold(),
                    .delta = fabsf(data.temperature_rate),
                    .rate = data.temperature_rate,
                    .timestamp_ms = data.timestamp_ms,
                };

                gateway_protocol_send_alarm(&alarm);
                g_last_alarm_tick = xTaskGetTickCount();
                xEventGroupSetBits(g_event_group, EVENT_ALARM_ACTIVE);
            }
        }
        /* Normal - no threshold exceeded */
        else {
            /* Periodic data logging (~every 60s) */
            static uint32_t cnt = 0;
            if (++cnt % (TEMP_SAMPLE_RATE_HZ * 60) == 0) {
                ESP_LOGD(TAG, "Normal: %.2f°C, Rate=%.3f°C/s",
                         data.temperature_c, data.temperature_rate);
            }
        }
    }
}

BaseType_t sensor_transient_task_create(void)
{
    return xTaskCreate(sensor_transient_task, SENSOR_TRANSIENT_TASK_NAME,
                       SENSOR_TRANSIENT_TASK_STACK, NULL,
                       SENSOR_TRANSIENT_TASK_PRIO, NULL);
}
