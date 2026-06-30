/**
 * @file    sensor_acq_task.c
 * @brief   Temperature Sensor Acquisition Task Implementation
 *
 * Task 1: Sensor_Acq_Task (Priority: 5 - Medium)
 *
 * Reads MAX31865 RTD temperature via SPI.
 * When woken from deep sleep by ULP, reads the temperature
 * that triggered the wake-up from RTC slow memory.
 */

#include "tasks/sensor_acq_task.h"
#include "drivers/max31865.h"
#include "ulp/ulp_shared.h"
#include "main.h"
#include <math.h>

static const char *TAG = "sensor_acq";

/* Moving average filter for temperature noise reduction */
#define FILTER_WINDOW_SIZE  8

typedef struct {
    float buffer[FILTER_WINDOW_SIZE];
    uint8_t idx;
    uint8_t count;
    bool filled;
    float last_valid;
} temp_filter_t;

static void filter_init(temp_filter_t *f)
{
    memset(f, 0, sizeof(temp_filter_t));
}

static float filter_update(temp_filter_t *f, float new_val)
{
    /* Reject obviously invalid readings */
    if (isnan(new_val) || isinf(new_val)) return f->last_valid;
    if (new_val < -200.0f || new_val > 850.0f) return f->last_valid;

    f->buffer[f->idx] = new_val;
    f->idx = (f->idx + 1) % FILTER_WINDOW_SIZE;
    if (f->count < FILTER_WINDOW_SIZE) f->count++;
    if (f->count == FILTER_WINDOW_SIZE) f->filled = true;

    if (!f->filled) {
        f->last_valid = new_val;
        return new_val;
    }

    /* Weighted moving average: more weight to recent samples */
    float sum = 0, weight_sum = 0;
    for (int i = 0; i < FILTER_WINDOW_SIZE; i++) {
        int pos = (f->idx - 1 - i + FILTER_WINDOW_SIZE) % FILTER_WINDOW_SIZE;
        float weight = (float)(FILTER_WINDOW_SIZE - i);
        sum += f->buffer[pos] * weight;
        weight_sum += weight;
    }

    f->last_valid = sum / weight_sum;
    return f->last_valid;
}

/* Rate of change tracking */
typedef struct {
    float prev_temp;
    uint32_t prev_time_ms;
    bool valid;
} rate_tracker_t;

static float rate_calculate(rate_tracker_t *r, float current_temp, uint32_t now_ms)
{
    float rate = 0.0f;
    if (r->valid) {
        float dt_sec = (float)(now_ms - r->prev_time_ms) / 1000.0f;
        if (dt_sec > 0.01f) {
            rate = (current_temp - r->prev_temp) / dt_sec;
        }
    }
    r->prev_temp = current_temp;
    r->prev_time_ms = now_ms;
    r->valid = true;
    return rate;
}

static void sensor_acq_task(void *arg)
{
    ESP_LOGI(TAG, "Temperature Sensor Acquisition Task started");

    temp_filter_t filt;
    rate_tracker_t rate_tracker = {0};
    filter_init(&filt);

    /* If woken by ULP, read the temperature that triggered wake-up */
    if (g_wake_reason == WAKE_REASON_ULP_TEMP) {
        uint32_t *rtc_mem = (uint32_t *)RTC_MEM_BASE;
        uint32_t alarm_flags = rtc_mem[RTC_OFFSET_ALARM_FLAG / 4];

        ESP_LOGI(TAG, "ULP wake-up: alarm_flags=0x%04X", (unsigned int)alarm_flags);

        if (alarm_flags & (ULP_FLAG_TEMP_HIGH | ULP_FLAG_TEMP_LOW)) {
            /* Read the temperature stored by ULP
             * ULP stores temp as scaled int (x100) */
            int32_t temp_scaled = (int32_t)rtc_mem[RTC_OFFSET_LAST_TEMP / 4];
            float ulp_temp = (float)temp_scaled / 100.0f;

            ESP_LOGI(TAG, "ULP reported temperature: %.2f°C", ulp_temp);
        }
    }

    /* Active mode: continuous temperature reading */
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1000 / TEMP_SAMPLE_RATE_HZ);

    while (1) {
        float temp_c;
        esp_err_t ret = max31865_read_temperature(&temp_c);

        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Temperature read failed: %d", ret);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        /* Apply moving average filter */
        float filt_temp = filter_update(&filt, temp_c);

        /* Calculate rate of change */
        uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
        float rate = rate_calculate(&rate_tracker, filt_temp, now_ms);

        /* Read fault status */
        uint8_t fault;
        uint16_t rtd_raw;
        max31865_read_raw(&rtd_raw, &fault);

        /* Build sensor data */
        temp_sensor_data_t data = {
            .temperature_c = filt_temp,
            .temperature_rate = rate,
            .resistance = (uint16_t)((float)rtd_raw * RTD_REF_RESISTOR / 32768.0f * 100),
            .fault_status = fault,
            .timestamp_ms = now_ms,
            .sensor_id = DEVICE_TYPE,
        };

        /* Queue data for transient detection task */
        if (xQueueSend(g_sensor_data_queue, &data, 0) != pdTRUE) {
            temp_sensor_data_t dummy;
            xQueueReceive(g_sensor_data_queue, &dummy, 0);
            xQueueSend(g_sensor_data_queue, &data, 0);
        }

        xEventGroupSetBits(g_event_group, EVENT_SENSOR_READY);

        /* Check for sensor faults */
        if (fault != 0) {
            ESP_LOGW(TAG, "Sensor fault: 0x%02X", fault);
            xEventGroupSetBits(g_event_group, EVENT_DEEP_SLEEP_REQ);
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

BaseType_t sensor_acq_task_create(void)
{
    BaseType_t ret;
    TaskHandle_t handle;
    ret = xTaskCreate(sensor_acq_task, SENSOR_ACQ_TASK_NAME,
                      SENSOR_ACQ_TASK_STACK, NULL, SENSOR_ACQ_TASK_PRIO, &handle);
    if (ret == pdPASS) {
        g_sensor_task_handle = handle;
        ESP_LOGI(TAG, "Task created: prio=%d", SENSOR_ACQ_TASK_PRIO);
    }
    return ret;
}

void sensor_acq_task_notify_wakeup(void)
{
    if (g_sensor_task_handle != NULL) {
        xTaskNotifyGive(g_sensor_task_handle);
    }
}
