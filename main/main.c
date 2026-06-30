/**
 * @file    main.c
 * @brief   MAX31865 Temperature Sensor Node - Main Entry Point
 *
 * ESP32-C6 + FreeRTOS with ULP LP-Core co-processor.
 *
 * Key Architecture Difference from MPU6050:
 *   MAX31865 has NO interrupt pin. ULP LP-Core handles ALL temperature
 *   sampling during deep sleep using SPI bit-banging.
 *
 *   During deep sleep:
 *     1. ULP LP-Core wakes every ULP_WAKEUP_PERIOD_US
 *     2. ULP bit-bangs SPI to read MAX31865 temperature
 *     3. ULP compares against RTC-stored thresholds
 *     4. If threshold exceeded → ULP wakes main CPU
 *     5. If OK → ULP goes back to sleep
 *
 *   4 Tasks:
 *     1. Sensor_Acq_Task (prio 5)  - Read MAX31865 via SPI, filter, queue
 *     2. sensor_transient_Task (prio 8) - Threshold check, alarm dispatch
 *     3. command_task (prio 7) - Parse gateway commands
 *     4. Power_Mgmt_Task (prio 3) - Battery, sleep control, ULP config
 */

#include "main.h"
#include "tasks/sensor_acq_task.h"
#include "tasks/sensor_transient_task.h"
#include "tasks/command_task.h"
#include "tasks/power_mgmt_task.h"
#include "drivers/max31865.h"
#include "drivers/lora_uart.h"
#include "drivers/adc_battery.h"
#include "protocol/gateway_protocol.h"
#include "ulp/ulp_shared.h"

static const char *TAG = "main";

/* ================================================================
 *  Global Variables
 * ================================================================ */
EventGroupHandle_t g_event_group = NULL;
QueueHandle_t g_sensor_data_queue = NULL;
QueueHandle_t g_command_queue = NULL;
QueueHandle_t g_alarm_queue = NULL;
SemaphoreHandle_t g_spi_mutex = NULL;
TaskHandle_t g_sensor_task_handle = NULL;

system_state_t g_system_state = SYS_STATE_INIT;
wake_reason_t g_wake_reason = WAKE_REASON_POWER_ON;

/* ================================================================
 *  Initialization
 * ================================================================ */

void app_init_nvs(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS erased, reinitializing...");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    ESP_LOGI(TAG, "NVS initialized");
}

wake_reason_t app_get_wake_reason(void)
{
    esp_sleep_wake_cause_t cause = esp_sleep_get_wakeup_cause();

    switch (cause) {
        case ESP_SLEEP_WAKEUP_ULP:
            ESP_LOGI(TAG, "Wake-up by ULP LP-Core (temperature threshold)");
            return WAKE_REASON_ULP_TEMP;

        case ESP_SLEEP_WAKEUP_TIMER:
            ESP_LOGI(TAG, "Wake-up by timer (periodic check)");
            return WAKE_REASON_TIMER;

        case ESP_SLEEP_WAKEUP_UNDEFINED:
        default:
            ESP_LOGI(TAG, "Cold boot / power-on reset");
            return WAKE_REASON_POWER_ON;
    }
}

static void app_init_rtos_objects(void)
{
    g_event_group = xEventGroupCreate();
    configASSERT(g_event_group != NULL);

    g_sensor_data_queue = xQueueCreate(SENSOR_DATA_QUEUE_LEN,
                                        sizeof(temp_sensor_data_t));
    configASSERT(g_sensor_data_queue != NULL);

    g_command_queue = xQueueCreate(COMMAND_QUEUE_LEN, sizeof(gateway_cmd_t));
    configASSERT(g_command_queue != NULL);

    g_alarm_queue = xQueueCreate(ALARM_QUEUE_LEN, sizeof(temp_alarm_data_t));
    configASSERT(g_alarm_queue != NULL);

    g_spi_mutex = xSemaphoreCreateMutex();
    configASSERT(g_spi_mutex != NULL);

    ESP_LOGI(TAG, "RTOS objects created");
}

static void app_init_gpio(void)
{
    gpio_config_t led_conf = {
        .pin_bit_mask = (1ULL << STATUS_LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&led_conf);
    gpio_set_level(STATUS_LED_GPIO, 0);

    ESP_LOGI(TAG, "GPIOs initialized");
}

static void app_configure_sleep_wakeup(void)
{
    /* Primary wake-up: ULP LP-Core (temperature threshold exceeded) */
    esp_sleep_enable_ulp_wakeup();

    /* Fallback: timer wake-up (30 minutes for periodic health check) */
    esp_sleep_enable_timer_wakeup(30ULL * 60 * 1000 * 1000);

    ESP_LOGI(TAG, "Sleep wake-up: ULP + Timer(30min)");
}

static void app_load_ulp_program(void)
{
    extern const uint8_t ulp_main_bin_start[] asm("_binary_ulp_main_bin_start");
    extern const uint8_t ulp_main_bin_end[] asm("_binary_ulp_main_bin_end");

    esp_err_t ret = ulp_lp_core_load_binary(ulp_main_bin_start,
        (ulp_main_bin_end - ulp_main_bin_start));
    ESP_ERROR_CHECK(ret);
    ESP_LOGI(TAG, "ULP program loaded (%d bytes)",
             (int)(ulp_main_bin_end - ulp_main_bin_start));
}

static void app_init_hardware(void)
{
    /* Initialize SPI for MAX31865 */
    ESP_ERROR_CHECK(max31865_spi_init());

    /* Initialize MAX31865 sensor */
    ESP_ERROR_CHECK(max31865_init());

    /* Initialize LoRa UART with DMA+IDLE */
    ESP_ERROR_CHECK(lora_uart_init());

    /* Initialize battery ADC */
    ESP_ERROR_CHECK(battery_adc_init());

    ESP_LOGI(TAG, "Hardware initialized");
}

/* ================================================================
 *  Main Entry
 * ================================================================ */
void app_main(void)
{
    ESP_LOGI(TAG, "============================================");
    ESP_LOGI(TAG, " MAX31865 Temp Sensor Node v1.0");
    ESP_LOGI(TAG, " ESP32-C6 + FreeRTOS + ULP LP-Core");
    ESP_LOGI(TAG, " RTD: PT100, Device: 0x%02X%02X",
             DEVICE_ADDR_H, DEVICE_ADDR_L);
    ESP_LOGI(TAG, "============================================");

    g_wake_reason = app_get_wake_reason();

    app_init_nvs();
    app_init_rtos_objects();
    app_init_gpio();
    app_configure_sleep_wakeup();

    /* Load ULP LP-Core program for temperature sampling during sleep */
    app_load_ulp_program();

    app_init_hardware();

    /* Initialize gateway protocol */
    gateway_protocol_init();

    /* Restore thresholds from NVS */
    gateway_protocol_load_thresholds();

    /* If woken by ULP, read the temperature that triggered wake-up */
    if (g_wake_reason == WAKE_REASON_ULP_TEMP) {
        uint32_t *rtc_mem = (uint32_t *)RTC_MEM_BASE;
        uint32_t alarm_flags = rtc_mem[RTC_OFFSET_ALARM_FLAG / 4];

        ESP_LOGI(TAG, "Woken by ULP! Alarm flags: 0x%08X", (unsigned int)alarm_flags);
        xEventGroupSetBits(g_event_group, EVENT_WOKEN_BY_ULP);
    }

    g_system_state = SYS_STATE_ACTIVE;

    /* Create FreeRTOS tasks */
    BaseType_t ret;
    ret = sensor_acq_task_create();
    ESP_ERROR_CHECK(ret == pdPASS ? ESP_OK : ESP_FAIL);
    ret = sensor_transient_task_create();
    ESP_ERROR_CHECK(ret == pdPASS ? ESP_OK : ESP_FAIL);
    ret = command_task_create();
    ESP_ERROR_CHECK(ret == pdPASS ? ESP_OK : ESP_FAIL);
    ret = power_mgmt_task_create();
    ESP_ERROR_CHECK(ret == pdPASS ? ESP_OK : ESP_FAIL);

    ESP_LOGI(TAG, "All tasks created. System running.");

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}
