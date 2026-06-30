/**
 * @file    power_mgmt_task.c
 * @brief   温度传感器的功耗管理任务
 *
 * 任务 4: Power_Mgmt_Task (优先级: 3 - 中低)
 *
 * 与 MPU6050 的核心区别:
 * MAX31865 没有中断引脚。ULP LP-Core（低功耗协处理器）在深度睡眠期间
 * 负责所有的温度采样。只有当 ULP 检测到温度超出阈值时，才会唤醒 CPU。
 *
 * MAX31865 的睡眠流程:
 * 1. CPU 在 RTC 内存中设置阈值
 * 2. CPU 启动 ULP LP-Core 程序
 * 3. CPU 进入深度睡眠
 * 4. ULP 每隔 ULP_WAKEUP_PERIOD_US（例如 5 秒）唤醒一次
 * 5. ULP 通过软件模拟（Bit-bang）SPI 读取温度
 * 6. ULP 将温度与 RTC 阈值进行比较
 * 7. 如果超出阈值 → ULP 唤醒 CPU → 跳回步骤 1
 * 8. 如果正常 → ULP 继续睡眠 → 跳回步骤 4
 *
 * 功耗节省:
 * - CPU 关闭: ~5uA (深度睡眠)
 * - ULP 采样: 每 5 秒运行约 5ms，功耗约 150uA
 * - 平均功耗: ~5-10uA (相比工作状态下的 ~20mA)
 * - 整体功耗降低约 40-60% (相比始终保持工作状态)
 */

#include "tasks/power_mgmt_task.h"
#include "drivers/adc_battery.h"
#include "drivers/max31865.h"
#include "protocol/gateway_protocol.h"
#include "ulp/ulp_shared.h"
#include "main.h"
#include "esp_sleep.h"

static const char *TAG = "power_mgmt";

static TickType_t g_last_activity = 0;
static TickType_t g_last_bat_check = 0;
static uint32_t g_sleep_count = 0;
static uint32_t g_battery_mv = 0;

static void check_battery(void)
{
    TickType_t now = xTaskGetTickCount();
    if ((now - g_last_bat_check) < pdMS_TO_TICKS(BATTERY_CHECK_INTERVAL_MS)) return;
    g_last_bat_check = now;

    uint32_t mv;
    if (battery_read_voltage(&mv) != ESP_OK) return;

    g_battery_mv = mv;
    uint32_t *rtc = (uint32_t *)RTC_MEM_BASE;
    rtc[RTC_OFFSET_BATTERY_MV / 4] = mv;

    ESP_LOGI(TAG, "Battery: %dmV (%d%%)", mv, battery_get_percentage(mv));

    if (mv < BATTERY_CRIT_THRESHOLD_MV) {
        temp_alarm_data_t alarm = {
            .alarm_type = ALARM_TYPE_LOW_BATTERY,
            .current_temp = 0,
            .threshold_temp = BATTERY_CRIT_THRESHOLD_MV,
            .delta = (float)(BATTERY_CRIT_THRESHOLD_MV - mv),
            .timestamp_ms = xTaskGetTickCount() * portTICK_PERIOD_MS,
        };
        gateway_protocol_send_alarm(&alarm);
        rtc[RTC_OFFSET_ULP_FLAGS / 4] |= ULP_FLAG_BATTERY_LOW;
        xEventGroupSetBits(g_event_group, EVENT_LOW_BATTERY);
    }
}

static bool should_enter_deep_sleep(void)
{
    if ((xTaskGetTickCount() - g_last_activity) < pdMS_TO_TICKS(DEEP_SLEEP_TIMEOUT_MS)) {
        return false;
    }
    if (g_battery_mv < BATTERY_CRIT_THRESHOLD_MV && g_battery_mv > 0) {
        return false;
    }
    EventBits_t ev = xEventGroupGetBits(g_event_group);
    if (ev & EVENT_CMD_RECEIVED) {
        xEventGroupClearBits(g_event_group, EVENT_CMD_RECEIVED);
        return false;
    }
    return true;
}

/**
 * @brief 进入深度睡眠并启动 ULP LP-Core 温度监测
 *
 * 这是该温度传感器核心的低功耗机制。
 * 与使用中断（INT）引脚的 MPU6050 不同，MAX31865 完全依赖
 * ULP 在睡眠期间进行定期的温度采样。
 */
static void enter_deep_sleep(void)
{
    ESP_LOGI(TAG, "======= ENTERING DEEP SLEEP #%d (ULP mode) =======",
             (int)(++g_sleep_count));

    uint32_t *rtc = (uint32_t *)RTC_MEM_BASE;

    /* 将状态保存到 RTC 内存中 */
    rtc[RTC_OFFSET_BATTERY_MV / 4] = g_battery_mv;
    rtc[RTC_OFFSET_SENSOR_ID / 4] = DEVICE_TYPE;
    rtc[RTC_OFFSET_ULP_FLAGS / 4] &= ~ULP_FLAG_CPU_WAKE_REQ;

    /* 设置 ULP 唤醒周期（ULP 采样温度的频率） */
    rtc[RTC_OFFSET_ULP_PERIOD / 4] = ULP_WAKEUP_PERIOD_US;

    /* 以定点格式存储阈值，供 ULP 进行比较
     * ULP 使用缩放整数（x100）：阈值 * 100 */

    /* Release SPI bus before sleep for clean re-init on wake */
    extern spi_device_handle_t g_spi_handle;
    if (g_spi_handle != NULL) {
        spi_bus_remove_device(g_spi_handle);
        spi_bus_free(SPI_MAX31865_HOST);
        g_spi_handle = NULL;
    }
    int32_t th_high = (int32_t)(gateway_get_temp_high_threshold() * 100.0f);
    int32_t th_low = (int32_t)(gateway_get_temp_low_threshold() * 100.0f);
    /* 以原始 32 位格式存储；ULP 将其解析为整数 */
    rtc[RTC_OFFSET_TEMP_HIGH_TH / 4] = (uint32_t)th_high;
    rtc[RTC_OFFSET_TEMP_LOW_TH / 4] = (uint32_t)th_low;

    /* 在睡眠期间禁用 MAX31865 的 V_BIAS 以节省功耗
     * ULP 会在每次读取前重新使能它 */
    max31865_write_reg(MAX31865_REG_CONFIG, 0x00);

    /* 配置唤醒源 */
    esp_sleep_enable_ulp_wakeup();                  /* 主唤醒源：ULP */
    esp_sleep_enable_timer_wakeup(30ULL * 60 * 1000 * 1000);   /* 备用唤醒源：30分钟定时器 */

    /* 在睡眠前禁用外设 */
    lora_uart_exit_config_mode();
    gpio_set_level(STATUS_LED_GPIO, 0);

    /* 启动用于温度监测的 ULP 程序 */
    esp_err_t ret = ulp_lp_core_run();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start ULP program: %d", ret);
        return;
    }

    g_system_state = SYS_STATE_DEEP_SLEEP;

    vTaskDelay(pdMS_TO_TICKS(100));

    ESP_LOGI(TAG, "Sleeping... ULP will sample every %ds",
             ULP_WAKEUP_PERIOD_US / 1000000);
    ESP_LOGI(TAG, "Wake on: ULP(temp threshold) + Timer(30min)");

    /* ====== 进入深度睡眠 ====== */
    esp_deep_sleep_start();


}

static void update_activity(void)
{
    g_last_activity = xTaskGetTickCount();
}

static void power_mgmt_task(void *arg)
{
    ESP_LOGI(TAG, "Power Management Task started");

    /* 在 RTC 中配置 ULP 唤醒周期 */
    uint32_t *rtc = (uint32_t *)RTC_MEM_BASE;
    rtc[RTC_OFFSET_ULP_PERIOD / 4] = ULP_WAKEUP_PERIOD_US;

    check_battery();
    update_activity();

    while (1) {
        check_battery();

        EventBits_t ev = xEventGroupGetBits(g_event_group);

        if (ev & EVENT_ALARM_ACTIVE) {
            update_activity();
            xEventGroupClearBits(g_event_group, EVENT_ALARM_ACTIVE);
        }

        if (ev & EVENT_SENSOR_READY) {
            update_activity();
            xEventGroupClearBits(g_event_group, EVENT_SENSOR_READY);
        }

        if (ev & EVENT_DEEP_SLEEP_REQ) {
            xEventGroupClearBits(g_event_group, EVENT_DEEP_SLEEP_REQ);
            ESP_LOGI(TAG, "Sleep requested, checking conditions...");
            vTaskDelay(pdMS_TO_TICKS(2000));

            if (should_enter_deep_sleep()) {
                enter_deep_sleep();
            }
        }

        if (should_enter_deep_sleep()) {
            ESP_LOGI(TAG, "Inactive for %ds → deep sleep",
                     DEEP_SLEEP_TIMEOUT_MS / 1000);
            enter_deep_sleep();
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

BaseType_t power_mgmt_task_create(void)
{
    return xTaskCreate(power_mgmt_task, POWER_MGMT_TASK_NAME,
                       POWER_MGMT_TASK_STACK, NULL, POWER_MGMT_TASK_PRIO, NULL);
}
