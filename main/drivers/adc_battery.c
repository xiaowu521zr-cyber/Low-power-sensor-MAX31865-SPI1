/**
 * @file    adc_battery.c
 * @brief   Battery ADC Driver Implementation
 */
#include "drivers/adc_battery.h"

static const char *TAG = "adc_battery";
static adc_oneshot_unit_handle_t g_adc_handle = NULL;

esp_err_t battery_adc_init(void)
{
    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = BATTERY_ADC_UNIT,
        .clk_src = ADC_DIGI_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_cfg, &g_adc_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = BATTERY_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(g_adc_handle,
                                                BATTERY_ADC_CHANNEL, &chan_cfg));
    ESP_LOGI(TAG, "Battery ADC: Unit=%d, Ch=%d", BATTERY_ADC_UNIT, BATTERY_ADC_CHANNEL);
    return ESP_OK;
}

esp_err_t battery_read_voltage(uint32_t *voltage_mv)
{
    int sum = 0;
    for (int i = 0; i < 8; i++) {
        int raw;
        esp_err_t ret = adc_oneshot_read(g_adc_handle, BATTERY_ADC_CHANNEL, &raw);
        if (ret != ESP_OK) return ret;
        sum += raw;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    int adc_raw = sum / 8;
    const float divider_ratio = 2.0f;
    uint32_t adc_mv = (uint32_t)((float)adc_raw * 3900.0f / 4095.0f);
    *voltage_mv = (uint32_t)((float)adc_mv * divider_ratio);
    return ESP_OK;
}

uint8_t battery_get_percentage(uint32_t voltage_mv)
{
    if (voltage_mv >= 4200) return 100;
    if (voltage_mv <= 3300) return 0;
    return (uint8_t)((voltage_mv - 3300) * 100 / 900);
}
