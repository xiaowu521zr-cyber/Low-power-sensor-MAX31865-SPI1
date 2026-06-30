/**
 * @file    gateway_protocol.c
 * @brief   Gateway Protocol Implementation for Temperature Sensor
 */
#include "protocol/gateway_protocol.h"
#include "drivers/lora_uart.h"
#include "drivers/adc_battery.h"
#include "ulp/ulp_shared.h"
#include <string.h>
#include <math.h>

static const char *TAG = "gw_proto";

static uint8_t g_seq_num = 0;
static float g_temp_high_th = DEFAULT_TEMP_HIGH_THRESHOLD;
static float g_temp_low_th = DEFAULT_TEMP_LOW_THRESHOLD;
static float g_temp_rate_th = DEFAULT_TEMP_RATE_THRESHOLD;
static uint32_t g_sample_count = 0;
static uint32_t g_alarm_count = 0;

void gateway_protocol_init(void)
{
    uint32_t *rtc_mem = (uint32_t *)RTC_MEM_BASE;
    uint32_t high_bits, low_bits, rate_bits;
    memcpy(&high_bits, &g_temp_high_th, 4);
    memcpy(&low_bits, &g_temp_low_th, 4);
    memcpy(&rate_bits, &g_temp_rate_th, 4);

    rtc_mem[RTC_OFFSET_TEMP_HIGH_TH / 4] = high_bits;
    rtc_mem[RTC_OFFSET_TEMP_LOW_TH / 4] = low_bits;
    rtc_mem[RTC_OFFSET_TEMP_RATE_TH / 4] = rate_bits;
    rtc_mem[RTC_OFFSET_ULP_FLAGS / 4] = ULP_FLAG_FIRST_BOOT;
    rtc_mem[RTC_OFFSET_WAKE_COUNT / 4] = 0;
    rtc_mem[RTC_OFFSET_SENSOR_ID / 4] = DEVICE_TYPE;
    rtc_mem[RTC_OFFSET_ULP_PERIOD / 4] = ULP_WAKEUP_PERIOD_US;

    ESP_LOGI(TAG, "Protocol initialized, thresholds in RTC");
}

void gateway_protocol_load_thresholds(void)
{
    nvs_handle_t nvs;
    if (nvs_open("thresholds", NVS_READONLY, &nvs) == ESP_OK) {
        float val;
        size_t sz = sizeof(float);
        nvs_get_blob(nvs, "temp_high", &val, &sz);
        if (val > 0 && val < 1000) g_temp_high_th = val;
        nvs_get_blob(nvs, "temp_low", &val, &sz);
        if (val > -100) g_temp_low_th = val;
        nvs_get_blob(nvs, "temp_rate", &val, &sz);
        if (val > 0) g_temp_rate_th = val;
        nvs_close(nvs);
        ESP_LOGI(TAG, "Thresholds loaded: H=%.1f L=%.1f Rate=%.1f",
                 g_temp_high_th, g_temp_low_th, g_temp_rate_th);
    }
}

esp_err_t gateway_protocol_save_thresholds(void)
{
    nvs_handle_t nvs;
    if (nvs_open("thresholds", NVS_READWRITE, &nvs) != ESP_OK) return ESP_FAIL;

    nvs_set_blob(nvs, "temp_high", &g_temp_high_th, sizeof(float));
    nvs_set_blob(nvs, "temp_low", &g_temp_low_th, sizeof(float));
    nvs_set_blob(nvs, "temp_rate", &g_temp_rate_th, sizeof(float));
    nvs_commit(nvs);
    nvs_close(nvs);

    uint32_t *rtc_mem = (uint32_t *)RTC_MEM_BASE;
    memcpy(&rtc_mem[RTC_OFFSET_TEMP_HIGH_TH / 4], &g_temp_high_th, 4);
    memcpy(&rtc_mem[RTC_OFFSET_TEMP_LOW_TH / 4], &g_temp_low_th, 4);
    memcpy(&rtc_mem[RTC_OFFSET_TEMP_RATE_TH / 4], &g_temp_rate_th, 4);
    rtc_mem[RTC_OFFSET_ULP_FLAGS / 4] |= ULP_FLAG_THRESHOLD_UPDATED;

    ESP_LOGI(TAG, "Thresholds saved to NVS + RTC");
    return ESP_OK;
}

static esp_err_t send_frame(uint8_t frame_type, const uint8_t *payload,
                            uint16_t payload_len)
{
    uint8_t packet[256];
    uint16_t offset = 0;

    proto_header_t hdr = {
        .sync = PROTOCOL_SYNC_WORD,
        .frame_type = frame_type,
        .src_addr_h = DEVICE_ADDR_H,
        .src_addr_l = DEVICE_ADDR_L,
        .dst_addr_h = GATEWAY_ADDR_H,
        .dst_addr_l = GATEWAY_ADDR_L,
        .seq_num = g_seq_num++,
        .payload_len = (uint8_t)payload_len,
    };

    memcpy(&packet[offset], &hdr, sizeof(hdr));
    offset += sizeof(hdr);
    memcpy(&packet[offset], payload, payload_len);
    offset += payload_len;

    return lora_send_directed(
        ((uint16_t)GATEWAY_ADDR_H << 8) | GATEWAY_ADDR_L,
        LORA_CHANNEL, packet, offset);
}

esp_err_t gateway_protocol_send_data(const temp_sensor_data_t *data)
{
    proto_data_payload_t p = {
        .temperature_c = data->temperature_c,
        .temperature_rate = data->temperature_rate,
        .resistance = data->resistance,
        .fault_status = data->fault_status,
        .timestamp = data->timestamp_ms,
    };
    g_sample_count++;
    return send_frame(FRAME_TYPE_DATA, (uint8_t *)&p, sizeof(p));
}

esp_err_t gateway_protocol_send_alarm(const temp_alarm_data_t *alarm)
{
    uint32_t bat_mv = 0;
    battery_read_voltage(&bat_mv);

    proto_alarm_payload_t p = {
        .alarm_type = alarm->alarm_type,
        .current_temp = alarm->current_temp,
        .threshold_temp = alarm->threshold_temp,
        .delta = alarm->delta,
        .rate = alarm->rate,
        .timestamp = alarm->timestamp_ms,
        .battery_mv = bat_mv,
    };
    g_alarm_count++;

    ESP_LOGW(TAG, "!!! TEMP ALARM type=%d: %.2f°C (thr=%.2f, delta=%.2f)",
             alarm->alarm_type, alarm->current_temp,
             alarm->threshold_temp, alarm->delta);

    return send_frame(FRAME_TYPE_ALARM, (uint8_t *)&p, sizeof(p));
}

esp_err_t gateway_protocol_send_status(void)
{
    uint32_t bat_mv = 0;
    battery_read_voltage(&bat_mv);
    uint32_t *rtc_mem = (uint32_t *)RTC_MEM_BASE;

    proto_status_payload_t p = {
        .device_type = DEVICE_TYPE,
        .firmware_ver = FIRMWARE_VERSION,
        .uptime_ms = xTaskGetTickCount() * portTICK_PERIOD_MS,
        .battery_mv = bat_mv,
        .sensor_status = 0x01,
        .sample_count = g_sample_count,
        .alarm_count = g_alarm_count,
        .ulp_wake_count = (uint8_t)(rtc_mem[RTC_OFFSET_WAKE_COUNT / 4] & 0xFF),
    };
    return send_frame(FRAME_TYPE_STATUS, (uint8_t *)&p, sizeof(p));
}

esp_err_t gateway_protocol_send_cmd_response(gateway_cmd_t *cmd, uint8_t result)
{
    uint8_t buf[64];
    buf[0] = cmd->cmd_type;
    buf[1] = result;
    memcpy(&buf[2], cmd->params, cmd->param_len);
    return send_frame(FRAME_TYPE_CMD_RESP, buf, cmd->param_len + 2);
}

esp_err_t gateway_protocol_process_cmd(const gateway_cmd_t *cmd)
{
    switch (cmd->cmd_type) {
        case CMD_SET_TEMP_HIGH_THRESHOLD:
            if (cmd->param_len >= 4) {
                memcpy(&g_temp_high_th, cmd->params, 4);
                gateway_protocol_save_thresholds();
            }
            break;
        case CMD_SET_TEMP_LOW_THRESHOLD:
            if (cmd->param_len >= 4) {
                memcpy(&g_temp_low_th, cmd->params, 4);
                gateway_protocol_save_thresholds();
            }
            break;
        case CMD_SET_TEMP_RATE_THRESHOLD:
            if (cmd->param_len >= 4) {
                memcpy(&g_temp_rate_th, cmd->params, 4);
                gateway_protocol_save_thresholds();
            }
            break;
        case CMD_GET_STATUS:
            gateway_protocol_send_status();
            break;
        case CMD_SOFT_RESET:
            vTaskDelay(pdMS_TO_TICKS(500));
            esp_restart();
            break;
        default:
            return ESP_ERR_NOT_SUPPORTED;
    }
    return ESP_OK;
}

uint8_t gateway_protocol_get_seq_num(void)          { return g_seq_num; }
float gateway_get_temp_high_threshold(void)          { return g_temp_high_th; }
float gateway_get_temp_low_threshold(void)           { return g_temp_low_th; }
float gateway_get_temp_rate_threshold(void)          { return g_temp_rate_th; }
void gateway_set_temp_high_threshold(float val)      { g_temp_high_th = val; }
void gateway_set_temp_low_threshold(float val)       { g_temp_low_th = val; }
void gateway_set_temp_rate_threshold(float val)      { g_temp_rate_th = val; }
