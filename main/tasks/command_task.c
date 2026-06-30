/**
 * @file    command_task.c
 * @brief   Command Parsing Task for Temperature Sensor
 *
 * Task 3: command_task (Priority: 7 - High)
 *
 * Parses gateway commands received via DMA+IDLE UART queue.
 * Handles: threshold settings, status queries, reset.
 */

#include "tasks/command_task.h"
#include "protocol/gateway_protocol.h"
#include "drivers/adc_battery.h"
#include "ulp/ulp_shared.h"
#include <string.h>
#include <math.h>

static const char *TAG = "command";

static bool validate_command(const gateway_cmd_t *cmd)
{
    switch (cmd->cmd_type) {
        case CMD_SET_TEMP_HIGH_THRESHOLD:
        case CMD_SET_TEMP_LOW_THRESHOLD:
            if (cmd->param_len < 4) return false;
            float val;
            memcpy(&val, cmd->params, 4);
            if (isnan(val) || isinf(val)) return false;
            if (val < -200.0f || val > 850.0f) return false;
            break;
        case CMD_SET_TEMP_RATE_THRESHOLD:
            if (cmd->param_len < 4) return false;
            memcpy(&val, cmd->params, 4);
            if (val < 0.01f || val > 100.0f) return false;
            break;
        case CMD_SET_ULP_PERIOD:
            if (cmd->param_len < 4) return false;
            uint32_t period;
            memcpy(&period, cmd->params, 4);
            if (period < 500000 || period > 3600000000ULL) return false;
            break;
        case CMD_GET_STATUS:
        case CMD_GET_THRESHOLDS:
        case CMD_GET_BATTERY:
        case CMD_GET_LAST_TEMP:
        case CMD_CLEAR_FAULTS:
        case CMD_SOFT_RESET:
            break;
        default:
            return false;
    }
    return true;
}

static void command_task(void *arg)
{
    ESP_LOGI(TAG, "Command Task started");

    gateway_cmd_t cmd;
    while (1) {
        if (xQueueReceive(g_command_queue, &cmd, pdMS_TO_TICKS(500)) != pdTRUE) {
            continue;
        }

        xEventGroupSetBits(g_event_group, EVENT_CMD_RECEIVED);
        ESP_LOGI(TAG, "Cmd: 0x%02X len=%d", cmd.cmd_type, cmd.param_len);

        if (!validate_command(&cmd)) {
            ESP_LOGW(TAG, "Invalid command: 0x%02X", cmd.cmd_type);
            gateway_protocol_send_cmd_response(&cmd, 0x01);
            continue;
        }

        esp_err_t ret = gateway_protocol_process_cmd(&cmd);

        /* Handle query commands with response */
        switch (cmd.cmd_type) {
            case CMD_GET_THRESHOLDS: {
                uint8_t resp[12];
                float v;
                v = gateway_get_temp_high_threshold();
                memcpy(&resp[0], &v, 4);
                v = gateway_get_temp_low_threshold();
                memcpy(&resp[4], &v, 4);
                v = gateway_get_temp_rate_threshold();
                memcpy(&resp[8], &v, 4);
                gateway_cmd_t r = {.cmd_type = CMD_GET_THRESHOLDS, .param_len = 12};
                memcpy(r.params, resp, 12);
                gateway_protocol_send_cmd_response(&r, 0x00);
                break;
            }
            case CMD_GET_BATTERY: {
                uint32_t mv;
                if (battery_read_voltage(&mv) == ESP_OK) {
                    gateway_cmd_t r = {.cmd_type = CMD_GET_BATTERY, .param_len = 4};
                    memcpy(r.params, &mv, 4);
                    gateway_protocol_send_cmd_response(&r, 0x00);
                }
                break;
            }
            case CMD_GET_LAST_TEMP: {
                uint32_t *rtc = (uint32_t *)RTC_MEM_BASE;
                int32_t temp_x100 = (int32_t)rtc[RTC_OFFSET_LAST_TEMP / 4];
                float temp = (float)temp_x100 / 100.0f;
                gateway_cmd_t r = {.cmd_type = CMD_GET_LAST_TEMP, .param_len = 4};
                memcpy(r.params, &temp, 4);
                gateway_protocol_send_cmd_response(&r, 0x00);
                break;
            }
            case CMD_CLEAR_FAULTS:
                max31865_clear_faults();
                gateway_protocol_send_cmd_response(&cmd, 0x00);
                break;
            default:
                gateway_protocol_send_cmd_response(&cmd,
                    (ret == ESP_OK) ? 0x00 : 0x02);
                break;
        }

        /* Update RTC after threshold changes */
        if (cmd.cmd_type >= CMD_SET_TEMP_HIGH_THRESHOLD &&
            cmd.cmd_type <= CMD_SET_TEMP_RATE_THRESHOLD) {
            uint32_t *rtc = (uint32_t *)RTC_MEM_BASE;
            rtc[RTC_OFFSET_ULP_FLAGS / 4] |= ULP_FLAG_THRESHOLD_UPDATED;
            ESP_LOGI(TAG, "RTC thresholds updated");
        }
    }
}

BaseType_t command_task_create(void)
{
    return xTaskCreate(command_task, COMMAND_TASK_NAME,
                       COMMAND_TASK_STACK, NULL, COMMAND_TASK_PRIO, NULL);
}
