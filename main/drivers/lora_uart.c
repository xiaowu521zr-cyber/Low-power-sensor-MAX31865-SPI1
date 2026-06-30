/**
 * @file    lora_uart.c
 * @brief   LoRa Module UART Driver with DMA+IDLE Implementation
 *          DMA for TX, UART IDLE line interrupt for variable-length RX
 */
#include "drivers/lora_uart.h"
#include <string.h>

static const char *TAG = "lora_uart";

static uint8_t g_lora_mode = LORA_MODE_CONFIG;
static QueueHandle_t g_lora_rx_queue = NULL;
static SemaphoreHandle_t g_uart_tx_done = NULL;

static DRAM_ATTR uint8_t g_rx_dma_buf[LORA_UART_RX_BUF_SIZE];

#define LORA_MD0_HIGH()  gpio_set_level(LORA_MD0_GPIO, 1)
#define LORA_MD0_LOW()   gpio_set_level(LORA_MD0_GPIO, 0)
#define LORA_AUX_READ()  gpio_get_level(LORA_AUX_GPIO)

static bool IRAM_ATTR lora_uart_event_handler(uart_port_t uart_num, void *user_ctx)
{
    uart_event_t event;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    while (xQueueReceiveFromISR(*(QueueHandle_t *)user_ctx, &event, NULL)) {
        switch (event.type) {
            case UART_DATA:
                if (event.size > 0 && event.size <= LORA_UART_RX_BUF_SIZE) {
                    uint8_t buf[256];
                    int len = uart_read_bytes(uart_num, buf,
                                              (event.size > 256) ? 256 : event.size, 0);
                    if (len > 0) {
                        gateway_cmd_t cmd = {0};
                        cmd.cmd_type = 0x00;
                        cmd.param_len = (len > 32) ? 32 : len;
                        memcpy(cmd.params, buf, cmd.param_len);
                        xQueueSendFromISR(g_command_queue, &cmd, &xHigherPriorityTaskWoken);
                    }
                }
                break;
            case UART_FIFO_OVF:
                uart_flush_input(uart_num);
                break;
            case UART_BUFFER_FULL:
                uart_flush_input(uart_num);
                break;
            default:
                break;
        }
    }
    return xHigherPriorityTaskWoken;
}

esp_err_t lora_uart_init(void)
{
    gpio_config_t ctrl_conf = {
        .pin_bit_mask = (1ULL << LORA_MD0_GPIO) | (1ULL << LORA_AUX_GPIO),
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&ctrl_conf);
    gpio_set_direction(LORA_AUX_GPIO, GPIO_MODE_INPUT);
    LORA_MD0_LOW();

    uart_config_t uart_conf = {
        .baud_rate = LORA_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(LORA_UART_NUM, LORA_UART_RX_BUF_SIZE,
                                        LORA_UART_TX_BUF_SIZE, 20,
                                        &g_lora_rx_queue, 0));
    ESP_ERROR_CHECK(uart_param_config(LORA_UART_NUM, &uart_conf));
    ESP_ERROR_CHECK(uart_set_pin(LORA_UART_NUM, LORA_TX_GPIO, LORA_RX_GPIO,
                                  UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    uart_set_rx_timeout(LORA_UART_NUM, 3);  /* 3 char times for IDLE detection */
    uart_set_rx_full_threshold(LORA_UART_NUM, 120);

    uart_isr_register(LORA_UART_NUM, (intr_handler_t)lora_uart_event_handler,
                      NULL, ESP_INTR_FLAG_IRAM, (QueueHandle_t *)&g_lora_rx_queue);
    uart_enable_rx_intr(LORA_UART_NUM);

    g_uart_tx_done = xSemaphoreCreateBinary();
    xSemaphoreGive(g_uart_tx_done);

    ESP_LOGI(TAG, "LoRa UART: TX=GPIO%d, RX=GPIO%d, %d baud",
             LORA_TX_GPIO, LORA_RX_GPIO, LORA_UART_BAUD);
    return ESP_OK;
}

esp_err_t lora_init_module(void)
{
    int timeout = 100;
    while (LORA_AUX_READ() && --timeout > 0) vTaskDelay(pdMS_TO_TICKS(10));
    if (timeout == 0) return ESP_ERR_TIMEOUT;

    ESP_ERROR_CHECK(lora_enter_config_mode());

    char response[128];
    if (lora_send_at_cmd("AT", response, 200) != ESP_OK) {
        ESP_LOGE(TAG, "LoRa module not responding");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "LoRa module detected");
    return ESP_OK;
}

esp_err_t lora_set_config(uint16_t addr, uint8_t channel, uint8_t power,
                          uint8_t rate, uint8_t mode)
{
    char cmd[64], resp[128];
    snprintf(cmd, sizeof(cmd), "AT+ADDR=%02X,%02X", (addr >> 8) & 0xFF, addr & 0xFF);
    lora_send_at_cmd(cmd, resp, 500);
    lora_send_at_cmd("AT+CWMODE=0", resp, 200);
    lora_send_at_cmd("AT+TMODE=1", resp, 200);
    snprintf(cmd, sizeof(cmd), "AT+TPOWER=%d", power);
    lora_send_at_cmd(cmd, resp, 200);
    snprintf(cmd, sizeof(cmd), "AT+WLRATE=%d,5", channel);
    lora_send_at_cmd(cmd, resp, 200);
    lora_send_at_cmd("AT+WLTIME=0", resp, 200);
    lora_send_at_cmd("AT+UART=7,0", resp, 200);
    return ESP_OK;
}

esp_err_t lora_send_data(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0) return ESP_ERR_INVALID_ARG;

    int timeout = 500;
    while (!LORA_AUX_READ() && --timeout > 0) vTaskDelay(pdMS_TO_TICKS(1));
    if (timeout == 0) return ESP_ERR_TIMEOUT;

    int sent = uart_write_bytes(LORA_UART_NUM, (const char *)data, len);
    if (sent < 0) return ESP_FAIL;

    uart_wait_tx_done(LORA_UART_NUM, pdMS_TO_TICKS(500));

    timeout = 500;
    while (LORA_AUX_READ() && --timeout > 0) vTaskDelay(pdMS_TO_TICKS(1));
    return ESP_OK;
}

esp_err_t lora_send_directed(uint16_t dest_addr, uint8_t dest_chn,
                             const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0 || len > 253) return ESP_ERR_INVALID_ARG;
    uint8_t pkt[256];
    pkt[0] = (dest_addr >> 8) & 0xFF;
    pkt[1] = dest_addr & 0xFF;
    pkt[2] = dest_chn;
    memcpy(&pkt[3], data, len);
    return lora_send_data(pkt, len + 3);
}

esp_err_t lora_send_at_cmd(const char *cmd, char *response, uint32_t timeout_ms)
{
    char at_cmd[128];
    int len = snprintf(at_cmd, sizeof(at_cmd), "%s\r\n", cmd);
    int sent = uart_write_bytes(LORA_UART_NUM, at_cmd, len);
    if (sent < 0) return ESP_FAIL;
    if (response != NULL) {
        memset(response, 0, 128);
        uart_read_bytes(LORA_UART_NUM, (uint8_t *)response, 127, pdMS_TO_TICKS(timeout_ms));
    }
    return ESP_OK;
}

esp_err_t lora_enter_config_mode(void)
{
    while (LORA_AUX_READ()) vTaskDelay(pdMS_TO_TICKS(10));
    LORA_MD0_HIGH();
    vTaskDelay(pdMS_TO_TICKS(50));
    g_lora_mode = LORA_MODE_CONFIG;
    return ESP_OK;
}

esp_err_t lora_exit_config_mode(void)
{
    LORA_MD0_LOW();
    vTaskDelay(pdMS_TO_TICKS(50));
    while (LORA_AUX_READ()) vTaskDelay(pdMS_TO_TICKS(10));
    g_lora_mode = LORA_MODE_DIRECTED;
    return ESP_OK;
}

uint8_t lora_get_mode(void) { return g_lora_mode; }
