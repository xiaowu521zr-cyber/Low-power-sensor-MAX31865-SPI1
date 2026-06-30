/**
 * @file    lora_uart.h
 * @brief   LoRa UART Driver with DMA+IDLE Header
 */
#ifndef __LORA_UART_H__
#define __LORA_UART_H__

#include "config/app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LORA_MODE_CONFIG            0
#define LORA_MODE_TRANSPARENT       1
#define LORA_MODE_DIRECTED          2

esp_err_t lora_uart_init(void);
esp_err_t lora_init_module(void);
esp_err_t lora_set_config(uint16_t addr, uint8_t channel, uint8_t power,
                          uint8_t rate, uint8_t mode);
esp_err_t lora_send_data(const uint8_t *data, uint16_t len);
esp_err_t lora_send_directed(uint16_t dest_addr, uint8_t dest_chn,
                             const uint8_t *data, uint16_t len);
esp_err_t lora_send_at_cmd(const char *cmd, char *response, uint32_t timeout_ms);
esp_err_t lora_enter_config_mode(void);
esp_err_t lora_exit_config_mode(void);
uint8_t lora_get_mode(void);

#ifdef __cplusplus
}
#endif
#endif
