/**
 * @file    gateway_protocol.h
 * @brief   Gateway Communication Protocol for Temperature Sensor
 */
#ifndef __GATEWAY_PROTOCOL_H__
#define __GATEWAY_PROTOCOL_H__

#include "config/app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PROTOCOL_SYNC_WORD          0xA5A5

#define FRAME_TYPE_DATA             0x01
#define FRAME_TYPE_ALARM            0x02
#define FRAME_TYPE_STATUS           0x03
#define FRAME_TYPE_CMD_RESP         0x11

typedef struct __attribute__((packed)) {
    uint16_t sync;
    uint8_t  frame_type;
    uint8_t  src_addr_h;
    uint8_t  src_addr_l;
    uint8_t  dst_addr_h;
    uint8_t  dst_addr_l;
    uint8_t  seq_num;
    uint8_t  payload_len;
} proto_header_t;

typedef struct __attribute__((packed)) {
    float    temperature_c;
    float    temperature_rate;
    uint16_t resistance;
    uint8_t  fault_status;
    uint32_t timestamp;
} proto_data_payload_t;

typedef struct __attribute__((packed)) {
    uint8_t  alarm_type;
    float    current_temp;
    float    threshold_temp;
    float    delta;
    float    rate;
    uint32_t timestamp;
    uint32_t battery_mv;
} proto_alarm_payload_t;

typedef struct __attribute__((packed)) {
    uint8_t  device_type;
    uint16_t firmware_ver;
    uint32_t uptime_ms;
    uint32_t battery_mv;
    uint8_t  sensor_status;
    uint32_t sample_count;
    uint32_t alarm_count;
    uint8_t  ulp_wake_count;
} proto_status_payload_t;

void gateway_protocol_init(void);
void gateway_protocol_load_thresholds(void);
esp_err_t gateway_protocol_save_thresholds(void);
esp_err_t gateway_protocol_send_data(const temp_sensor_data_t *data);
esp_err_t gateway_protocol_send_alarm(const temp_alarm_data_t *alarm);
esp_err_t gateway_protocol_send_status(void);
esp_err_t gateway_protocol_send_cmd_response(gateway_cmd_t *cmd, uint8_t result);
esp_err_t gateway_protocol_process_cmd(const gateway_cmd_t *cmd);
uint8_t gateway_protocol_get_seq_num(void);

float gateway_get_temp_high_threshold(void);
float gateway_get_temp_low_threshold(void);
float gateway_get_temp_rate_threshold(void);
void gateway_set_temp_high_threshold(float val);
void gateway_set_temp_low_threshold(float val);
void gateway_set_temp_rate_threshold(float val);

#ifdef __cplusplus
}
#endif
#endif
