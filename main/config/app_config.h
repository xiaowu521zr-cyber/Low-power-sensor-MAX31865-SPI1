/**
 * @file    app_config.h
 * @brief   Application configuration for MAX31865 Temperature Sensor Node
 * @author  ESP32-C6 FreeRTOS Project
 *
 * MAX31865: PT100/PT1000 RTD-to-Digital Converter via SPI
 * ULP LP-Core performs SPI bit-banging during deep sleep for temperature sampling.
 * No interrupt pin needed - ULP handles everything during CPU sleep.
 */

#ifndef __APP_CONFIG_H__
#define __APP_CONFIG_H__

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "esp_sleep.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/spi_master.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "ulp_lp_core.h"
#include "ulp_lp_core_utils.h"
#include "hal/rtc_io_ll.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  System Identification
 * ================================================================ */
#define DEVICE_TYPE                 0x02        /* 0x02 = Temperature Sensor */
#define DEVICE_ADDR_H               0x0D        /* Device address high */
#define DEVICE_ADDR_L               0x81        /* Device address low */
#define FIRMWARE_VERSION            0x0100

/* ================================================================
 *  GPIO Pin Definitions
 * ================================================================ */
/* SPI for MAX31865 */
#define SPI_MAX31865_HOST           SPI2_HOST
#define SPI_SCK_GPIO                GPIO_NUM_4
#define SPI_MISO_GPIO               GPIO_NUM_5
#define SPI_MOSI_GPIO               GPIO_NUM_6
#define SPI_CS_GPIO                 GPIO_NUM_7
#define SPI_CLK_SPEED_HZ            1000000     /* 1MHz */

/* LoRa UART */
#define LORA_UART_NUM               UART_NUM_1
#define LORA_TX_GPIO                GPIO_NUM_8
#define LORA_RX_GPIO                GPIO_NUM_9
#define LORA_AUX_GPIO               GPIO_NUM_10
#define LORA_MD0_GPIO               GPIO_NUM_11
#define LORA_UART_BAUD              115200
#define LORA_UART_RX_BUF_SIZE       1024
#define LORA_UART_TX_BUF_SIZE       512

/* Battery ADC */
#define BATTERY_ADC_UNIT            ADC_UNIT_1
#define BATTERY_ADC_CHANNEL         ADC_CHANNEL_0
#define BATTERY_ADC_ATTEN           ADC_ATTEN_DB_12
#define BATTERY_ADC_GPIO            GPIO_NUM_0

/* Status LED */
#define STATUS_LED_GPIO             GPIO_NUM_3

/* ================================================================
 *  MAX31865 Configuration
 * ================================================================ */
#define MAX31865_SPI_HOST           SPI2_HOST
#define MAX31865_SPI_CS             SPI_CS_GPIO
#define MAX31865_RTD_TYPE           PT100       /* PT100 or PT1000 */
#define MAX31865_WIRE_MODE          3           /* 3-wire RTD */
#define MAX31865_CONVERSION_MODE    0           /* 0=auto, 1=manual */
#define MAX31865_NOTCH_FREQ         0           /* 0=60Hz, 1=50Hz */
#define MAX31865_FAULT_CYCLE        3           /* Fault detection cycles */

/* Sample rate for CPU active mode */
#define TEMP_SAMPLE_RATE_HZ         10          /* 10Hz when CPU active */

/* ================================================================
 *  FreeRTOS Task Configuration
 * ================================================================ */
#define SENSOR_ACQ_TASK_NAME        "sensor_acq"
#define SENSOR_ACQ_TASK_STACK       3584
#define SENSOR_ACQ_TASK_PRIO        5

#define SENSOR_TRANSIENT_TASK_NAME  "sensor_transient"
#define SENSOR_TRANSIENT_TASK_STACK 3584
#define SENSOR_TRANSIENT_TASK_PRIO  8

#define COMMAND_TASK_NAME           "command_task"
#define COMMAND_TASK_STACK          3584
#define COMMAND_TASK_PRIO           7

#define POWER_MGMT_TASK_NAME        "power_mgmt"
#define POWER_MGMT_TASK_STACK       3072
#define POWER_MGMT_TASK_PRIO        3

/* ================================================================
 *  Queue Configuration
 * ================================================================ */
#define SENSOR_DATA_QUEUE_LEN       16
#define COMMAND_QUEUE_LEN           8
#define ALARM_QUEUE_LEN             8

/* ================================================================
 *  Temperature Threshold & Alarm Configuration
 * ================================================================ */
#define DEFAULT_TEMP_HIGH_THRESHOLD 85.0f       /* °C - high temperature alarm */
#define DEFAULT_TEMP_LOW_THRESHOLD  -20.0f      /* °C - low temperature alarm */
#define DEFAULT_TEMP_RATE_THRESHOLD 5.0f        /* °C/s - rapid change alarm */
#define DRIFT_WINDOW_SIZE           10
#define DRIFT_THRESHOLD_RATIO       0.03f       /* 3% drift tolerance */
#define ALARM_COOLDOWN_MS           10000       /* 10s cooldown for temp alarms */
#define TEMP_CHANGE_DELTA_MIN       2.0f        /* Minimum 2°C change for alarm */

/* ================================================================
 *  Power Management Configuration
 * ================================================================ */
#define BATTERY_LOW_THRESHOLD_MV    3300
#define BATTERY_CRIT_THRESHOLD_MV   3000
#define BATTERY_CHECK_INTERVAL_MS   120000      /* 120s between battery checks */
#define DEEP_SLEEP_TIMEOUT_MS       15000       /* 15s inactivity → deep sleep */
#define ULP_WAKEUP_PERIOD_US        5000000     /* ULP samples every 5 seconds during sleep */

/* ================================================================
 *  LoRa / Gateway
 * ================================================================ */
#define LORA_CHANNEL                23
#define LORA_TX_POWER               20
#define LORA_AIR_RATE               5
#define GATEWAY_ADDR_H              0x04
#define GATEWAY_ADDR_L              0xD2

/* ================================================================
 *  Event Group Bits
 * ================================================================ */
#define EVENT_SENSOR_READY          BIT0
#define EVENT_ALARM_ACTIVE          BIT1
#define EVENT_CMD_RECEIVED          BIT2
#define EVENT_LOW_BATTERY           BIT3
#define EVENT_DEEP_SLEEP_REQ        BIT4
#define EVENT_WOKEN_BY_ULP          BIT5
#define EVENT_TEMP_HIGH             BIT6
#define EVENT_TEMP_LOW              BIT7
#define EVENT_TEMP_RATE             BIT8

/* ================================================================
 *  Data Structures
 * ================================================================ */

/* MAX31865 register data */
typedef struct {
    uint16_t rtd_resistance;    /* RTD resistance (ohms * 100) */
    float temperature_c;        /* Temperature in Celsius */
    uint8_t fault_status;       /* Fault register value */
    bool fault_detected;        /* Any fault detected */
} max31865_data_t;

/* Processed temperature data */
typedef struct {
    float temperature_c;        /* Current temperature (°C) */
    float temperature_rate;     /* Rate of change (°C/s) */
    uint16_t resistance;        /* RTD resistance (0.01 ohm) */
    uint8_t fault_status;       /* Sensor fault flags */
    uint32_t timestamp_ms;      /* Sample timestamp */
    uint8_t sensor_id;          /* Sensor identifier */
} temp_sensor_data_t;

/* Temperature alarm data */
typedef struct {
    uint8_t alarm_type;         /* 0x05=hightemp, 0x06=lowtemp, 0x07=rate */
    float current_temp;         /* Current temperature */
    float threshold_temp;       /* Threshold temperature */
    float delta;                /* Temperature difference */
    float rate;                 /* Rate of change if applicable */
    uint32_t timestamp_ms;      /* Alarm timestamp */
} temp_alarm_data_t;

/* Gateway command */
typedef struct {
    uint8_t cmd_type;
    uint8_t param_len;
    uint8_t params[32];
} gateway_cmd_t;

/* Command types */
#define CMD_SET_TEMP_HIGH_THRESHOLD  0x10
#define CMD_SET_TEMP_LOW_THRESHOLD   0x11
#define CMD_SET_TEMP_RATE_THRESHOLD  0x12
#define CMD_SET_SAMPLE_RATE          0x20
#define CMD_SET_ULP_PERIOD           0x21
#define CMD_GET_STATUS               0x30
#define CMD_GET_THRESHOLDS           0x31
#define CMD_GET_BATTERY              0x32
#define CMD_GET_LAST_TEMP            0x33
#define CMD_CLEAR_FAULTS             0x40
#define CMD_SOFT_RESET               0xFF

/* Alarm types */
#define ALARM_TYPE_TEMP_HIGH         0x05
#define ALARM_TYPE_TEMP_LOW          0x06
#define ALARM_TYPE_TEMP_RATE         0x07
#define ALARM_TYPE_SENSOR_FAULT      0xFF
#define ALARM_TYPE_LOW_BATTERY       0x08

/* ================================================================
 *  RTC Slow Memory Layout (Shared with ULP LP-Core)
 * ================================================================ */
#define RTC_MEM_BASE                 0x50000000

/* Threshold values (as raw float bits = uint32_t) */
#define RTC_OFFSET_TEMP_HIGH_TH      0x00    /* float: high temp threshold */
#define RTC_OFFSET_TEMP_LOW_TH       0x04    /* float: low temp threshold */
#define RTC_OFFSET_TEMP_RATE_TH      0x08    /* float: rate threshold */

/* ULP measured values */
#define RTC_OFFSET_LAST_TEMP         0x0C    /* float: last measured temperature */
#define RTC_OFFSET_LAST_RESISTANCE   0x10    /* uint16: last RTD resistance */
#define RTC_OFFSET_WAKE_COUNT        0x14    /* uint32: ULP wake cycle count */
#define RTC_OFFSET_BATTERY_MV        0x18    /* uint32: battery mV */

/* ULP control/status */
#define RTC_OFFSET_ULP_FLAGS         0x1C    /* uint32: control flags */
#define RTC_OFFSET_ULP_PERIOD        0x20    /* uint32: ULP wake period (us) */
#define RTC_OFFSET_SENSOR_ID         0x24    /* uint8: sensor type */
#define RTC_OFFSET_ALARM_FLAG        0x28    /* uint32: alarm pending */
#define RTC_OFFSET_CRC16             0x2C    /* uint16: CRC check */

/* ULP flag bits */
#define ULP_FLAG_THRESHOLD_UPDATED   BIT0
#define ULP_FLAG_BATTERY_LOW         BIT1
#define ULP_FLAG_SENSOR_FAULT        BIT2
#define ULP_FLAG_CPU_WAKE_REQ        BIT3
#define ULP_FLAG_FIRST_BOOT          BIT4
#define ULP_FLAG_TEMP_HIGH           BIT5    /* Temperature high alarm from ULP */
#define ULP_FLAG_TEMP_LOW            BIT6    /* Temperature low alarm from ULP */

/* ================================================================
 *  Global Handles
 * ================================================================ */
extern EventGroupHandle_t g_event_group;
extern QueueHandle_t g_sensor_data_queue;
extern QueueHandle_t g_command_queue;
extern QueueHandle_t g_alarm_queue;
extern SemaphoreHandle_t g_spi_mutex;
extern TaskHandle_t g_sensor_task_handle;

#ifdef __cplusplus
}
#endif

#endif /* __APP_CONFIG_H__ */
