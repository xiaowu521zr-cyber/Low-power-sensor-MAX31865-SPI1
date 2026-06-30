/**
 * @file    max31865.h
 * @brief   MAX31865 RTD-to-Digital Converter SPI Driver Header
 *
 * MAX31865 Features:
 *   - PT100/PT1000 RTD support
 *   - 2/3/4-wire configuration
 *   - 15-bit ADC resolution
 *   - Fault detection (open/short RTD, over/under voltage)
 *   - SPI interface (mode 1 or 3)
 */

#ifndef __MAX31865_H__
#define __MAX31865_H__

#include "config/app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  MAX31865 Register Map
 * ================================================================ */
#define MAX31865_REG_CONFIG             0x00
#define MAX31865_REG_RTD_MSB            0x01
#define MAX31865_REG_RTD_LSB            0x02
#define MAX31865_REG_HIGH_FAULT_MSB     0x03
#define MAX31865_REG_HIGH_FAULT_LSB     0x04
#define MAX31865_REG_LOW_FAULT_MSB      0x05
#define MAX31865_REG_LOW_FAULT_LSB      0x06
#define MAX31865_REG_FAULT_STATUS       0x07

/* ================================================================
 *  Configuration Register Bits
 * ================================================================ */
#define MAX31865_CONFIG_BIAS            BIT7   /* V_BIAS enable */
#define MAX31865_CONFIG_CONV_MODE       BIT6   /* 0=auto, 1=manual */
#define MAX31865_CONFIG_1SHOT           BIT5   /* 1-shot conversion (manual mode) */
#define MAX31865_CONFIG_3WIRE           BIT4   /* 0=2/4-wire, 1=3-wire */
#define MAX31865_CONFIG_FAULT_CLR       BIT1   /* Fault status clear */
#define MAX31865_CONFIG_50HZ            BIT0   /* 0=60Hz, 1=50Hz filter */

/* Fault detection cycle control */
#define MAX31865_CONFIG_FAULT_MANUAL    0x00   /* Manual fault detection */
#define MAX31865_CONFIG_FAULT_AUTO_D2   0x04   /* Auto delay 2 */
#define MAX31865_CONFIG_FAULT_AUTO_D4   0x08   /* Auto delay 4 */
#define MAX31865_CONFIG_FAULT_AUTO_D10  0x0C   /* Auto delay 10 */

/* ================================================================
 *  Fault Status Register Bits
 * ================================================================ */
#define MAX31865_FAULT_HIGH_THRESH      BIT7
#define MAX31865_FAULT_LOW_THRESH       BIT6
#define MAX31865_FAULT_REFIN_LOW        BIT5   /* REFIN- > 0.85*V_BIAS */
#define MAX31865_FAULT_REFIN_HIGH       BIT4   /* REFIN- < 0.85*V_BIAS */
#define MAX31865_FAULT_RTD_LOW          BIT3   /* RTDIN- < 0.85*V_BIAS */
#define MAX31865_FAULT_OV_UV            BIT2   /* Over/under voltage */

/* ================================================================
 *  RTD Configuration
 * ================================================================ */
#define PT100                           (100.0f)
#define PT1000                          (1000.0f)
#define RTD_REF_RESISTOR                430.0f  /* Reference resistor (ohms) */

/* Callendar-Van Dusen coefficients for PT100/PT1000 */
#define PT_A                            3.9083e-3f
#define PT_B                            -5.775e-7f
#define PT_C                            -4.183e-12f   /* Below 0°C only */

/* ================================================================
 *  Function Prototypes
 * ================================================================ */
esp_err_t max31865_spi_init(void);
esp_err_t max31865_init(void);
esp_err_t max31865_read_raw(uint16_t *rtd_raw, uint8_t *fault);
esp_err_t max31865_read_temperature(float *temperature_c);
esp_err_t max31865_read_full(max31865_data_t *data);
esp_err_t max31865_clear_faults(void);
esp_err_t max31865_self_test(void);
esp_err_t max31865_set_thresholds(uint16_t high_thresh, uint16_t low_thresh);

/* Direct register access */
esp_err_t max31865_write_reg(uint8_t reg, uint8_t value);
esp_err_t max31865_read_reg(uint8_t reg, uint8_t *value);

/* RTD conversion */
float max31865_resistance_to_temp(float resistance_ohm);

#ifdef __cplusplus
}
#endif

#endif /* __MAX31865_H__ */
