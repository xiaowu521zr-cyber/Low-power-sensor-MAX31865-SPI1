/**
 * @file    ulp_shared.h
 * @brief   Shared definitions between Main CPU and ULP LP-Core
 *
 * MAX31865: ULP handles SPI bit-banging to read temperature
 * during deep sleep. Compares against RTC-stored thresholds.
 */

#ifndef __ULP_SHARED_H__
#define __ULP_SHARED_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* RTC slow memory base */
#define RTC_MEM_BASE                0x50000000

/* RTC memory offsets */
#define RTC_OFFSET_TEMP_HIGH_TH     0x00
#define RTC_OFFSET_TEMP_LOW_TH      0x04
#define RTC_OFFSET_TEMP_RATE_TH     0x08
#define RTC_OFFSET_LAST_TEMP        0x0C
#define RTC_OFFSET_LAST_RESISTANCE  0x10
#define RTC_OFFSET_WAKE_COUNT       0x14
#define RTC_OFFSET_BATTERY_MV       0x18
#define RTC_OFFSET_ULP_FLAGS        0x1C
#define RTC_OFFSET_ULP_PERIOD       0x20
#define RTC_OFFSET_SENSOR_ID        0x24
#define RTC_OFFSET_ALARM_FLAG       0x28
#define RTC_OFFSET_CRC16            0x2C

/* ULP GPIO bitmap (for RTC GPIO access via LP_IO) */
#define ULP_GPIO_SCK_BIT            BIT4   /* RTC GPIO for SCK */
#define ULP_GPIO_MISO_BIT           BIT5   /* RTC GPIO for MISO */
#define ULP_GPIO_MOSI_BIT           BIT6   /* RTC GPIO for MOSI */
#define ULP_GPIO_CS_BIT             BIT7   /* RTC GPIO for CS */

/* ULP flags */
#define ULP_FLAG_THRESHOLD_UPDATED  BIT0
#define ULP_FLAG_BATTERY_LOW        BIT1
#define ULP_FLAG_SENSOR_FAULT       BIT2
#define ULP_FLAG_CPU_WAKE_REQ       BIT3
#define ULP_FLAG_FIRST_BOOT         BIT4
#define ULP_FLAG_TEMP_HIGH          BIT5
#define ULP_FLAG_TEMP_LOW           BIT6
#define ULP_FLAG_TEMP_OK            BIT7

/* MAX31865 SPI commands */
#define MAX31865_READ_RTD_MSB       0x81   /* Read RTD MSB register */
#define MAX31865_READ_RTD_LSB       0x82   /* Read RTD LSB register */
#define MAX31865_READ_FAULT         0x87   /* Read fault status register */

/* RTD conversion constants (scaled x1000 for fixed-point) */
#define PT_A_SCALED                 3908   /* 3.9083e-3 * 1e6 */
#define PT_B_SCALED                 -577   /* -5.775e-7 * 1e9 */
#define RREF                        430    /* Reference resistor */
#define ADC_FULL_SCALE              32768  /* 2^15 */

void ulp_main(void);

/* RTC memory access macros */
#define RTC_MEM_RD(offset)  (*(volatile uint32_t *)(RTC_MEM_BASE + (offset)))
#define RTC_MEM_WR(offset, val) \
    (*(volatile uint32_t *)(RTC_MEM_BASE + (offset))) = (val)

#ifdef __cplusplus
}
#endif

#endif /* __ULP_SHARED_H__ */
