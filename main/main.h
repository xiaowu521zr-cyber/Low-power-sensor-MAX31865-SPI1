/**
 * @file    main.h
 * @brief   Main header for MAX31865 Temperature Sensor Node
 */

#ifndef __MAIN_H__
#define __MAIN_H__

#include "config/app_config.h"

typedef enum {
    WAKE_REASON_POWER_ON = 0,
    WAKE_REASON_ULP_TEMP,           /* Woken by ULP: temp threshold exceeded */
    WAKE_REASON_ULP_FAULT,          /* Woken by ULP: sensor fault detected */
    WAKE_REASON_TIMER,              /* Timer wake-up */
    WAKE_REASON_RESET,              /* Software reset */
} wake_reason_t;

typedef enum {
    SYS_STATE_INIT = 0,
    SYS_STATE_ACTIVE,
    SYS_STATE_MONITORING,
    SYS_STATE_PRE_SLEEP,
    SYS_STATE_DEEP_SLEEP,
    SYS_STATE_WAKING,
} system_state_t;

extern system_state_t g_system_state;
extern wake_reason_t g_wake_reason;

void app_init_nvs(void);
wake_reason_t app_get_wake_reason(void);

#endif /* __MAIN_H__ */
