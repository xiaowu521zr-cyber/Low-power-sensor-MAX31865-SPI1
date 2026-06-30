/**
 * @file    max31865.c
 * @brief   MAX31865 RTD至数字转换器 SPI 驱动程序实现
 *
 * SPI 通信：
 * - 模式 1 或 3 (CPOL=1, CPHA=1 或 CPOL=0, CPHA=1)
 * - 高位先行 (MSB first)
 * - 最高速度：5MHz
 * - 读操作：发送 R/W 位置位的地址，接收数据
 * - 写操作：发送 R/W 位清零的地址，发送 data
 *
 * 温度转换：
 * RTD 电阻 = (ADC码 * R_ref) / (2^15)
 * 温度 = f(RTD电阻)，使用 Callendar-Van Dusen 方程
 */

#include "drivers/max31865.h"
#include <math.h>

static const char *TAG = "max31865";

static spi_device_handle_t g_spi_handle = NULL;
static float g_rtd_nominal = PT100;  /* 配置的 RTD 类型 */


esp_err_t max31865_spi_init(void)
{
    /* Clean up any stale SPI state from previous sleep cycle */
    if (g_spi_handle != NULL) {
        spi_bus_remove_device(g_spi_handle);
        spi_bus_free(SPI_MAX31865_HOST);
        g_spi_handle = NULL;
    }

    spi_bus_config_t bus_cfg = {
        .mosi_io_num = SPI_MOSI_GPIO,
        .miso_io_num = SPI_MISO_GPIO,
        .sclk_io_num = SPI_SCK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 32,
        .flags = SPICOMMON_BUSFLAG_MASTER,
    };

    esp_err_t ret = spi_bus_initialize(SPI_MAX31865_HOST, &bus_cfg,
                                        SPI_DMA_DISABLED);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI bus init failed: %d", ret);
        return ret;
    }

    spi_device_interface_config_t dev_cfg = {
        .mode = 1,                      /* CPOL=1, CPHA=1 */
        .clock_speed_hz = SPI_CLK_SPEED_HZ,
        .spics_io_num = SPI_CS_GPIO,
        .queue_size = 1,
        .address_bits = 0,
        .dummy_bits = 0,
        .cs_ena_pretrans = 1,           /* CS 建立时间（时钟周期） */
    };

    ret = spi_bus_add_device(SPI_MAX31865_HOST, &dev_cfg, &g_spi_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI 设备添加失败: %d", ret);
        return ret;
    }

    ESP_LOGI(TAG, "SPI 初始化成功: SCK=%d, MISO=%d, MOSI=%d, CS=%d, Freq=%dHz",
             SPI_SCK_GPIO, SPI_MISO_GPIO, SPI_MOSI_GPIO, SPI_CS_GPIO,
             SPI_CLK_SPEED_HZ);
    return ESP_OK;
}

/* ================================================================
 * 低级寄存器访问
 * ================================================================ */

esp_err_t max31865_write_reg(uint8_t reg, uint8_t value)
{
    /* MAX31865 SPI 写：发送 R/W=0 的地址字节，然后发送数据字节 */
    uint8_t tx_buf[2] = {
        (reg & 0x7F),   /* 清零 R/W 位以进行写操作 */
        value
    };

    spi_transaction_t trans = {
        .length = 16,
        .tx_buffer = tx_buf,
        .rx_buffer = NULL,
    };

    return spi_device_transmit(g_spi_handle, &trans);
}

esp_err_t max31865_read_reg(uint8_t reg, uint8_t *value)
{
    /* MAX31865 SPI 读：发送 R/W=1 的地址字节，然后接收数据 */
    uint8_t tx_buf[2] = {
        (reg | 0x80),   /* 置位 R/W 位以进行读操作 */
        0x00            /* 伪字节（Dummy byte），用于产生时钟以读出数据 */
    };
    uint8_t rx_buf[2];

    spi_transaction_t trans = {
        .length = 16,
        .tx_buffer = tx_buf,
        .rx_buffer = rx_buf,
    };

    esp_err_t ret = spi_device_transmit(g_spi_handle, &trans);
    if (ret == ESP_OK && value != NULL) {
        *value = rx_buf[1];
    }
    return ret;
}

/* ================================================================
 * 初始化
 * ================================================================ */

esp_err_t max31865_init(void)
{
    esp_err_t ret;

    /* 设置 RTD 类型 */
    g_rtd_nominal = (float)MAX31865_RTD_TYPE;

    /* 配置 MAX31865：
     * - 使能 V_BIAS
     * - 自动转换模式
     * - 3线模式（用于3线制 RTD）
     * - 60Hz 陷波滤波器
     * - 自动故障检测
     */
    uint8_t config = MAX31865_CONFIG_BIAS |
                     MAX31865_CONFIG_3WIRE |
                     MAX31865_CONFIG_FAULT_AUTO_D10;

    if (MAX31865_NOTCH_FREQ == 1) {
        config |= MAX31865_CONFIG_50HZ;
    }

    ret = max31865_write_reg(MAX31865_REG_CONFIG, config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "写入配置失败: %d", ret);
        return ret;
    }

    /* 清除任何未处理的故障 */
    ret = max31865_clear_faults();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "清除故障警告: %d", ret);
    }

    /* 自检：读取并验证通信是否正常 */
    ret = max31865_self_test();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "自检失败！");
        return ret;
    }

    ESP_LOGI(TAG, "MAX31865 初始化完成: %s, %d线制, %dHz 滤波器",
             (MAX31865_RTD_TYPE == PT100) ? "PT100" : "PT1000",
             MAX31865_WIRE_MODE,
             (MAX31865_NOTCH_FREQ == 0) ? 60 : 50);
    return ESP_OK;
}

esp_err_t max31865_self_test(void)
{
    /* 读取 RTD 以验证通信 */
    uint16_t rtd_raw;
    uint8_t fault;

    for (int i = 0; i < 3; i++) {
        esp_err_t ret = max31865_read_raw(&rtd_raw, &fault);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "自检正常: RTD 原始值=%d, 故障码=0x%02X",
                     rtd_raw, fault);

            /* 检查故障 */
            if (fault & MAX31865_FAULT_REFIN_LOW) {
                ESP_LOGW(TAG, "REFIN- < 0.85*V_BIAS - 请检查参考电阻");
            }
            if (fault & MAX31865_FAULT_RTD_LOW) {
                ESP_LOGW(TAG, "RTDIN- < 0.85*V_BIAS - 请检查 RTD 连接");
            }
            if (fault & MAX31865_FAULT_OV_UV) {
                ESP_LOGW(TAG, "检测到过压/欠压故障");
            }

            /* 即使存在故障，只要通信正常也意味着芯片在位 */
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    /* MAX31865 未响应 */
    ESP_LOGE(TAG, "MAX31865 未响应！");
    return ESP_ERR_NOT_FOUND;
}

/* ================================================================
 * 数据读取
 * ================================================================ */

esp_err_t max31865_read_raw(uint16_t *rtd_raw, uint8_t *fault)
{
    /* 读取 RTD MSB (0x01)、LSB (0x02) 和故障状态 (0x07) */
    uint8_t msb, lsb, fault_reg;

    esp_err_t ret = max31865_read_reg(MAX31865_REG_RTD_MSB, &msb);
    if (ret != ESP_OK) return ret;

    ret = max31865_read_reg(MAX31865_REG_RTD_LSB, &lsb);
    if (ret != ESP_OK) return ret;

    ret = max31865_read_reg(MAX31865_REG_FAULT_STATUS, &fault_reg);
    if (ret != ESP_OK) return ret;

    /* 组合 MSB 和 LSB
     * RTD 值为 15 位：MSB 的 bit6-0 || LSB 的 bit7-0
     * LSB 的 bit0 是故障标志位（不是 ADC 数据）
     */
    if (rtd_raw != NULL) {
        *rtd_raw = ((uint16_t)(msb & 0x7F) << 8) | (lsb & 0xFE);
        *rtd_raw >>= 1;  /* 右移以获取 15 位 ADC 值 */
    }

    if (fault != NULL) {
        *fault = fault_reg;
    }

    return ESP_OK;
}

esp_err_t max31865_read_temperature(float *temperature_c)
{
    uint16_t rtd_raw;
    uint8_t fault;
    esp_err_t ret;

    if (xSemaphoreTake(g_spi_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    ret = max31865_read_raw(&rtd_raw, &fault);
    xSemaphoreGive(g_spi_mutex);

    if (ret != ESP_OK) {
        return ret;
    }

    /* 将 ADC 码转换为电阻值
     * R_RTD = (ADC码 * R_ref) / 2^15 */
    float resistance = ((float)rtd_raw * RTD_REF_RESISTOR) / 32768.0f;

    /* 将电阻值转换为摄氏温度 */
    *temperature_c = max31865_resistance_to_temp(resistance);
    return ESP_OK;
}

esp_err_t max31865_read_full(max31865_data_t *data)
{
    uint16_t rtd_raw;
    uint8_t fault;
    esp_err_t ret;

    if (xSemaphoreTake(g_spi_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    ret = max31865_read_raw(&rtd_raw, &fault);
    xSemaphoreGive(g_spi_mutex);

    if (ret != ESP_OK) return ret;

    float resistance = ((float)rtd_raw * RTD_REF_RESISTOR) / 32768.0f;
    data->rtd_resistance = (uint16_t)(resistance * 100);  /* 0.01 欧姆分辨率 */
    data->temperature_c = max31865_resistance_to_temp(resistance);
    data->fault_status = fault;
    data->fault_detected = (fault != 0);

    return ESP_OK;
}

/* ================================================================
 * 温度转换 (Callendar-Van Dusen 方程)
 * ================================================================ */

float max31865_resistance_to_temp(float resistance_ohm)
{
    /* 针对 PT100 的 Callendar-Van Dusen 方程
     *
     * 当 T >= 0°C 时:
     * R(T) = R0 * (1 + A*T + B*T^2)
     *
     * 当 T < 0°C 时:
     * R(T) = R0 * (1 + A*T + B*T^2 + C*(T-100)*T^3)
     *
     * 对于 T >= 0°C 区域，本代码直接利用求根公式求出精确解；
     * 对于 T < 0°C 区域，则使用牛顿-拉夫逊（Newton-Raphson）迭代法进行数值反解。
     */

    float R0 = g_rtd_nominal;
    float R_ratio = resistance_ohm / R0;

    /* 快速检查断路/短路 */
    if (resistance_ohm <= 0.1f) return -999.0f;
    if (resistance_ohm >= 400.0f && g_rtd_nominal == PT100) return 999.0f;

    /* 对于 T >= 0°C (R_ratio >= 1.0):
     * 求解: R_ratio = 1 + A*T + B*T^2
     * => B*T^2 + A*T + (1 - R_ratio) = 0
     * => T = (-A + sqrt(A^2 - 4*B*(1-R_ratio))) / (2*B) */
    if (R_ratio >= 1.0f) {
        float discriminant = PT_A * PT_A - 4.0f * PT_B * (1.0f - R_ratio);
        if (discriminant < 0) return 999.0f;

        float temp = (-PT_A + sqrtf(discriminant)) / (2.0f * PT_B);
        return temp;
    }

    /* 对于 T < 0°C:
     * R_ratio = 1 + A*T + B*T^2 + C*(T-100)*T^3
     * 使用牛顿-拉夫逊（Newton-Raphson）迭代法 */
    float T = -50.0f;  /* 初始猜测值 */
    for (int i = 0; i < 20; i++) {
        float T2 = T * T;
        float T3 = T2 * T;
        float T4 = T3 * T;

        /* R(T) / R0 */
        float f = 1.0f + PT_A * T + PT_B * T2 + PT_C * (T - 100.0f) * T3 - R_ratio;

        /* d(R/R0)/dT */
        float df = PT_A + 2.0f * PT_B * T +
                   PT_C * (4.0f * T3 - 300.0f * T2);

        if (fabsf(df) < 1e-10f) break;

        float T_new = T - f / df;
        if (fabsf(T_new - T) < 0.001f) {
            return T_new;
        }
        T = T_new;
    }

    return T;
}

/* ================================================================
 * 故障管理
 * ================================================================ */

esp_err_t max31865_clear_faults(void)
{
    uint8_t config;
    esp_err_t ret;

    /* 读取当前配置 */
    ret = max31865_read_reg(MAX31865_REG_CONFIG, &config);
    if (ret != ESP_OK) return ret;

    /* 设置故障清除位 */
    config |= MAX31865_CONFIG_FAULT_CLR;

    /* 写入将清除位置位后的配置 */
    ret = max31865_write_reg(MAX31865_REG_CONFIG, config);
    if (ret != ESP_OK) return ret;

    /* 还必须通过读取故障状态寄存器来清除它 */
    uint8_t fault_status;
    ret = max31865_read_reg(MAX31865_REG_FAULT_STATUS, &fault_status);

    /* 恢复配置（故障清除位是自动清零的） */
    config &= ~MAX31865_CONFIG_FAULT_CLR;
    max31865_write_reg(MAX31865_REG_CONFIG, config);

    return ret;
}

esp_err_t max31865_set_thresholds(uint16_t high_thresh, uint16_t low_thresh)
{
    /* 写入高故障阈值 MSB/LSB */
    max31865_write_reg(MAX31865_REG_HIGH_FAULT_MSB,
                       (uint8_t)((high_thresh >> 7) & 0xFF));
    max31865_write_reg(MAX31865_REG_HIGH_FAULT_LSB,
                       (uint8_t)((high_thresh << 1) & 0xFE));

    /* 写入低故障阈值 MSB/LSB */
    max31865_write_reg(MAX31865_REG_LOW_FAULT_MSB,
                       (uint8_t)((low_thresh >> 7) & 0xFF));
    max31865_write_reg(MAX31865_REG_LOW_FAULT_LSB,
                       (uint8_t)((low_thresh << 1) & 0xFE));

    ESP_LOGI(TAG, "阈值设置成功: 高阈值=%d, 低阈值=%d", high_thresh, low_thresh);
    return ESP_OK;
}
