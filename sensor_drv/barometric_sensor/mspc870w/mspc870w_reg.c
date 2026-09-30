#include "mspc870w_reg.h"
#include "mspc870w_drv.h"
#include "sensor_board_api.h"

#ifdef USE_BARO_SENSOR_MSPC870W

static int mspc870w_i2c_write(uint8_t reg, uint8_t *data, uint16_t len)
{
    return sensor_i2c_write(msp870w_sensor.info->hardware_info->i2c_dev, msp870w_sensor.info->hardware_info->slave_addr, reg, data, len);
}

static int mspc870w_i2c_read(uint8_t reg, uint8_t *data, uint16_t len)
{
    return sensor_i2c_read(msp870w_sensor.info->hardware_info->i2c_dev, msp870w_sensor.info->hardware_info->slave_addr, reg, data, len);
}

int mspc870w_read_chip_id(uint8_t *chip_id)
{
    int ret = 0;

    ret = mspc870w_i2c_read(MSP870W_ID_REG, chip_id, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read chip id failed, ret = %x", ret);
        goto error;
    }

    if (*chip_id != MSP870W_ID_VALUE) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read chip id error, chip_id = %x", *chip_id);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc870w_software_reset(void)
{
    int ret = 0;
    uint8_t reg_data = MSP870W_SOFTWARE_SET_MASK;

    ret = mspc870w_i2c_write(MSP870W_SOFTWARE_SET_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w_software_reset failed,ret = %x", ret);
    }

    return ret;
}

int mspc870w_work_mode_set(msp870w_work_mode_t mode)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc870w_i2c_read(MSP870W_MODE_SEL_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read MSP870W_MODE_SEL_REG failed,ret = %x", ret);
        goto error;
    }
    reg_data &= ~(MSP870W_MODE_SEL_MASK);
    reg_data |= (mode << 4) & MSP870W_MODE_SEL_MASK;

    ret = mspc870w_i2c_write(MSP870W_MODE_SEL_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w write MSP870_MODE_SEL_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc870w_work_odr_set(msp870w_odr_t odr)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc870w_i2c_read(MSP870W_ODR_SET_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read MSP870W_ODR_SET_REG failed,ret = %x", ret);
        goto error;
    }
    reg_data &= ~(MSP870W_ODR_SET_MASK);
    reg_data |= odr & MSP870W_ODR_SET_MASK;

    ret = mspc870w_i2c_write(MSP870W_ODR_SET_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w write MSP870W_ODR_SET_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc870w_start_measure(msp870w_work_mode_t mode)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc870w_work_mode_set(mode);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w_work_mode_set failed,ret = %x", ret);
        goto error;
    }

    ret = mspc870w_i2c_read(MSP870W_START_MEASURE_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read MSP870W_START_MEASURE_REG failed,ret = %x", ret);
        goto error;
    }

    if (mode == MSP870W_CONTINUOUS_TEMPPREATURE_PRESSURE) { /* 根据厂商提供的fifo应用说明文档,连续模式下不设置SOC bit8为1 */
        reg_data &= ~MSP870W_START_MEASURE_MASK;
    }
    else {
        reg_data |= MSP870W_START_MEASURE_MASK;
    }

    ret = mspc870w_i2c_write(MSP870W_START_MEASURE_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w write MSP870W_START_MEASURE_REG failed,ret = %x", ret);
        goto error;
    }

    /* 根据网上查询信息 穿戴设备设置气压计的过采样率一般设置2048-4096 */
    ret = mspc870w_osr_p_set(MSP870W_2048x);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w write mspc870w_osr_p_set failed,ret = %x", ret);
        goto error;
    }

    /* 根据网上查询信息 穿戴设备设置气压计的过采样率一般设置2048-4096 */
    ret = mspc870w_osr_t_set(MSP870W_2048x);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w write mspc870w_osr_t_set failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc870w_osr_p_set(msp870w_osr_p_t osr_p)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc870w_i2c_read(MSP870W_OSR_P_SET_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read MSP870W_OSR_P_SET_REG failed,ret = %x", ret);
        goto error;
    }
    reg_data &= ~(MSP870W_OSR_P_SET_MASK);
    reg_data |= (osr_p << 3) & MSP870W_OSR_P_SET_MASK;

    ret = mspc870w_i2c_write(MSP870W_OSR_P_SET_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w write MSP870W_OSR_P_SET_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc870w_osr_t_set(msp870w_osr_t_t osr_t)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc870w_i2c_read(MSP870W_OSR_T_SET_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read MSP870W_OSR_T_SET_REG failed,ret = %x", ret);
        goto error;
    }
    reg_data &= ~(MSP870W_OSR_T_SET_MASK);
    reg_data |= osr_t & MSP870W_OSR_T_SET_MASK;

    ret = mspc870w_i2c_write(MSP870W_OSR_T_SET_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w write MSP870W_OSR_T_SET_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc870w_fifo_data_mode_set(msp870w_fifo_data_mode_t data)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc870w_i2c_read(MSP870W_FIFO_DATA_SEL_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read MSP870W_FIFO_DATA_SEL_REG failed,ret = %x", ret);
        goto error;
    }
    reg_data &= ~(MSP870W_FIFO_DATA_SEL_MASK);
    reg_data |= (data << 6) & MSP870W_FIFO_DATA_SEL_MASK;

    ret = mspc870w_i2c_write(MSP870W_FIFO_DATA_SEL_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w write MSP870W_FIFO_DATA_SEL_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc870w_set_fifo_mode(msp870w_fifo_mode_t fifo_mode)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc870w_i2c_read(MSP870W_FIFO_MODE_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read MSP870W_FIFO_MODE_REG failed,ret = %x", ret);
        goto error;
    }
    reg_data &= ~(MSP870W_FIFO_MODE_MASK);
    reg_data |= (fifo_mode << 6) & MSP870W_FIFO_MODE_MASK;

    ret = mspc870w_i2c_write(MSP870W_FIFO_MODE_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w write MSP870W_FIFO_MODE_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc870w_set_fifo_water_mark(uint8_t value)
{
    int ret = 0;
    uint8_t reg_data = 0;

    if (value >= MSP870W_MAX_FIFO_LEN) {
        value = MSP870W_MAX_FIFO_LEN;
    }

    ret = mspc870w_i2c_read(MSP870W_FIFO_WATERMARK_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read MSP870W_FIFO_WATERMARK_REG failed,ret = %x", ret);
        goto error;
    }
    reg_data &= ~(MSP870W_FIFO_WATERMARK_MASK);
    reg_data |= value & MSP870W_FIFO_WATERMARK_MASK;

    ret = mspc870w_i2c_write(MSP870W_FIFO_WATERMARK_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w write MSP870W_FIFO_WATERMARK_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc870w_get_fifo_buf_data_number(void)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc870w_i2c_read(MSP870W_FIFO_NUMBER_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read MSP870W_FIFO_NUMBER_REG failed,ret = %x", ret);
        goto error;
    }

    if (reg_data & MSP870W_FIFO_EMPTY_MASK) {
        return 0;
    }

    return reg_data & MSP870W_FIFO_NUMBER_MASK;

error:
    return 0;
}

__attribute__ ((unused)) static int mspc870w_reg_64_read(mspc870w_reg_64_value_t *value)
{
    int ret = 0;

    ret = mspc870w_i2c_read(MSP870W_REG_64, (uint8_t *)value, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read MSP870W_REG_64 failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

static int mspc870w_reg_64_write(mspc870w_reg_64_value_t value)
{
    int ret = 0;

    ret = mspc870w_i2c_write(MSP870W_REG_64, (uint8_t *)&value, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w write MSP870w_reg_64 failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc870w_int_func_config(mspc870w_reg_64_value_t value)
{
    return mspc870w_reg_64_write(value);
}

static int mspc870w_reg_65_read(mspc870w_reg_65_value_t *value)
{
    int ret = 0;

    ret = mspc870w_i2c_read(MSP870W_REG_65, (uint8_t *)value, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read MSP870W_REG_65 failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

__attribute__ ((unused))static int mspc870w_reg_65_write(mspc870w_reg_65_value_t value)
{
    int ret = 0;

    ret = mspc870w_i2c_write(MSP870W_REG_65, (uint8_t *)&value, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w write MSP870W_reg_65 failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc870w_get_int_flag(mspc870w_reg_65_value_t *value)
{
    return mspc870w_reg_65_read(value);
}

int mspc870w_read_fifo_data(uint8_t *data, uint8_t len)
{
    return mspc870w_i2c_read(MSP870W_FIFO_DATA_REG, data, len);
}

int mspc870w_read_pressure_raw_data(uint32_t *data)
{
    int ret = 0;

    uint8_t pressure_data[3];

    memset(pressure_data, 0x0, sizeof(pressure_data));

    ret = mspc870w_i2c_read(MSP870W_PRESSURE_DATA1_L_REG, &pressure_data[0], 3);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read MSP870W_PRESSURE_DATA1_L_REG failed,ret = %x", ret);
        goto error;
    }

    *data = ((pressure_data[0] << 16) | (pressure_data[1] << 8) | pressure_data[2]);

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc870w_read_temperature_raw_data(uint16_t *temp_raw)
{
    int ret = 0;

    uint8_t temperature_data[2];

    memset(temperature_data, 0x0, sizeof(temperature_data));

    ret = mspc870w_i2c_read(MSP870W_TEMP_DATA0_H_REG, &temperature_data[0], 2);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read MSP870_TEMP_DATA0_H_REG failed,ret = %x", ret);
        goto error;
    }

    *temp_raw = (temperature_data[0] << 8) | temperature_data[1];

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc870w_read_temperature_data(msp870w_temperature_polarity_t *polarity, float *data)
{
    int ret = 0;
    uint16_t temp_raw = 0;
    uint8_t temperature_data[2];

    ret = mspc870w_i2c_read(MSP870W_TEMP_DATA0_H_REG, temperature_data, 2);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w read MSP870W_TEMP_DATA0_H_REG failed,ret = %x", ret);
        goto error;
    }
    ret = mspc870w_read_temperature_raw_data(&temp_raw);
    if (ret) {
        goto error;
    }

    if (temp_raw & 0x8000) {
        *polarity = NEGATIVE_TEMPERATURE;
        *data = (float)(temp_raw) / 128.0f;
    }
    else {
        *polarity = POSITIVE_TEMPERATURE;
        *data = (float)(temp_raw - 32768) / 128.0f;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc870w_read_otp_cfg_data(uint8_t *data, uint8_t len)
{
    int ret = 0;

    if (!data) {
        goto error;
    }

    ret = mspc870w_i2c_read(MSP870W_OPT_REG_START, data, len);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w mspc870w_read_otp_cfg_data failed\n");
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

#if 0
void mspc870w_dump_reg(void)
{
    uint8_t reg_5A = 0;
    uint8_t reg_5B = 0;
    uint8_t reg_5C = 0;
    uint8_t reg_5D = 0;
    uint8_t reg_62 = 0;
    uint8_t reg_63 = 0;
    uint8_t reg_64 = 0;
    uint8_t reg_65 = 0;

    mspc870w_i2c_read(0x5A, &reg_5A, 1);
    mspc870w_i2c_read(0x5B, &reg_5B, 1);
    mspc870w_i2c_read(0x5C, &reg_5C, 1);
    mspc870w_i2c_read(0x5D, &reg_5D, 1);
    mspc870w_i2c_read(0x62, &reg_62, 1);
    mspc870w_i2c_read(0x63, &reg_63, 1);
    mspc870w_i2c_read(0x64, &reg_64, 1);
    mspc870w_i2c_read(0x65, &reg_65, 1);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc870w 0x5A = %x, 0x5B = %x, 0x5C = %x, 0x5D = %x, reg_62 = %x, reg_63 = %x, reg_64 = %x, reg_65 = %x\n", reg_5A, reg_5B, reg_5C, reg_5D, reg_62, reg_63, reg_64, reg_65);
}
#endif

#endif
