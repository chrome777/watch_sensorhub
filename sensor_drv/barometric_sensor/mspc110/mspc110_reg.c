#include "mspc110_reg.h"
#include "mspc110_drv.h"
#include "sensor_board_api.h"

#ifdef USE_BARO_SENSOR_MSPC110

static int mspc110_i2c_write(uint8_t reg, uint8_t *data, uint16_t len)
{
    return sensor_i2c_write(msp110_sensor.info->hardware_info->i2c_dev, msp110_sensor.info->hardware_info->slave_addr, reg, data, len);
}

static int mspc110_i2c_read(uint8_t reg, uint8_t *data, uint16_t len)
{
    return sensor_i2c_read(msp110_sensor.info->hardware_info->i2c_dev, msp110_sensor.info->hardware_info->slave_addr, reg, data, len);
}

int mspc110_read_chip_id(uint8_t *chip_id)
{
    int ret = 0;

    ret = mspc110_i2c_read(MSP110_ID_REG, chip_id, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110 read chip id failed, ret = %x", ret);
        goto error;
    }

    if (*chip_id != MSP110_ID_VALUE) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110 read chip id error, chip_id = %x", *chip_id);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_software_reset(void)
{
    int ret = 0;
    uint8_t reg_data = MSP110_SOFTWARE_SET_MASK;

    ret = mspc110_i2c_write(MSP110_SOFTWARE_SET_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100_software_reset failed,ret = %x", ret);
    }

    return ret;
}

int mspc110_work_mode_set(msp110_work_mode_t mode)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc110_i2c_read(MSP110_MODE_SEL_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 read MSP110_MODE_SEL_REG failed,ret = %x", ret);
        goto error;
    }
    reg_data &= ~(MSP110_MODE_SEL_MASK);
    reg_data |= (mode << 4) & MSP110_MODE_SEL_MASK;

    ret = mspc110_i2c_write(MSP110_MODE_SEL_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 write MSP110_MODE_SEL_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_work_odr_set(msp110_odr_t odr)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc110_i2c_read(MSP110_ODR_SET_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 read MSP110_ODR_SET_REG failed,ret = %x", ret);
        goto error;
    }
    reg_data &= ~(MSP110_ODR_SET_MASK);
    reg_data |= odr & MSP110_ODR_SET_MASK;

    ret = mspc110_i2c_write(MSP110_ODR_SET_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 write MSP110_ODR_SET_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_start_measure(msp110_work_mode_t mode)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc110_work_mode_set(mode);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110_work_mode_set failed,ret = %x", ret);
        goto error;
    }

    ret = mspc110_i2c_read(MSP110_START_MEASURE_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 read MSP110_START_MEASURE_REG failed,ret = %x", ret);
        goto error;
    }

    if (mode == CONTINUOUS_TEMPPREATURE_PRESSURE) { /* 根据厂商提供的fifo应用说明文档,连续模式下不设置SOC bit8为1 */
        reg_data &= ~MSP110_START_MEASURE_MASK;
    }
    else {
        reg_data |= MSP110_START_MEASURE_MASK;
    }

    ret = mspc110_i2c_write(MSP110_START_MEASURE_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 write MSP110_START_MEASURE_REG failed,ret = %x", ret);
        goto error;
    }

    /* 根据网上查询信息 穿戴设备设置气压计的过采样率一般设置2048-4096 */
    ret = mspc110_osr_p_set(MSP_2048x);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 write mspc110_osr_p_set failed,ret = %x", ret);
        goto error;
    }

    /* 根据网上查询信息 穿戴设备设置气压计的过采样率一般设置2048-4096 */
    ret = mspc110_osr_t_set(MSP_2048x);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 write mspc110_osr_t_set failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_osr_p_set(msp110_osr_p_t osr_p)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc110_i2c_read(MSP110_OSR_P_SET_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 read MSP110_OSR_P_SET_REG failed,ret = %x", ret);
        goto error;
    }
    reg_data &= ~(MSP110_OSR_P_SET_MASK);
    reg_data |= (osr_p << 3) & MSP110_OSR_P_SET_MASK;

    ret = mspc110_i2c_write(MSP110_OSR_P_SET_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 write MSP110_OSR_P_SET_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_osr_t_set(msp110_osr_t_t osr_t)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc110_i2c_read(MSP110_OSR_T_SET_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 read MSP110_OSR_T_SET_REG failed,ret = %x", ret);
        goto error;
    }
    reg_data &= ~(MSP110_OSR_T_SET_MASK);
    reg_data |= osr_t & MSP110_OSR_T_SET_MASK;

    ret = mspc110_i2c_write(MSP110_OSR_T_SET_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 write MSP110_OSR_T_SET_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_fifo_data_mode_set(msp110_fifo_data_mode_t data)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc110_i2c_read(MSP110_FIFO_DATA_SEL_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 read MSP110_FIFO_DATA_SEL_REG failed,ret = %x", ret);
        goto error;
    }
    reg_data &= ~(MSP110_FIFO_DATA_SEL_MASK);
    reg_data |= (data << 6) & MSP110_FIFO_DATA_SEL_MASK;

    ret = mspc110_i2c_write(MSP110_FIFO_DATA_SEL_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 write MSP110_FIFO_DATA_SEL_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

/* 以下函数的接口功能暂时未使用到，先使用#if 0注释掉 */
#if 0
static int mspc110_reg_5d_read(mspc110_reg_5d_value_t *value)
{
    int ret = 0;

    ret = mspc110_i2c_read(MSP110_REG_5D, (uint8_t *)value, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 read MSP110_REG_5D failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

static int mspc110_reg_5d_write(mspc110_reg_5d_value_t value)
{
    int ret = 0;

    ret = mspc110_i2c_write(MSP110_REG_5D, (uint8_t *)&value, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 write MSP110_REG_5D failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_auto_ref_p_enable(bool enable)
{
    int ret = 0;
    mspc110_reg_5d_value_t value;

    ret = mspc110_reg_5d_read(&value);
    if (ret) {
        goto error;
    }

    value.auto_refp = enable;

    ret = mspc110_reg_5d_write(value);
    if (ret) {
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_auto_ref_p_reset(void)
{
    int ret = 0;

    mspc110_reg_5d_value_t value;

    ret = mspc110_reg_5d_read(&value);
    if (ret) {
        goto error;
    }

    value.rst_arp = 1;

    ret = mspc110_reg_5d_write(value);
    if (ret) {
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_auto_zero_enable(bool enable)
{
    int ret = 0;

    mspc110_reg_5d_value_t value;

    ret = mspc110_reg_5d_read(&value);
    if (ret) {
        goto error;
    }

    value.auto_zero = enable;

    ret = mspc110_reg_5d_write(value);
    if (ret) {
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_auto_zero_reset(void)
{
    int ret = 0;

    mspc110_reg_5d_value_t value;

    ret = mspc110_reg_5d_read(&value);
    if (ret) {
        goto error;
    }

    value.rst_az = 1;

    ret = mspc110_reg_5d_write(value);
    if (ret) {
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_diff_enable(bool enable)
{
    int ret = 0;

    mspc110_reg_5d_value_t value;

    ret = mspc110_reg_5d_read(&value);
    if (ret) {
        goto error;
    }

    value.diff_en = enable;

    ret = mspc110_reg_5d_write(value);
    if (ret) {
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_lir_enable(bool enable)
{
    int ret = 0;

    mspc110_reg_5d_value_t value;

    ret = mspc110_reg_5d_read(&value);
    if (ret) {
        goto error;
    }

    value.lir = enable;

    ret = mspc110_reg_5d_write(value);
    if (ret) {
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_set_pressure_threshold_value(uint16_t value)
{
    int ret = 0;
    uint8_t data_h = (value >> 8) & 0x7f;
    uint8_t data_l = value & 0xff;

    ret = mspc110_i2c_write(MSP110_THS_PRESSURE_H_REG, &data_h, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110_i2c_write MSP110_THS_PRESSURE_H_REG failed,ret = %x", ret);
        goto error;
    }

    ret = mspc110_i2c_write(MSP110_THS_PRESSURE_L_REG, &data_l, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110_i2c_write MSP110_THS_PRESSURE_L_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_set_pressure_threshold_ref_value(uint16_t value)
{
    int ret = 0;
    uint8_t data_h = (value >> 8) & 0xff;
    uint8_t data_l = value & 0xff;

    ret = mspc110_i2c_write(MSP110_REF_PRESSURE_H_REG, &data_h, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110_i2c_write MSP110_THS_PRESSURE_H_REG failed,ret = %x", ret);
        goto error;
    }

    ret = mspc110_i2c_write(MSP110_REF_PRESSURE_L_REG, &data_l, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110_i2c_write MSP110_THS_PRESSURE_L_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}
#endif

int mspc110_set_fifo_mode(msp110_fifo_mode_t fifo_mode)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc110_i2c_read(MSP110_FIFO_MODE_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 read MSP110_FIFO_MODE_REG failed,ret = %x", ret);
        goto error;
    }
    reg_data &= ~(MSP110_FIFO_MODE_MASK);
    reg_data |= (fifo_mode << 6) & MSP110_FIFO_MODE_MASK;

    ret = mspc110_i2c_write(MSP110_FIFO_MODE_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 write MSP110_FIFO_MODE_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_set_fifo_water_mark(uint8_t value)
{
    int ret = 0;
    uint8_t reg_data = 0;

    if (value >= MSP110_MAX_FIFO_LEN) {
        value = MSP110_MAX_FIFO_LEN;
    }

    ret = mspc110_i2c_read(MSP110_FIFO_WATERMARK_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 read MSP110_FIFO_WATERMARK_REG failed,ret = %x", ret);
        goto error;
    }
    reg_data &= ~(MSP110_FIFO_WATERMARK_MASK);
    reg_data |= value & MSP110_FIFO_WATERMARK_MASK;

    ret = mspc110_i2c_write(MSP110_FIFO_WATERMARK_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 write MSP110_FIFO_WATERMARK_REG failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_get_fifo_buf_data_number(void)
{
    int ret = 0;
    uint8_t reg_data = 0;

    ret = mspc110_i2c_read(MSP110_FIFO_NUMBER_REG, &reg_data, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 read MSP110_FIFO_EMPTY_REG failed,ret = %x", ret);
        goto error;
    }

    if (reg_data & MSP110_FIFO_EMPTY_MASK) {
        return 0;
    }

    return reg_data & MSP110_FIFO_NUMBER_MASK;

error:
    return 0;
}

__attribute__ ((unused)) static int mspc110_reg_64_read(mspc110_reg_64_value_t *value)
{
    int ret = 0;

    ret = mspc110_i2c_read(MSP110_REG_64, (uint8_t *)value, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 read MSP110_REG_64 failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

static int mspc110_reg_64_write(mspc110_reg_64_value_t value)
{
    int ret = 0;

    ret = mspc110_i2c_write(MSP110_REG_64, (uint8_t *)&value, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 write MSP110_reg_64 failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_int_func_config(mspc110_reg_64_value_t value)
{
    return mspc110_reg_64_write(value);
}

static int mspc110_reg_65_read(mspc110_reg_65_value_t *value)
{
    int ret = 0;

    ret = mspc110_i2c_read(MSP110_REG_65, (uint8_t *)value, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 read MSP110_REG_65 failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

__attribute__ ((unused))static int mspc110_reg_65_write(mspc110_reg_65_value_t value)
{
    int ret = 0;

    ret = mspc110_i2c_write(MSP110_REG_65, (uint8_t *)&value, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 write MSP110_reg_65 failed,ret = %x", ret);
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_get_int_flag(mspc110_reg_65_value_t *value)
{
    return mspc110_reg_65_read(value);
}

int mspc110_read_fifo_data(uint8_t *data, uint8_t len)
{
    return mspc110_i2c_read(MSP110_FIFO_DATA_REG, data, len);
}

int mspc110_read_pressure_raw_data(uint32_t *data)
{
    int ret = 0;

    uint8_t pressure_data[3];

    memset(pressure_data, 0x0, sizeof(pressure_data));

    ret = mspc110_i2c_read(MSP110_PRESSURE_DATA1_L_REG, &pressure_data[0], 3);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 read MSP110_PRESSURE_DATA1_L_REG failed,ret = %x", ret);
        goto error;
    }

    *data = ((pressure_data[0] << 16) | (pressure_data[1] << 8) | pressure_data[2]);

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_read_temperature_raw_data(uint16_t *temp_raw)
{
    int ret = 0;

    uint8_t temperature_data[2];

    memset(temperature_data, 0x0, sizeof(temperature_data));

    ret = mspc110_i2c_read(MSP110_TEMP_DATA0_H_REG, &temperature_data[0], 2);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 read MSP110_TEMP_DATA0_H_REG failed,ret = %x", ret);
        goto error;
    }

    *temp_raw = (temperature_data[0] << 8) | temperature_data[1];

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

int mspc110_read_temperature_data(msp110_temperature_polarity_t *polarity, float *data)
{
    int ret = 0;
    uint16_t temp_raw = 0;
    uint8_t temperature_data[2];

    ret = mspc110_i2c_read(MSP110_TEMP_DATA0_H_REG, temperature_data, 2);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc100 read MSP110_TEMP_DATA0_H_REG failed,ret = %x", ret);
        goto error;
    }
    ret = mspc110_read_temperature_raw_data(&temp_raw);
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

int mspc110_read_otp_cfg_data(uint8_t *data, uint8_t len)
{
    int ret = 0;

    if (!data) {
        goto error;
    }

    ret = mspc110_i2c_read(MSPC110_OPT_REG_START, data, len);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110 mspc110_read_otp_cfg_data failed\n");
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

#if 0
void mspc110_dump_reg(void)
{
    uint8_t reg_5A = 0;
    uint8_t reg_5B = 0;
    uint8_t reg_5C = 0;
    uint8_t reg_5D = 0;
    uint8_t reg_62 = 0;
    uint8_t reg_63 = 0;
    uint8_t reg_64 = 0;
    uint8_t reg_65 = 0;

    mspc110_i2c_read(0x5A, &reg_5A, 1);
    mspc110_i2c_read(0x5B, &reg_5B, 1);
    mspc110_i2c_read(0x5C, &reg_5C, 1);
    mspc110_i2c_read(0x5D, &reg_5D, 1);
    mspc110_i2c_read(0x62, &reg_62, 1);
    mspc110_i2c_read(0x63, &reg_63, 1);
    mspc110_i2c_read(0x64, &reg_64, 1);
    mspc110_i2c_read(0x65, &reg_65, 1);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110 0x5A = %x, 0x5B = %x, 0x5C = %x, 0x5D = %x, reg_62 = %x, reg_63 = %x, reg_64 = %x, reg_65 = %x\n", reg_5A, reg_5B, reg_5C, reg_5D, reg_62, reg_63, reg_64, reg_65);
}
#endif

#endif
