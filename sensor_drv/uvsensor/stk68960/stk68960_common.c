#include "stk68960_common.h"
#include "uv_sensor_list.h"

#if defined(USE_UV_SENSOR_STK68960_ALS) || defined(USE_UV_SENSOR_STK68960_UV)

static uint16_t g_stk68960_it_code;
static uint32_t g_stk68960_it_us;

static stk68960_gain_t g_stk68960_gain_uv;
static stk68960_gain_t g_stk68960_gain_clear;
static stk68960_gain_t g_stk68960_gain_ir;
static stk68960_gain_t g_stk68960_gain_dummy;

static int32_t stk68960_platform_i2c_read(uint8_t reg, uint8_t *buf, uint32_t len)
{
    if (!buf) {
        return IOT_ERR_S_FAILURE;
    }

    return sensor_i2c_read(UV_SENSOR_I2C_INDEX, STK68960_I2C_ADDR_7BIT, reg, buf, len);
}

static int32_t stk68960_platform_i2c_write(uint8_t reg, const uint8_t *buf, uint32_t len)
{
    if (!buf) {
        return IOT_ERR_S_FAILURE;
    }

    return sensor_i2c_write(UV_SENSOR_I2C_INDEX, STK68960_I2C_ADDR_7BIT, reg, buf, len);
}

static uint16_t stk68960_u16(uint8_t h, uint8_t l)
{
    return ((uint16_t)h << 8) | l;
}

uint32_t stk68960_gain_multiple(stk68960_gain_t gain)
{
    if (gain > STK68960_GAIN_X4096) {
        return 1U;
    }

    return (uint32_t)1U << (uint8_t)gain;
}

uint16_t stk68960_it_code_from_us(uint32_t it_us)
{
    uint32_t code;

    if (it_us <= STK68960_IT_UNIT_US) {
        return 0;
    }

    code = (it_us + STK68960_IT_UNIT_US - 1U) / STK68960_IT_UNIT_US;
    if (code == 0U) {
        code = 1U;
    }

    code -= 1U;

    if (code > STK68960_IT_MAX_CODE) {
        code = STK68960_IT_MAX_CODE;
    }

    return (uint16_t)code;
}

uint32_t stk68960_it_us_from_code(uint16_t it_code)
{
    it_code &= STK68960_IT_MAX_CODE;
    return STK68960_IT_UNIT_US * ((uint32_t)it_code + 1);
}

int32_t stk68960_read_reg(uint8_t reg, uint8_t *val)
{
    if (!val) {
        return IOT_ERR_S_FAILURE;
    }

    return stk68960_platform_i2c_read(reg, val, 1);
}

int32_t stk68960_write_reg(uint8_t reg, uint8_t val)
{
    return stk68960_platform_i2c_write(reg, &val, 1);
}

int32_t stk68960_update_bits(uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t old_val;
    uint8_t new_val;
    int32_t ret;

    ret = stk68960_read_reg(reg, &old_val);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    new_val = (old_val & (uint8_t)(~mask)) | (val & mask);
    if (new_val == old_val) {
        return IOT_ERR_S_SUCCESS;
    }

    return stk68960_write_reg(reg, new_val);
}

int32_t stk68960_soft_reset(void)
{
    int32_t ret;

    ret = stk68960_write_reg(STK68960_REG_SOFT_RESET, 0x5A);
    if (ret) {
        return ret;
    }

    sensor_delay_ms(2);

    return IOT_ERR_S_SUCCESS;
}

int32_t stk68960_check_chip_id(void)
{
    uint8_t pid = 0;
    int32_t ret;

    ret = stk68960_read_reg(STK68960_REG_PID, &pid);
    if (ret != IOT_ERR_S_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read pid failed ret=%d", __func__, ret);
        return ret;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "%s pid=0x%02X", __func__, pid);

    if (pid != STK68960_PID_VALUE) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s invalid pid expect=0x%02X actual=0x%02X",
                      __func__,
                      STK68960_PID_VALUE,
                      pid);
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

int32_t stk68960_enable_als(uint8_t enable)
{
    uint8_t value = 0;

    if (enable) {
        value = STK68960_STATE_EN_ALS;
    } else {
        value = 0;
    }

    return stk68960_update_bits(STK68960_REG_STATE,
                                STK68960_STATE_EN_ALS,
                                value);
}

int32_t stk68960_shutdown(void)
{
    return stk68960_update_bits(STK68960_REG_STATE,
                                STK68960_STATE_EN_ALS | STK68960_STATE_EN_WAIT,
                                0);
}

int32_t stk68960_config_continuous_mode(void)
{
    return stk68960_update_bits(STK68960_REG_STATE,
                                STK68960_STATE_EN_ALS | STK68960_STATE_EN_WAIT,
                                STK68960_STATE_EN_ALS);
}

int32_t stk68960_set_gain(stk68960_gain_t uv_gain,
                          stk68960_gain_t clear_gain,
                          stk68960_gain_t ir_gain,
                          stk68960_gain_t dummy_gain)
{
    uint8_t val;
    int32_t ret;

    if ((uv_gain > STK68960_GAIN_X4096) ||
        (clear_gain > STK68960_GAIN_X4096) ||
        (ir_gain > STK68960_GAIN_X4096) ||
        (dummy_gain > STK68960_GAIN_X4096)) {
        return IOT_ERR_S_FAILURE;
    }

    /*
     * 0x01 bit[3:0] = ALS1 / UV gain.
     */
    ret = stk68960_write_reg(STK68960_REG_ALS_DGAIN1,
                             (uint8_t)uv_gain & 0x0F);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    /*
     * 0x02 bit[7:4] = ALS2 / Clear gain.
     * 0x02 bit[3:0] = ALS3 / IR gain.
     */
    val = (((uint8_t)clear_gain & 0x0F) << 4) |
          ((uint8_t)ir_gain & 0x0F);

    ret = stk68960_write_reg(STK68960_REG_ALS_DGAIN2, val);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    /*
     * 0x03 bit[3:0] = ALS4 / Dummy gain.
     */
    ret = stk68960_write_reg(STK68960_REG_ALS_DGAIN3,
                             (uint8_t)dummy_gain & 0x0F);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    g_stk68960_gain_uv = uv_gain;
    g_stk68960_gain_clear = clear_gain;
    g_stk68960_gain_ir = ir_gain;
    g_stk68960_gain_dummy = dummy_gain;

    return IOT_ERR_S_SUCCESS;
}

int32_t stk68960_set_gain_all(stk68960_gain_t gain)
{
    return stk68960_set_gain(gain, gain, gain, gain);
}

int32_t stk68960_set_it(uint32_t it_us)
{
    uint16_t it_code;
    uint8_t buf[2];

    it_code = stk68960_it_code_from_us(it_us);
    buf[0] = (uint8_t)((it_code >> 8) & 0x3F);
    buf[1] = (uint8_t)(it_code & 0xFF);

    if (stk68960_platform_i2c_write(STK68960_REG_IT_ALS_H,
                                    buf,
                                    2U) != IOT_ERR_S_SUCCESS) {
        return IOT_ERR_S_FAILURE;
    }

    g_stk68960_it_code = it_code;
    g_stk68960_it_us = stk68960_it_us_from_code(it_code);

    return IOT_ERR_S_SUCCESS;
}

int32_t stk68960_common_init(uint32_t it_us, stk68960_gain_t gain)
{
    int32_t ret;
    /*
     * Gain and integration time must be configured before EN_ALS.
     */
    ret = stk68960_enable_als(1);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = stk68960_set_gain_all(gain);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = stk68960_set_it(it_us);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = stk68960_config_continuous_mode();
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    sensor_delay_ms((g_stk68960_it_us + 999U) / 1000U + 2U);

    return IOT_ERR_S_SUCCESS;
}

int32_t stk68960_get_flag(uint8_t *flag)
{
    if (!flag) {
        return IOT_ERR_S_FAILURE;
    }

    return stk68960_read_reg(STK68960_REG_FLAG, flag);
}

int32_t stk68960_wait_data_ready(uint32_t timeout_ms)
{
    uint8_t flag = 0;

    while (timeout_ms > 0U) {
        if (stk68960_get_flag(&flag) != IOT_ERR_S_SUCCESS) {
            return IOT_ERR_S_FAILURE;
        }

        if ((flag & STK68960_FLAG_ALS_DR) != 0U) {
            return IOT_ERR_S_SUCCESS;
        }

        sensor_delay_ms(1);
        timeout_ms--;
    }

    return IOT_ERR_S_FAILURE;
}

int32_t stk68960_read_all_raw(stk68960_raw_data_t *raw)
{
    uint8_t buf[I2C_DMA_MIN_BUF_SIZE] __attribute__((aligned(__DMA_ALIGNED_LINE_SIZE)));

    if (!raw) {
        return IOT_ERR_S_FAILURE;
    }

    /*
     * Sequentially read ALS1_H ~ ALS4_L.
     * Reading ALS1 locks data. Reading ALS4 unlocks data.
     */
    if (stk68960_platform_i2c_read(STK68960_REG_DATA_ALS1_H,
                                   buf,
                                   8) != IOT_ERR_S_SUCCESS) {
        return IOT_ERR_S_FAILURE;
    }

    raw->uv = stk68960_u16(buf[0], buf[1]);
    raw->clear = stk68960_u16(buf[2], buf[3]);
    raw->ir = stk68960_u16(buf[4], buf[5]);
    raw->dummy = stk68960_u16(buf[6], buf[7]);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "uv = %d, clear = %d, ir = %d, dummy = %d\n",
                      raw->uv, raw->clear, raw->ir, raw->dummy);

    return IOT_ERR_S_SUCCESS;
}

int32_t stk68960_read_channel_raw(stk68960_channel_t ch, uint16_t *raw)
{
    stk68960_raw_data_t all;

    if (!raw) {
        return IOT_ERR_S_FAILURE;
    }

    if (stk68960_read_all_raw(&all) != IOT_ERR_S_SUCCESS) {
        return IOT_ERR_S_FAILURE;
    }

    switch (ch) {
        case STK68960_CH_UV:
            *raw = all.uv;
            break;

        case STK68960_CH_CLEAR:
            *raw = all.clear;
            break;

        case STK68960_CH_IR:
            *raw = all.ir;
            break;

        case STK68960_CH_DUMMY:
            *raw = all.dummy;
            break;

        default:
            return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}
#endif

