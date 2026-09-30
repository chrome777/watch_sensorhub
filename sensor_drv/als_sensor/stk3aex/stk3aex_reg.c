#include "stk3aex_reg.h"
#include "stk3aex_drv.h"

#ifdef USE_ALS_SENSOR_STK3AEX

static unsigned int STK_REG_READ(struct stk3aex_data *alps_data, unsigned char reg_addr, unsigned char *data)
{
    unsigned int ret = 0;

    ret = sensor_i2c_read(stk3aex_als_sensor.info->hardware_info->i2c_dev, alps_data->i2c_addr, reg_addr, data, 1);

    return ret;
}

static unsigned int STK_REG_WRITE(struct stk3aex_data *alps_data, unsigned char reg_addr, unsigned char data)
{
    unsigned int ret = 0;

    ret = sensor_i2c_write(stk3aex_als_sensor.info->hardware_info->i2c_dev, alps_data->i2c_addr, reg_addr, &data, 1);

    return ret;
}

static unsigned int STK_REG_WRITE_BLOCK(struct stk3aex_data *alps_data, unsigned char reg_addr, unsigned char *data, unsigned int len)
{
    unsigned int ret = 0;

    ret = sensor_i2c_write(stk3aex_als_sensor.info->hardware_info->i2c_dev, alps_data->i2c_addr, reg_addr, data, len);

    return ret;
}

static unsigned int STK_REG_READ_BLOCK(struct stk3aex_data *alps_data, unsigned char reg_addr, unsigned int len, unsigned char *data)
{
    unsigned int ret = 0;

    ret = sensor_i2c_read(stk3aex_als_sensor.info->hardware_info->i2c_dev, alps_data->i2c_addr, reg_addr, data, len);

    return ret;
}

/* ****************************************************
* System control function
* ****************************************************/
int stk3aex_get_alsps_state(struct stk3aex_data *alps_data)
{
    int ret = 0;
    uint8_t value = 0;

    ret = STK_REG_READ(alps_data, STK_STATE_REG, &value);
    if (!ret) {
        if (value & 0x01) {
            alps_data->state_val = 1;
        }
    }

    return ret;
}

int stk3aex_read_flag_value(struct stk3aex_data *alps_data)
{
    int ret = 0;
    uint8_t value = 0;

    ret = STK_REG_READ(alps_data, STK_FLAG_REG, &value);
    if (!ret) {
        if (value & 0x80) {
            alps_data->als_rdy = 1;
        }
    }

    return ret;
}

#ifdef STK_ALS_AGC_ENABLE
static uint32_t stk3aex_pow(uint32_t base, uint8_t exp)
{
    uint32_t result = 1;

    while (exp) {
        if (exp & 1) {
            result *= base;
        }
        exp >>= 1;
        base *= base;
    }
    return result;
}

#endif

#ifdef STK3AEX_ALS_ENABLE
/* ****************************************************
* ALS function
* ****************************************************/
#ifdef ALS_MID_FIR
static void stk3aex_als_bubble_sort(uint16_t *sort_array, uint8_t size_n)
{
    int i, j, tmp;

    for (i = 1; i < size_n; i++) {
        tmp = sort_array[i];
        j = i - 1;

        while (j >= 0 && sort_array[j] > tmp) {
            sort_array[j + 1] = sort_array[j];
            j = j - 1;
        }

        sort_array[j + 1] = tmp;
    }
}

static void stk3aex_als_recal_filter(struct stk3aex_data *alps_data, uint16_t *channel_data)
{
    if (alps_data->als_data_filter.number < STK_ALS_MID_FIR_LEN) {
        alps_data->als_data_filter.raw[alps_data->als_data_filter.number] = *channel_data;
        alps_data->als_data_filter.number++;
        alps_data->als_data_filter.index++;
    }
    else {
        uint8_t index;
        uint16_t mid_als;
        uint16_t cpraw[STK_ALS_MID_FIR_LEN] = { 0 };
        index = alps_data->als_data_filter.index % alps_data->als_data_filter.number;
        alps_data->als_data_filter.raw[index] = *channel_data;
        alps_data->als_data_filter.index++;
        memcpy(cpraw, alps_data->als_data_filter.raw, sizeof(cpraw));
        stk3aex_als_bubble_sort(cpraw, sizeof(cpraw) / sizeof(cpraw[0]));
        mid_als = cpraw[STK_ALS_MID_FIR_LEN / 2];
        *channel_data = mid_als;
    }
}

#endif

int stk3aex_set_als_power_on(struct stk3aex_data *alps_data, uint8_t State)
{
    uint8_t txBuf = 0;

    alps_data->alsPowerOn = true;
    txBuf = State | STK_STATE_EN_ALS_MASK;
#ifdef ALS_MID_FIR
    alps_data->als_data_filter.number = 0;
    alps_data->als_data_filter.index = 0;
#endif
    return STK_REG_WRITE(alps_data, STK_STATE_REG, txBuf);
}

int stk3aex_set_als_power_off(struct stk3aex_data *alps_data, uint8_t State)
{
    uint8_t txBuf = 0;

    alps_data->alsPowerOn = false;
    txBuf = State & ~STK_STATE_EN_ALS_MASK;
    return STK_REG_WRITE(alps_data, STK_STATE_REG, txBuf);
}

int stk3aex_set_manual_gain_mode(struct stk3aex_data *alps_data)
{
    uint8_t txBuf = 0x01;

    return STK_REG_WRITE(alps_data, STK_AGC_CTRL2_REG, txBuf);
}

int stk3aex_set_it_slow(struct stk3aex_data *alps_data)
{
    uint8_t txBuf[2] = { 0 };

    txBuf[0] = STK_IT_H(STK_ALS_IT_25MS);
    txBuf[1] = STK_IT_L(STK_ALS_IT_25MS);
    return STK_REG_WRITE_BLOCK(alps_data, STK_IT_SLOW1_REG, txBuf, 2);
}

int stk3aex_get_power_status(struct stk3aex_data *alps_data)
{
    int ret = 0;
    uint8_t value = 0;

    ret = STK_REG_READ(alps_data, STK_FLKCTRL_REG, &value);
    if (!ret) {
        if (value & 0x01) {
            alps_data->alsPowerOn = 1;
        }
    }

    return ret;
}

int stk3aex_set_power_mode(struct stk3aex_data *alps_data, uint8_t power_state)
{
#ifdef STK_FIFO_ENABLE
    return STK_REG_WRITE(alps_data, STK_FLKCTRL_REG, power_state | STK3AEX_ALS_FAST_MODE);
#else
    return STK_REG_WRITE(alps_data, STK_FLKCTRL_REG, power_state & (~STK3AEX_ALS_FAST_MODE));
#endif
}

#ifdef STK_FIFO_ENABLE
int stk3aex_get_fifo_status(struct stk3aex_data *alps_data)
{
    int ret = 0;
    uint8_t value = 0;

    ret = STK_REG_READ(alps_data, STK_FIFO_CTRL1_REG, &value);
    if (!ret) {
        value &= 0xB0;
        alps_data->fifo_ctrl1_status = value;
    }

    return ret;
}

int stk3aex_set_fifoctrl1(struct stk3aex_data *alps_data)
{
    return STK_REG_WRITE(alps_data, STK_FIFO_CTRL1_REG, alps_data->fifo_ctrl1_status);
}

int stk3aex_fifo_enable(struct stk3aex_data *alps_data, uint8_t status)
{
    STK_REG_WRITE(alps_data, 0x69, 0x30);

    alps_data->fifo_ctrl1_status = status | STK3AEX_FIFO_MODE_STREAM;
    return STK_REG_WRITE(alps_data, STK_FIFO_CTRL1_REG, alps_data->fifo_ctrl1_status);
}

int stk3aex_fifo_disable(struct stk3aex_data *alps_data, uint8_t status)
{
    STK_REG_WRITE(alps_data, 0x69, 0x00);

    alps_data->fifo_ctrl1_status = status & (~STK3AEX_FIFO_MODE_STREAM);
    alps_data->fifo_data_ready = false;
    return STK_REG_WRITE(alps_data, STK_FIFO_CTRL1_REG, alps_data->fifo_ctrl1_status);
}

int stk3aex_read_fifo_fcnt(struct stk3aex_data *alps_data)
{
    int ret = 0;
    uint8_t value[2];

    ret = STK_REG_READ_BLOCK(alps_data, STK_FIFO_FCNT1_REG, 2, value);
    if (!ret) {
        alps_data->fifo_frame_cnt = (value[0] & 0x01 << 8) | value[1];
    }

    return ret;
}

int stk3aex_read_fifo_data(struct stk3aex_data *alps_data, uint8_t *data)
{
    alps_data->fifo_frame_cnt = (data[0] << 8) | data[1];
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "fifo_frame_cnt = %d", alps_data->fifo_frame_cnt);

    if (alps_data->fifo_frame_cnt >= STK_FIFO_I2C_READ_FRAME) {
        alps_data->fifo_frame_cnt = STK_FIFO_I2C_READ_FRAME;
    }

    if (alps_data->fifo_frame_cnt < STK_FIFO_I2C_READ_FRAME_TARGET) {
        alps_data->fifo_read_bytes = 0;
        alps_data->fifo_frame_cnt = 0;
        return 2;
    }
    else {
        alps_data->fifo_read_bytes = alps_data->fifo_frame_cnt * alps_data->fifo_frame_byte;
        return STK_REG_READ_BLOCK(alps_data, STK_FIFO_OUT_REG, alps_data->fifo_read_bytes, alps_data->fifo_raw_buf);
    }
}

static void fifo_data_avg(struct stk3aex_data *alps_data, uint16_t *als0_raw_data, uint16_t *als1_raw_data)
{
    uint32_t als0_sum = 0, als1_sum = 0;
    uint16_t i;

    if (0 == alps_data->fifo_frame_cnt) {
        return;
    }

    for (i = 0; i < alps_data->fifo_frame_cnt; i++) {
        als0_sum += (alps_data->fifo_data0[i]);
        if (alps_data->fifo_data_type != STK_FIFO_SEL_DATA_ALS0) {
            als1_sum += (alps_data->fifo_data1[i]);
        }
    }

    *als0_raw_data = (uint16_t)(als0_sum / alps_data->fifo_frame_cnt);
    if (alps_data->fifo_data_type != STK_FIFO_SEL_DATA_ALS0) {
        *als1_raw_data = (uint16_t)(als1_sum / alps_data->fifo_frame_cnt);
    }
}

int stk3aex_get_fifo_value(struct stk3aex_data *alps_data)
{
    uint8_t *raw_data = alps_data->fifo_raw_buf;
    uint16_t *fifo_data0 = alps_data->fifo_data0;
    uint16_t *fifo_data1 = alps_data->fifo_data1;
    uint16_t i, offset;

    alps_data->fifo_data_ready = false;

    if (alps_data->fifo_read_bytes == 0) {
        return 0;
    }

    switch (alps_data->fifo_data_type) {
        case STK_FIFO_SEL_DATA_ALS0:
        case STK_FIFO_SEL_DATA_ALS1:
            for (i = 0, offset = 0; i < alps_data->fifo_frame_cnt; i++, offset += alps_data->fifo_frame_byte) {
                *(fifo_data0 + i) = (*(raw_data + offset) << 8 | *(raw_data + offset + 1)); /* als data or c data */
            }

            break;

        case STK_FIFO_SEL_DATA_ALS0_ALS1:
            for (i = 0, offset = 0; i < alps_data->fifo_frame_cnt; i++, offset += alps_data->fifo_frame_byte) {
                *(fifo_data0 + i) = (*(raw_data + offset) << 8 | *(raw_data + offset + 1));     /* als data */
                *(fifo_data1 + i) = (*(raw_data + offset + 2) << 8 | *(raw_data + offset + 3)); /* c data */
            }

            break;

        default:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, ": unavailable type");
            break;
    }

    alps_data->fifo_data_ready = true;
    return 0;
}

#endif

int stk3aex_get_agc_status(struct stk3aex_data *alps_data)
{
    int ret = 0;
    uint8_t value;

#ifdef STK_FIFO_ENABLE

    if (!alps_data->fifo_data_ready)
#else
    if (!alps_data->als_rdy)
#endif
    {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "data not ready");
        return 2;
    }

    ret = STK_REG_READ(alps_data, STK_DATA_AGC_REG, &value);
    if (!ret) {
        alps_data->als0_gain_ratio = ((value & 0xF0) >> 4) * 4096 / 255;
        alps_data->als1_gain_ratio = ((value & 0xF0) >> 4) * 4096 / 255;
    }

    return ret;
}

#ifdef STK_ALS_AGC_ENABLE
int stk3aex_get_agc_ctrl1(struct stk3aex_data *alps_data)
{
    int ret = 0;
    uint8_t value;

    ret = STK_REG_READ(alps_data, STK_AGC_CTRL1_REG, &value);

    return ret;
}

int stk3aex_agc_enable(struct stk3aex_data *alps_data, uint8_t Data)
{
    uint8_t Data_ = 0;

    Data_ = Data | STK_ALS_AGC_EN;
    if (alps_data->als1_sel) {
        Data_ = Data | (STK_ALS_AGC_EN >> 1);
    }
    return STK_REG_WRITE(alps_data, STK_AGC_CTRL1_REG, Data_);
}

int stk3aex_agc_disable(struct stk3aex_data *alps_data, uint8_t Data)
{
    uint8_t Data_ = 0;

    Data_ = Data & (~STK_ALS_AGC_EN);
    if (alps_data->als1_sel) {
        Data_ = Data & (~(STK_ALS_AGC_EN >> 1));
    }
    return STK_REG_WRITE(alps_data, STK_AGC_CTRL1_REG, Data_);
}

static uint32_t stk3aex_als0_agc_status(uint8_t i2c_value)
{
    uint8_t reg_value = 0;
    int32_t ratio = 0;

    reg_value = (i2c_value & 0xF0) >> 4;

    switch (reg_value) {
        case 1:
            ratio = 2;
            break;
        case 2:
        case 3:
        case 4:
        case 5:
        case 6:
        case 7:
        case 8:
            ratio = (reg_value + 2);
            break;
        case 9:
            ratio = 12;
            break;
        case 10:
            ratio = 14;
            break;
        case 11:
        case 12:
        case 13:
        case 14:
        case 15:
            ratio = (reg_value + 5);
            break;
        default:
            break;
    }
    return stk3aex_pow(2, 20 - ratio);
}

static uint32_t stk3aex_als1_agc_status(uint8_t i2c_value)
{
    uint8_t reg_value = 0;
    int32_t ratio = 0;

    reg_value = i2c_value & 0x0F;

    switch (reg_value) {
        case 1:
        case 2:
        case 3:
        case 4:
        case 5:
        case 6:
        case 7:
        case 8:
            ratio = (reg_value + 1);
            break;
        case 9:
            ratio = 11;
            break;
        case 10:
            ratio = 13;
            break;
        case 11:
        case 12:
        case 13:
        case 14:
        case 15:
            ratio = (reg_value + 4);
            break;
        default:
            break;
    }
    return stk3aex_pow(2, 19 - ratio);
}

#else
int stk3aex_set_gain_level(struct stk3aex_data *alps_data)
{
    uint8_t txBuf = STK_ALS_DEFAULF_GAIN_LEVEL;

    if (alps_data->als1_sel) {
        txBuf |= (STK_ALS_DEFAULF_GAIN_LEVEL >> 4);
    }

    return STK_REG_WRITE_BLOCK(alps_data, STK_DATA_AGC_REG, &txBuf, 1);
}

#endif

int stk3aex_get_als_status(struct stk3aex_data *alps_data, uint8_t flag)
{
    uint8_t value[2];

    alps_data->als_rdy = ((flag & 0x80) != 0) ? true : false;

    if (alps_data->als_rdy) {
        return STK_REG_READ_BLOCK(alps_data, STK_DATA1_ALS_REG, 2, value);
    }
    else {
        /* SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "ALS is not ready ..."); */
        return -1;
    }
}

int stk3aex_get_als_value(struct stk3aex_data *alps_data)
{
#ifdef STK_FIFO_ENABLE
    if (alps_data->fifo_data_ready) {
        fifo_data_avg(alps_data, &alps_data->als0_raw_data, &alps_data->als1_raw_data);
    }
#else
    int ret = 0;
    uint8_t als_raw_data[2] = { 0 };

    ret = STK_REG_READ_BLOCK(alps_data, STK_DATA1_ALS_REG, 2, als_raw_data);
    if (ret) {
        return -1;
    }
    alps_data->als0_raw_data = ((als_raw_data[0] << 8) | als_raw_data[1]);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "als_raw = %d", alps_data->als0_raw_data);
#ifdef ALS_MID_FIR
    stk3aex_als_recal_filter(alps_data, &alps_data->als0_raw_data);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "ALS raw data(FIR) = %d", alps_data->als0_raw_data);
#endif
#endif
    return 0;
}

#endif

int stk3aex_als_notify(struct stk3aex_data *alps_data, uint8_t agc)
{
    (void)agc;
#ifdef STK_FIFO_ENABLE
    if (!alps_data->fifo_data_ready)
#else
    if (!alps_data->als_rdy)
#endif
    {
        return 2;
    }
#ifdef STK_ALS_AGC_ENABLE
    alps_data->als0_gain_ratio = stk3aex_als0_agc_status(agc);
    if (alps_data->als1_sel) {
        alps_data->als1_gain_ratio = stk3aex_als1_agc_status(agc);
    }
    else {
        alps_data->als1_gain_ratio = alps_data->als0_gain_ratio;
    }

#endif
    if (alps_data->alsCali != 0) {
#ifdef STK_ALS_AGC_ENABLE
        alps_data->last_raw_data[0] = (uint32_t)alps_data->als0_raw_data * alps_data->als0_gain_ratio * alps_data->alsCali;
#else
        alps_data->last_raw_data[0] = (uint32_t)alps_data->als0_raw_data * alps_data->alsCali;
#endif
    }
    else {
        alps_data->last_raw_data[0] = (uint32_t)alps_data->als0_raw_data;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "stk unify raw = %d, ratio = %d, cali = %d\n", (int)alps_data->last_raw_data[0], (int)alps_data->als0_gain_ratio, (int)alps_data->alsCali);
    //STK3AEX_ALS_REPORT(alps_data, alps_data->last_raw_data[0]);
    return 0;
}

int stk3aex_set_sw_reset(struct stk3aex_data *alps_data)
{
    return STK_REG_WRITE(alps_data, STK_SW_RESET_REG, 0x00);
}

int stk3aex_get_pid(struct stk3aex_data *alps_data)
{
    int ret = 0;
    uint8_t value = 0;

    ret = STK_REG_READ(alps_data, STK_PDT_ID_REG, &value);
    if (!ret) {
        alps_data->PID = value;
    }

    return ret;
}

int stk3aex_check_pid(uint8_t pid)
{
    uint16_t i = 0, pid_num = (sizeof(stk3aex_pid_list) / sizeof(uint8_t));

    for (i = 0; i < pid_num; i++) {
        if (pid == stk3aex_pid_list[i]) {
            return 0;
        }
    }

    return -1;
}

int stk3aex_set_alsps_conf(struct stk3aex_data *alps_data)
{
    uint8_t txBuf[5] = { 0 };

    txBuf[0] = alps_data->state_val;
    txBuf[1] = 0;

#ifdef STK_FIFO_ENABLE
    txBuf[2] = STK_IT_H(STK_ALS_IT_594US);  /* STK_IT_FAST1_REG */
    txBuf[3] = STK_IT_L(STK_ALS_IT_594US);  /* STK_IT_FAST2_REG */
#else
    txBuf[2] = STK_IT_H(STK_ALS_IT_396US);  /*STK_IT_FAST1_REG */
    txBuf[3] = STK_IT_L(STK_ALS_IT_396US);  /*STK_IT_FAST2_REG */
#endif
    txBuf[4] = 0;

    if (alps_data->pdata->als_is_dri) {
        txBuf[4] |= 1 << STK_INT_ALS_SHIFT;
    }

    return STK_REG_WRITE_BLOCK(alps_data, STK_STATE_REG, txBuf, 5);
}

int stk3aex_set_als_sample_time(struct stk3aex_data *alps_data)
{
    uint8_t txBuf[4] = { 0 };

#ifdef STK_FIFO_ENABLE
    txBuf[0] = STK_SAMPLE_TIME_H(0);    /* STK_SAMPLE_FAST1_REG */
    txBuf[1] = STK_SAMPLE_TIME_L(0);    /* STK_SAMPLE_FAST2_REG */
    txBuf[2] = 0;
    txBuf[3] = 0;
#else
    //txBuf[0] = STK_SAMPLE_TIME_H(STK_SAMPLE_TIME_25MS); /* STK_SAMPLE_FAST1_REG */
    //txBuf[1] = STK_SAMPLE_TIME_L(STK_SAMPLE_TIME_25MS); /* STK_SAMPLE_FAST2_REG */
    txBuf[2] = STK_SAMPLE_TIME_H(STK_SAMPLE_TIME_200MS);    /* STK_SAMPLE_SLOW1_REG */
    txBuf[3] = STK_SAMPLE_TIME_L(STK_SAMPLE_TIME_200MS);    /* STK_SAMPLE_SLOW2_REG */
#endif
    return STK_REG_WRITE_BLOCK(alps_data, STK_SAMPLE_FAST1_REG, txBuf, 4);
}

int stk3aex_set_default_als_thd(struct stk3aex_data *alps_data)
{
    uint8_t txBuf[4] = { 0 };

    txBuf[0] = 0x00;
    txBuf[1] = 0x00;
    txBuf[2] = 0xFF;
    txBuf[3] = 0xFF;
    return STK_REG_WRITE_BLOCK(alps_data, STK_THDH1_ALS_REG, txBuf, 4);
}

int stk3aex_get_reg1(struct stk3aex_data *alps_data)
{
    int ret = 0;
    uint8_t value;

    ret = STK_REG_READ(alps_data, 0x6D, &value);

    return ret;
}

int stk3aex_set_reg1(struct stk3aex_data *alps_data, uint8_t Data)
{
    return STK_REG_WRITE(alps_data, 0x6D, ((Data & (~0x1F)) | 0x04));
}

int stk3aex_get_reg2(struct stk3aex_data *alps_data)
{
    int ret = 0;
    uint8_t value;

    ret = STK_REG_READ(alps_data, 0x6B, &value);

    return ret;
}

int stk3aex_set_reg2(struct stk3aex_data *alps_data, uint8_t Data)
{
#ifdef STK_ALS_AGC_ENABLE
    return STK_REG_WRITE(alps_data, 0x6B, (Data & (~0x01)));
#else
    return STK_REG_WRITE(alps_data, 0x6B, (Data | 0x01));
#endif
}

int stk3aex_get_reg3(struct stk3aex_data *alps_data)
{
    int ret = 0;
    uint8_t value;

    ret = STK_REG_READ(alps_data, 0xF1, &value);

    return ret;
}

int stk3aex_get_pd_sel(struct stk3aex_data *alps_data, uint8_t Data)
{
    if ((Data & 0x04) == 0) {
        alps_data->als1_sel = true;
    }
    return 0;
}
#endif
