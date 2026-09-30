#include "stk8321.h"

#ifdef USE_GSENSOR_STK8321
#undef LOG_TAG
#define LOG_TAG "stk8321"

#define SENSOR_DATA_LEN 4 //index 3 for save timestamp
#define STK8321_MAX_FIFO_LEN  64
static struct stk_data stk8321_data;
static struct stk_data *stk = &stk8321_data;
static int stk_res = 0;
static uint64_t start_time = 0;

#define STK_LOWPOWER    1
static uint8_t anymotion_en = 0;
static uint8_t sigmotion_en = 0;

uint16_t get_stk8321_accel_sample_range(SensorDevice *dev)
{
    uint16_t sample_range = STK_8G;

    if (!dev) {
        return sample_range;
    }

    /* SAMPLE_RANGE_4G表示从正2G到负2G的范围值, STK_2G表示±2G */
    switch (dev->info->sample_range) {
        case SAMPLE_RANGE_4G:
            sample_range = STK_2G;
            break;
        case SAMPLE_RANGE_8G:
            sample_range = STK_4G;
            break;
        case SAMPLE_RANGE_16G:
            sample_range = STK_8G;
            break;
        case SAMPLE_RANGE_32G:
            sample_range = STK_8G; /* 最大支持±8G */
            break;
        default:
            break;
    }

    return sample_range;
}

static int stk8321_reg_read(uint8_t addr, uint8_t *data, uint8_t len)
{
    int ret = 0;

    ret = sensor_i2c_read(stk8321_gsensor.info->hardware_info->i2c_dev, STK8321_IIC_ADDR, addr, data, len);

    if (ret) {
        return ret;
    }

    return 0;
}

static int stk8321_reg_write(uint8_t addr, uint8_t data)
{
    int ret = 0;

    ret = sensor_i2c_write(stk8321_gsensor.info->hardware_info->i2c_dev, STK8321_IIC_ADDR, addr, &data, 1);

    if (ret) {
        return ret;
    }

    return 0;
}

_stkOdrMap stk_odr_map[20];

/* SENSOR_HZ(_hz) = ((uint32_t)((_hz)*1024.0f)) */
static const _stkOdrMap stkODRTable[] =
{
    /* 0: ODR = 1Hz */
    {
        .sample_rate_us = 1000000,
        .regBwsel = STK8XXX_BWSEL_BW_7_81,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 15
    },
    /* 1: ODR = 5Hz */
    {
        .sample_rate_us = 200000,
        .regBwsel = STK8XXX_BWSEL_BW_7_81,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 0
    },
    /* 2: ODR = 15.62Hz */
    {
        .sample_rate_us = 62500,
        .regBwsel = STK8XXX_BWSEL_BW_7_81,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 0
    },
    /* 3: ODR = 31.26Hz */
    {
        .sample_rate_us = 32000,
        .regBwsel = STK8XXX_BWSEL_BW_15_63,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 0
    },
    /* 4: ODR = 50Hz */
    {
        .sample_rate_us = 20000,
        .regBwsel = STK8XXX_BWSEL_BW_125,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 5
    },
    /* 5: ODR = 125Hz */
    {
        .sample_rate_us = 8000,
        .regBwsel = STK8XXX_BWSEL_BW_62_5,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 0
    },
    /* 6: 200Hz */
    {
        .sample_rate_us = 5000,
        .regBwsel = STK8XXX_BWSEL_BW_500,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 5
    },
    /* 7: 250Hz */
    {
        .sample_rate_us = 4000,
        .regBwsel = STK8XXX_BWSEL_BW_125,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 0
    },
    /* 7: ODR = 400Hz */
    {
        .sample_rate_us = 2500,
        .regBwsel = STK8XXX_BWSEL_BW_250,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 0
    },
};

/* ESM mode only for stk8327 & stk8329 */
static const _stkOdrMap stkESMTable[] =
{
    /* 0: ODR = 1Hz */
    {
        .sample_rate_us = 1000000,
        .regBwsel = STK8XXX_BWSEL_BW_7_81,
        .regPwsel = STK8XXX_PWMD_LOWPOWER | STK8XXX_PWMD_SLEEP_TIMER | STK8XXX_PWMD_1,
        .drop = 0
    },
    /* 1: ODR = 2Hz */
    {
        .sample_rate_us = 500000,
        .regBwsel = STK8XXX_BWSEL_BW_7_81,
        .regPwsel = STK8XXX_PWMD_LOWPOWER | STK8XXX_PWMD_SLEEP_TIMER | STK8XXX_PWMD_2,
        .drop = 0
    },
    /* 2: ODR = 5Hz (normal mode + FIFO) */
    {
        .sample_rate_us = 200000,
        .regBwsel = STK8XXX_BWSEL_BW_7_81,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 0

    },
    /* 3: ODR = 10Hz */
    {
        .sample_rate_us = 100000,
        .regBwsel = STK8XXX_BWSEL_BW_31_25,
        .regPwsel = STK8XXX_PWMD_LOWPOWER | STK8XXX_PWMD_SLEEP_TIMER | STK8XXX_PWMD_10,
        .drop = 0
    },
    /* 4: ODR = 16Hz (normal mode)*/
    {
        .sample_rate_us = 62500,
        .regBwsel = STK8XXX_BWSEL_BW_7_81,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 0
    },
    /* 5: ODR = 20Hz */
    {
        .sample_rate_us = 50000,
        .regBwsel = STK8XXX_BWSEL_BW_62_5,
        .regPwsel = STK8XXX_PWMD_LOWPOWER | STK8XXX_PWMD_SLEEP_TIMER | STK8XXX_PWMD_20,
        .drop = 0
    },
    /* 6: ODR = 25Hz */
    {
        .sample_rate_us = 40000,
        .regBwsel = STK8XXX_BWSEL_BW_62_5,
        .regPwsel = STK8XXX_PWMD_LOWPOWER | STK8XXX_PWMD_SLEEP_TIMER | STK8XXX_PWMD_25,
        .drop = 0
    },
    /* 7: ODR = 31Hz (normal mode)*/
    {
        .sample_rate_us = 32000,
        .regBwsel = STK8XXX_BWSEL_BW_15_63,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 0
    },
    /* 8: ODR = 50Hz */
    {
        .sample_rate_us = 20000,
        .regBwsel = STK8XXX_BWSEL_BW_62_5,
        .regPwsel = STK8XXX_PWMD_LOWPOWER | STK8XXX_PWMD_SLEEP_TIMER | STK8XXX_PWMD_50,
        .drop = 0
    },
    /* 9: ODR = 62.5Hz (normal mode)*/
    {
        .sample_rate_us = 16000,
        .regBwsel = STK8XXX_BWSEL_BW_31_25,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 0
    },
    /* 10: ODR = =100Hz */
    {
        .sample_rate_us = 10000,
        .regBwsel = STK8XXX_BWSEL_BW_250,
        .regPwsel = STK8XXX_PWMD_LOWPOWER | STK8XXX_PWMD_SLEEP_TIMER | STK8XXX_PWMD_100,
        .drop = 0
    },
    /* 11: ODR = 125Hz (normal mode)*/
    {
        .sample_rate_us = 8000,
        .regBwsel = STK8XXX_BWSEL_BW_62_5,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 0
    },
    /* 12: ODR = =200Hz */
    {
        .sample_rate_us = 5000,
        .regBwsel = STK8XXX_BWSEL_BW_500,
        .regPwsel = STK8XXX_PWMD_LOWPOWER | STK8XXX_PWMD_SLEEP_TIMER | STK8XXX_PWMD_200,
        .drop = 0
    },
    /* 13: ODR = 250Hz (normal mode)*/
    {
        .sample_rate_us = 4000,
        .regBwsel = STK8XXX_BWSEL_BW_125,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 0
    },
    /* 14: ODR = =300Hz */
    {
        .sample_rate_us = 3333,
        .regBwsel = STK8XXX_BWSEL_BW_500,
        .regPwsel = STK8XXX_PWMD_LOWPOWER | STK8XXX_PWMD_SLEEP_TIMER | STK8XXX_PWMD_300,
        .drop = 0
    },
    /* 15: ODR = 400Hz (normal mode + FIFO)*/
    {
        .sample_rate_us = 2500,
        .regBwsel = STK8XXX_BWSEL_BW_250,
        .regPwsel = STK8XXX_PWMD_NORMAL,
        .drop = 0
    },
};

/*	direction settings	*/
const int coordinate_trans[8][3][3] =
{
    /* x_after, y_after, z_after */
    { { 0, -1, 0 }, { 1, 0, 0 }, { 0, 0, 1 } },
    { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } },
    { { 0, 1, 0 }, { -1, 0, 0 }, { 0, 0, 1 } },
    { { -1, 0, 0 }, { 0, -1, 0 }, { 0, 0, 1 } },
    { { 0, -1, 0 }, { 1, 0, 0 }, { 0, 0, -1 } },
    { { -1, 0, 0 }, { 0, 1, 0 }, { 0, 0, -1 } },
    { { 0, -1, 0 }, { -1, 0, 0 }, { 0, 0, 1 } },
    { { 1, 0, 0 }, { 0, -1, 0 }, { 0, 0, -1 } },
};


/*
 * @brief: Initialize some data in stk_data.
 *
 * @param[in/out] stk: struct stk_data *
 */
void stk_data_initialize(void)
{
    memset(stk, 0, sizeof(struct stk_data));
    atomic_set(&stk->enabled, 0);
    stk->temp_enable = false;
    stk->sr_no = stk->odr_table_count - 1;
    atomic_set(&stk->selftest, STK_SELFTEST_RESULT_NA);
#ifdef STK_CALI
    memset(stk->cali_sw, 0x0, sizeof(stk->cali_sw));
    atomic_set(&stk->cali_status, STK_K_NO_CALI);
#ifdef STK_AUTOK
    atomic_set(&stk->first_enable, 1);
    stk->offset[0] = 0;
    stk->offset[1] = 0;
    stk->offset[2] = 0;
#endif  /* STK_AUTOK */
#endif  /* STK_CALI */
#ifdef STK_HW_STEP_COUNTER
    stk->steps = 0;
#endif /* STK_HW_STEP_COUNTER */
//#ifdef STK_FIR
//    memset(&stk->fir, 0, sizeof(struct data_fir));
//    atomic_set(&stk->fir_len, STK_FIR_LEN);
//#endif /* STK_FIR */
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "stk_data init done");
}

/*
 * @brief: SW reset for stk8xxx
 *
 * @param[in/out] stk: struct stk_data *
 *
 * @return: Success or fail.
 *          0: Success
 *          others: Fail
 */
int stk_sw_reset(void)
{
    stk_res = stk8321_reg_write(STK8XXX_REG_SWRST, STK8XXX_SWRST_VAL);

    if (stk_res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s error ret=0x%x", __func__, stk_res);

        return IOT_ERR_S_FAILURE;
    }

    //STK_TIMER_BUSY_WAIT(stk, 1000, 2000, US_RANGE_DELAY);
    stk->power_mode = STK8XXX_PWMD_NORMAL;
    atomic_set(&stk->enabled, 1);

    return IOT_ERR_SUCCESS;
}

/*
 * @brief: Read PID and write to stk_data.pid.
 *
 * @param[in/out] stk: struct stk_data *
 *
 * @return: Success or fail.
 *          0: Success
 *          others: Fail
 */
int stk_get_pid(void)
{
    stk_res = stk8321_reg_read(STK8XXX_REG_CHIPID, &stk->pid, 1);

    if (stk_res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "stk_get_pid error ret=0x%x", stk_res);

        return IOT_ERR_S_FAILURE;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "stk8321 get chip id is 0x%x", stk->pid);
    switch (stk->pid) {
        case STK8BA50_R_ID:
            stk->data_shift = 6;// 10bit
            stk->fifo = false;
            stk->is_esm_mode = false;
            memcpy(&stk_odr_map, &stkODRTable, sizeof(stkODRTable));
            stk->odr_table_count = sizeof(stkODRTable) / sizeof(_stkOdrMap);
            break;

        case STK8BA53_ID:
            stk->data_shift = 4;// 12bit
            stk->fifo = false;
            stk->is_esm_mode = false;
            memcpy(&stk_odr_map, &stkODRTable, sizeof(stkODRTable));
            stk->odr_table_count = sizeof(stkODRTable) / sizeof(_stkOdrMap);
            break;

        case STK8323_ID:
            stk->data_shift = 4;// 12bit
            stk->fifo = true;
            stk->is_esm_mode = false;
            memcpy(&stk_odr_map, &stkODRTable, sizeof(stkODRTable));
            stk->odr_table_count = sizeof(stkODRTable) / sizeof(_stkOdrMap);
            break;

        case STK8327_ID:
        case STK8329_ID:
            stk->data_shift = 0;// 16bit
            stk->fifo = true;
            stk->is_esm_mode = true;
            memcpy(&stk_odr_map, &stkESMTable, sizeof(stkESMTable));
            stk->odr_table_count = sizeof(stkESMTable) / sizeof(_stkOdrMap);
            break;

        default:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "Cannot find correct PID: 0x%X", stk->pid);

            return IOT_ERR_S_FAILURE;
    }

    return STK_SUCCESS;
}

/*
 * @brief: Get sensitivity. Set result to stk_data.sensitivity.
 *          sensitivity = number bit per G (LSB/g)
 *          Example: RANGESEL=8g, 12 bits for STK8xxx full resolution
 *          Ans: number bit per G = 2^12 / (8x2) = 256 (LSB/g)
 *
 * @param[in/out] stk: struct stk_data *
 */
int stk_get_sensitivity(void)
{
    uint8_t val = 0;

    stk->sensitivity = 0;
    stk_res = stk8321_reg_read(STK8XXX_REG_RANGESEL, &val, 1);

    if (stk_res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "read RANGE failed ret=0x%x", stk_res);

        return IOT_ERR_S_FAILURE;
    }

    val = val & STK8XXX_RANGESEL_BW_MASK;

    switch (val) {
        case STK8XXX_RANGESEL_2G:
            if (stk->pid == STK8327_ID ||
                stk->pid == STK8329_ID) {
                stk->sensitivity = 16384;
            }
            else if (stk->pid == STK8BA50_R_ID) {
                stk->sensitivity = 256;
            }
            else {
                stk->sensitivity = 1024;
            }

            break;

        case STK8XXX_RANGESEL_4G:
            if (stk->pid == STK8327_ID ||
                stk->pid == STK8329_ID) {
                stk->sensitivity = 8192;
            }
            else if (stk->pid == STK8BA50_R_ID) {
                stk->sensitivity = 128;
            }
            else {
                stk->sensitivity = 512;
            }

            break;

        case STK8XXX_RANGESEL_8G:
            if (stk->pid == STK8327_ID ||
                stk->pid == STK8329_ID) {
                stk->sensitivity = 4096;
            }
            else if (stk->pid == STK8BA50_R_ID) {
                stk->sensitivity = 64;
            }
            else {
                stk->sensitivity = 256;
            }

            break;

        //case STK8XXX_RANGESEL_16G:
        //stk->sensitivity = 2048;
        //break;

        default:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "got wrong RANGE: 0x%X", val);
            stk->sensitivity = 256;
            break;
    }

    return IOT_ERR_SUCCESS;
}

/*
 * @brief: Set range
 *          1. Setting STK8XXX_REG_RANGESEL
 *          2. Calculate sensitivity and store to stk_data.sensitivity
 *
 * @param[in/out] stk: struct stk_data *
 * @param[in] range: range for STK8XXX_REG_RANGESEL
 *              STK_2G
 *              STK_4G
 *              STK_8G
 *
 * @return: Success or fail
 *          0: Success
 *          others: Fail
 */
int stk_range_selection(stk_rangesel range)
{
    stk_res = stk8321_reg_write(STK8XXX_REG_RANGESEL, range);

    if (stk_res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "set RANGE failed ret=0x%x", stk_res);

        return IOT_ERR_S_FAILURE;
    }

    stk_get_sensitivity();

    return IOT_ERR_SUCCESS;
}

/*
 * @brief: Change power mode
 *
 * @param[in/out] stk: struct stk_data *
 * @param[in] pwd_md: power mode for STK8XXX_REG_POWMODE
 *              STK8XXX_PWMD_SUSPEND
 *              STK8XXX_PWMD_LOWPOWER
 *              STK8XXX_PWMD_NORMAL
 *
 * @return: Success or fail
 *          0: Success
 *          others: Fail
 */
int stk_change_power_mode(uint8_t pwd_md)
{
    if (pwd_md != stk->power_mode) {
        uint8_t reg = STK8XXX_REG_POWMODE, val = 0;
        stk_res = stk8321_reg_read(reg, &val, 1);

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }

        val = val & STK8XXX_PWMD_SLP_MASK;
        stk_res = stk8321_reg_write( reg, (val | pwd_md));

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }

        stk->power_mode = pwd_md;
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "change power mode: 0x%X", pwd_md);
    }
    else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Same as original power mode: 0x%X", stk->power_mode);
    }

    return IOT_ERR_SUCCESS;
}

#ifdef STK_LOWPOWER
/*stk_lowpower settting*/
int stk_set_lowpower_mode(uint8_t en, uint8_t mode, uint8_t duration)
{
    uint8_t reg_val = 0;

    reg_val = (en << 6) | (mode << 5) | (duration << 1);
    stk_res = stk_change_power_mode(reg_val);

    if (stk_res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s error ret=0x%x", __func__, stk_res);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}
#endif

/*
 * @brief: Change FIFO status
 *          If wm = 0, change FIFO to bypass mode.
 *          STK8XXX_CFG1_XYZ_FRAME_MAX >= wm, change FIFO to FIFO mode +
 *                                          STK8XXX_CFG2_FIFO_DATA_SEL_XYZ.
 *          Do nothing if STK8XXX_CFG1_XYZ_FRAME_MAX < wm.
 *
 * @param[in/out] stk: struct stk_data *
 * @param[in] wm: water mark
 *
 * @return: Success or fail
 *          0: Success
 *          Others: Fail
 */
static int stk_change_fifo_status(uint8_t wm, uint8_t fifo_mode)
{
    uint8_t regIntmap2 = 0, regInten2 = 0;

    if (!stk->fifo) {

        return IOT_ERR_S_FAILURE;
    }

    if (STK8XXX_CFG1_XYZ_FRAME_MAX < wm) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "water mark out of range(%d)", wm);

        return IOT_ERR_S_FAILURE;
    }

    stk_res = stk8321_reg_write(STK8XXX_REG_POWMODE, STK8XXX_PWMD_SUSPEND);

    if (stk_res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_PWMD_SUSPEND error ret=0x%x", __func__, stk_res);

        return IOT_ERR_S_FAILURE;
    }

    stk_res = stk8321_reg_read(STK8XXX_REG_INTMAP2, &regIntmap2, 1);

    if (stk_res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTMAP2 error ret=0x%x", __func__, stk_res);

        return IOT_ERR_S_FAILURE;
    }

    stk_res = stk8321_reg_read(STK8XXX_REG_INTEN2, &regInten2, 1);

    if (stk_res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTEN2 error ret=0x%x", __func__, stk_res);

        return IOT_ERR_S_FAILURE;
    }

    if (wm) {
        /* FIFO settings: FIFO mode + XYZ per frame */
        stk_res = stk8321_reg_write(STK8XXX_REG_CFG2,
                                    (fifo_mode << STK8XXX_CFG2_FIFO_MODE_SHIFT)
                                    | STK8XXX_CFG2_FIFO_DATA_SEL_XYZ);
        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_CFG2 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }

        stk_res = stk8321_reg_write(STK8XXX_REG_INTMAP2, regIntmap2 | STK8XXX_INTMAP2_FWM2INT1 | STK8XXX_INTMAP2_FUL2INT1);

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTMAP2 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }


        stk_res = stk8321_reg_write(STK8XXX_REG_INTEN2, regInten2 | STK8XXX_INTEN2_FWM_EN | STK8XXX_INTEN2_FUL_EN);

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTEN2 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }

    }
    else {
        /* FIFO settings: bypass mode */
        stk_res = stk8321_reg_write(STK8XXX_REG_CFG2,
                                    STK8XXX_CFG2_FIFO_MODE_BYPASS << STK8XXX_CFG2_FIFO_MODE_SHIFT);

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_CFG2 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }

#ifdef STK_INTERRUPT_MODE
        stk_res = stk8321_reg_write(STK8XXX_REG_INTMAP2, regIntmap2 & (~STK8XXX_INTMAP2_FWM2INT1));

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTMAP2 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }

        stk_res = stk8321_reg_write(STK8XXX_REG_INTEN2, regInten2 & (~STK8XXX_INTEN2_FWM_EN));

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTEN2 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }

#endif /* STK_INTERRUPT_MODE */
    }

    stk_res = stk8321_reg_write(STK8XXX_REG_CFG1, wm);

    if (stk_res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_CFG1 error ret=0x%x", __func__, stk_res);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}


/**
 * @brief: Read FIFO data
 *
 * @param[in/out] stk: struct stk_data *
 * @param[out] fifo: FIFO data
 * @param[in] len: FIFO size what you want to read
 */
void stk_fifo_reading(uint8_t fifo[], int len)
{
    if (!stk->fifo) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "No fifo data");

        return;
    }

    /* Reject all register R/W to protect FIFO data reading */
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Start to read FIFO data");

    if (stk8321_reg_read(STK8XXX_REG_FIFOOUT, fifo, len)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Break to read FIFO data");
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Done for reading FIFO data");
}

static int stk8321_motion_cfg(void)
{
    if (anymotion_en || sigmotion_en) {
        /* enable xyz new data interrupt for anymotion/significant motion */
        stk_res = stk8321_reg_write(STK8XXX_REG_INTEN1, STK8XXX_INTEN1_SLP_EN_XYZ);
        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTEN1 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }
        /* map motion interrupt to int1 */
        stk_res = stk8321_reg_write(STK8XXX_REG_INTMAP1, (anymotion_en << 2) | sigmotion_en);

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTMAP1 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }
        /* SIGMOT2 enable motion*/
        stk_res = stk8321_reg_write(STK8XXX_REG_SIGMOT2, (anymotion_en << 2) | (sigmotion_en << 1));

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_SIGMOT2 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }
        /* latched interrupt*/
        stk_res = stk8321_reg_write(STK8XXX_REG_INTCFG2, STK8XXX_INTCFG2_LATCHED);

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTCFG2 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }
    }
    else {
        /* non-latch int */
        stk_res = stk8321_reg_write(STK8XXX_REG_INTCFG2, STK8XXX_INTCFG2_NOLATCHED);

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTCFG2 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }

        /* SIGMOT2 disable motion*/
        stk_res = stk8321_reg_write(STK8XXX_REG_SIGMOT2, 0);

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_SIGMOT2 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }
    }
    /* SLOPE DELAY */
    stk_res = stk8321_reg_write(STK8XXX_REG_SLOPEDLY, 0x00);

    if (stk_res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_SLOPEDLY error ret=0x%x", __func__, stk_res);

        return IOT_ERR_S_FAILURE;
    }

    /* SLOPE THRESHOLD */
    stk_res = stk8321_reg_write(STK8XXX_REG_SLOPETHD, STK8XXX_SLOPETHD_DEF);

    if (stk_res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_SLOPETHD error ret=0x%x", __func__, stk_res);

        return IOT_ERR_S_FAILURE;
    }

    /* SIGMOT1 SKIP_TIME*/
    stk_res = stk8321_reg_write(STK8XXX_REG_SIGMOT1, STK8XXX_SIGMOT1_SKIP_TIME_3SEC);

    if (stk_res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_SIGMOT1 error ret=0x%x", __func__, stk_res);

        return IOT_ERR_S_FAILURE;
    }

    /* SIGMOT3 PROOF TIME*/
    stk_res = stk8321_reg_write(STK8XXX_REG_SIGMOT3, STK8XXX_SIGMOT3_PROOF_TIME_1SEC);

    if (stk_res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_SIGMOT3 error ret=0x%x", __func__, stk_res);

        return IOT_ERR_S_FAILURE;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "stk8321 motion config done. anymotion_en= %d, sigmotion_en= %d", anymotion_en, sigmotion_en);

    return IOT_ERR_SUCCESS;
}


int stk_any_motion_cfg(uint8_t enable)
{
    if (enable) {
        anymotion_en = 1;
    }
    else {
        anymotion_en = 0;
    }

    stk_res = stk8321_motion_cfg();

    if (stk_res) {

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

int stk_significant_motion_cfg(uint8_t enable)
{
    if (enable) {
        sigmotion_en = 1;
    }
    else {
        sigmotion_en = 0;
    }

    stk_res = stk8321_motion_cfg();

    if (stk_res) {

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

#ifdef TEST_OFFSET_NOISE
/* Datasheet recommends:
 * Self-test offset >= 80 mg
 * Noise <= 20 mg
 * (x + N/2) / N 四舍五入写法, 80mg / 1000 = g;g * sensitivity=raw_data
 * return value mg
 */
static int stk_selftest_offset_factor(uint32_t sensitivity)
{
    return (80 * sensitivity + 500) / 1000;
}

static int stk_selftest_noise_factor(uint32_t sensitivity)
{
    return (20 * sensitivity + 500) / 1000;
}

/**
 * @brief: Selftest for XYZ offset and noise.
 *
 * @param[in/out] stk: struct stk_data *
 *
 * @return: Success or fail
 *          0: Success
 *          others: Fail
 */
static char stk_testOffsetNoise()
{
    int read_delay_ms = 8;          /* 125Hz = 8ms */
    int acc_ave[3] = { 0, 0, 0 };
    int acc_min[3] = { 0, 0, 0 };   //{INT_MAX, INT_MAX, INT_MAX};
    int acc_max[3] = { 0, 0, 0 };   //{INT_MIN, INT_MIN, INT_MIN};
    int noise[3] = { 0, 0, 0 };
    int sn = 0, axis = 0;
    int thresholdOffset = 0;
    int thresholdNoise = 0;
    char localResult = 0;

    if (stk_sw_reset()) {

        return IOT_ERR_S_FAILURE;
    }

    if (stk8321_reg_write(STK8XXX_REG_BWSEL, 0x0B)) { /* ODR = 125Hz */

        return IOT_ERR_S_FAILURE;
    }

    if (stk_range_selection(STK8XXX_RANGESEL_8G)) {

        return IOT_ERR_S_FAILURE;
    }

    thresholdOffset = stk_selftest_offset_factor(stk->sensitivity);
    thresholdNoise = stk_selftest_noise_factor(stk->sensitivity);

    for (sn = 0; sn < STK_SELFTEST_SAMPLE_NUM; sn++) {
        //STK_TIMER_BUSY_WAIT(stk, read_delay_ms, read_delay_ms, MS_DELAY);
        stk_read_accel_rawdata();
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "acc = %d, %d, %d", stk->xyz[0], stk->xyz[1], stk->xyz[2]);

        for (axis = 0; axis < 3; axis++) {
            acc_ave[axis] += stk->xyz[axis];

            if (stk->xyz[axis] > acc_max[axis]) {
                acc_max[axis] = stk->xyz[axis];
            }

            if (stk->xyz[axis] < acc_min[axis]) {
                acc_min[axis] = stk->xyz[axis];
            }
        }
    }

    for (axis = 0; axis < 3; axis++) {
        acc_ave[axis] /= STK_SELFTEST_SAMPLE_NUM;
        noise[axis] = acc_max[axis] - acc_min[axis];
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "acc_ave=%d, %d, %d, noise=%d, %d, %d",
                     acc_ave[0], acc_ave[1], acc_ave[2], noise[0], noise[1], noise[2]);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "offset threshold=%d, noise threshold=%d",
                     thresholdOffset, thresholdNoise);

    if (0 < acc_ave[2]) {
        acc_ave[2] -= stk->sensitivity;
    }
    else {
        acc_ave[2] += stk->sensitivity;
    }

    if (0 == acc_ave[0] && 0 == acc_ave[1] && 0 == acc_ave[2]) {
        localResult |= STK_SELFTEST_RESULT_NO_OUTPUT;
    }

    if (thresholdOffset <= abs(acc_ave[0])
        || 0 == noise[0] || thresholdNoise <= noise[0]) {
        localResult |= STK_SELFTEST_RESULT_FAIL_X;
    }

    if (thresholdOffset <= abs(acc_ave[1])
        || 0 == noise[1] || thresholdNoise <= noise[1]) {
        localResult |= STK_SELFTEST_RESULT_FAIL_Y;
    }

    if (thresholdOffset <= abs(acc_ave[2])
        || 0 == noise[2] || thresholdNoise <= noise[2]) {
        localResult |= STK_SELFTEST_RESULT_FAIL_Z;
    }

    if (0 == localResult) {
        atomic_set(&stk->selftest, STK_SELFTEST_RESULT_NO_ERROR);
    }
    else {
        atomic_set(&stk->selftest, localResult);
    }

    return IOT_ERR_SUCCESS;
}
#endif
/**
 * @brief: SW selftest function.
 *
 * @param[in/out] stk: struct stk_data *
 */
static int stk_selftest(void)
{
    int i = 0;
    uint8_t data = 0;

    //STK_ACC_FUN();
    atomic_set(&stk->selftest, STK_SELFTEST_RESULT_RUNNING);

    /* Check PID */
    if (stk_get_pid()) {
        atomic_set(&stk->selftest, STK_SELFTEST_RESULT_DRIVER_ERROR);
        return IOT_ERR_S_FAILURE;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "PID 0x%x", stk->pid);

    for (i = 0; i < (sizeof(STK_ID) / sizeof(STK_ID[0])); i++) {

        if (STK_ID[i] == stk->pid) {
            break;
        }

        if (sizeof(STK_ID) / sizeof(STK_ID[0]) - 1 == i) {
            atomic_set(&stk->selftest, STK_SELFTEST_RESULT_DRIVER_ERROR);
            return IOT_ERR_S_FAILURE;
        }
    }

    /* Touch all register */
    for (i = 0; i <= 0x3F; i++) {
        stk_res = stk8321_reg_read(i, &data, 1);

        if (stk_res) {
            atomic_set(&stk->selftest, STK_SELFTEST_RESULT_DRIVER_ERROR);
            return IOT_ERR_S_FAILURE;
        }

        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[0x%2X]=0x%2X", i, data);
    }

#ifdef TEST_OFFSET_NOISE
    if (stk_testOffsetNoise()) {
        atomic_set(&stk->selftest, STK_SELFTEST_RESULT_DRIVER_ERROR);
    }
#endif
#if 0
    stk_rangesel rangsel = STK_8G;
    int sr_no = (int)(stk->odr_table_count - 1);
    stk_reg_init(rangsel, sr_no);
#endif

    return IOT_ERR_SUCCESS;
}

/**
 * @brief: read accel raw data from register.
 *
 * @param[in/out] stk: struct stk_data *
 *
 * @return: Success or fail
 *          0: Success
 *          others: Fail
 */
static int32_t stk_read_accel_rawdata(void)
{
    uint8_t data[6] = { 0 };
    uint8_t ii = 0;

    stk_res = stk8321_reg_read(STK8XXX_REG_XOUT1, data, 6);

    if (stk_res) {

        return IOT_ERR_S_FAILURE;
    }

    stk->xyz[0] = (data[1] << 8) | data[0];
    stk->xyz[1] = (data[3] << 8) | data[2];
    stk->xyz[2] = (data[5] << 8) | data[4];

    if (stk->data_shift > 0) {
        stk->xyz[0] >>= stk->data_shift;
        stk->xyz[1] >>= stk->data_shift;
        stk->xyz[2] >>= stk->data_shift;
    }

    /*stk->direction = 4;//set in 3GELEC for tic algo */
    stk->direction = 6;// set in 3661 fulmar evb for tic algo
    for (ii = 0; ii < 3; ii++) {
        stk->xyz[0] += stk->xyz[0] * coordinate_trans[stk->direction][0][ii];
        stk->xyz[0] += stk->xyz[0] * coordinate_trans[stk->direction][1][ii];
        stk->xyz[0] += stk->xyz[0] * coordinate_trans[stk->direction][2][ii];
    }

    //SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%6f\t%6f\t%6f",  stk->xyz[0],  stk->xyz[1],  stk->xyz[2]);

    return IOT_ERR_SUCCESS;
}

static int32_t stk8321_anymotion_switch(SensorDevice *dev, uint8_t on)
{
    uint8_t regIntmap2 = 0;
    uint8_t regInten2 = 0;

    (void)dev;

    if (on) {

        stk_res = stk8321_reg_read(STK8XXX_REG_INTMAP2, &regIntmap2, 1);

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTMAP2 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }

        stk_res = stk8321_reg_read(STK8XXX_REG_INTEN2, &regInten2, 1);

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTEN2 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }

        stk_res = stk8321_reg_write(STK8XXX_REG_INTMAP2, regIntmap2 & 0xF9);

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTMAP2 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }

        stk_res = stk8321_reg_write(STK8XXX_REG_INTEN2, regInten2 & 0x9F);
        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTEN2 error ret=0x%x", __func__, stk_res);

            return IOT_ERR_S_FAILURE;
        }

        /*enable any-motion config*/
        stk_res = stk_any_motion_cfg(1);

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s stk_any_motion_cfg  enable error", __func__);

            return IOT_ERR_S_FAILURE;
        }
    }
    else {
        /*disable any-motion config*/
        stk_res = stk_any_motion_cfg(0);

        if (stk_res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s stk_any_motion_cfg disable error", __func__);

            return IOT_ERR_S_FAILURE;
        }
    }

    return IOT_ERR_SUCCESS;
}

static int32_t stk8321_set_odr(SensorDevice *sensor)
{
    int ret = 0;

    ret = stk_change_power_mode(STK8XXX_PWMD_SUSPEND);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "stk8321_change_power_mode STK8XXX_PWMD_NORMAL error");
        return IOT_ERR_S_FAILURE;
    }

    if (stk8321_reg_write(STK8XXX_REG_BWSEL, STK8XXX_BWSEL_BW_500)) { //set data rate
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "write STK8XXX_REG_BWSEL error");

        return IOT_ERR_S_FAILURE;
    }

    switch (sensor->info->odr) {
        case SENSOR_SAMPLING_FREQUENCY_25HZ:
            ret = stk8321_reg_write(STK8XXX_REG_POWMODE, 0x74);
            ret = stk8321_reg_write(STK8XXX_REG_CFG2, 0xC8);
            break;
        case SENSOR_SAMPLING_FREQUENCY_35HZ:
            ret = stk8321_reg_write(STK8XXX_REG_POWMODE, 0x76);
            ret = stk8321_reg_write(STK8XXX_REG_CFG2, 0xC0);
            break;
        case SENSOR_SAMPLING_FREQUENCY_50HZ:
            ret = stk8321_reg_write(STK8XXX_REG_POWMODE, 0x74);
            ret = stk8321_reg_write(STK8XXX_REG_CFG2, 0xC4);
            break;
        case SENSOR_SAMPLING_FREQUENCY_100HZ:
            ret = stk8321_reg_write(STK8XXX_REG_POWMODE, 0xE2);
            ret = stk8321_reg_write(STK8XXX_REG_CFG2, 0xC0);
            break;
        default:
            ret = stk8321_reg_write(STK8XXX_REG_POWMODE, 0x74);
            ret = stk8321_reg_write(STK8XXX_REG_CFG2, 0xC8);
            break;
    }

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "stk8321 set output data frequency error");

        return IOT_ERR_S_FAILURE;
    }

    ret = stk_change_power_mode(STK8XXX_PWMD_NORMAL);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "stk8321_change_power_mode STK8XXX_PWMD_LOWPOWER error");
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t stk8321_set_mode(SensorDevice *sensor)
{
    int ret = 0;

    ret = stk_change_power_mode(STK8XXX_PWMD_NORMAL);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "stk8321_change_power_mode STK8XXX_PWMD_NORMAL error");
        return IOT_ERR_S_FAILURE;
    }

    switch (sensor->info->work_mode) {
        case SENSOR_POLLING_MODE:
            stk->fifo = false;
            ret = stk_change_fifo_status(sensor->info->fifo_wm, STK8XXX_CFG2_FIFO_MODE_BYPASS);
            break;
        case SENSOR_FIFO_MODE:
            stk->fifo = true;
            ret = stk_change_fifo_status(sensor->info->fifo_wm, STK8XXX_CFG2_FIFO_MODE_STREAM);
            break;
        case SENSOR_ANYMOTION_INT:
            ret = stk8321_anymotion_switch(sensor, 1);
            break;
        default:
            break;
    }

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "stk8321 set output data frequency error");
        return IOT_ERR_S_FAILURE;
    }

    /* i2c watchdog enable */
    ret = stk8321_reg_write(STK8XXX_REG_INTFCFG, STK8XXX_INTFCFG_I2C_WDT_EN);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTCFG error", __func__);
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

/*
 * if more than one interrupt source map into a same INT,
 * multiple bits of INTSTS1 & INTSTS2 may be set to 1 at the same time
 */
static int32_t stk8321_interrupt_src_detect(SensorDevice *dev, uint8_t *type)
{
    uint8_t int_src_flg = 0;
    uint8_t data1 = 0;
    uint8_t data2 = 0;

    if (stk8321_reg_read(STK8XXX_REG_INTSTS1, &data1, 1)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "any-motion interrupt detected");

        return IOT_ERR_S_FAILURE;
    }
    stk8321_reg_read(STK8XXX_REG_INTSTS2, &data2, 1);

    if (data1 & STK8XXX_INTSTS1_ANY_MOT_STS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "any-motion interrupt detected");
        int_src_flg |= STK_ANY_MOT;
    }

    if (data1 & STK8XXX_INTSTS1_SIG_MOT_STS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "sig-motion interrupt detected");
        int_src_flg |= STK_SIG_MOT;
    }

    if (data2 & STK8XXX_INTSTS2_DATA_STS_MASK) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "NEW Data detected");
        int_src_flg |= STK_NEWDATA;
    }

    if (data2 & STK8XXX_INTSTS2_FWM_STS_MASK) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "fifo watermark detected");
        int_src_flg |= STK_FWM;
    }

    if (data2 &  STK8XXX_INTSTS2_FFULL_STS_MASK) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "fifo full detected");
        int_src_flg |= STK_FFULL;
    }
    *type = int_src_flg;

    return IOT_ERR_SUCCESS;
}

static int32_t stk8321_clear_latch(SensorDevice *dev)
{
    uint8_t data = 0;

    stk_res = stk8321_reg_read(STK8XXX_REG_INTCFG2, &data, 1);

    if (stk_res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read STK8XXX_REG_INTCFG2 error ret=0x%x", __func__, stk_res);

        return IOT_ERR_S_FAILURE;
    }

    data |= STK8XXX_INTCFG2_INT_RST;//reset any latch
    stk_res = stk8321_reg_write(STK8XXX_REG_INTCFG2, data);

    if (stk_res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read STK8XXX_REG_INTCFG2 error ret=0x%x", __func__, stk_res);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t stk8321_read_fifo_data(SensorDevice *dev)
{
    uint64_t cur_time_ns = 0;
    int err = 0;
    uint8_t wm = 0;
    uint8_t wm_overrun = 0;
    struct sensor_dat_point_t points;
    struct sensor_dat_point_t *dst_buf = NULL;

    memset(&points, 0x00, sizeof(struct sensor_dat_point_t));
    err = stk8321_reg_read(STK8XXX_REG_FIFOSTS, &wm, 1);

    if (err < 0) {
        goto error;
    }
    wm_overrun = wm & STK8XXX_FIFOSTS_FIFOOVER;
    wm = wm & STK8XXX_FIFOSTS_FIFO_FRAME_CNT_MASK;

    if ((wm >= dev->info->hardware_info->fifo_max) || (wm_overrun)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor fifo buf overrun is comming");
        wm = 32;
        //goto error;//need to read sensor data avoid drop irq event
    }

    dev->data_len = 0;
    dst_buf = (struct sensor_dat_point_t *)(dev->data_buf);

    if ((wm) && (wm < 33)) {
        uint8_t fifo[192] __attribute__((aligned(32)));/*32 frame *3 axis * 2 bytes*/
        int i, fifo_len;

        memset(fifo, 0, 192 * sizeof(uint8_t));
        fifo_len = (int)wm * 6; /* xyz * 2 bytes/axis */

        if (stk8321_reg_read(STK8XXX_REG_FIFOOUT, fifo, fifo_len)) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "Break to read FIFO data,wm = %d", wm);
            goto error;
        }
        update_sensor_dev_interval_time(dev, wm);

        cur_time_ns = dev->new_timestamp - wm * dev->interval_time;

        for (i = 0; i < (int)wm; i++) {
            int16_t xyz[3] = { 0 };
            int ii;
            int16_t coor_trans[3] = { 0 };
            xyz[0] = fifo[i * 6 + 1] << 8 | fifo[i * 6];
            xyz[0] >>= 4;
            xyz[1] = fifo[i * 6 + 3] << 8 | fifo[i * 6 + 2];
            xyz[1] >>= 4;
            xyz[2] = fifo[i * 6 + 5] << 8 | fifo[i * 6 + 4];
            xyz[2] >>= 4;

            /* 3661 evb静止平放容易出现异常数据-1，如果屏蔽会导致gsensor数据输出频率低于预设odr*/
#if 0
            if ((xyz[0] == -1) || (xyz[1] == -1) || (xyz[2] == -1)) {
                break;
            }
#endif

            /*stk->direction = 4;//set in 3GELEC for tic algo */
            stk->direction = 6;// set in 3661 fulmar evb for tic algo
            for (ii = 0; ii < 3; ii++) {
                coor_trans[0] += xyz[ii] * coordinate_trans[stk->direction][0][ii];
                coor_trans[1] += xyz[ii] * coordinate_trans[stk->direction][1][ii];
                coor_trans[2] += xyz[ii] * coordinate_trans[stk->direction][2][ii];
            }

            xyz[0] = coor_trans[0];
            xyz[1] = coor_trans[1];
            xyz[2] = coor_trans[2];
            points.timestamp = cur_time_ns;
            points.axis = TripleAxisSensorEvent;
            points.x = xyz[0];
            points.y = xyz[1];
            points.z = xyz[2];

            memcpy(dst_buf, (void *)(&points), sizeof(struct sensor_dat_point_t));
            cur_time_ns += dev->interval_time;
            dst_buf++;
            dev->data_len++;
            if (dev->data_len >= STK8321_MAX_FIFO_LEN) {
                dev->data_len = 0;
            }
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "timestamp = %lld, x = %f, y = %f, z = %f", points.timestamp, points.x, points.y, points.z);
        }

    }
    dev->old_timestamp = cur_time_ns;

    return IOT_ERR_SUCCESS;

error:

    return IOT_ERR_S_FAILURE;
}

static int32_t stk8321_read_data_polling(SensorDevice *dev)
{
    int ret = 0;
    float stk8321_GSensorData[SENSOR_DATA_LEN];
    float *p = NULL;

    memset(stk8321_GSensorData, 0x00, sizeof(stk8321_GSensorData));
    ret = stk_read_accel_rawdata();
    if (ret) {
        stk8321_GSensorData[0] = 0.0f;
        stk8321_GSensorData[1] = 0.0f;
        stk8321_GSensorData[2] = 0.0f;
        stk8321_GSensorData[3] = 0.0f;

        return IOT_ERR_S_FAILURE;
    }

    stk8321_GSensorData[0] = (float)(stk->xyz[0]) * 9.80665f / stk->sensitivity;    //m/s2
    stk8321_GSensorData[1] = (float)(stk->xyz[1]) * 9.80665f / stk->sensitivity;    //m/s2
    stk8321_GSensorData[2] = (float)(stk->xyz[2]) * 9.80665f / stk->sensitivity;    //m/s2
    stk8321_GSensorData[3] = (float)(sensor_get_ms());
    p = (float *)dev->data_buf + dev->data_len;
    memcpy((void *)p, &stk8321_GSensorData[0], sizeof(stk8321_GSensorData));
    dev->data_len++;

    if (dev->data_len >= dev->info->hardware_info->fifo_max) {
        dev->data_len = 0;
    }

    return IOT_ERR_SUCCESS;
}

static void stk8321_power_on(void)
{
#ifndef SENSOR_HUB_APP
    //pmic_sensor_power_enable(1, TAG_ACCEL -1);
#endif
}

static void stk8321_power_off(void)
{
#ifndef SENSOR_HUB_APP
    //pmic_sensor_power_enable(0, TAG_ACCEL - 1);
#endif
}

/* sensor.c probe create mutex, invoke sensor->ops->init */
static int32_t stk8321_init(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        goto error;
    }
    stk8321_power_on();
    stk_data_initialize();  //init struct stk_data
    ret = stk_get_pid();    //check chip id
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "stk8321 get chip id failed!");

        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "stk8321_Init Done!");
    stk8321_power_off();

    return IOT_ERR_SUCCESS;

error:
    stk8321_power_off();

    return IOT_ERR_S_FAILURE;
}

/**********************************************************************
 * stk8321_set_power function be used for st serial device close and open
 ***********************************************************************/
static int32_t stk8321_set_power(SensorDevice *dev, uint8_t on)
{
    int32_t ret = 0;

    if (on) {
        stk8321_power_on();
        ret = stk_sw_reset();
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s stk_sw_reset error", __func__);
            goto error;
        }
        ret = stk8321_reg_write(STK8XXX_REG_INTCFG1, STK8XXX_INTCFG1_INT2_ACTIVE_H | STK8XXX_INTCFG1_INT1_OD_PUSHPULL);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK8XXX_REG_INTCFG1 error ret=0x%x", __func__, ret);
            goto error;
        }
    }
    else {
        dev->old_timestamp = 0;
        ret = stk_change_power_mode(STK8XXX_PWMD_SUSPEND);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s stk_change_power_mode STK8XXX_PWMD_SUSPEND error", __func__);
            goto error;
        }
    }
    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

static int32_t stk8321_io_read_data(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        goto error;
    }
    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            stk->fifo = true;
            ret = stk8321_read_data_polling(dev);
            break;
        case SENSOR_FIFO_MODE:
            stk->fifo = true;
            ret = stk8321_read_fifo_data(dev);
            break;
        case SENSOR_ANYMOTION_INT:
            break;
        default:
            break;
    }

    return ret;
error:

    return ret;
}

static int32_t stk8321_control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;
    uint32_t max_odr = 0;
    SensorItemInfo *node = NULL;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    switch (cmd) {
        case SENSOR_CTRL_GET_ID:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            *((uint8_t *)arg) = dev->info->hardware_info->chip_id;
            break;
        case SENSOR_CTRL_SET_RANGE:
            (void)arg;
            ret = stk_range_selection((stk_rangesel)(dev->info->sample_range));
            dev->info->senstive = stk->sensitivity;
            break;
        case SENSOR_CTRL_SET_ODR:
            (void)arg;
            SENSOR_LL_READ(dev->algo_list, node) {
                if ((node) && (node->odr > max_odr)) {
                    max_odr = node->odr;
                }
            }
            dev->info->odr = max_odr;
            printf("%s set max odr = %d\n", __func__, max_odr);
            ret = stk8321_set_odr(dev);
            break;
        case SENSOR_CTRL_SET_MODE:
            (void)arg;
            ret = stk8321_set_mode(dev);
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            ret = stk8321_set_power(dev, *(uint8_t *)arg);
            break;
        case SENSOR_CTRL_SELF_TEST:
            ret = stk_selftest();
            break;
        case SENSOR_CTRL_GET_INT_STATUS:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            ret = stk8321_interrupt_src_detect(dev, (uint8_t *)arg);
            break;
        case SENSOR_CTRL_CLEAR_INT_STATUS:
            ret = stk8321_clear_latch(dev);
            break;
        case SENSOR_CTRL_SET_FUNC:
            break;
        case SENSOR_CTRL_EXEC_CALIBRATION:
            break;
        case SENSOR_CTRL_SUSPEND:
            ret = stk8321_set_power(dev, 0);
            break;
        case SENSOR_CTRL_SOFT_RESET:
            ret = stk_sw_reset();
            break;
        default:
            break;
    }

    return ret;
}

static const SensorOps stk8321_ops = {
    .init = stk8321_init,
    .io_read_data = stk8321_io_read_data,
    .control = stk8321_control,
};

static const SensorHardWareInfo stk8321_hw_info = {
    .i2c_dev = G_SENSOR_I2C_INDEX,
    .slave_addr = STK8321_IIC_ADDR,
    .pin_conf_index = 0,
    .gpio_irq_1 = G_SENSOR_GPIO_INT1,
    .gpio_irq_2 = G_SENSOR_GPIO_INT2,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = STK8321_MAX_FIFO_LEN,
    .chip_id = 0x23,
};

/*if need support more sports function, sensor odr set 35hz*/
static SensorInfo stk8321_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = SAMPLE_RANGE_16G,
    .senstive = 256,
    .hardware_info = &stk8321_hw_info,
};

SensorDevice stk8321_gsensor = {
    .ops = &stk8321_ops,
    .name = "stk8321",
    .tag = TAG_ACCEL,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &stk8321_info,
    .polling_timer = NULL,
    .polling_period = 0,//ms
    .polling_timer_callback = NULL,
    .hardware_info = NULL,
};

#endif
