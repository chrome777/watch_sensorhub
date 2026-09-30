/**
 * Copyright (c) 2020-2021 PixArt Imaging Inc.
 * All Rights Reserved.
 * Confidential and Proprietary - PixArt Imaging Inc.
 **/
#include "pah_815x_hal.h"
#include "pah_815x_main.h"
#include "pah_815x_define.h"
#include "pah_util.h"

/*============================================================================ */
/* Macro */
/*============================================================================ */
#define DEBUG_PRINT(...)    PAH_815X_DEBUG_PRINT(plat->printer, __VA_ARGS__)
#define DELAY_MS(ms)    plat->time.delay_ms(&plat->time, ms)

#define PAH_815X_SET_BITSLICE(var, bitname, val) \
        PAH_SET_BITSLICE(var, bitname ## __POS, bitname ## __MSK, val)

#define PAH_815X_GET_BITSLICE(var, bitname) \
        PAH_GET_BITSLICE(var, bitname ## __POS, bitname ## __MSK)

#define WRITE_BIT(var, pos, value) \
        do { \
            if (value) \
            PAH_SET_BIT(var, pos); \
            else \
            PAH_CLEAR_BIT(var, pos); \
        } while (0)

/*============================================================================ */
/* Definition */
/*============================================================================ */
#define POWER_TOOGLE_DELAY_MS (2)

/*============================================================================ */
/* Private function */
/*============================================================================ */
static pah_ret comm_write(pah_plat *plat, uint8_t addr, uint8_t data);

#define comm_burst_write(plat, addr, data, write_size)  pah_815x_hal_comm_write(plat, addr, data, write_size)
#define comm_read(plat, addr, data)                     pah_815x_hal_comm_read(plat, addr, data, 1)
#define comm_burst_read(plat, addr, data, read_size)    pah_815x_hal_comm_read(plat, addr, data, read_size)

/*============================================================================ */
/* Public function */
/*============================================================================ */
pah_ret pah_815x_hal_comm_write(pah_plat *plat, uint8_t addr, const uint8_t *data, size_t write_size)
{
#ifdef PAH_815X_ENABLE_SPI_READ_WRITE_BIT_CONTROL
    if (plat->comm.type == PAH_PLAT_COMM_SPI) {
        PAH_CLEAR_BIT(addr, 7);
    }
#endif

    return plat->comm.write(&plat->comm, addr, data, write_size);
}

pah_ret pah_815x_hal_comm_read(pah_plat *plat, uint8_t addr, uint8_t *data, size_t read_size)
{
#ifdef PAH_815X_ENABLE_SPI_READ_WRITE_BIT_CONTROL
    if (plat->comm.type == PAH_PLAT_COMM_SPI) {
        PAH_SET_BIT(addr, 7);
    }
#endif

    return plat->comm.read(&plat->comm, addr, data, read_size);
}

pah_ret pah_815x_hal_switch_bank(pah_plat *plat, uint8_t bank)
{
    return comm_write(plat, PAH_815X_SWITCH_BANK__ADDR, bank);
}

pah_ret pah_815x_hal_set_power(pah_plat *plat, bool power_up)
{
    pah_ret ret;
    uint8_t data = (power_up ? PAH_815X_B4_POWERDN_MODE__POWER_UP : PAH_815X_B4_POWERDN_MODE__POWER_DOWN);

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__4);
    PAH_CHECK_RET(ret);
    ret = comm_write(plat, PAH_815X_B4_POWERDN_MODE__ADDR, data);
    PAH_CHECK_RET(ret);

    DELAY_MS(POWER_TOOGLE_DELAY_MS);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_soft_reset(pah_plat *plat)
{
    pah_ret ret;

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__4);
    PAH_CHECK_RET(ret);

    ret = comm_write(plat, PAH_815X_B4_POWERDN_MODE__ADDR, PAH_815X_B4_POWERDN_MODE__POWER_DOWN);
    PAH_CHECK_RET(ret);
    DELAY_MS(POWER_TOOGLE_DELAY_MS);

    ret = comm_write(plat, PAH_815X_B4_POWERDN_MODE__ADDR, PAH_815X_B4_POWERDN_MODE__POWER_UP);
    PAH_CHECK_RET(ret);
    DELAY_MS(POWER_TOOGLE_DELAY_MS);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_report_start_timer_enable(pah_plat *plat)
{
    pah_ret ret;

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__2);
    PAH_815X_CHECK_RET(ret);
    ret = comm_write(plat, PAH_815X_B2_RPTTIMER_ENABLE__ADDR, PAH_815X_B2_RPTTIMER_ENABLE__VALUE);
    PAH_815X_CHECK_RET(ret);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_set_update_flag(pah_plat *plat)
{
    pah_ret ret;

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__2);
    PAH_815X_CHECK_RET(ret);
    ret = comm_write(plat, PAH_815X_B2_UPDATE_FLAG__ADDR, PAH_815X_B2_UPDATE_FLAG__VALUE);
    PAH_815X_CHECK_RET(ret);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_set_int_status(pah_plat *plat, const pah_815x_int_status *int_status)
{
    pah_ret ret;

    if (int_status->value == 0) {
        return PAH_RET_SUCCESS;
    }

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__2);
    PAH_815X_CHECK_RET(ret);

    if (int_status->data[0] > 0) {
        ret = comm_write(plat, PAH_815X_B2_INT_REQ_1__ADDR, int_status->data[0]);
        PAH_815X_CHECK_RET(ret);
    }
    if (int_status->data[1] > 0) {
        ret = comm_write(plat, PAH_815X_B2_INT_REQ_2__ADDR, int_status->data[1]);
        PAH_815X_CHECK_RET(ret);
    }

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_set_fifo_clk(pah_plat *plat, bool enable)
{
    pah_ret ret;
    uint8_t value = (enable ? PAH_815X_B2_MANUAL_CLK__ENABLE : PAH_815X_B2_MANUAL_CLK__DISABLE);

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__2);
    PAH_815X_CHECK_RET(ret);
    ret = comm_write(plat, PAH_815X_B2_MANUAL_CLK__ADDR, value);
    PAH_815X_CHECK_RET(ret);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_set_fifo_cs(pah_plat *plat, bool enable)
{
    pah_ret ret;
    uint8_t value = (enable ? PAH_815X_B2_FIFO_CS__ENABLE_PPG : PAH_815X_B2_FIFO_CS__DISABLE);

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__2);
    PAH_815X_CHECK_RET(ret);
    ret = comm_write(plat, PAH_815X_B2_FIFO_CS__ADDR, value);
    PAH_815X_CHECK_RET(ret);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_write_reg_arr(pah_plat *plat, const pah_reg_arr *reg_arr)
{
    return pah_815x_hal_write_reg_array(plat, reg_arr->reg_arr, reg_arr->reg_arr_len);
}

pah_ret pah_815x_hal_write_reg_array(pah_plat *plat, const uint8_t reg_array[][2], size_t length)
{
    pah_ret ret;
    size_t i = 0;

    if (length == 0) {
        return PAH_RET_SUCCESS;
    }
    if (plat->comm.write_array) {
        return plat->comm.write_array(&plat->comm, reg_array, length);
    }

    for (i = 0; i < length; ++i) {
        ret = comm_write(plat, reg_array[i][0], reg_array[i][1]);
        if (PAH_FAILED(ret)) {
            return ret;
        }
    }

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_write_ppg_reg_arr(pah_plat *plat, const pah_reg_arr *ppg_reg_arr, uint16_t *rpt_divider)
{
    pah_ret ret;
    bool is_bank2 = false;
    uint32_t i = 0;
    uint8_t rpt_divider_low = PAH_UINT16_LOW(*rpt_divider);
    uint8_t rpt_divider_high = PAH_UINT16_HIGH(*rpt_divider);

    ret = pah_815x_hal_write_reg_arr(plat, ppg_reg_arr);
    PAH_815X_CHECK_RET(ret);

    for (i = 0; i < ppg_reg_arr->reg_arr_len; ++i) {
        uint8_t addr = ppg_reg_arr->reg_arr[i][0];
        uint8_t value = ppg_reg_arr->reg_arr[i][1];

        if (addr == PAH_815X_SWITCH_BANK__ADDR) {
            is_bank2 = (value == PAH_815X_SWITCH_BANK__2);
        }

        if (is_bank2) {
            if (addr == PAH_815X_B2_RPT_DIVIDER__L__ADDR) {
                rpt_divider_low = value;
            }
            else if (addr == PAH_815X_B2_RPT_DIVIDER__H__ADDR) {
                rpt_divider_high = value;
            }
        }
    }

    *rpt_divider = ((uint16_t)rpt_divider_high << 8) | rpt_divider_low;

    return PAH_RET_SUCCESS;
}

pah_ret pah_815X_hal_write_ppg_led_on(pah_plat *plat, uint8_t ppg_ch_led_value[PAH_815X_PPG_CH_NUM])
{
    const uint8_t reg_array[][2] = {
        { PAH_815X_SWITCH_BANK__ADDR, PAH_815X_SWITCH_BANK__1 },
        { PAH_815X_REG_B1_LED_D, ppg_ch_led_value[PAH_815X_PPG_CH_D] },
        { PAH_815X_SWITCH_BANK__ADDR, PAH_815X_SWITCH_BANK__2 },
        { PAH_815X_REG_B2_LED_A, ppg_ch_led_value[PAH_815X_PPG_CH_A] },
        { PAH_815X_REG_B2_LED_B, ppg_ch_led_value[PAH_815X_PPG_CH_B] },
        { PAH_815X_REG_B2_LED_C, ppg_ch_led_value[PAH_815X_PPG_CH_C] },
    };

    return pah_815x_hal_write_reg_array(plat, reg_array, PAH_ARRAY_SIZE(reg_array));
}

pah_ret pah_815X_hal_write_ppg_led_off(pah_plat *plat, uint8_t ppg_ch_led_value[PAH_815X_PPG_CH_NUM])
{
    const uint8_t reg_array[][2] = {
        { PAH_815X_SWITCH_BANK__ADDR, PAH_815X_SWITCH_BANK__1 },
        { PAH_815X_REG_B1_LED_D, PAH_815X_SET_BITSLICE(ppg_ch_led_value[PAH_815X_PPG_CH_D], PAH_815X_B1_LED_D_CTRL, 0x00) },
        { PAH_815X_SWITCH_BANK__ADDR, PAH_815X_SWITCH_BANK__2 },
        { PAH_815X_REG_B2_LED_A, PAH_815X_SET_BITSLICE(ppg_ch_led_value[PAH_815X_PPG_CH_A], PAH_815X_B2_LED_A_CTRL, 0x00) },
        { PAH_815X_REG_B2_LED_B, PAH_815X_SET_BITSLICE(ppg_ch_led_value[PAH_815X_PPG_CH_B], PAH_815X_B2_LED_B_CTRL, 0x00) },
        { PAH_815X_REG_B2_LED_C, PAH_815X_SET_BITSLICE(ppg_ch_led_value[PAH_815X_PPG_CH_C], PAH_815X_B2_LED_C_CTRL, 0x00) },
    };

    return pah_815x_hal_write_reg_array(plat, reg_array, PAH_ARRAY_SIZE(reg_array));
}

pah_ret pah_815x_hal_write_ppg_ps_reg(pah_plat *plat, uint8_t ppg_ps_reg[PAH831X_PPG_PS_REG__NUM])
{
    const uint8_t reg_array[][2] = {
        { PAH_815X_SWITCH_BANK__ADDR, PAH_815X_SWITCH_BANK__1 },
        { PAH_815X_B1_CH_D_MAX_EXPOTIME_1__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X08] },
        { PAH_815X_B1_CH_D_MAX_EXPOTIME_2__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X09] },
        { PAH_815X_B1_LED_DAC_MAX_D__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X0B] },
        { PAH_815X_B1_CH_D_AE__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X10] },
        { PAH_815X_SWITCH_BANK__ADDR, PAH_815X_SWITCH_BANK__2 },
        { PAH_815X_B2_CH_A_MAX_EXPOTIME_1__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X48] },
        { PAH_815X_B2_CH_A_MAX_EXPOTIME_2__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X49] },
        { PAH_815X_B2_LED_DAC_MAX_A__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X4B] },
        { PAH_815X_B2_CH_A_AE__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X4D] },
        { PAH_815X_B2_CH_B_MAX_EXPOTIME_1__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X53] },
        { PAH_815X_B2_CH_B_MAX_EXPOTIME_2__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X54] },
        { PAH_815X_B2_LED_DAC_MAX_B__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X56] },
        { PAH_815X_B2_CH_B_AE__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X58] },
        { PAH_815X_B2_CH_C_MAX_EXPOTIME_1__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X5E] },
        { PAH_815X_B2_CH_C_MAX_EXPOTIME_2__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X5F] },
        { PAH_815X_B2_LED_DAC_MAX_C__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X61] },
        { PAH_815X_B2_CH_C_AE__ADDR, ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X63] },
    };

    return pah_815x_hal_write_reg_array(plat, reg_array, PAH_ARRAY_SIZE(reg_array));
}

pah_ret pah_815x_hal_write_ppg_report_data_num(pah_plat *plat, uint16_t report_data_num)
{
    const uint8_t reg_array[][2] = {
        { PAH_815X_SWITCH_BANK__ADDR, PAH_815X_SWITCH_BANK__2 },
        { PAH_815X_B2_PPG_REPORT_NUM__L__ADDR, PAH_UINT16_LOW(report_data_num) },
        { PAH_815X_B2_PPG_REPORT_NUM__H__ADDR, (PAH_UINT16_HIGH(report_data_num) & PAH_815X_B2_PPG_REPORT_NUM__H__MSK) },
    };

    return pah_815x_hal_write_reg_array(plat, reg_array, PAH_ARRAY_SIZE(reg_array));
}

pah_ret pah_815x_hal_write_cap_report_data_num(pah_plat *plat, uint16_t report_data_num)
{
    const uint8_t reg_array[][2] = {
        { PAH_815X_SWITCH_BANK__ADDR, PAH_815X_SWITCH_BANK__2 },
        { PAH_815X_B2_CAP_REPORT_NUM__L__ADDR, PAH_UINT16_LOW(report_data_num) },
        { PAH_815X_B2_CAP_REPORT_NUM__H__ADDR, (PAH_UINT16_HIGH(report_data_num) & PAH_815X_B2_CAP_REPORT_NUM__H__MSK) },
    };

    return pah_815x_hal_write_reg_array(plat, reg_array, PAH_ARRAY_SIZE(reg_array));
}

pah_ret pah_815x_hal_write_cap_touch_threshold(pah_plat *plat, uint16_t touch_threshold)
{
    const uint8_t reg_array[][2] = {
        { PAH_815X_SWITCH_BANK__ADDR, PAH_815X_SWITCH_BANK__9 },
        { PAH_815X_B9_CAP_TOUCH_THRESHOLD__L__ADDR, PAH_UINT16_LOW(touch_threshold) },
        { PAH_815X_B9_CAP_TOUCH_THRESHOLD__H__ADDR, PAH_UINT16_HIGH(touch_threshold) },
    };

    return pah_815x_hal_write_reg_array(plat, reg_array, PAH_ARRAY_SIZE(reg_array));
}

pah_ret pah_815x_hal_write_cap_notouch_threshold(pah_plat *plat, uint16_t notouch_threshold)
{
    const uint8_t reg_array[][2] = {
        { PAH_815X_SWITCH_BANK__ADDR, PAH_815X_SWITCH_BANK__9 },
        { PAH_815X_B9_CAP_NOTOUCH_THRESHOLD__L__ADDR, PAH_UINT16_LOW(notouch_threshold) },
        { PAH_815X_B9_CAP_NOTOUCH_THRESHOLD__H__ADDR, PAH_UINT16_HIGH(notouch_threshold) },
    };

    return pah_815x_hal_write_reg_array(plat, reg_array, PAH_ARRAY_SIZE(reg_array));
}

pah_ret pah_815x_hal_read_product_id(pah_plat *plat, uint16_t *product_id)
{
    pah_ret ret;

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__2);
    PAH_CHECK_RET(ret);
    ret = comm_burst_read(plat, PAH_815X_B2_PRODUCT_ID__ADDR, (uint8_t *)product_id, PAH_815X_B2_PRODUCT_ID__SIZE);
    PAH_CHECK_RET(ret);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_read_int_status(pah_plat *plat, pah_815x_int_status *int_status)
{
    pah_ret ret;
    pah_815x_int_status result_int_status;

    result_int_status.value = 0;

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__2);
    PAH_815X_CHECK_RET(ret);
    ret = comm_read(plat, PAH_815X_B2_INT_REQ_1__ADDR, &result_int_status.data[0]);
    PAH_815X_CHECK_RET(ret);

    if (result_int_status.has_int_req_2) {
        ret = comm_read(plat, PAH_815X_B2_INT_REQ_2__ADDR, &result_int_status.data[1]);
        PAH_815X_CHECK_RET(ret);
    }

    *int_status = result_int_status;

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_read_ppg_data_num(pah_plat *plat, uint16_t *ppg_data_num)
{
    pah_ret ret;

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__2);
    PAH_815X_CHECK_RET(ret);
    ret = comm_burst_read(plat, PAH_815X_B2_PPG_FIFO_NUM__ADDR, (uint8_t *)ppg_data_num, PAH_815X_B2_PPG_FIFO_NUM__SIZE);
    PAH_815X_CHECK_RET(ret);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_read_ppg_fifo(pah_plat *plat, uint8_t *buffer, size_t buffer_size, uint16_t sample_size, uint16_t request_sample_num, uint16_t *actual_sample_num)
{
    pah_ret ret;
    uint16_t result_sample_num_read = request_sample_num;
    uint16_t allow_sample_num = 0;
    size_t total_read_size = 0;
    size_t max_read_size = 0;
    size_t fifo_index = 0;
    uint8_t tmp_buffer[PPG_SAMPLE_POINTS] __attribute__ ((aligned(32)));

    /* Determine read sample number which is limit by buffer size */
    allow_sample_num = (uint16_t)(buffer_size / sample_size);
    if (result_sample_num_read > allow_sample_num) {
        result_sample_num_read = allow_sample_num;
    }

/*
 * e.g. hr
 * result_sample_num_read = 20
 * sample_size = 3 * 4 = 12.
 * total_read_size = 240.
 * #define PXI_I2C_MAX_COMM_SIZE    0xFF
 * plat->comm.max_length = PXI_I2C_MAX_COMM_SIZE
 * max_read_size = 240
 */

    /* Determine read size which must be less than the platform limit */
    total_read_size = (size_t)result_sample_num_read * sample_size;
    max_read_size = (total_read_size < plat->comm.max_length) ? total_read_size : plat->comm.max_length;
    max_read_size = (max_read_size / sample_size) * sample_size;

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__2);
    PAH_815X_CHECK_RET(ret);
    ret = comm_write(plat, PAH_815X_B2_MANUAL_CLK__ADDR, PAH_815X_B2_MANUAL_CLK__ENABLE);
    PAH_815X_CHECK_RET(ret);
    ret = comm_write(plat, PAH_815X_B2_FIFO_CS__ADDR, PAH_815X_B2_FIFO_CS__ENABLE_PPG);
    PAH_815X_CHECK_RET(ret);
    while (fifo_index < total_read_size) {
        size_t remaining_size = total_read_size - fifo_index;
        size_t read_size = (remaining_size < max_read_size) ? remaining_size : max_read_size;
/*
 * if use polling mode, sample base gsensor irq.
 * if gsensor sample rate is 25Hz, watermark is 30, so gsensor report irq period is 1200ms.
 * 1200ms ppg data over 256, need read subpackage, and calc max_read_size.
 * e.g.
 * request_sample_num = 22
 * total_read_size = 22 * 12 = 264
 * max_read_size = (256 / 12) * 12 = 252.
 * So cannot promise buffer addr 32 align.
 * Less than 256 can read once, and input buffer default 32 align.
 */
        if (total_read_size > PXI_I2C_MAX_COMM_SIZE) {
            ret = comm_burst_read(plat, PAH_815X_B2_PPG_FIFO_DATA__ADDR, tmp_buffer, read_size);
            memcpy(&buffer[fifo_index], tmp_buffer, read_size);
        }
        else {
            ret = comm_burst_read(plat, PAH_815X_B2_PPG_FIFO_DATA__ADDR, &buffer[fifo_index], read_size);
        }
        PAH_815X_CHECK_RET(ret);
        fifo_index += read_size;
    }

    ret = comm_write(plat, PAH_815X_B2_FIFO_CS__ADDR, PAH_815X_B2_FIFO_CS__DISABLE);
    PAH_815X_CHECK_RET(ret);
    ret = comm_write(plat, PAH_815X_B2_MANUAL_CLK__ADDR, PAH_815X_B2_MANUAL_CLK__DISABLE);
    PAH_815X_CHECK_RET(ret);

    *actual_sample_num = result_sample_num_read;

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_read_touch_flag(pah_plat *plat, bool *is_touched)
{
    pah_ret ret;
    uint8_t data = 0;

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__2);
    PAH_815X_CHECK_RET(ret);
    ret = comm_read(plat, PAH_815X_B2_TOUCH_FLAG__ADDR, &data);
    PAH_815X_CHECK_RET(ret);

    *is_touched = PAH_815X_GET_BITSLICE(data, PAH_815X_B2_TOUCH_FLAG);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_read_ir_touch_value(pah_plat *plat, uint16_t *ir_touch_value)
{
    pah_ret ret;

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__2);
    PAH_815X_CHECK_RET(ret);
    ret = comm_burst_read(plat, PAH_815X_B2_IR_TOUCH_VALUE__ADDR, (uint8_t *)ir_touch_value, PAH_815X_B2_IR_TOUCH_VALUE__SIZE);
    PAH_815X_CHECK_RET(ret);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_read_cap_data_num(pah_plat *plat, uint16_t *cap_data_num)
{
    pah_ret ret;

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__2);
    PAH_815X_CHECK_RET(ret);
    ret = comm_burst_read(plat, PAH_815X_B2_CAP_FIFO_NUM__ADDR, (uint8_t *)cap_data_num, PAH_815X_B2_CAP_FIFO_NUM__SIZE);
    PAH_815X_CHECK_RET(ret);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_read_cap_fifo(pah_plat *plat, uint8_t *buffer, size_t buffer_size, uint16_t sample_size, uint16_t request_sample_num, uint16_t *actual_sample_num)
{
    pah_ret ret;
    uint16_t result_sample_num_read = request_sample_num;
    uint16_t allow_sample_num = 0;
    size_t total_read_size = 0;
    size_t max_read_size = 0;
    size_t fifo_index = 0;

    /* Determine read sample number which is limit by buffer size */
    allow_sample_num = (uint16_t)(buffer_size / sample_size);
    if (result_sample_num_read > allow_sample_num) {
        result_sample_num_read = allow_sample_num;
    }

    /* Determine read size which must be less than the platform limit */
    total_read_size = (size_t)result_sample_num_read * sample_size;
    max_read_size = (total_read_size < plat->comm.max_length) ? total_read_size : plat->comm.max_length;
    max_read_size = (max_read_size / sample_size) * sample_size;

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__2);
    PAH_815X_CHECK_RET(ret);
    ret = comm_write(plat, PAH_815X_B2_MANUAL_CLK__ADDR, PAH_815X_B2_MANUAL_CLK__ENABLE);
    PAH_815X_CHECK_RET(ret);
    ret = comm_write(plat, PAH_815X_B2_FIFO_CS__ADDR, PAH_815X_B2_FIFO_CS__ENABLE_CAP);
    PAH_815X_CHECK_RET(ret);

    while (fifo_index < total_read_size) {
        size_t remaining_size = total_read_size - fifo_index;
        size_t read_size = (remaining_size < max_read_size) ? remaining_size : max_read_size;

        ret = comm_burst_read(plat, PAH_815X_REG_B2_CAP_FIFO_DATA, &buffer[fifo_index], read_size);
        PAH_815X_CHECK_RET(ret);

        fifo_index += read_size;
    }

    ret = comm_write(plat, PAH_815X_B2_FIFO_CS__ADDR, PAH_815X_B2_FIFO_CS__DISABLE);
    PAH_815X_CHECK_RET(ret);
    ret = comm_write(plat, PAH_815X_B2_MANUAL_CLK__ADDR, PAH_815X_B2_MANUAL_CLK__DISABLE);
    PAH_815X_CHECK_RET(ret);

    *actual_sample_num = result_sample_num_read;

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_hal_read_cap_raw_data(pah_plat *plat, uint8_t *data, size_t read_size)
{
    pah_ret ret;

    ret = pah_815x_hal_switch_bank(plat, PAH_815X_SWITCH_BANK__2);
    PAH_815X_CHECK_RET(ret);
    ret = comm_write(plat, PAH_815X_B2_MANUAL_CLK__ADDR, PAH_815X_B2_MANUAL_CLK__ENABLE);
    PAH_815X_CHECK_RET(ret);
    ret = comm_write(plat, PAH_815X_B2_FIFO_CS__ADDR, PAH_815X_B2_FIFO_CS__ENABLE_CAP_RAW);
    PAH_815X_CHECK_RET(ret);

    ret = comm_burst_read(plat, PAH_815X_B2_CAP_RAW_DATA__ADDR, data, read_size);
    PAH_815X_CHECK_RET(ret);

    ret = comm_write(plat, PAH_815X_B2_FIFO_CS__ADDR, PAH_815X_B2_FIFO_CS__DISABLE);
    PAH_815X_CHECK_RET(ret);
    ret = comm_write(plat, PAH_815X_B2_MANUAL_CLK__ADDR, PAH_815X_B2_MANUAL_CLK__DISABLE);
    PAH_815X_CHECK_RET(ret);

    return PAH_RET_SUCCESS;
}

void pah_815x_hal_get_ppg_ch_led_value(const pah_reg_arr *ppg_reg_arr, uint8_t ppg_ch_led_value[PAH_815X_PPG_CH_NUM])
{
    uint32_t i = 0;
    bool is_bank1 = false;
    bool is_bank2 = false;

    memset(ppg_ch_led_value, 0, sizeof(uint8_t) * PAH_815X_PPG_CH_NUM);

    for (i = 0; i < ppg_reg_arr->reg_arr_len; ++i) {
        uint8_t addr = ppg_reg_arr->reg_arr[i][0];
        uint8_t value = ppg_reg_arr->reg_arr[i][1];

        if (addr == PAH_815X_SWITCH_BANK__ADDR) {
            is_bank1 = (value == PAH_815X_SWITCH_BANK__1);
            is_bank2 = (value == PAH_815X_SWITCH_BANK__2);
        }

        if (is_bank1) {
            if (addr == PAH_815X_REG_B1_LED_D) {
                ppg_ch_led_value[PAH_815X_PPG_CH_D] = value;
            }
        }
        else if (is_bank2) {
            if (addr == PAH_815X_REG_B2_LED_A) {
                ppg_ch_led_value[PAH_815X_PPG_CH_A] = value;
            }
            else if (addr == PAH_815X_REG_B2_LED_B) {
                ppg_ch_led_value[PAH_815X_PPG_CH_B] = value;
            }
            else if (addr == PAH_815X_REG_B2_LED_C) {
                ppg_ch_led_value[PAH_815X_PPG_CH_C] = value;
            }
        }
    }
}

void pah_815x_hal_get_ppg_ch_value(const pah_reg_arr *ppg_reg_arr, uint8_t ppg_ch_value[PAH_815X_PPG_CH_NUM])
{
    uint32_t i = 0;
    bool is_bank1 = false;
    bool is_bank2 = false;

    memset(ppg_ch_value, 0, sizeof(ppg_ch_value[0]) * PAH_815X_PPG_CH_NUM);

    for (i = 0; i < ppg_reg_arr->reg_arr_len; ++i) {
        uint8_t addr = ppg_reg_arr->reg_arr[i][0];
        uint8_t value = ppg_reg_arr->reg_arr[i][1];

        if (addr == PAH_815X_SWITCH_BANK__ADDR) {
            is_bank1 = (value == PAH_815X_SWITCH_BANK__1);
            is_bank2 = (value == PAH_815X_SWITCH_BANK__2);
        }

        if (is_bank1) {
            if (addr == PAH_815X_B1_CH_D__ADDR) {
                ppg_ch_value[PAH_815X_PPG_CH_D] = value;
            }
        }
        else if (is_bank2) {
            if (addr == PAH_815X_B2_CH_A__ADDR) {
                ppg_ch_value[PAH_815X_PPG_CH_A] = value;
            }
            else if (addr == PAH_815X_B2_CH_B__ADDR) {
                ppg_ch_value[PAH_815X_PPG_CH_B] = value;
            }
            else if (addr == PAH_815X_B2_CH_C__ADDR) {
                ppg_ch_value[PAH_815X_PPG_CH_C] = value;
            }
        }
    }
}

void pah_815x_hal_get_ppg_ch_enabled(uint8_t ppg_ch_value[PAH_815X_PPG_CH_NUM], bool ppg_ch_enabled[PAH_815X_PPG_CH_NUM])
{
    int i = 0;

    for (i = 0; i < PAH_815X_PPG_CH_NUM; ++i) {
        uint8_t value = ppg_ch_value[i];
        ppg_ch_enabled[i] = PAH_CHECK_BIT(value, PAH_815X_CH_X_ENABLE__POS)
                            && PAH_CHECK_BIT(value, PAH_815X_CH_X_FIFO_WRITE__POS);
    }
}

uint8_t pah_815x_hal_get_ppg_ch_num(uint8_t ppg_ch_value[PAH_815X_PPG_CH_NUM])
{
    uint8_t ch_num = 0;
    int i = 0;
    bool ppg_ch_enabled[PAH_815X_PPG_CH_NUM];

    pah_815x_hal_get_ppg_ch_enabled(ppg_ch_value, ppg_ch_enabled);

    for (i = 0; i < PAH_815X_PPG_CH_NUM; ++i) {
        if (ppg_ch_enabled[i]) {
            ++ch_num;
        }
    }

    return ch_num;
}

void pah_815x_hal_get_default_ppg_ps_reg(uint8_t ppg_ps_reg[PAH831X_PPG_PS_REG__NUM])
{
    ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X08] = PAH_815X_B1_CH_D_MAX_EXPOTIME_1__DEFAULT;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X09] = PAH_815X_B1_CH_D_MAX_EXPOTIME_2__DEFAULT;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X0B] = PAH_815X_B1_LED_DAC_MAX_D__DEFAULT;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X10] = PAH_815X_B1_CH_D_AE__DEFAULT;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X48] = PAH_815X_B2_CH_A_MAX_EXPOTIME_1__DEFAULT;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X49] = PAH_815X_B2_CH_A_MAX_EXPOTIME_2__DEFAULT;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X4B] = PAH_815X_B2_LED_DAC_MAX_A__DEFAULT;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X4D] = PAH_815X_B2_CH_A_AE__DEFAULT;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X53] = PAH_815X_B2_CH_B_MAX_EXPOTIME_1__DEFAULT;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X54] = PAH_815X_B2_CH_B_MAX_EXPOTIME_2__DEFAULT;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X56] = PAH_815X_B2_LED_DAC_MAX_B__DEFAULT;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X58] = PAH_815X_B2_CH_B_AE__DEFAULT;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X5E] = PAH_815X_B2_CH_C_MAX_EXPOTIME_1__DEFAULT;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X5F] = PAH_815X_B2_CH_C_MAX_EXPOTIME_2__DEFAULT;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X61] = PAH_815X_B2_LED_DAC_MAX_C__DEFAULT;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X63] = PAH_815X_B2_CH_C_AE__DEFAULT;
}

void pah_815x_hal_get_enable_ppg_ps_reg(uint8_t ppg_ps_reg[PAH831X_PPG_PS_REG__NUM])
{
    ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X08] = 0x19;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X09] = 0x00;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X0B] = 0x01;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X10] = 0x00;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X48] = 0x19;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X49] = 0x00;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X4B] = 0x01;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X4D] = 0x00;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X53] = 0x19;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X54] = 0x00;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X56] = 0x01;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X58] = 0x00;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X5E] = 0x19;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X5F] = 0x00;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X61] = 0x01;
    ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X63] = 0x00;
}

void pah_815x_hal_get_ppg_ps_reg(const pah_reg_arr *ppg_reg_arr, uint8_t ppg_ps_reg[PAH831X_PPG_PS_REG__NUM])
{
    uint32_t i = 0;
    bool is_bank1 = false;
    bool is_bank2 = false;

    for (i = 0; i < ppg_reg_arr->reg_arr_len; ++i) {
        uint8_t addr = ppg_reg_arr->reg_arr[i][0];
        uint8_t value = ppg_reg_arr->reg_arr[i][1];

        if (addr == PAH_815X_SWITCH_BANK__ADDR) {
            is_bank1 = (value == PAH_815X_SWITCH_BANK__1);
            is_bank2 = (value == PAH_815X_SWITCH_BANK__2);
        }

        if (is_bank1) {
            if (addr == PAH_815X_B1_CH_D_MAX_EXPOTIME_1__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X08] = value;
            }
            else if (addr == PAH_815X_B1_CH_D_MAX_EXPOTIME_2__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X09] = value;
            }
            else if (addr == PAH_815X_B1_LED_DAC_MAX_D__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X0B] = value;
            }
            else if (addr == PAH_815X_B1_CH_D_AE__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B1_0X10] = value;
            }
        }
        else if (is_bank2) {
            if (addr == PAH_815X_B2_CH_A_MAX_EXPOTIME_1__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X48] = value;
            }
            else if (addr == PAH_815X_B2_CH_A_MAX_EXPOTIME_2__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X49] = value;
            }
            else if (addr == PAH_815X_B2_LED_DAC_MAX_A__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X4B] = value;
            }
            else if (addr == PAH_815X_B2_CH_A_AE__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X4D] = value;
            }
            else if (addr == PAH_815X_B2_CH_B_MAX_EXPOTIME_1__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X53] = value;
            }
            else if (addr == PAH_815X_B2_CH_B_MAX_EXPOTIME_2__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X54] = value;
            }
            else if (addr == PAH_815X_B2_LED_DAC_MAX_B__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X56] = value;
            }
            else if (addr == PAH_815X_B2_CH_B_AE__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X58] = value;
            }
            else if (addr == PAH_815X_B2_CH_C_MAX_EXPOTIME_1__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X5E] = value;
            }
            else if (addr == PAH_815X_B2_CH_C_MAX_EXPOTIME_2__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X5F] = value;
            }
            else if (addr == PAH_815X_B2_LED_DAC_MAX_C__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X61] = value;
            }
            else if (addr == PAH_815X_B2_CH_C_AE__ADDR) {
                ppg_ps_reg[PAH831X_PPG_PS_REG__B2_0X63] = value;
            }
        }
    }
}

uint16_t pah_815x_hal_get_rpt_divider(const pah_reg_arr *ppg_enable_reg_arr, uint16_t old_rpt_divider)
{
    bool is_bank2 = false;
    uint32_t i = 0;
    uint8_t rpt_divider_l = PAH_UINT16_LOW(old_rpt_divider);
    uint8_t rpt_divider_h = PAH_UINT16_HIGH(old_rpt_divider);

    for (i = 0; i < ppg_enable_reg_arr->reg_arr_len; ++i) {
        uint8_t addr = ppg_enable_reg_arr->reg_arr[i][0];
        uint8_t value = ppg_enable_reg_arr->reg_arr[i][1];

        if (addr == PAH_815X_SWITCH_BANK__ADDR) {
            is_bank2 = (value == PAH_815X_SWITCH_BANK__2);
        }

        if (is_bank2) {
            if (addr == PAH_815X_B2_RPT_DIVIDER__L__ADDR) {
                rpt_divider_l = value;
            }
            else if (addr == PAH_815X_B2_RPT_DIVIDER__H__ADDR) {
                rpt_divider_h = value;
            }
        }
    }

    return ((uint16_t)rpt_divider_h << 8) | rpt_divider_l;
}

float pah_815x_hal_get_frame_rate(uint16_t rpt_divider)
{
    /*return 1000000.0f / (rpt_divider * 31.25f); */
    return (float)PAH_815X_B2_RPT_DIVIDER__MAGIC_NUM / rpt_divider;
}

int32_t pah_815x_hal_get_ppg_four_bytes_data(const uint8_t *fifo_data, size_t sample_index, size_t ch_num, size_t ch_index)
{
    return ((fifo_data[(sample_index * ch_num + ch_index) * 4 + 3] << 24) & 0xFF000000)
           | ((fifo_data[(sample_index * ch_num + ch_index) * 4 + 2] << 16) & 0x00FF0000)
           | ((fifo_data[(sample_index * ch_num + ch_index) * 4 + 1] << 8) & 0x0000FF00)
           | ((fifo_data[(sample_index * ch_num + ch_index) * 4 + 0] << 0) & 0x000000FF);
}

uint8_t pah_815x_hal_get_drives_num(const pah_reg_arr *reg_arr)
{
    bool is_right_bank = false;
    uint8_t data = 0;
    uint32_t i = 0;

    for (i = 0; i < reg_arr->reg_arr_len; ++i) {
        uint8_t addr = reg_arr->reg_arr[i][0];
        uint8_t value = reg_arr->reg_arr[i][1];

        if (addr == PAH_815X_SWITCH_BANK__ADDR) {
            is_right_bank = (value == PAH_815X_SWITCH_BANK__7);
        }

        if (is_right_bank) {
            if (addr == PAH_815X_B7_DRIVES_NUM__ADDR) {
                data = value;
            }
        }
    }

    return data + PAH_815X_B7_DRIVES_NUM__PLUS;
}

pah_815x_cap_format pah_815x_hal_get_cap_format(const pah_reg_arr *reg_arr)
{
    pah_815x_cap_format format = PAH_815X_CAP_FORMAT__NONE;
    bool is_bank_2 = false;
    bool is_bank_9 = false;
    uint8_t cap_format_data = 0;
    uint8_t llob_mode_data = 0;
    uint8_t drives_num = pah_815x_hal_get_drives_num(reg_arr);
    uint32_t i = 0;

    for (i = 0; i < reg_arr->reg_arr_len; ++i) {
        uint8_t addr = reg_arr->reg_arr[i][0];
        uint8_t value = reg_arr->reg_arr[i][1];

        if (addr == PAH_815X_SWITCH_BANK__ADDR) {
            is_bank_2 = (value == PAH_815X_SWITCH_BANK__2);
            is_bank_9 = (value == PAH_815X_SWITCH_BANK__9);
        }

        if (is_bank_2) {
            if (addr == PAH_815X_B2_CAP_FORMAT__ADDR) {
                cap_format_data = PAH_815X_GET_BITSLICE(value, PAH_815X_B2_CAP_FORMAT);
            }
        }

        if (is_bank_9) {
            if (addr == PAH_815X_B9_LLOB_MODE__ADDR) {
                llob_mode_data = value;
            }
        }
    }

    switch (cap_format_data) {
        case PAH_815X_B2_CAP_FORMAT__CORDIC:
            format = PAH_815X_CAP_FORMAT__HCCCC;
            break;

        case PAH_815X_B2_CAP_FORMAT__DELTA:
            if (llob_mode_data == PAH_815X_B9_LLOB_MODE__DELTA) {
                format = PAH_815X_CAP_FORMAT__HDDDD;
            }
            else if (llob_mode_data == PAH_815X_B9_LLOB_MODE__REFERENCE && drives_num > 1) {
                format = PAH_815X_CAP_FORMAT__HRPD;
            }
            break;

        case PAH_815X_B2_CAP_FORMAT__CORDIC_DELTA:
            if (llob_mode_data == PAH_815X_B9_LLOB_MODE__DELTA) {
                format = PAH_815X_CAP_FORMAT__HCDCDCDCD;
            }
            else if (llob_mode_data == PAH_815X_B9_LLOB_MODE__REFERENCE && drives_num > 1) {
                format = PAH_815X_CAP_FORMAT__HCCCCRPD;
            }
            break;

        default:
            break;
    }

    return format;
}

uint8_t pah_815x_hal_get_cap_sample_size(pah_815x_cap_format cap_format, uint8_t drives_num)
{
    switch (cap_format) {
        case PAH_815X_CAP_FORMAT__HCCCC:
            return PAH_815X_B2_CAP_FIFO_DATA__HEADER_SIZE
                   + PAH_815X_B2_CAP_FIFO_DATA__CORDIC_SIZE * drives_num;

        case PAH_815X_CAP_FORMAT__HDDDD:
            return PAH_815X_B2_CAP_FIFO_DATA__HEADER_SIZE
                   + PAH_815X_B2_CAP_FIFO_DATA__DELTA_SIZE * drives_num;

        case PAH_815X_CAP_FORMAT__HCDCDCDCD:
            return PAH_815X_B2_CAP_FIFO_DATA__HEADER_SIZE
                   + PAH_815X_B2_CAP_FIFO_DATA__CORDIC_SIZE * drives_num
                   + PAH_815X_B2_CAP_FIFO_DATA__DELTA_SIZE * drives_num;

        case PAH_815X_CAP_FORMAT__HRPD:
            return PAH_815X_B2_CAP_FIFO_DATA__HEADER_SIZE
                   + PAH_815X_B2_CAP_FIFO_DATA__REF_SIZE
                   + PAH_815X_B2_CAP_FIFO_DATA__COMP_SIZE
                   + PAH_815X_B2_CAP_FIFO_DATA__DELTA_SIZE;

        case PAH_815X_CAP_FORMAT__HCCCCRPD:
            return PAH_815X_B2_CAP_FIFO_DATA__HEADER_SIZE
                   + PAH_815X_B2_CAP_FIFO_DATA__CORDIC_SIZE * drives_num
                   + PAH_815X_B2_CAP_FIFO_DATA__REF_SIZE
                   + PAH_815X_B2_CAP_FIFO_DATA__COMP_SIZE
                   + PAH_815X_B2_CAP_FIFO_DATA__DELTA_SIZE;

        default:
            return 0;
    }
}

void pah_815x_hal_get_cap_data(const uint8_t *fifo_data, size_t sample_index, pah_815x_cap_format cap_format, uint8_t drives_num, pah_815x_cap_data *cap_data)
{
    uint8_t sample_size = pah_815x_hal_get_cap_sample_size(cap_format, drives_num);
    const uint8_t *fifo = &fifo_data[sample_index * sample_size];
    uint8_t i = 0;

    memset(cap_data, 0, sizeof(*cap_data));

    if (cap_format != PAH_815X_CAP_FORMAT__NONE) {
        cap_data->header = fifo[0];
    }

    switch (cap_format) {
        case PAH_815X_CAP_FORMAT__HCCCC:
            for (i = 0; i < drives_num; ++i) {
                uint8_t pos = PAH_815X_B2_CAP_FIFO_DATA__HEADER_SIZE + i * PAH_815X_B2_CAP_FIFO_DATA__CORDIC_SIZE;
                memcpy(&cap_data->cordic[i], &fifo[pos], PAH_815X_B2_CAP_FIFO_DATA__CORDIC_SIZE);
            }
            break;

        case PAH_815X_CAP_FORMAT__HDDDD:
            for (i = 0; i < drives_num; ++i) {
                uint8_t pos = PAH_815X_B2_CAP_FIFO_DATA__HEADER_SIZE + i * PAH_815X_B2_CAP_FIFO_DATA__DELTA_SIZE;
                memcpy(&cap_data->delta[i], &fifo[pos], PAH_815X_B2_CAP_FIFO_DATA__DELTA_SIZE);
            }
            break;

        case PAH_815X_CAP_FORMAT__HCDCDCDCD:
            for (i = 0; i < drives_num; ++i) {
                uint8_t cd_size = PAH_815X_B2_CAP_FIFO_DATA__CORDIC_SIZE + PAH_815X_B2_CAP_FIFO_DATA__DELTA_SIZE;
                uint8_t cordic_pos = PAH_815X_B2_CAP_FIFO_DATA__HEADER_SIZE + i * cd_size;
                uint8_t delta_pos = cordic_pos + PAH_815X_B2_CAP_FIFO_DATA__CORDIC_SIZE;

                memcpy(&cap_data->cordic[i], &fifo[cordic_pos], PAH_815X_B2_CAP_FIFO_DATA__CORDIC_SIZE);
                memcpy(&cap_data->delta[i], &fifo[delta_pos], PAH_815X_B2_CAP_FIFO_DATA__DELTA_SIZE);
            }
            break;

        case PAH_815X_CAP_FORMAT__HRPD:
        {
            uint8_t ref_pos = 0 + PAH_815X_B2_CAP_FIFO_DATA__HEADER_SIZE;
            uint8_t comp_pos = ref_pos + PAH_815X_B2_CAP_FIFO_DATA__REF_SIZE;
            uint8_t delta_pos = comp_pos + PAH_815X_B2_CAP_FIFO_DATA__COMP_SIZE;

            memcpy(&cap_data->ref, &fifo[ref_pos], PAH_815X_B2_CAP_FIFO_DATA__REF_SIZE);
            memcpy(&cap_data->comp, &fifo[comp_pos], PAH_815X_B2_CAP_FIFO_DATA__COMP_SIZE);
            memcpy(&cap_data->delta[0], &fifo[delta_pos], PAH_815X_B2_CAP_FIFO_DATA__DELTA_SIZE);
        }
        break;

        case PAH_815X_CAP_FORMAT__HCCCCRPD:
        {
            uint8_t cordic_pos = 0 + PAH_815X_B2_CAP_FIFO_DATA__HEADER_SIZE;
            uint8_t ref_pos = cordic_pos + drives_num * PAH_815X_B2_CAP_FIFO_DATA__CORDIC_SIZE;
            uint8_t comp_pos = ref_pos + PAH_815X_B2_CAP_FIFO_DATA__REF_SIZE;
            uint8_t delta_pos = comp_pos + PAH_815X_B2_CAP_FIFO_DATA__COMP_SIZE;

            for (i = 0; i < drives_num; ++i) {
                uint8_t pos = cordic_pos + i * PAH_815X_B2_CAP_FIFO_DATA__CORDIC_SIZE;
                memcpy(&cap_data->cordic[i], &fifo[pos], PAH_815X_B2_CAP_FIFO_DATA__CORDIC_SIZE);
            }

            memcpy(&cap_data->ref, &fifo[ref_pos], PAH_815X_B2_CAP_FIFO_DATA__REF_SIZE);
            memcpy(&cap_data->comp, &fifo[comp_pos], PAH_815X_B2_CAP_FIFO_DATA__COMP_SIZE);
            memcpy(&cap_data->delta[0], &fifo[delta_pos], PAH_815X_B2_CAP_FIFO_DATA__DELTA_SIZE);
        }
        break;

        default:
            break;
    }
}

/*============================================================================ */
/* Private function */
/*============================================================================ */
static pah_ret comm_write(pah_plat *plat, uint8_t addr, uint8_t data)
{
    return pah_815x_hal_comm_write(plat, addr, &data, 1);
}

/*============================================================================ */
/* Time Tuning function */
/*============================================================================ */

static float time_target_avg = 50.00f;
static bool time_target_init = 0;
void pah_815x_do_timing_tuning_hal(pah_plat *plat, int time_diff /*ms*/, int samples_per_ch, float _time_target)
{
    float exp_sampling_time;
    float exp_packet_time;
    float f_tuning_factor;
    float _time_thd_high = _time_target + 0.02f;
    float _time_thd_low = _time_target - 0.02f;
    float _time_target_20_percent = _time_target * 0.20f; /*20% mistake */

    int i_tuninf_factor = 0;
    uint8_t u8_tuning_factor_h;
    uint8_t u8_tuning_factor_l;
    float actual_sampling_time = (float)time_diff / samples_per_ch;

    /*float tuning_cutoff; */

    if (time_target_init == 0) {
        time_target_init = 1;
        return;
    }
/*    if (g_state.flags.stream == pah_stream_dri) */
/*        time_target_avg = ((_time_target*3)+(actual_sampling_time))/4; */
/*    else */
/*        time_target_avg = ((_time_target*15)+(actual_sampling_time))/16; */
    time_target_avg = ((_time_target * 3) + (actual_sampling_time)) / 4;
    /* DEBUG_PRINT("time_diff= %d  samples_per_ch =%d  actual_sampling_time = %f time_target_back =  %f time_target_avg =  %f\n", time_diff,samples_per_ch,actual_sampling_time,time_target_back,time_target_avg); */
    DEBUG_PRINT("%s \n", __func__);

    actual_sampling_time = time_target_avg;
    if (actual_sampling_time > _time_target) {
        if (actual_sampling_time > (_time_target + _time_target_20_percent)) {
            return;
        }
    }
    else {
        if (actual_sampling_time < (_time_target - _time_target_20_percent)) {
            return;
        }
    }

    if (actual_sampling_time > _time_thd_low &&
        actual_sampling_time < _time_thd_high) {
        return;
    }

    pah_815x_hal_switch_bank(plat, 0x02);

    comm_burst_read(plat, PAH_815X_REG_B2_RPT_DIVIDER_L, (uint8_t *)(&i_tuninf_factor), 2);

    /*exp_sampling_time = _time_target; */
    exp_sampling_time = time_target_avg;
    exp_packet_time = (float)(exp_sampling_time * samples_per_ch);
    f_tuning_factor = (float)(exp_packet_time * i_tuninf_factor) / time_diff;
    i_tuninf_factor = (int)(f_tuning_factor + 0.5f);
    u8_tuning_factor_h = (i_tuninf_factor >> 8) & 0xFF;
    u8_tuning_factor_l = (i_tuninf_factor & 0xFF);

    comm_write(plat, PAH_815X_REG_B2_RPT_DIVIDER_L, u8_tuning_factor_l);
    comm_write(plat, PAH_815X_REG_B2_RPT_DIVIDER_H, u8_tuning_factor_h);
    pah_815x_hal_set_update_flag(plat);
}

/*============================================================================ */
/* AE Information Read function */
/*============================================================================ */

uint8_t pah_815x_ae_info_read(pah_plat *plat, uint32_t *Expo_time, uint8_t *LEDDAC, uint32_t *touch_data, uint8_t ch_d_en)
{
    (void)ch_d_en;
    pah_ret ret;

    ret = pah_815x_hal_switch_bank(plat, 0x02);
    PAH_815X_CHECK_RET(ret);
    ret = comm_burst_read(plat, PAH_815X_REG_B2_EXPO_A, (uint8_t *)&Expo_time[0], 3);
    PAH_815X_CHECK_RET(ret);
    ret = comm_burst_read(plat, PAH_815X_REG_B2_EXPO_B, (uint8_t *)&Expo_time[1], 3);
    PAH_815X_CHECK_RET(ret);
    ret = comm_burst_read(plat, PAH_815X_REG_B2_EXPO_C, (uint8_t *)&Expo_time[2], 3);
    PAH_815X_CHECK_RET(ret);
    ret = comm_read(plat, PAH_815X_REG_B2_LED_DAC_A, &LEDDAC[0]);
    PAH_815X_CHECK_RET(ret);
    ret = comm_read(plat, PAH_815X_REG_B2_LED_DAC_B, &LEDDAC[1]);
    PAH_815X_CHECK_RET(ret);
    ret = comm_read(plat, PAH_815X_REG_B2_LED_DAC_C, &LEDDAC[2]);
    PAH_815X_CHECK_RET(ret);
    ret = comm_burst_read(plat, PAH_815X_REG_B2_IR_TOUCH_VALUE, (uint8_t *)touch_data, 3);
    PAH_815X_CHECK_RET(ret);

    ret = comm_burst_read(plat, PAH_815X_REG_B2_EXPO_D, (uint8_t *)&Expo_time[3], 3);
    PAH_815X_CHECK_RET(ret);
    ret = comm_read(plat, PAH_815X_REG_B2_LED_DAC_D, &LEDDAC[3]);
    PAH_815X_CHECK_RET(ret);

    return true;
}

/*============================================================================ */
/* CHECK SUM  function */
/*============================================================================ */

#ifdef pah_815x_ENABLE_FIFO_CHECKSUM

pah_ret pah_815x_hal_read_fifo_checksum(pah_plat *plat, uint8_t *fifo_checksum)
{
    pah_ret ret;

    ret = pah_815x_hal_switch_bank(plat, 0x02);
    PAH_815X_CHECK_RET(ret);
    ret = comm_read(plat, 0x79, fifo_checksum);
    PAH_815X_CHECK_RET(ret);

    return PAH_RET_SUCCESS;
}

#endif // PAH815X_ENABLE_FIFO_CHECKSUM
