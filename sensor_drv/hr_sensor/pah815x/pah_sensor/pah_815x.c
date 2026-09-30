/**
 * Copyright (c) 2020-2021 PixArt Imaging Inc.
 * All Rights Reserved.
 * Confidential and Proprietary - PixArt Imaging Inc.
 **/
#include "pah_815x.h"

#include "pah_815x_hal.h"
#include "pah_815x_define.h"
#include "pah_815x_comm.h"
/*============================================================================ */
/* Macro */
/*============================================================================ */
#ifndef DEBUG_PRINT
#define DEBUG_PRINT(...)    PAH_815X_DEBUG_PRINT(state->plat.printer, __VA_ARGS__)
#endif
#define TRACE_PRINT(...)    PAH_815X_TRACE_PRINT(state->plat.printer, __VA_ARGS__)
#define DELAY_MS(ms)    state->plat.time.delay_ms(&state->plat.time, ms)

/*============================================================================ */
/* Private function */
/*============================================================================ */
static pah_ret update_ppg_report_num(pah_815x *state);
static pah_ret read_int_status(pah_815x *state, pah_815x_int_status *int_status);

/*============================================================================ */
/* Public function */
/*============================================================================ */
uint16_t pah_815x_default_i2c_slave_addr(void)
{
    return PAH_815X_DEFAULT_I2C_SLAVE_ADDR;
}

void pah_815x_init(pah_815x *state, const pah_plat *plat, const pah_815x_init_reg_setting *init_reg_setting)
{
#ifdef PAH_815X_ENABLE_ZERO_INIT
    memset(state, 0, sizeof(*state));
#endif

    state->plat = *plat;
    state->ppg.data_size = PAH_815X_DEFAULT_PPG_DATA_SIZE;

    state->config.init_reg_setting = *init_reg_setting;
    state->config.ppg_led_on = PAH_815X_PPG_LED_ON_INSTANTLY;
    state->config.ppg_watermark = PAH_815X_DEFAULT_PPG_WATERMARK;
    state->config.cap_watermark = PAH_815X_DEFAULT_CAP_WATERMARK;
    state->config.enable_ppg_auto_power_saving = false;
}

void pah_815x_deinit(pah_815x *state)
{
    pah_815x_hal_write_reg_arr(&state->plat, &state->config.init_reg_setting.deinit);
    pah_815x_hal_set_power(&state->plat, PAH_815X_DISABLE);
}

void pah_815x_set_ppg_watermark(pah_815x *state, uint16_t ppg_watermark)
{
    state->config.ppg_watermark = ppg_watermark;
}

void pah_815x_set_ppg_led_on(pah_815x *state, pah_815x_ppg_led_on ppg_led_on)
{
    state->config.ppg_led_on = ppg_led_on;
}

void pah_815x_set_ppg_auto_power_saving(pah_815x *state, bool enable_ppg_auto_power_saving)
{
    state->config.enable_ppg_auto_power_saving = enable_ppg_auto_power_saving;
}

void pah_815x_set_cap_watermark(pah_815x *state, uint16_t cap_watermark)
{
    state->config.cap_watermark = cap_watermark;
}

void pah_815x_set_cap_threshold(pah_815x *state, bool has_cap_threshold, const pah_815x_cap_threshold *cap_threshold)
{
    state->config.has_cap_threshold = has_cap_threshold;

    if (has_cap_threshold) {
        state->config.cap_threshold = *cap_threshold;
    }
}

void pah_815x_set_ir_leddac(pah_815x *state, bool has_ir_leddac, uint8_t ir_leddac)
{
    state->config.has_ir_leddac = has_ir_leddac;
    state->config.ir_leddac = ir_leddac;
}

pah_ret pah_815x_soft_reset(pah_815x *state)
{
    pah_ret ret;
    pah_815x_ppg_state *ppg = &state->ppg;

    ret = pah_815x_hal_set_power(&state->plat, PAH_815X_DISABLE);
    PAH_CHECK_RET(ret);
    ret = pah_815x_hal_set_power(&state->plat, PAH_815X_ENABLE);
    PAH_CHECK_RET(ret);

    state->cache.rpt_divider = PAH_815X_B2_RPT_DIVIDER__DEFAULT;
    state->has_both_touch_int = false;
    state->is_started = false;

    ppg->ch_num = 0;

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_power_off(pah_815x *state)
{
    pah_ret ret;

    ret = pah_815x_hal_set_power(&state->plat, PAH_815X_DISABLE);
    PAH_CHECK_RET(ret);

    state->is_started = false;

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_start(pah_815x *state, const pah_reg_arr *reg_arr)
{
    pah_ret ret;
    pah_815x_ppg_state *ppg = &state->ppg;

    ret = pah_815x_soft_reset(state);
    PAH_815X_CHECK_RET(ret);

    pah_815x_hal_get_ppg_ch_value(reg_arr, ppg->ch_off_value);
    pah_815x_hal_get_ppg_ch_value(reg_arr, ppg->ch_on_value);
    ppg->ch_num = pah_815x_hal_get_ppg_ch_num(ppg->ch_on_value);
    pah_815x_hal_get_ppg_ch_led_value(reg_arr, ppg->ch_led_value);

    ret = pah_815x_hal_write_reg_arr(&state->plat, &state->config.init_reg_setting.init);
    PAH_815X_CHECK_RET(ret);
    ret = pah_815x_hal_write_reg_arr(&state->plat, &state->config.init_reg_setting.init_cal);
    PAH_815X_CHECK_RET(ret);
    ret = pah_815x_hal_write_reg_arr(&state->plat, &state->config.init_reg_setting.init_cal_2);
    PAH_815X_CHECK_RET(ret);
    ret = pah_815x_hal_write_ppg_reg_arr(&state->plat, reg_arr, &state->cache.rpt_divider);
    PAH_815X_CHECK_RET(ret);

    if (state->config.enable_ppg_auto_power_saving) {
        pah_815x_hal_get_default_ppg_ps_reg(ppg->ppg_non_ps_regs);
        pah_815x_hal_get_ppg_ps_reg(&state->config.init_reg_setting.init, ppg->ppg_non_ps_regs);
        pah_815x_hal_get_ppg_ps_reg(&state->config.init_reg_setting.init_cal, ppg->ppg_non_ps_regs);
        pah_815x_hal_get_ppg_ps_reg(&state->config.init_reg_setting.init_cal_2, ppg->ppg_non_ps_regs);
        pah_815x_hal_get_ppg_ps_reg(reg_arr, ppg->ppg_non_ps_regs);
    }

    if (state->config.has_cap_threshold) {
        ret = pah_815x_hal_write_cap_touch_threshold(&state->plat, state->config.cap_threshold.touch_threshold);
        PAH_815X_CHECK_RET(ret);
        ret = pah_815x_hal_write_cap_notouch_threshold(&state->plat, state->config.cap_threshold.notouch_threshold);
        PAH_815X_CHECK_RET(ret);
    }

    if (state->config.has_ir_leddac) {
        pah_815x_comm_write(0x7F, 0x02);
        pah_815x_comm_write(0x6E, state->config.ir_leddac);
    }

    if (state->config.ppg_watermark > 0) {
        ret = update_ppg_report_num(state);
        PAH_815X_CHECK_RET(ret);
    }

    ppg->is_led_on = true;
    if (state->config.ppg_led_on == PAH_815X_PPG_LED_ON_DEFERRED) {
        ret = pah_815X_hal_write_ppg_led_off(&state->plat, ppg->ch_led_value);
        PAH_815X_CHECK_RET(ret);

        ppg->is_led_on = false;
    }

    ret = pah_815x_hal_set_update_flag(&state->plat);
    PAH_815X_CHECK_RET(ret);

    DELAY_MS(1);

    ret = pah_815x_hal_report_start_timer_enable(&state->plat);
    PAH_815X_CHECK_RET(ret);

    DELAY_MS(3);

    if (state->config.has_cap_threshold) {
        ret = pah_815x_hal_write_cap_notouch_threshold(&state->plat, state->config.cap_threshold.notouch_threshold);
        PAH_815X_CHECK_RET(ret);
    }

    state->is_started = true;

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_verify_product_id(pah_815x *state, uint16_t *product_id)
{
    uint16_t data = 0;

    TRACE_PRINT("pah_815x_verify_product_id()");

    pah_815x_hal_read_product_id(&state->plat, &data);

    if (product_id) {
        *product_id = data;
    }

    if (data != PAH_815X_PRODUCT_ID) {
        return PAH_RET_VERIFY_FAILED;
    }

    return PAH_RET_SUCCESS;
}

uint16_t pah_815x_ppg_get_max_watermark(pah_815x *state)
{
    pah_815x_ppg_state *ppg = &state->ppg;

    if (ppg->ch_num == 0) {
        return 0;
    }

    return PAH_815X_FIFO_SIZE / (ppg->ch_num * ppg->data_size);
}

pah_ret pah_815x_ppg_reset_watermark(pah_815x *state, uint16_t ppg_watermark)
{
    pah_ret ret;
    pah_815x_ppg_state *ppg = &state->ppg;
    uint16_t min_watermark = 1;
    uint16_t max_watermark = pah_815x_ppg_get_max_watermark(state);

    TRACE_PRINT("pah_815x_ppg_set_watermark()");

    if (!state->is_started) {
        return PAH_RET_INVALID_OPERATION;
    }
    if (ppg->ch_num == 0) {
        return PAH_RET_INVALID_OPERATION;
    }

    if (ppg_watermark < min_watermark) {
        ppg_watermark = min_watermark;
    }
    else if (ppg_watermark > max_watermark) {
        ppg_watermark = max_watermark;
    }

    if (state->config.ppg_watermark != ppg_watermark) {
        state->config.ppg_watermark = ppg_watermark;

        ret = update_ppg_report_num(state);
        PAH_815X_CHECK_RET(ret);
        ret = pah_815x_hal_set_update_flag(&state->plat);
        PAH_815X_CHECK_RET(ret);
    }

    return PAH_RET_SUCCESS;
}

uint16_t pah_815x_ppg_get_watermark(pah_815x *state)
{
    return state->config.ppg_watermark;
}

uint8_t pah_815x_ppg_get_ch_num(pah_815x *state)
{
    pah_815x_ppg_state *ppg = &state->ppg;

    return ppg->ch_num;
}

void pah_815x_ppg_get_ch_enabled(pah_815x *state, bool ppg_ch_enabled[PAH_815X_PPG_CH_NUM])
{
    pah_815x_hal_get_ppg_ch_enabled(state->ppg.ch_on_value, ppg_ch_enabled);
}

uint16_t pah_815x_ppg_get_sample_num(pah_815x *state)
{
    pah_ret ret;
    pah_815x_ppg_state *ppg = &state->ppg;
    uint16_t ppg_data_num = 0;

    TRACE_PRINT("pah_815x_ppg_get_sample_num()");

    if (ppg->ch_num == 0) {
        return 0;
    }

    ret = pah_815x_hal_read_ppg_data_num(&state->plat, &ppg_data_num);
    if (PAH_FAILED(ret)) {
        return 0;
    }

    return ppg_data_num / ppg->ch_num;
}

/*
 * #define PAH_815X_DEFAULT_PPG_WATERMARK  (20)
 * #define PAH_815X_DEFAULT_CAP_WATERMARK  (10)
 * #define PAH_815X_DEFAULT_PPG_DATA_SIZE  (4)
 * e.g. hr ch_num = 3, spo2 ch_num = 2.
 */

uint16_t pah_815x_ppg_get_sample_size(pah_815x *state)
{
    pah_815x_ppg_state *ppg = &state->ppg;

    return (uint16_t)ppg->data_size * ppg->ch_num;
}

pah_ret pah_815x_ppg_read_fifo(pah_815x *state, uint8_t *buffer, size_t buffer_len, uint16_t request_sample_num, uint16_t *actual_sample_num)
{
    pah_ret ret;

    TRACE_PRINT("pah_815x_ppg_read_fifo()");

    ret = pah_815x_hal_read_ppg_fifo(&state->plat, buffer, buffer_len, pah_815x_ppg_get_sample_size(state), request_sample_num, actual_sample_num);
    PAH_815X_CHECK_RET(ret);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_ppg_manual_read_fifo_begin(pah_815x *state)
{
    pah_ret ret;

    ret = pah_815x_hal_set_fifo_clk(&state->plat, true);
    PAH_815X_CHECK_RET(ret);
    ret = pah_815x_hal_set_fifo_cs(&state->plat, true);
    PAH_815X_CHECK_RET(ret);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_ppg_manual_read_fifo_end(pah_815x *state)
{
    pah_ret ret;

    ret = pah_815x_hal_set_fifo_cs(&state->plat, false);
    PAH_815X_CHECK_RET(ret);
    ret = pah_815x_hal_set_fifo_clk(&state->plat, false);
    PAH_815X_CHECK_RET(ret);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_touch_get_data(pah_815x *state, pah_815x_touch_data *touch_data)
{
    pah_ret ret;
    pah_815x_cap_data cap_data;
    uint16_t ir_touch_value = 0;
    bool is_touched = false;

    TRACE_PRINT("pah_815x_touch_get_data()");

    memset(touch_data, 0, sizeof(*touch_data));

    ret = read_int_status(state, NULL);
    PAH_815X_CHECK_RET(ret);

    if (state->has_both_touch_int) {
        ret = pah_815x_hal_read_touch_flag(&state->plat, &is_touched);
        PAH_815X_CHECK_RET(ret);

        touch_data->status = (is_touched ? PAH_815X_TOUCH_STATUS__ON : PAH_815X_TOUCH_STATUS__OFF);
    }
    else {
        touch_data->status = PAH_815X_TOUCH_STATUS__UNKNOWN;
    }

    ret = pah_815x_hal_read_ir_touch_value(&state->plat, &ir_touch_value);
    PAH_815X_CHECK_RET(ret);
    ret = pah_815x_cap_read_data(state, &cap_data);
    PAH_815X_CHECK_RET(ret);

    touch_data->ir_value = ir_touch_value;
    touch_data->cap_value = cap_data.delta[0];
    touch_data->cap_value_ref = cap_data.ref;
    touch_data->cap_value_comp = cap_data.comp;
    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_cap_start(pah_815x *state, const pah_reg_arr *reg_arr)
{
    return pah_815x_cap_start_2(state, reg_arr, NULL);
}

pah_ret pah_815x_cap_start_2(pah_815x *state, const pah_reg_arr *reg_arr, const pah_reg_arr *param_cal_reg_arr)
{
    pah_ret ret;
    pah_815x_cap_fifo_state *cap_fifo_state = &state->cap_fifo_state;
    pah_815x_cap_format cap_format = pah_815x_hal_get_cap_format(reg_arr);
    uint8_t drives_num = pah_815x_hal_get_drives_num(reg_arr);
    uint8_t sample_size = pah_815x_hal_get_cap_sample_size(cap_format, drives_num);

    if (cap_format == PAH_815X_CAP_FORMAT__NONE) {
        return PAH_RET_INVALID_ARGUMENT;
    }

    ret = pah_815x_soft_reset(state);
    PAH_815X_CHECK_RET(ret);

    ret = pah_815x_hal_write_reg_arr(&state->plat, reg_arr);
    PAH_815X_CHECK_RET(ret);
    if (param_cal_reg_arr) {
        ret = pah_815x_hal_write_reg_arr(&state->plat, param_cal_reg_arr);
        PAH_815X_CHECK_RET(ret);
    }
    ret = pah_815x_hal_write_cap_report_data_num(&state->plat, state->config.cap_watermark * sample_size);
    PAH_815X_CHECK_RET(ret);
    ret = pah_815x_hal_set_update_flag(&state->plat);
    PAH_815X_CHECK_RET(ret);

    DELAY_MS(1);

    ret = pah_815x_hal_report_start_timer_enable(&state->plat);
    PAH_815X_CHECK_RET(ret);

    DELAY_MS(1);

    cap_fifo_state->cap_format = cap_format;
    cap_fifo_state->drives_num = drives_num;
    cap_fifo_state->sample_size = sample_size;

    return PAH_RET_SUCCESS;
}

uint16_t pah_815x_cap_get_sample_num(pah_815x *state)
{
    pah_ret ret;
    pah_815x_cap_fifo_state *cap_fifo_state = &state->cap_fifo_state;
    uint16_t cap_data_num = 0;

    if (cap_fifo_state->sample_size == 0) {
        return 0;
    }

    ret = pah_815x_hal_read_cap_data_num(&state->plat, &cap_data_num);
    if (PAH_FAILED(ret)) {
        return 0;
    }

    return cap_data_num / cap_fifo_state->sample_size;
}

pah_ret pah_815x_cap_read_fifo(pah_815x *state, uint8_t *buffer, size_t buffer_len, uint16_t request_sample_num, uint16_t *actual_sample_num)
{
    pah_ret ret;
    pah_815x_cap_fifo_state *cap_fifo_state = &state->cap_fifo_state;

    ret = pah_815x_hal_read_cap_fifo(&state->plat, buffer, buffer_len, cap_fifo_state->sample_size, request_sample_num, actual_sample_num);
    PAH_815X_CHECK_RET(ret);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_cap_read_data(pah_815x *state, pah_815x_cap_data *cap_data)
{
    pah_ret ret;
    uint8_t data[PAH_815X_B2_CAP_RAW_DATA__SIZE];
    uint8_t pos = 0;

    ret = pah_815x_hal_read_cap_raw_data(&state->plat, data, sizeof(data));
    PAH_815X_CHECK_RET(ret);

    memcpy(&cap_data->ref, &data[pos], PAH_815X_B2_CAP_RAW_DATA__REF_SIZE);
    pos += PAH_815X_B2_CAP_RAW_DATA__REF_SIZE;

    memcpy(&cap_data->comp, &data[pos], PAH_815X_B2_CAP_RAW_DATA__COMP_SIZE);
    pos += PAH_815X_B2_CAP_RAW_DATA__COMP_SIZE;

    memcpy(&cap_data->delta[0], &data[pos], PAH_815X_B2_CAP_RAW_DATA__DELTA_SIZE);

    return PAH_RET_SUCCESS;
}

pah_ret pah_815x_get_int_status(pah_815x *state, pah_815x_int_status *int_status)
{
    return read_int_status(state, int_status);
}

pah_ret pah_815x_task(pah_815x *state)
{
    pah_ret ret;
    pah_815x_ppg_state *ppg = &state->ppg;
    pah_815x_int_status int_status;
    bool is_touched = false;
    bool need_read_touch_flag = !ppg->is_led_on || state->config.enable_ppg_auto_power_saving;
    bool need_update_flag = false;

    ret = read_int_status(state, &int_status);
    PAH_815X_CHECK_RET(ret);

    ret = pah_815x_hal_set_int_status(&state->plat, &int_status);
    PAH_815X_CHECK_RET(ret);

    if (need_read_touch_flag && state->has_both_touch_int) {
        ret = pah_815x_hal_read_touch_flag(&state->plat, &is_touched);
        PAH_815X_CHECK_RET(ret);

        if (ppg->ch_num > 0 && !ppg->is_led_on) {
            if (is_touched) {
                ret = pah_815X_hal_write_ppg_led_on(&state->plat, ppg->ch_led_value);
                PAH_815X_CHECK_RET(ret);
                need_update_flag = true;

                ppg->is_led_on = true;
            }
        }

        if (ppg->ch_num > 0 && state->config.enable_ppg_auto_power_saving) {
            if (is_touched && ppg->ppg_in_ps) {
                ret = pah_815x_hal_write_ppg_ps_reg(&state->plat, ppg->ppg_non_ps_regs);
                PAH_815X_CHECK_RET(ret);
                need_update_flag = true;

                ppg->ppg_in_ps = false;
            }

            if (!is_touched && !ppg->ppg_in_ps) {
                uint8_t enable_ppg_ps_reg[PAH831X_PPG_PS_REG__NUM];

                pah_815x_hal_get_enable_ppg_ps_reg(enable_ppg_ps_reg);

                ret = pah_815x_hal_write_ppg_ps_reg(&state->plat, enable_ppg_ps_reg);
                PAH_815X_CHECK_RET(ret);
                need_update_flag = true;

                ppg->ppg_in_ps = true;
            }
        }
    }

    if (need_update_flag) {
        ret = pah_815x_hal_set_update_flag(&state->plat);
        PAH_815X_CHECK_RET(ret);
    }

    if (PAH_815X_FIFO_IS_OVERFLOW(int_status)) {
        return PAH_RET_FIFO_OVERFLOW;
    }

    return PAH_RET_SUCCESS;
}

int32_t pah_815x_get_ppg_four_bytes_data(pah_815x *state, const uint8_t *fifo_data, size_t sample_index, size_t ch_index)
{
    return pah_815x_hal_get_ppg_four_bytes_data(fifo_data, sample_index, state->ppg.ch_num, ch_index);
}

void pah_815x_get_cap_data(pah_815x *state, const uint8_t *fifo_data, size_t sample_index, pah_815x_cap_data *cap_data)
{
    pah_815x_cap_fifo_state *cap_fifo_state = &state->cap_fifo_state;

    pah_815x_hal_get_cap_data(fifo_data, sample_index, cap_fifo_state->cap_format, cap_fifo_state->drives_num, cap_data);
}

float pah_815x_calculate_ppg_sample_rate(pah_815x *state, const pah_reg_arr *ppg_enable_reg_arr)
{
    float sample_rate = 0.0f;
    uint16_t rpt_divider = state->cache.rpt_divider;

    rpt_divider = pah_815x_hal_get_rpt_divider(ppg_enable_reg_arr, rpt_divider);
    sample_rate = pah_815x_hal_get_frame_rate(rpt_divider);

    return sample_rate;
}

uint16_t pah_815x_calculate_ppg_sample_size(pah_815x *state, const pah_reg_arr *ppg_enable_reg_arr)
{
    pah_815x_ppg_state *ppg = &state->ppg;
    uint8_t ppg_ch_value[PAH_815X_PPG_CH_NUM];
    uint8_t ch_num = 0;

    pah_815x_hal_get_ppg_ch_value(ppg_enable_reg_arr, ppg_ch_value);
    ch_num = pah_815x_hal_get_ppg_ch_num(ppg_ch_value);

    return (uint16_t)ppg->data_size * ch_num;
}

uint16_t pah_815x_calculate_ppg_max_watermark(pah_815x *state, const pah_reg_arr *ppg_enable_reg_arr)
{
    pah_815x_ppg_state *ppg = &state->ppg;
    uint8_t ppg_ch_value[PAH_815X_PPG_CH_NUM];
    uint8_t ch_num = 0;

    pah_815x_hal_get_ppg_ch_value(ppg_enable_reg_arr, ppg_ch_value);
    ch_num = pah_815x_hal_get_ppg_ch_num(ppg_ch_value);

    return PAH_815X_FIFO_SIZE / (ch_num * ppg->data_size);
}

/*============================================================================ */
/* Private function */
/*============================================================================ */
static pah_ret update_ppg_report_num(pah_815x *state)
{
    pah_ret ret;
    pah_815x_ppg_state *ppg = &state->ppg;
    uint16_t report_data_num = state->config.ppg_watermark * ppg->ch_num;

    ret = pah_815x_hal_write_ppg_report_data_num(&state->plat, report_data_num);
    PAH_815X_CHECK_RET(ret);

    return PAH_RET_SUCCESS;
}

static pah_ret read_int_status(pah_815x *state, pah_815x_int_status *int_status)
{
    pah_ret ret;
    pah_815x_int_status int_status_tmp;

    memset(&int_status_tmp, 0, sizeof(int_status_tmp));

    ret = pah_815x_hal_read_int_status(&state->plat, &int_status_tmp);
    PAH_815X_CHECK_RET(ret);

    /* Assume that CAP_TOUCH_INT always come before IR_TOUCH_INT */
    if (!state->has_both_touch_int && PAH_815X_HAS_IR_TOUCH_INT(int_status_tmp)) {
        state->has_both_touch_int = true;
    }

    if (int_status) {
        *int_status = int_status_tmp;
    }

    return PAH_RET_SUCCESS;
}

/*============================================================================ */
/* Time Tuning */
/*============================================================================ */

void pah_815x_do_timing_tuning(pah_815x *state, int time_diff /*ms*/, int samples_per_ch, float _time_target)
{
    pah_815x_do_timing_tuning_hal(&state->plat, time_diff /*ms*/, samples_per_ch, _time_target);
}

/*============================================================================ */
/* AE Infor read */
/*============================================================================ */
void pah_815x_get_ae_info_read(pah_815x *state, pah_ae_info *pah_ae_info_data)
{
    uint32_t Expo_time[4] = { 0 };
    uint8_t LEDDAC[4] = { 0 };
    uint32_t touch_value = 0;

    pah_815x_ae_info_read(&state->plat, Expo_time, LEDDAC, &touch_value, 0);
    pah_ae_info_data->Expo_time_A = Expo_time[0];
    pah_ae_info_data->Expo_time_B = Expo_time[1];
    pah_ae_info_data->Expo_time_C = Expo_time[2];
    pah_ae_info_data->Expo_time_D = Expo_time[3];
    pah_ae_info_data->LEDDAC_A = LEDDAC[0];
    pah_ae_info_data->LEDDAC_B = LEDDAC[1];
    pah_ae_info_data->LEDDAC_C = LEDDAC[2];
    pah_ae_info_data->LEDDAC_D = LEDDAC[3];
    pah_ae_info_data->touch_data = touch_value;
}

/*============================================================================ */
/* CHECK SUM  function */
/*============================================================================ */
#ifdef pah_815x_ENABLE_FIFO_CHECKSUM
uint8_t pah_815x_ppg_calculate_fifo_checksum(const uint8_t *fifo_data, uint16_t sample_num_per_ch, uint32_t ch_num)
{
    uint8_t cal_ppg_fifo_checksum = 0;
    size_t i = 0;

    for (i = 0; i < sample_num_per_ch * ch_num * PAH815X_PPG_BYTES_PER_SAMPLE; ++i) {
        cal_ppg_fifo_checksum ^= fifo_data[i];
    }

    return cal_ppg_fifo_checksum;
}

pah_ret pah_815x_ppg_get_fifo_checksum(pah_815x *state, uint8_t *fifo_checksum)
{
    return pah_815x_hal_read_fifo_checksum(&state->plat, fifo_checksum);
}

#endif
