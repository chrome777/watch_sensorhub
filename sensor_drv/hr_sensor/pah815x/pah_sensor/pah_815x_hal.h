#pragma once
/**
 * Copyright (c) 2020-2021 PixArt Imaging Inc.
 * All Rights Reserved.
 * Confidential and Proprietary - PixArt Imaging Inc.
 **/

#include "pah_815x_config.h"
#include "pah_815x_define.h"

#include "pah_plat.h"
#include "pah_reg.h"
#include "pah_ret.h"

/*============================================================================ */
/* Macro */
/*============================================================================ */
#ifdef PAH_815X_ENABLE_DEBUG_PRINT
#define PAH_815X_DEBUG_PRINT(printer, ...) \
        do { \
            if (printer.print) \
            printer.print(&printer, __LINE__, __func__, __FILENAME__, __VA_ARGS__); \
        } while (0)
#else
#define PAH_815X_DEBUG_PRINT(printer, ...) \
        do { \
        } while (0)
#endif

#ifdef PAH_815X_ENABLE_TRACE_FUNCTION
#define PAH_815X_TRACE_PRINT(printer, ...)   PAH_815X_DEBUG_PRINT(printer, __VA_ARGS__)
#else
#define PAH_815X_TRACE_PRINT(printer, ...)
#endif

#ifdef PAH_815X_ENABLE_STRICT_CHECK_RET
#define PAH_815X_CHECK_RET(ret)  PAH_CHECK_RET(ret)
#else
#define PAH_815X_CHECK_RET(ret)  PAH_UNUSED_VAR(ret)
#endif

/*============================================================================ */
/* Public function */
/*============================================================================ */
#ifdef __cplusplus
extern  "C" {
#endif

/*// comm */
pah_ret pah_815x_hal_comm_write(pah_plat *plat, uint8_t addr, const uint8_t *data, size_t write_size);
pah_ret pah_815x_hal_comm_read(pah_plat *plat, uint8_t addr, uint8_t *data, size_t read_size);

/*// modify */
pah_ret pah_815x_hal_switch_bank(pah_plat *plat, uint8_t bank);
pah_ret pah_815x_hal_set_power(pah_plat *plat, bool power_up);
pah_ret pah_815x_hal_soft_reset(pah_plat *plat);
pah_ret pah_815x_hal_report_start_timer_enable(pah_plat *plat);
pah_ret pah_815x_hal_set_update_flag(pah_plat *plat);
pah_ret pah_815x_hal_set_int_status(pah_plat *plat, const pah_815x_int_status *int_status);
pah_ret pah_815x_hal_set_fifo_clk(pah_plat *plat, bool enable);
pah_ret pah_815x_hal_set_fifo_cs(pah_plat *plat, bool enable);

/*// write operations (require set update_flag to update) */
pah_ret pah_815x_hal_write_reg_arr(pah_plat *plat, const pah_reg_arr *reg_arr);
pah_ret pah_815x_hal_write_reg_array(pah_plat *plat, const uint8_t reg_array[][2], size_t length);
pah_ret pah_815x_hal_write_ppg_reg_arr(pah_plat *plat, const pah_reg_arr *ppg_reg_arr, uint16_t *rpt_divider);
pah_ret pah_815X_hal_write_ppg_led_on(pah_plat *plat, uint8_t ppg_ch_led_value[PAH_815X_PPG_CH_NUM]);
pah_ret pah_815X_hal_write_ppg_led_off(pah_plat *plat, uint8_t ppg_ch_led_value[PAH_815X_PPG_CH_NUM]);
pah_ret pah_815x_hal_write_ppg_ps_reg(pah_plat *plat, uint8_t ppg_ps_reg[PAH831X_PPG_PS_REG__NUM]);
pah_ret pah_815x_hal_write_ppg_report_data_num(pah_plat *plat, uint16_t report_data_num);
pah_ret pah_815x_hal_write_cap_report_data_num(pah_plat *plat, uint16_t report_data_num);
pah_ret pah_815x_hal_write_cap_touch_threshold(pah_plat *plat, uint16_t touch_threshold);
pah_ret pah_815x_hal_write_cap_notouch_threshold(pah_plat *plat, uint16_t notouch_threshold);

/*// read */
pah_ret pah_815x_hal_read_product_id(pah_plat *plat, uint16_t *product_id);
pah_ret pah_815x_hal_read_int_status(pah_plat *plat, pah_815x_int_status *int_status);
pah_ret pah_815x_hal_read_ppg_data_num(pah_plat *plat, uint16_t *ppg_data_num);
pah_ret pah_815x_hal_read_ppg_fifo(pah_plat *plat, uint8_t *buffer, size_t buffer_size, uint16_t sample_size, uint16_t request_sample_num, uint16_t *actual_sample_num);
pah_ret pah_815x_hal_read_touch_flag(pah_plat *plat, bool *is_touched);
pah_ret pah_815x_hal_read_ir_touch_value(pah_plat *plat, uint16_t *ir_touch_value);
pah_ret pah_815x_hal_read_cap_data_num(pah_plat *plat, uint16_t *cap_data_num);
pah_ret pah_815x_hal_read_cap_fifo(pah_plat *plat, uint8_t *buffer, size_t buffer_size, uint16_t sample_size, uint16_t request_sample_num, uint16_t *actual_sample_num);
pah_ret pah_815x_hal_read_cap_raw_data(pah_plat *plat, uint8_t *data, size_t read_size);

/*// Helper */
void    pah_815x_hal_get_ppg_ch_led_value(const pah_reg_arr *ppg_reg_arr, uint8_t ppg_ch_led_value[PAH_815X_PPG_CH_NUM]);
void    pah_815x_hal_get_ppg_ch_value(const pah_reg_arr *ppg_reg_arr, uint8_t ppg_ch_value[PAH_815X_PPG_CH_NUM]);
void    pah_815x_hal_get_ppg_ch_enabled(uint8_t ppg_ch_value[PAH_815X_PPG_CH_NUM], bool ppg_ch_enabled[PAH_815X_PPG_CH_NUM]);
uint8_t pah_815x_hal_get_ppg_ch_num(uint8_t ppg_ch_value[PAH_815X_PPG_CH_NUM]);
void    pah_815x_hal_get_default_ppg_ps_reg(uint8_t ppg_ps_reg[PAH831X_PPG_PS_REG__NUM]);
void    pah_815x_hal_get_enable_ppg_ps_reg(uint8_t ppg_ps_reg[PAH831X_PPG_PS_REG__NUM]);
void    pah_815x_hal_get_ppg_ps_reg(const pah_reg_arr *ppg_reg_arr, uint8_t ppg_ps_reg[PAH831X_PPG_PS_REG__NUM]);
uint16_t pah_815x_hal_get_rpt_divider(const pah_reg_arr *ppg_enable_reg_arr, uint16_t old_rpt_divider);
float   pah_815x_hal_get_frame_rate(uint16_t rpt_divider);
int32_t pah_815x_hal_get_ppg_four_bytes_data(const uint8_t *fifo_data, size_t sample_index, size_t ch_num, size_t ch_index);
uint8_t pah_815x_hal_get_drives_num(const pah_reg_arr *reg_arr);
pah_815x_cap_format pah_815x_hal_get_cap_format(const pah_reg_arr *reg_arr);
uint8_t pah_815x_hal_get_cap_sample_size(pah_815x_cap_format cap_format, uint8_t drives_num);
void    pah_815x_hal_get_cap_data(const uint8_t *fifo_data, size_t sample_index, pah_815x_cap_format cap_format, uint8_t drives_num, pah_815x_cap_data *cap_data);

/* Time Tuning */
void pah_815x_do_timing_tuning_hal(pah_plat *plat, int time_diff /*ms*/, int samples_per_ch, float _time_target);

/* AE Info Read */
uint8_t pah_815x_ae_info_read(pah_plat *plat, uint32_t *Expo_time, uint8_t *LEDDAC, uint32_t *touch_data, uint8_t ch_d_en);

/*  CheckSum */
#ifdef pah_815x_ENABLE_FIFO_CHECKSUM
pah_ret pah_815x_hal_write_fifo_checksum_manual(pah_plat *plat, bool enable, uint8_t *int_mask_item);
pah_ret pah_815x_hal_read_fifo_checksum(pah_plat *plat, uint8_t *fifo_checksum);
pah_ret pah_815x_hal_workaround_for_fifo_checksum(pah_plat *plat);
#endif

#ifdef __cplusplus
}
#endif
