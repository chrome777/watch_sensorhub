#pragma once
/**
 * Copyright (c) 2020-2021 PixArt Imaging Inc.
 * All Rights Reserved.
 * Confidential and Proprietary - PixArt Imaging Inc.
 **/

#include "pah_815x_define.h"
#include "pah_815x_config.h"

#include "pah_plat.h"
#include "pah_reg.h"
#include "pah_ret.h"

/*============================================================================ */
/* Glossary */
/*============================================================================ */
/**
 *
 * [data]: channel data.
 * [data_size]: the size in bytes of [data].
 * [data_num]: the number of [data]
 * Ex: ch_num=2, data_size=4
 * |---------------------------|---------------------------|-
 * |          data(ch0)        |          data(ch1)        |
 * |---------------------------|---------------------------|-
 * | byte | byte | byte | byte | byte | byte | byte | byte |
 * |---------------------------|---------------------------|-
 *
 *
 * [sample]: combination of one or more [data] at a point in time.
 * [ch_num]: the number of channel per [sample].
 * Ex: ch_num=2,
 * |-----------------------|-----------------------|-----------------------|-
 * |       sample(0)       |       sample(1)       |       sample(2)       |
 * |-----------------------|-----------------------|-----------------------|-
 * | data(ch0) | data(ch1) | data(ch0) | data(ch1) | data(ch0) | data(ch1) |
 * |-----------------------|-----------------------|-----------------------|-
 *
 *
 * [sample_num]: the number of [sample]
 * [sample_rate]: [sample_num] per second
 * Ex: sample_rate=20Hz
 * |-------------|-------------|-------------|-------------|-------------|-
 * |  time=50ms  |  time=100ms |  time=150ms |  time=200ms |  time=250ms |
 * |-------------|-------------|-------------|-------------|-------------|-
 * |  sample(0)  |  sample(1)  |  sample(2)  |  sample(3)  |  sample(4)  |
 * |-----------------------------------------|---------------------------|-
 *                                           v                           v
 *                                     sample_num=3                sample_num=5
 *
 *
 * [watermark]: a number that the sensor triggers interrupt when [sample_num]
 *              reaches.
 * Ex: watermark=3
 * |-----------------------------------|-----------------------------------|-
 * | sample(0) | sample(1) | sample(2) | sample(0) | sample(1) | sample(2) |
 * |-----------------------------------|-----------------------------------|-
 *                                     v                                   v
 *                                 interrupt                           interrupt
 *
 **/

/*============================================================================ */
/* Public definition */
/*============================================================================ */
typedef enum {
    /* When enabling PPG, the driver turns on LED instantly */
    PAH_815X_PPG_LED_ON_INSTANTLY = 0,

    /* When enabling PPG, the driver does not turn on LED. */
    /* and turn on LED once the first touch has been detected. */
    PAH_815X_PPG_LED_ON_DEFERRED,
} pah_815x_ppg_led_on;

typedef enum {
    PAH_815X_TOUCH_STATUS__UNKNOWN  = 0,

    PAH_815X_TOUCH_STATUS__ON       = 1,
    PAH_815X_TOUCH_STATUS__OFF      = 2,
} pah_815x_touch_status;

typedef struct {
    int16_t touch_threshold;
    int16_t notouch_threshold;
} pah_815x_cap_threshold;

typedef struct {
    pah_reg_arr init;
    pah_reg_arr init_cal;   /* optional */
    pah_reg_arr init_cal_2; /* optional */
    pah_reg_arr cap_cal;    /* optional */
    pah_reg_arr deinit;     /* optional */
} pah_815x_init_reg_setting;

typedef struct {
    pah_815x_touch_status status;
    uint16_t ir_value;
    int16_t cap_value;
    int16_t cap_value_ref;
    int16_t cap_value_comp;
} pah_815x_touch_data;

/*============================================================================ */
/* Internal definition */
/*============================================================================ */
typedef struct {
    pah_815x_init_reg_setting init_reg_setting;
    pah_815x_cap_threshold cap_threshold;

    pah_815x_ppg_led_on ppg_led_on;

    uint16_t ppg_watermark;
    uint16_t cap_watermark;

    uint8_t ir_leddac;

    bool enable_ppg_auto_power_saving;
    bool has_cap_threshold;
    bool has_ir_leddac;
} pah_815x_config;

typedef struct {
    uint8_t ppg_non_ps_regs[PAH831X_PPG_PS_REG__NUM];
    uint8_t ch_on_value[PAH_815X_PPG_CH_NUM];
    uint8_t ch_off_value[PAH_815X_PPG_CH_NUM];
    uint8_t ch_led_value[PAH_815X_PPG_CH_NUM];
    uint8_t ch_num;
    uint8_t data_size;

    bool ppg_in_ps;
    bool is_led_on;
} pah_815x_ppg_state;

typedef struct {
    uint16_t rpt_divider;
} pah_815x_cache;

typedef struct {
    pah_815x_cap_format cap_format;
    uint8_t drives_num;
    uint8_t sample_size;
} pah_815x_cap_fifo_state;

typedef struct {
    pah_plat plat;
    pah_815x_config config;
    pah_815x_ppg_state ppg;
    pah_815x_cache cache;
    pah_815x_cap_fifo_state cap_fifo_state;
    pah_reg_arr enable_reg_arr;

    bool is_started;
    bool has_both_touch_int;
} pah_815x;

/* AE Info Read */
typedef struct {

    uint32_t Expo_time_A;
    uint32_t Expo_time_B;
    uint32_t Expo_time_C;
    uint32_t Expo_time_D;
    uint32_t touch_data;
    uint8_t LEDDAC_A;
    uint8_t LEDDAC_B;
    uint8_t LEDDAC_C;
    uint8_t LEDDAC_D;
    int32_t cap_touch_data;
} pah_ae_info;

/*============================================================================ */
/* Public function */
/*============================================================================ */
#ifdef __cplusplus
extern  "C" {
#endif

/* Default */
uint16_t    pah_815x_default_i2c_slave_addr(void);

/* Init */
void        pah_815x_init(pah_815x *state, const pah_plat *plat, const pah_815x_init_reg_setting *init_reg_setting);
void        pah_815x_deinit(pah_815x *state);

/* Optional config (Set before the sensor is started) */
void        pah_815x_set_ppg_watermark(pah_815x *state, uint16_t ppg_watermark);
void        pah_815x_set_ppg_led_on(pah_815x *state, pah_815x_ppg_led_on ppg_led_on);
void        pah_815x_set_ppg_auto_power_saving(pah_815x *state, bool enable_ppg_auto_power_saving);
void        pah_815x_set_cap_watermark(pah_815x *state, uint16_t cap_watermark);
void        pah_815x_set_cap_threshold(pah_815x *state, bool has_cap_threshold, const pah_815x_cap_threshold *cap_threshold);
void        pah_815x_set_ir_leddac(pah_815x *state, bool has_ir_leddac, uint8_t ir_leddac);

/* Power */
pah_ret     pah_815x_soft_reset(pah_815x *state);
pah_ret     pah_815x_power_off(pah_815x *state);
pah_ret     pah_815x_start(pah_815x *state, const pah_reg_arr *reg_arr);

/* Basic verification */
pah_ret     pah_815x_verify_product_id(pah_815x *state, uint16_t *product_id);

/* PPG */
uint16_t    pah_815x_ppg_get_max_watermark(pah_815x *state);
pah_ret     pah_815x_ppg_reset_watermark(pah_815x *state, uint16_t ppg_watermark); /* Only when the sensor is started */
uint16_t    pah_815x_ppg_get_watermark(pah_815x *state);
uint8_t     pah_815x_ppg_get_ch_num(pah_815x *state);
void        pah_815x_ppg_get_ch_enabled(pah_815x *state, bool ppg_ch_enabled[PAH_815X_PPG_CH_NUM]);
uint16_t    pah_815x_ppg_get_sample_num(pah_815x *state);
uint16_t    pah_815x_ppg_get_sample_size(pah_815x *state);
pah_ret     pah_815x_ppg_read_fifo(pah_815x *state, uint8_t *buffer, size_t buffer_len, uint16_t request_sample_num, uint16_t *actual_sample_num);
pah_ret     pah_815x_ppg_manual_read_fifo_begin(pah_815x *state);
pah_ret     pah_815x_ppg_manual_read_fifo_end(pah_815x *state);

/* Touch */
pah_ret     pah_815x_touch_get_data(pah_815x *state, pah_815x_touch_data *touch_data);

/* Cap */
pah_ret     pah_815x_cap_start(pah_815x *state, const pah_reg_arr *reg_arr);
pah_ret     pah_815x_cap_start_2(pah_815x *state, const pah_reg_arr *reg_arr, const pah_reg_arr *param_cal_reg_arr);
uint16_t    pah_815x_cap_get_sample_num(pah_815x *state);
pah_ret     pah_815x_cap_read_fifo(pah_815x *state, uint8_t *buffer, size_t buffer_len, uint16_t request_sample_num, uint16_t *actual_sample_num);
pah_ret     pah_815x_cap_read_data(pah_815x *state, pah_815x_cap_data *cap_data);

/* Task */
pah_ret     pah_815x_get_int_status(pah_815x *state, pah_815x_int_status *int_status);
pah_ret     pah_815x_task(pah_815x *state);

/* Helper */
int32_t     pah_815x_get_ppg_four_bytes_data(pah_815x *state, const uint8_t *fifo_data, size_t sample_index, size_t ch_index);
void        pah_815x_get_cap_data(pah_815x *state, const uint8_t *fifo_data, size_t sample_index, pah_815x_cap_data *cap_data);
float       pah_815x_calculate_ppg_sample_rate(pah_815x *state, const pah_reg_arr *ppg_enable_reg_arr);
uint16_t    pah_815x_calculate_ppg_sample_size(pah_815x *state, const pah_reg_arr *ppg_enable_reg_arr);
uint16_t    pah_815x_calculate_ppg_max_watermark(pah_815x *state, const pah_reg_arr *ppg_enable_reg_arr);

/* Time Tuning */
void pah_815x_do_timing_tuning(pah_815x *state, int time_diff /*ms*/, int samples_per_ch, float _time_target);
/* AE Info */
void pah_815x_get_ae_info_read(pah_815x *state, pah_ae_info *pah_ae_info_data);

/* CheckSum */
#ifdef pah_815x_ENABLE_FIFO_CHECKSUM
uint8_t     pah_815x_ppg_calculate_fifo_checksum(const uint8_t *fifo_data, uint16_t sample_num_per_ch, uint32_t ch_num);
pah_ret     pah_815x_ppg_get_fifo_checksum(pah_815x *state, uint8_t *fifo_checksum);
#endif

#ifdef __cplusplus
}
#endif
