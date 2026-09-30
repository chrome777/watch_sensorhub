#pragma once
/**
 * Copyright (c) 2018-2019 PixArt Imaging Inc.
 * All Rights Reserved.
 * Confidential and Proprietary - PixArt Imaging Inc.
 **/
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

/* PXI bsp */
#include "pah_815x.h"
#include "pah_815x_reg_default.h"
#include "pah_815x_reg_cap_cal.h"

#include "sensor_board_private.h"
#include "hr_sensor_list.h"

uint32_t get_ppg_sample_rate(void);
uint32_t get_reg_ppg_cnt(uint32_t reg_setting);

#define I2C_SLAVE_ID  0x15

typedef struct {
    uint32_t ppg_sample_rate;
    uint32_t ppg_watermark;

    bool touch_enable;
} sensor_config;

typedef struct {
    volatile bool keep_running;
    volatile bool has_interrupt;
    volatile uint64_t interrupt_timestamp;
    pah_815x pah_815x;

    sensor_config curr_config;
    sensor_config new_config;

    /* ppg */
    uint64_t ppg_prev_timestamp;
    float ppg_sample_interval;

    /* touch */
    pah_815x_touch_status touch_status;
    uint64_t touch_timestamp;

    /* ppg */
    bool ppg_is_enabled;
    uint64_t ppg_last_report_timestamp;

    /* touch */
    bool touch_is_enabled;
    int touch_last_is_touched;
    bool touch_is_enabled_polling;
    /*timing_tuning */
    bool timing_tuning_init;

    bool ppg_mode_only;
    bool touch_mode_only;
    uint8_t work_mode;
    uint8_t operate_mode;
    uint8_t reg_setting;
    uint8_t sample_period;
    uint16_t interrupt_report_num;
    /* polling time */
    uint64_t now_timestamp;
    uint64_t next_polling_timestamp;

    int32_t delta_sum;
    size_t delta_count;

    pah_815x_int_status int_status;
    pah_815x_touch_data touch_data;
} main_state;

typedef struct {
    uint64_t end_timestamp;
    uint64_t start_timestamp;
    uint8_t ppg_data_ready;
    uint32_t duration;
    uint8_t is_touched;
    uint8_t ch_num;
    uint32_t sample_num_per_ch;
    uint8_t *ppg_raw_data;
    pah_ae_info pah_ae_info_data;
    pah_815x_touch_data touch_data;
    /*uint8_t             ppg_status; */
} ppg_data_out;

/*typedef struct { */
/*    uint8_t            have_cap_dalta_air; */
/*    int32_t            cap_dalta_air; */
/*    uint8_t            have_cap_dalta_touch; */
/*    int32_t            cap_dalta_touch; */

/*} cap_cali_data; */

/*============================================================================ */
/* Definition */
/*============================================================================ */
typedef enum {
    /* When enabling PPG, the driver turns on LED instantly */
    PAH815X_PPG_LED_ON_INSTANTLY = 0,

    /* When enabling PPG, the driver does not turn on LED. */
    /* and turn on LED once the first touch has been detected. */
    PAH815X_PPG_LED_ON_DEFERRED,
} pah815x_ppg_led_on;

typedef enum {
    PAH815X_WORK_IDLE = 0,
    PAH815X_WORK_DRI,
    PAH815X_WORK_POLLING,
} pah815x_work_mode;
typedef enum {
    PAH815X_REG_SETTING_IDLE = 0,
    PAH815X_REG_SETTING_1,
    PAH815X_REG_SETTING_2,
    PAH815X_REG_SETTING_3,
    PAH815X_REG_SETTING_4,
    PAH815X_REG_SETTING_5,
    PAH815X_REG_SETTING_6,  /* add */
    PAH815X_REG_CAP_CAL,    /* add */
} pah815x_reg_setting_table;

typedef enum {
    PAH815X_INIT_IDLE = 0,
    PAH815X_INIT_AUTO_MODE,
    PAH815X_INIT_ALWAYS_PPG,
    PAH815X_INIT_TOUCH_ONLY,
    PAH815X_INIT_CAP_CAL_NOTOUCH,
    PAH815X_INIT_CAP_CAL_TOUCH,
} pah815x_operate_mode;

typedef struct {
    pah815x_ppg_led_on ppg_led_on;
} pah815x_config;

typedef struct {
    pah_reg_arr poweron_init;
    pah_reg_arr common_init;
    pah_reg_arr startup_init_cal;       /* option */
    pah_reg_arr shutdown_deinit;

    pah_reg_arr ppg_enable;
    pah_reg_arr ppg_enable_set_1;
    pah_reg_arr ppg_enable_set_2;
    pah_reg_arr ppg_enable_set_3;
    pah_reg_arr ppg_enable_set_4;
    pah_reg_arr ppg_enable_set_5;
    pah_reg_arr ppg_enable_set_6;     /* add */
    pah_reg_arr ppg_disable;
} pah815x_reg_setting;

typedef enum {
    alg_status_idle,
    alg_status_process,
    alg_status_close,
    alg_status_finish,
    alg_status_data_weak,
} alg_status_e;

/*============================================================================ */
/* Private function */
/*============================================================================ */
void demo_pah_815x(main_state * this);
void demo_data_ready_interrupt(main_state * this);
void demo_polling(main_state * this);

bool sensor_basic_verification(main_state * this);
bool verify_product_id(uint16_t product_id);

void enable_ppg_sensor(main_state * this);
void disable_ppg_sensor(main_state * this);
void enable_touch_sensor(main_state * this);
void disable_touch_sensor(main_state * this);
void config_sensor(main_state * this);

void process_interrupt(main_state * this);
void process_flush(main_state * this);

void update_touch_status(main_state * this, uint64_t timestamp, pah_815x_touch_status touch_status);
void read_ppg_fifo(main_state * this, uint16_t sample_num);

void report_ppg_data(uint64_t timestamp, int32_t *ppg_data, size_t ch_num);
void report_touch_data(uint64_t timestamp, pah_815x_touch_status touch_state);

/* Pah_Sensor_parameter_init */
int pah_sensor_init(void);
void pah_sensor_start(uint8_t work_mode, uint8_t operate_mode, uint8_t reg_setting, uint16_t interrupt_report_num, uint8_t sample_period);
void pah_sensor_task(void);
void pah_sensor_stop(void);
void pah_interrupt_handle(uint64_t timestamp);

bool pah_815x_get_cap_calibration_data(int32_t *cap_dalta_air_out, int32_t *cap_dalta_touch_out);

bool pah_815x_get_cap_calibration_ready(void);

void pah815x_cap_th_init(void);

uint8_t get_ppg_data_ready(void);

void clear_ppg_data_ready(void);

ppg_data_out get_ppg_data_out(void);

uint8_t get_ppg_enable(void);

uint8_t get_ppg_setting_version(void);

void write_cap_calibration_data(uint8_t mode, int16_t cap_dalta_in);
void pah8151hu_exec_calibration(void *data);
void pah8151hu_set_calibration_data(void *data);
int pah8151hu_factory_test(uint32_t mode);
