/**
 * Copyright (c) 2018-2019 PixArt Imaging Inc.
 * All Rights Reserved.
 * Confidential and Proprietary - PixArt Imaging Inc.
 **/

#include <stdarg.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdlib.h>

/* PXI bsp */
#include "pah_815x.h"
#include "pah_815x_main.h"
#include "pah_815x_comm.h"

#include "pah_815x_config.h"
#include "pah_815x_factory_test_v1.h"
#include "pah_815x_cap_factory_test.h"

static main_state _state;
static pah_ae_info _pah_ae_info;

uint8_t buffer[PPG_SAMPLE_POINTS] __attribute__ ((aligned(32)));
uint8_t first_polling = 1;
ppg_data_out _ppg_data_out;

uint32_t *addr_flash;   /* Cap add */

uint8_t PAH_815X_REG_PPG_ENABLE_1[][2] = {
    { 0x7F, 0x01 }, /*switch to bank1 */
    { 0x10, 0x00 },
    { 0x0B, 0x1F },
    { 0x11, 0x00 },
    { 0x7F, 0x02 }, /*switch to bank2 */
    { 0x4C, 0x12 },
    { 0x57, 0x18 },
    { 0x62, 0x11 },
    { 0x50, 0x02 },
    { 0x5B, 0x0A },
    { 0x66, 0x0A },
    { 0x51, 0x0B },
    { 0x5C, 0x1B },
    { 0x67, 0x1B },
    { 0x4B, 0x3F },
    { 0x56, 0x7F },
    { 0x61, 0x7F },
    { 0x70, 0x01 },
    { 0x73, 0x40 },
    { 0x74, 0x06 },
    { 0x31, 0x02 },
    { 0x6C, 0x1F },
};

uint8_t PAH_815X_REG_PPG_ENABLE_2[][2] = {
    { 0x7F, 0x01 }, /*switch to bank1 */
    { 0x10, 0x00 },
    { 0x0B, 0x1F },
    { 0x11, 0x00 },
    { 0x7F, 0x02 }, /*switch to bank2 */
    { 0x4C, 0x12 },
    { 0x57, 0x18 },
    { 0x62, 0x11 },
    { 0x50, 0x02 },
    { 0x5B, 0x05 },
    { 0x66, 0x05 },
    { 0x51, 0x0B },
    { 0x5C, 0x18 },
    { 0x67, 0x18 },
    { 0x4B, 0x3F },
    { 0x56, 0x7F },
    { 0x61, 0x7F },
    { 0x70, 0x01 },
    { 0x73, 0x00 },
    { 0x74, 0x05 },
    { 0x31, 0x02 },
    { 0x6C, 0x1F },
};

uint8_t PAH_815X_REG_PPG_ENABLE_3[][2] = {
    { 0x7F, 0x01 }, /*switch to bank1 */
    { 0x10, 0x00 },
    { 0x0B, 0x1F },
    { 0x11, 0x00 },
    { 0x7F, 0x02 }, /*switch to bank2 */
    { 0x4C, 0x12 },
    { 0x57, 0x18 },
    { 0x62, 0x11 },
    { 0x50, 0x02 },
    { 0x5B, 0x05 },
    { 0x66, 0x05 },
    { 0x51, 0x0B },
    { 0x5C, 0x18 },
    { 0x67, 0x1B },
    { 0x4B, 0x3F },
    { 0x56, 0x7F },
    { 0x61, 0x7F },
    { 0x70, 0x01 },
    { 0x73, 0x00 },
    { 0x74, 0x05 },
    { 0x31, 0x02 },
    { 0x6C, 0x1F },
};

uint8_t PAH_815X_REG_PPG_ENABLE_4[][2] = {
    { 0x7F, 0x01 }, /*switch to bank1 */
    { 0x30, 0x00 },
    { 0x10, 0x00 },
    { 0x0B, 0x1F },
    { 0x11, 0x00 },
    { 0x7F, 0x02 }, /*switch to bank2 */
    { 0x4C, 0x12 },
    { 0x57, 0x18 },
    { 0x62, 0x11 },
    { 0x50, 0x02 },
    { 0x5B, 0x0A },
    { 0x66, 0x0A },
    { 0x51, 0x08 },
    { 0x5C, 0x1B },
    { 0x67, 0x1B },
    { 0x4B, 0x3F },
    { 0x56, 0x7F },
    { 0x61, 0x7F },
    { 0x70, 0x01 },
    { 0x73, 0x00 },
    { 0x74, 0x05 },
    { 0x31, 0x02 },
    { 0x6C, 0x1F },
};

uint8_t PAH_815X_REG_PPG_ENABLE_5[][2] = {
    { 0x7F, 0x01 }, /*switch to bank1 */
    { 0x10, 0x00 },
    { 0x0B, 0x1F },
    { 0x11, 0x00 },
    { 0x7F, 0x02 }, /*switch to bank2 */
    { 0x4C, 0x12 },
    { 0x57, 0x18 },
    { 0x62, 0x11 },
    { 0x50, 0x02 },
    { 0x5B, 0x05 },
    { 0x66, 0x05 },
    { 0x51, 0x0B },
    { 0x5C, 0x1B },
    { 0x67, 0x1B },
    { 0x4B, 0x3F },
    { 0x56, 0x7F },
    { 0x61, 0x7F },
    { 0x70, 0x01 },
    { 0x73, 0x00 },
    { 0x74, 0x05 },
    { 0x31, 0x02 },
    { 0x6C, 0x1F },
};

//1 channel, 20hz, G.
uint8_t PAH_815X_REG_PPG_ENABLE_6[][2] = {
    { 0x7F, 0x01 }, //switch to bank1
    { 0x10, 0x00 },
    { 0x0B, 0x1F },
    { 0x11, 0x00 },
    { 0x7F, 0x02 }, //switch to bank2
    { 0x4C, 0x12 },
    { 0x57, 0x18 },
    { 0x62, 0x11 },
    { 0x50, 0x02 },
    { 0x5B, 0x05 },
    { 0x66, 0x05 },
    { 0x51, 0x0B },
    { 0x5C, 0x18 },
    { 0x67, 0x18 },
    { 0x4B, 0x3F },
    { 0x56, 0x7F },
    { 0x61, 0x7F },
    { 0x70, 0x01 },
    { 0x73, 0x40 },
    { 0x74, 0x06 },
    { 0x31, 0x02 },
    { 0x6C, 0x1F },
};

uint32_t get_reg_ppg_cnt(uint32_t reg_setting)
{
    uint32_t cnt;

    switch (reg_setting) {
        case PAH815X_REG_SETTING_1:
            cnt = PAH_ARRAY_SIZE(PAH_815X_REG_PPG_ENABLE_1);
            break;
        case PAH815X_REG_SETTING_2:
            cnt = PAH_ARRAY_SIZE(PAH_815X_REG_PPG_ENABLE_2);
            break;
        case PAH815X_REG_SETTING_3:
            cnt = PAH_ARRAY_SIZE(PAH_815X_REG_PPG_ENABLE_3);
            break;
        case PAH815X_REG_SETTING_4:
            cnt = PAH_ARRAY_SIZE(PAH_815X_REG_PPG_ENABLE_4);
            break;
        case PAH815X_REG_SETTING_5:
            cnt = PAH_ARRAY_SIZE(PAH_815X_REG_PPG_ENABLE_5);
            break;
        case PAH815X_REG_SETTING_6:
            cnt = PAH_ARRAY_SIZE(PAH_815X_REG_PPG_ENABLE_6);
            break;
        default:
            cnt = 0;
            break;
    }

    return cnt;
}

int pah_sensor_init(void)
{
    memset(&_state, 0, sizeof(_state));
    main_state *this = (main_state *)&_state;
    pah_plat plat = {
        .comm.user_data = this,
        .comm.type = PAH_PLAT_COMM_I2C,
        .comm.max_length = PXI_I2C_MAX_COMM_SIZE,
        .comm.write = pah_plat_comm_i2c_write,
        .comm.read = pah_plat_comm_i2c_read,
        .time.delay_ms = pah_plat_delay_ms,
    };
    pah_815x_init_reg_setting init_reg_setting;
    memset(&init_reg_setting, 0, sizeof(init_reg_setting));
    PAH_REG_ARR_SETUP(init_reg_setting.init, PAH_815X_REG_INIT);
    PAH_REG_ARR_SETUP(init_reg_setting.deinit, PAH_815X_REG_DEINIT);
    PAH_REG_ARR_SETUP(init_reg_setting.cap_cal, PAH_815X_REG_CAP_CAL);
    pah_815x_init(&this->pah_815x, &plat, &init_reg_setting);

    if (!sensor_basic_verification(this)) {
        return -1;
    }

    return 0;
}

void pah_sensor_start(uint8_t work_mode, uint8_t operate_mode, uint8_t reg_setting, uint16_t interrupt_report_num, uint8_t sample_period)
{
    _state.work_mode = work_mode;
    _state.operate_mode = operate_mode;
    _state.reg_setting = reg_setting;
    _state.interrupt_report_num = interrupt_report_num;
    _state.sample_period = sample_period;
    _state.keep_running = true;
    /*_state.now_timestamp= pxi_nrf_get_tick_count(); */
    /*_state.next_polling_timestamp=_state.now_timestamp + POLLING_PERIOD_MS; */

    DEBUG_PRINT(" work_mode =%d ,operate_mode =%d , reg_setting =%d ,interrupt_report_num =%d ,sample_period =%d \n", _state.work_mode, _state.operate_mode, _state.reg_setting, _state.interrupt_report_num, _state.sample_period);

    if (_state.operate_mode == PAH815X_INIT_AUTO_MODE) {
        enable_touch_sensor(&_state);
        _state.touch_mode_only = 0;
        _state.ppg_mode_only = 0;
        DEBUG_PRINT(" PAH815X_INIT_AUTO_MODE \n");
    }
    else if (_state.operate_mode == PAH815X_INIT_ALWAYS_PPG) {
        enable_ppg_sensor(&_state);
        enable_touch_sensor(&_state);
        _state.touch_mode_only = 0;
        _state.ppg_mode_only = 1;
        DEBUG_PRINT(" PAH815X_INIT_ALWAYS_PPG \n");
    }
    else if (_state.operate_mode == PAH815X_INIT_TOUCH_ONLY) {
        enable_touch_sensor(&_state);
        _state.touch_mode_only = 1;
        _state.ppg_mode_only = 0;
        DEBUG_PRINT(" PAH815X_INIT_TOUCH_ONLY \n");
    }
}

void pah_sensor_stop(void)
{
    disable_touch_sensor(&_state);
    disable_ppg_sensor(&_state);
    _state.touch_mode_only = 0;
    _state.ppg_mode_only = 0;
    _state.work_mode = PAH815X_WORK_IDLE;
    _state.keep_running = false;
}

void pah_sensor_task(void)
{
    if (_state.work_mode == PAH815X_WORK_DRI) {
        demo_data_ready_interrupt(&_state);
    }
    else if (_state.work_mode == PAH815X_WORK_POLLING) {
        demo_polling(&_state);
    }
}

void demo_data_ready_interrupt(main_state *this)
{
    if (this->has_interrupt) {
        this->has_interrupt = false;

        process_interrupt(this);
        if (_state.operate_mode == PAH815X_INIT_AUTO_MODE) {

/*            DEBUG_PRINT(" touch_last_is_touched %d \n",this->touch_last_is_touched); */
/*            DEBUG_PRINT(" ppg_is_enabled %d \n",this->ppg_is_enabled); */

            if ((this->touch_last_is_touched == 1) && (this->ppg_is_enabled == 0)) {
                enable_ppg_sensor(this);
            }
            else if ((this->touch_last_is_touched == 2) && (this->ppg_is_enabled == 1)) {
                disable_ppg_sensor(this);
            }
            /*DEBUG_PRINT(" ppg_is_enabled %d \n",this->ppg_is_enabled); */
        }
    }
}

static uint8_t count = 0;
void demo_polling(main_state *this)
{

    if (first_polling) {
        _state.now_timestamp = sensor_get_ms();
        LOG_PRINT("now_timestamp %llu \n", _state.now_timestamp);
        _state.next_polling_timestamp = _state.now_timestamp + POLLING_PERIOD_MS;
        LOG_PRINT("next_polling_timestamp %llu \n", _state.next_polling_timestamp);
        first_polling = 0;
    }
    else {
        _state.now_timestamp = sensor_get_ms();
        /* LOG_PRINT("now_timestamp %llu \n", _state.now_timestamp); */
    }
    if (_state.next_polling_timestamp < _state.now_timestamp) {
        count++;
        /*next_polling_timestamp = now_timestamp + POLLING_PERIOD_MS; */
        _state.next_polling_timestamp = _state.now_timestamp + POLLING_PERIOD_MS;
        process_flush(this);

        if (_state.operate_mode == PAH815X_INIT_AUTO_MODE) {
/*            DEBUG_PRINT(" touch_last_is_touched %d \n",this->touch_last_is_touched); */
/*            DEBUG_PRINT(" ppg_is_enabled %d \n",this->ppg_is_enabled); */

            if ((this->touch_last_is_touched == 1) && (this->ppg_is_enabled == 0)) {
                enable_ppg_sensor(this);
            }
            else if ((this->touch_last_is_touched == 2) && (this->ppg_is_enabled == 1)) {
                disable_ppg_sensor(this);
            }
        }
    }
}

bool sensor_basic_verification(main_state *this)
{
    uint16_t product_id = 0;
    int retry = 3;

    do{
        if (pah_815x_soft_reset(&this->pah_815x)) {
            goto next;
        }

        if (pah_815x_verify_product_id(&this->pah_815x, &product_id)) {
            goto next;
        }

        if (verify_product_id(product_id)) {
            DEBUG_PRINT("product_id = 0x%04X, Success to verify product_id \n", product_id);
            return true;
        }
next:
        --retry;
    } while (retry > 0);

    DEBUG_PRINT("product_id = 0x%04X, Failed to verify product_id \n", product_id);
    return false;
}

bool verify_product_id(uint16_t product_id)
{
    return product_id == 0x8151;
}

void enable_ppg_sensor(main_state *this)
{
    switch (this->reg_setting) {
        case 1:
            this->new_config.ppg_sample_rate = get_ppg_sample_rate();//PAH_815X_REG_PPG_ENABLE_1_ODR;
            /*this->new_config.ppg_watermark = PPG_WATERMARK; */
            this->new_config.ppg_watermark = this->interrupt_report_num;
            break;

        case 2:
            this->new_config.ppg_sample_rate = get_ppg_sample_rate();//PAH_815X_REG_PPG_ENABLE_2_ODR;
            /*this->new_config.ppg_watermark = PPG_WATERMARK; */
            this->new_config.ppg_watermark = this->interrupt_report_num;
            break;

        case 3:
            this->new_config.ppg_sample_rate = get_ppg_sample_rate();//PAH_815X_REG_PPG_ENABLE_3_ODR;
            /*this->new_config.ppg_watermark = PPG_WATERMARK; */
            this->new_config.ppg_watermark = this->interrupt_report_num;
            break;

        case 4:
            this->new_config.ppg_sample_rate = get_ppg_sample_rate();//PAH_815X_REG_PPG_ENABLE_4_ODR;
            /*this->new_config.ppg_watermark = PPG_WATERMARK; */
            this->new_config.ppg_watermark = this->interrupt_report_num;
            break;
        case 5:
            this->new_config.ppg_sample_rate = get_ppg_sample_rate();//PAH_815X_REG_PPG_ENABLE_5_ODR;
            /*this->new_config.ppg_watermark = PPG_WATERMARK; */
            this->new_config.ppg_watermark = this->interrupt_report_num;
            break;
        case 6:
            this->new_config.ppg_sample_rate = get_ppg_sample_rate();//PAH_815X_REG_PPG_ENABLE_6_ODR;
            /*this->new_config.ppg_watermark = PPG_WATERMARK; */
            this->new_config.ppg_watermark = this->interrupt_report_num;
            break;
        default:
            DEBUG_PRINT("Enable_PPG_Sensor_error\n");
            break;
    }

    this->ppg_is_enabled = true;
    this->has_interrupt = false;
    this->timing_tuning_init = false;
    config_sensor(this);
}

void disable_ppg_sensor(main_state *this)
{
    this->new_config.ppg_sample_rate = 0;
    this->ppg_is_enabled = 0;
    this->timing_tuning_init = false;
    config_sensor(this);
}

void enable_touch_sensor(main_state *this)
{
    this->new_config.touch_enable = true;
    this->touch_is_enabled = 1;
    config_sensor(this);
}

void disable_touch_sensor(main_state *this)
{
    this->new_config.touch_enable = false;
    this->touch_is_enabled = 0;
    _state.keep_running = false;
    config_sensor(this);
}

void config_sensor(main_state *this)
{
    if (0 == memcmp(&this->curr_config, &this->new_config, sizeof(this->new_config))) {
        return;
    }

    bool old_is_enabled = (this->curr_config.ppg_sample_rate > 0 || this->curr_config.touch_enable);
    bool new_is_enabled = (this->new_config.ppg_sample_rate > 0 || this->new_config.touch_enable);
    DEBUG_PRINT("config_sensor = %d ,%d\n", old_is_enabled, new_is_enabled);
    DEBUG_PRINT("ppg_sample_rate = %d ,%d\n", this->curr_config.ppg_sample_rate, this->new_config.ppg_sample_rate);

    if (!new_is_enabled) {
        if (old_is_enabled) {
            pah_815x_power_off(&this->pah_815x);
            DEBUG_PRINT("config_sensor = %d ,%d\n", old_is_enabled, old_is_enabled);
        }
        return;
    }

    if (this->new_config.ppg_sample_rate > 0) {
        if (this->curr_config.ppg_sample_rate != this->new_config.ppg_sample_rate) {
            pah_reg_arr reg_arr;
            /*if (this->new_config.ppg_sample_rate >= PAH_815X_REG_PPG_ENABLE_1_ODR) */
            /*PAH_REG_ARR_SETUP(reg_arr, PAH_815X_REG_PPG_ENABLE_1); */

            switch (this->reg_setting) {
                case 1:
                    PAH_REG_ARR_SETUP(reg_arr, PAH_815X_REG_PPG_ENABLE_1);
                    break;

                case 2:
                    PAH_REG_ARR_SETUP(reg_arr, PAH_815X_REG_PPG_ENABLE_2);
                    break;

                case 3:
                    PAH_REG_ARR_SETUP(reg_arr, PAH_815X_REG_PPG_ENABLE_3);
                    break;

                case 4:
                    PAH_REG_ARR_SETUP(reg_arr, PAH_815X_REG_PPG_ENABLE_4);
                    break;
                case 5:
                    PAH_REG_ARR_SETUP(reg_arr, PAH_815X_REG_PPG_ENABLE_5);
                    break;
                case 6:
                    PAH_REG_ARR_SETUP(reg_arr, PAH_815X_REG_PPG_ENABLE_6);
                    break;
                default:
                    DEBUG_PRINT("Reg Setting error  \n");
                    break;
            }

            pah_815x_set_ppg_watermark(&this->pah_815x, this->new_config.ppg_watermark);
            pah_815x_start(&this->pah_815x, &reg_arr);

            this->ppg_prev_timestamp = sensor_get_ms();
            DEBUG_PRINT("ppg_prev_timestamp_configure %llu  \n", this->ppg_prev_timestamp);
        }
        else if (this->curr_config.ppg_watermark != this->new_config.ppg_watermark) {
            pah_815x_ppg_reset_watermark(&this->pah_815x, this->new_config.ppg_watermark);
        }
    }
    else if (this->new_config.touch_enable) {
        if (!this->curr_config.touch_enable) {
            pah_reg_arr reg_arr;
            PAH_REG_ARR_SETUP(reg_arr, PAH_815X_REG_PPG_DISABLE);
            pah_815x_start(&this->pah_815x, &reg_arr);
        }
        if ((this->curr_config.touch_enable) && (this->curr_config.ppg_sample_rate > 0)) {
            pah_reg_arr reg_arr;
            PAH_REG_ARR_SETUP(reg_arr, PAH_815X_REG_PPG_DISABLE);
            pah_815x_start(&this->pah_815x, &reg_arr);
        }

        /*pah_815x_touch_data touch_data; */
        pah_815x_touch_get_data(&this->pah_815x, &this->touch_data);

        uint64_t now_timestamp = sensor_get_ms();
        update_touch_status(this, now_timestamp, this->touch_data.status);
    }
    this->curr_config = this->new_config;
}

void process_interrupt(main_state *this)
{
    pah_ret ret;

    /*DEBUG_PRINT("================== process_interrupt() =================="); */

    /*pah_815x_int_status int_status; */
    pah_815x_get_int_status(&this->pah_815x, &this->int_status);

    /*pah_815x_touch_data touch_data; */
    pah_815x_touch_get_data(&this->pah_815x, &this->touch_data);

    if (this->new_config.touch_enable) {
#if ENABLE_CAP_TOUCH_DETECT
        LOG_PRINT("touch_value(ir, cap,cap_ref,cap_comp): (%d, %d ,%d,%d ) \n", (int)this->touch_data.ir_value, (int)this->touch_data.cap_value, (int)this->touch_data.cap_value_ref, (int)this->touch_data.cap_value_comp);
#else
        LOG_PRINT("touch_value(ir): (%d ) \n", (int)this->touch_data.ir_value);
#endif
        LOG_PRINT("int_status(ppg, ir, cap): (%d, %d, %d) \n",
                    PAH_815X_HAS_PPG_INT(this->int_status), PAH_815X_HAS_IR_TOUCH_INT(this->int_status), PAH_815X_HAS_CAP_TOUCH_INT(this->int_status));
        /*   if (PAH_815X_HAS_TOUCH_INT(int_status)) */
        LOG_PRINT("touch_status(touch, ir, cap): (%d, %d, %d) \n", (int)this->touch_data.status, (int)this->int_status.ir_touch_status, (int)this->int_status.cap_touch_status);

        update_touch_status(this, this->interrupt_timestamp, this->touch_data.status);

        this->touch_last_is_touched = this->touch_data.status;
    }

    if (this->ppg_is_enabled) {
        if (this->curr_config.ppg_sample_rate > 0 && PAH_815X_HAS_PPG_INT(this->int_status)) {
            uint16_t sample_num = pah_815x_ppg_get_sample_num(&this->pah_815x);
            uint16_t ppg_watermark = pah_815x_ppg_get_watermark(&this->pah_815x);
            if (sample_num >= ppg_watermark) {
                this->ppg_sample_interval = (float)(this->interrupt_timestamp - this->ppg_prev_timestamp) / ppg_watermark;
                _ppg_data_out.duration = (float)(this->interrupt_timestamp - this->ppg_prev_timestamp);
                read_ppg_fifo(this, ppg_watermark);
            }
        }
    }
    ret = pah_815x_task(&this->pah_815x);
    if (PAH_FAILED(ret)) {
        DEBUG_PRINT("pah_815x_task_end() failed, ret = %d \n", ret);
    }
}

void process_flush(main_state *this)
{
    pah_ret ret;
    uint64_t now_timestamp = sensor_get_ms();

    /* DEBUG_PRINT("process_flush now_timestamp %llu \n", now_timestamp); */
    /*DEBUG_PRINT("================== process_flush() =================="); */
    /*pah_815x_int_status int_status; */
    pah_815x_get_int_status(&this->pah_815x, &this->int_status);
    /*pah_815x_touch_data touch_data; */
    pah_815x_touch_get_data(&this->pah_815x, &this->touch_data);

    if (this->new_config.touch_enable) {
        LOG_PRINT("touch_value(ir, cap,cap_ref,cap_comp): (%d, %d ,%d,%d ) \n", (int)this->touch_data.ir_value, (int)this->touch_data.cap_value, (int)this->touch_data.cap_value_ref, (int)this->touch_data.cap_value_comp);
        LOG_PRINT("touch_status(touch, ir, cap): (%d, %d, %d) \n", (int)this->touch_data.status, (int)this->int_status.ir_touch_status, (int)this->int_status.cap_touch_status);
        update_touch_status(this, now_timestamp, this->touch_data.status);
        this->touch_last_is_touched = this->touch_data.status;
    }

    if (this->ppg_is_enabled) {
        if (this->curr_config.ppg_sample_rate > 0) {
            uint16_t sample_num = pah_815x_ppg_get_sample_num(&this->pah_815x);
            LOG_PRINT("sample_nume_process_flush %lu \n", sample_num);

            if (sample_num > 0) {
                this->ppg_sample_interval = (float)(now_timestamp - this->ppg_prev_timestamp) / sample_num;
                _ppg_data_out.duration = (float)(now_timestamp - this->ppg_prev_timestamp);
                read_ppg_fifo(this, sample_num);
            }
        }
    }

    ret = pah_815x_task(&this->pah_815x);
    if (PAH_FAILED(ret)) {
        DEBUG_PRINT("pah_815x_task_end() failed, ret = %d \n", ret);
    }
}

void update_touch_status(main_state *this, uint64_t timestamp, pah_815x_touch_status touch_status)
{
    if (this->touch_status == touch_status) {
        return;
    }

    this->touch_status = touch_status;
    this->touch_timestamp = timestamp;

    if (this->curr_config.touch_enable) {
        report_touch_data(this->touch_timestamp, this->touch_status);
        _ppg_data_out.is_touched = this->touch_status;
    }
}

//sample = watermark, e.g. hr 20hz, watermark = 20.
void read_ppg_fifo(main_state *this, uint16_t sample_num)
{
    if (sample_num == 0) {
        return;
    }

    uint16_t read_sample_count = 0;
    /*uint64_t duration = (this->interrupt_timestamp - this->ppg_prev_timestamp); */

    while (read_sample_count < sample_num) {
        /*uint8_t buffer[256]; */
        uint16_t request_sample_num = sample_num - read_sample_count;
        uint16_t actual_sample_num = 0;
        pah_815x_ppg_read_fifo(&this->pah_815x, buffer, sizeof(buffer), request_sample_num, &actual_sample_num);

        uint8_t ch_num = pah_815x_ppg_get_ch_num(&this->pah_815x);

        /* Time Tunning */
#ifdef Timing_Tuning
        pah_815x_do_timing_tuning(&this->pah_815x, _ppg_data_out.duration, actual_sample_num, (float)this->sample_period);
#endif
        /* AE Info Read */
        pah_815x_get_ae_info_read(&this->pah_815x, &_pah_ae_info);

        for (uint16_t i = 0; i < actual_sample_num; ++i) {
            /*uint64_t sample_timestamp = this->ppg_prev_timestamp + (uint64_t)(read_sample_count * this->ppg_sample_interval);*/
            /*DEBUG_PRINT(" sample_timestamp = %d \n", sample_timestamp); */
            int32_t ppg_data[PAH_815X_PPG_CH_NUM];
            memset(ppg_data, 0, sizeof(ppg_data));
            for (uint8_t ch = 0; ch < ch_num; ++ch) {
                ppg_data[ch] = pah_815x_get_ppg_four_bytes_data(&this->pah_815x, buffer, i, ch);
            }
            /*report_ppg_data(sample_timestamp, ppg_data, ch_num); */
            ++read_sample_count;
        }

#ifdef pah_815x_ENABLE_FIFO_CHECKSUM
        uint8_t cal_checksum = pah_815x_ppg_calculate_fifo_checksum(buffer, actual_sample_num, ch_num);
        uint8_t fifo_checksum = 0;
        pah_815x_ppg_get_fifo_checksum(&this->pah_815x, &fifo_checksum);
        if (fifo_checksum != cal_checksum) {
            DEBUG_PRINT("checksum fail! (fifo, cal) = (0x%02X, 0x%02X)\n", fifo_checksum, cal_checksum);
        }
        else {
            DEBUG_PRINT("checksum pass! checksum = (0x%02X)\n", fifo_checksum);
        }
#endif
        _ppg_data_out.ppg_data_ready++;
        /*_ppg_data_out.duration = duration; */
        _ppg_data_out.is_touched = _state.touch_last_is_touched;
        _ppg_data_out.ch_num = ch_num;
        _ppg_data_out.sample_num_per_ch = actual_sample_num;
        _ppg_data_out.ppg_raw_data = buffer;
        _ppg_data_out.pah_ae_info_data = _pah_ae_info;
        /*DEBUG_PRINT(" PPG data ready = %d", _ppg_data_out.ppg_data_ready); */
    }

    this->ppg_prev_timestamp += (uint64_t)(sample_num * this->ppg_sample_interval);
}

void report_ppg_data(uint64_t timestamp, int32_t *ppg_data, size_t ch_num)
{
    if (ch_num >= 4) {
        LOG_PRINT("PPG: time = { %llu }, data = { %d, %d, %d, %d } \n", timestamp, ppg_data[0], ppg_data[1], ppg_data[2], ppg_data[3]);
    }
    else if (ch_num >= 3) {
        LOG_PRINT("PPG: time = { %llu }, data = { %d, %d, %d } \n", timestamp, ppg_data[0], ppg_data[1], ppg_data[2]);
    }
    else if (ch_num >= 2) {
        LOG_PRINT("PPG: time = { %llu }, data = { %d, %d } \n", timestamp, ppg_data[0], ppg_data[1]);
    }
    else if (ch_num >= 1) {
        LOG_PRINT("PPG: time = { %llu }, data = { %d } \n", timestamp, ppg_data[0]);
    }
}

void report_touch_data(uint64_t timestamp, pah_815x_touch_status touch_state)
{
    if (touch_state == PAH_815X_TOUCH_STATUS__UNKNOWN) {
        return;
    }

    if (touch_state == PAH_815X_TOUCH_STATUS__ON) {
        LOG_PRINT("TOUCH: time = { %llu }, status = { ON } \n", timestamp);
    }
    else if (touch_state == PAH_815X_TOUCH_STATUS__OFF) {
        LOG_PRINT("TOUCH: time = { %llu }, status = { OFF } \n", timestamp);
    }
}

uint8_t get_ppg_data_ready(void)
{
    return _ppg_data_out.ppg_data_ready;
}

void clear_ppg_data_ready(void)
{
    _ppg_data_out.ppg_data_ready--;
}

ppg_data_out get_ppg_data_out(void)
{
    return _ppg_data_out;
}

uint8_t get_ppg_enable(void)
{
    return _state.ppg_is_enabled;
}

void pah_interrupt_handle(uint64_t timestamp)
{
    if (_state.keep_running == true) {
        _state.has_interrupt = true;
        _state.interrupt_timestamp = timestamp;
    }
}

/* Cap */
void pah815x_cap_th_init(void)
{
    DEBUG_PRINT("Run Here2\n");
#if ENABLE_CAP_TOUCH_DETECT
    int32_t cap_dalta_air = 0;
    int32_t cap_dalta_touch = 0;

    int32_t cap_touch_threshold = 0;
    int32_t cap_notouch_threshold = 0;

    bool cap_calibration = false;
    cap_calibration = pah_815x_get_cap_calibration_data(&cap_dalta_air, &cap_dalta_touch);
    if ((cap_calibration == true) && ((cap_dalta_touch - cap_dalta_air) > CAP_DELTA_TOUCH_DIFF_VALUE)) {
        cap_touch_threshold = (cap_dalta_air + CAP_TOUCH_RATIO * (cap_dalta_touch - cap_dalta_air));
        cap_notouch_threshold = (cap_dalta_air + CAP_NOTOUCH_RATIO * (cap_dalta_touch - cap_dalta_air));
    }
    else {
        cap_touch_threshold = -4000;
        cap_notouch_threshold = -4010;
    }

    pah_815x_cap_threshold cap_threshold = {
        .touch_threshold = cap_touch_threshold,
        .notouch_threshold = cap_notouch_threshold,
    };
    pah_815x_set_cap_threshold(&_state.pah_815x, true, &cap_threshold);

    DEBUG_PRINT("cap_threshold: (touch,notouch) = (%d, %d)\n", (int)cap_threshold.touch_threshold, (int)cap_threshold.notouch_threshold);
#endif
}

int pah8151hu_factory_test(uint32_t mode)
{
    int ret = -1;
    uint8_t sensor_pid = 0;

    pah_815x_read_id(&sensor_pid);
    if (sensor_pid == 0x51) {
        LOG_PRINT("ID Check Success. Sensor_pid = 0x%x \n", sensor_pid);
    }
    else {
        LOG_PRINT("ID Check Fail. Sensor_pid = 0x%x \n", sensor_pid);
        return ret;
    }

    ret = demo_factory_mode((pah_815x_factory_test_e)mode, 0x45, 0x45, 0x45, 0x45);

    return ret;
}

#if ENABLE_CAP_TOUCH_DETECT
static int16_t air_cal_data = 2230;
static int16_t touch_cal_data = 2666;

void pah8151hu_set_calibration_data(void *data)
{
    Hr_Sensor_Calibration_Data *cal_data = (Hr_Sensor_Calibration_Data *)data;

    if (cal_data == NULL) {
        return;
    }

    air_cal_data = cal_data->difdata;
    touch_cal_data = cal_data->difdata2;
    DEBUG_PRINT("%s, air_cal_data:%d, touch_cal_data:%d.\n", __func__, air_cal_data, touch_cal_data);
}

void pah8151hu_exec_calibration(void *data)
{
#ifdef ENABLE_CAP_CAL_MODE
    int16_t cordic_comp = 0;
    int16_t cordic_ref = 0;
    int16_t cap_delta = 0;

    char *p = (char *)data;
    uint32_t air_or_touch;
    Hr_Sensor_Calibration_Data *cal_data;

    memcpy(&air_or_touch, p, sizeof(uint32_t));
    p += sizeof(uint32_t);
    cal_data = (Hr_Sensor_Calibration_Data *)p;

    cap_calibrate_flow(&cordic_ref, &cordic_comp, &cap_delta);
    LOG_PRINT("air_or_touch = %d, cordic_ref = %d,cordic_comp = %d, cap_delta =%d \n", air_or_touch, cordic_ref, cordic_comp, cap_delta);

    pah_sensor_stop();

    if (air_or_touch == HR_SENSOR_CAL_TO_AIR) {
        air_cal_data = cap_delta;
    }
    else if (air_or_touch == HR_SENSOR_CAL_TO_TOUCH) {
        touch_cal_data = cap_delta;
    }

    cal_data->wear_ref1 = HR_SENSOR_CAL_TO_AIR;
    cal_data->difdata = air_cal_data;

    cal_data->wear_ref2 = HR_SENSOR_CAL_TO_TOUCH;
    cal_data->difdata2 = touch_cal_data;

    cal_data->success_flag = 1;
#endif
}

bool pah_815x_get_cap_calibration_data(int32_t *cap_dalta_air_out, int32_t *cap_dalta_touch_out)
{
    if (air_cal_data != 0 && touch_cal_data != 0) {
        *cap_dalta_air_out = (int32_t)air_cal_data;
        *cap_dalta_touch_out = (int32_t)touch_cal_data;
        return true;
    }
    else {
        *cap_dalta_air_out = 0;
        *cap_dalta_touch_out = 0;
        return false;
    }
}
#endif
#if 0
bool pah_815x_get_cap_calibration_ready(void)
{
    uint32_t cap_dalta_air_ready_flag = 0;
    uint32_t cap_dalta_touch_ready_flag = 0;

    addr_flash = (uint32_t *)(FLASH_CAP_DELTA_AIR_READY_FLAG_ADDRESS);
    cap_dalta_air_ready_flag = (uint32_t)*(addr_flash);

    addr_flash = (uint32_t *)(FLASH_CAP_DELTA_TOUCH_READY_FLAG_ADDRESS);
    cap_dalta_touch_ready_flag = (uint32_t)*(addr_flash);

    if ((cap_dalta_air_ready_flag == 1) & (cap_dalta_touch_ready_flag == 1)) {
        return true;
    }
    else {
        return false;
    }
}

/*static void report_cap_data(uint64_t timestamp, int32_t cap_data) */
/*{ */
/*    DEBUG_PRINT("TOUCH_CAP: time = { %llu }, data = { %d }\n", timestamp, cap_data); */
/*} */

static void flash_uint32_t_write(uint32_t *address, uint32_t value)
{
    NRF_NVMC->CONFIG = (NVMC_CONFIG_WEN_Wen << NVMC_CONFIG_WEN_Pos);

    *address = value;

    /* Turn off flash write enable and wait until the NVMC is ready: */
    NRF_NVMC->CONFIG = (NVMC_CONFIG_WEN_Ren << NVMC_CONFIG_WEN_Pos);
}

/** @brief Function for filling a page in flash with a value.
 *
 * @param[in] address Address of the first float in the page to be filled.
 * @param[in] value Value to be read from flash.
 */
static void flash_uint32_t_read(uint32_t *address, uint32_t *value)
{
    *value = *address;
}

static void flash_page_erase(uint32_t *page_address)
{
    /* Turn on flash erase enable and wait until the NVMC is ready: */
    NRF_NVMC->CONFIG = (NVMC_CONFIG_WEN_Een << NVMC_CONFIG_WEN_Pos);

    while (NRF_NVMC->READY == NVMC_READY_READY_Busy) {
        /* Do nothing. */
    }

    /* Erase page: */
    NRF_NVMC->ERASEPAGE = (uint32_t)page_address;

    while (NRF_NVMC->READY == NVMC_READY_READY_Busy) {
        /* Do nothing. */
    }

    /* Turn off flash erase enable and wait until the NVMC is ready: */
    NRF_NVMC->CONFIG = (NVMC_CONFIG_WEN_Ren << NVMC_CONFIG_WEN_Pos);

    while (NRF_NVMC->READY == NVMC_READY_READY_Busy) {
        /* Do nothing. */
    }
}
#endif
