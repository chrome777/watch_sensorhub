#ifndef __pah_815x_factory_test_H
#define __pah_815x_factory_test_H

/* c */
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

#include "pah_815x_comm.h"

typedef enum {

    pah_verify_ch_t,
    pah_verify_ch_a,
    pah_verify_ch_b,
    pah_verify_ch_c,
    pah_verify_ch_d,
    pah_verify_ch_num,
} pah_verify_ch_e;

typedef struct {

    uint16_t value;

    uint16_t min;
    bool min_enabled_verify;
    bool min_verified_success;

    uint16_t max;
    bool max_enabled_verify;
    bool max_verified_success;
} pah_verify_ch_adc_data_s;

typedef struct {

    pah_verify_ch_adc_data_s ch_adc_data[pah_verify_ch_num];
} pah_verify_adc_data_s;

__attribute__ ((unused)) static uint16_t Brightness_FPC_Only_Spec[5][4] =
{
    { 1, 400, 3000, 400 },      /*check_ch_a_en,Brightness_FPC_Only_ch_a_min, Brightness_FPC_Only_ch_a_max */
    { 1, 400, 3000, 400 },      /*check_ch_b_en,Brightness_FPC_Only_ch_b_min, Brightness_FPC_Only_ch_b_max */
    { 1, 400, 3000, 400 },      /*check_ch_c_en,Brightness_FPC_Only_ch_c_min, Brightness_FPC_Only_ch_c_max */
    { 0, 600, 4090, 400 },      /*check_ch_d_en,Brightness_FPC_Only_ch_d_min, Brightness_FPC_Only_ch_d_max */
    { 0, 1250, 16000, 400 },    /*check_ch_t_en,Brightness_FPC_Only_touch_min,Brightness_FPC_Only_touch_min */
};

__attribute__ ((unused)) static uint16_t Brightness_with_cover_Spec[5][4] =
{
    { 1, 600, 4090, 400 },  /*check_ch_a_en,Brightness_with_cover_ch_a_min, Brightness_with_cover_ch_a_max */
    { 1, 600, 4090, 400 },  /*check_ch_b_en,Brightness_with_cover_ch_b_min, Brightness_with_cover_ch_b_max */
    { 1, 600, 4090, 400 },  /*check_ch_c_en,Brightness_with_cover_ch_c_min, Brightness_with_cover_ch_c_max */
    { 1, 600, 4090, 400 },  /*check_ch_d_en,Brightness_with_cover_ch_d_min, Brightness_with_cover_ch_d_max */
    { 1, 1250, 4090, 400 }, /*check_ch_t_en,Brightness_with_cover_touch_min,Brightness_with_cover_touch_min */
};

__attribute__ ((unused)) static uint16_t Light_Leak_Spec[5][4] =
{
    { 1, 0, 50, 400 },  /*check_ch_a_en, Light_Leak_ch_a_min , Light_Leak_ch_a_max , Light_Leak_ch_a_off_max */
    { 1, 0, 50, 400 },  /*check_ch_b_en, Light_Leak_ch_b_min , Light_Leak_ch_b_max , Light_Leak_ch_b_off_max */
    { 1, 0, 50, 400 },  /*check_ch_c_en, Light_Leak_ch_c_min , Light_Leak_ch_c_max , Light_Leak_ch_c_off_max */
    { 0, 0, 50, 400 },  /*check_ch_d_en, Light_Leak_ch_d_min , Light_Leak_ch_d_max , Light_Leak_ch_d_off_max */
    { 1, 0, 250, 400 }, /*check_ch_t_en, Light_Leak_touch_min, Light_Leak_touch_max, */
};

typedef enum {
    Check_Brightness_FPC_Only,
    INT_TEST,
    Check_Brightness_with_mechanical_cover_golden_sample,
    Check_Brightness_with_mechanical_cover,
    Light_Leak_Test_FPC_Only,
    Light_Leak_Test,
    Touchs_value,
    Power_Noise_Test,
    Check_factory_test_touch_calibration_with_cover,
    Factory_Test_Stop,
} pah_815x_factory_test_e;

void pah_815x_read_id(uint8_t *id);

int demo_factory_mode(pah_815x_factory_test_e test_mode, uint8_t expo_ch_a, uint8_t expo_ch_b, uint8_t expo_ch_c, uint8_t expo_ch_d);

#endif
