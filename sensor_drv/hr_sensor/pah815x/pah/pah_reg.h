#pragma once
/**
 * @file pah_reg.h
 *
 * Copyright (c) 2016-2018 PixArt Imaging Inc.
 * All Rights Reserved.
 * Confidential and Proprietary - PixArt Imaging Inc.
 **/

#include "pah_plat_inc.h"
#include "pah_util.h"

/*============================================================================ */
/* Definition */
/*============================================================================ */
typedef uint8_t (pah_reg)[2];

typedef struct {

    pah_reg *reg_arr;
    uint32_t reg_arr_len;
} pah_reg_arr;

#define PAH_REG_ARR_SETUP(pah_reg_arr, reg_array) \
        do { \
            pah_reg_arr.reg_arr = (pah_reg *)reg_array; \
            pah_reg_arr.reg_arr_len = PAH_ARRAY_SIZE(reg_array); \
        } while (0)
