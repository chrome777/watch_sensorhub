#pragma once
/**
 * @file pah_util.h
 *
 * Copyright (c) 2016-2018 PixArt Imaging Inc.
 * All Rights Reserved.
 * Confidential and Proprietary - PixArt Imaging Inc.
 **/

#include "pah_plat_inc.h"

#define PAH_ARRAY_SIZE(arr)         (sizeof(arr) / sizeof(arr[0]))

#define PAH_SET_BIT(var, pos)        do { ((var) |= (1 << (pos))); } while (0)
#define PAH_CLEAR_BIT(var, pos)      do { ((var) &= ~(1 << (pos))); } while (0)
#define PAH_CHECK_BIT(var, pos)      (((var) >> (pos)) & 1)

/* */
/* PAH_SET_BITSLICE */
/* */
/* ex1: */
/*      // var    = 0x00 : 00000000 */
/*      // pos    = 2    :      ^ */
/*      // mask   = 0x3C : 00111100 */
/*      // value  = 0x0D :   1101 */
/*      // ret    = 0x34 : 00110100 */
/*      uint8_t data = 0x00; */
/*      uint8_t ret = PAH_SET_BITSLICE(data, 2, 0x3C, 0x0D); */
/* */
/* ex2: */
/*      // var    = 0x6D : 01101101 */
/*      // pos    = 6    :  ^ */
/*      // mask   = 0xC0 : 11000000 */
/*      // value  = 0x02 : 10 */
/*      // ret    = 0xAD : 10101101 */
/*      uint8_t data = 0x6D; */
/*      uint8_t ret = PAH_SET_BITSLICE(data, 6, 0xC0, 0x02); */
/* */
#define PAH_SET_BITSLICE(var, pos, mask, value) \
        ((var & ~mask) | ((value << pos)&mask))

/* */
/* PAH_GET_BITSLICE */
/* */
/* ex1: */
/*      // var    = 0x5D : 01011101 */
/*      // pos    = 2    :      ^ */
/*      // mask   = 0x3C : 00111100 */
/*      // ret    = 0x07 :   0111 */
/*      uint8_t ret = PAH_GET_BITSLICE(0x5D, 2, 0x3C); */
/* */
/* ex2: */
/*      // var    = 0xA6 : 10100110 */
/*      // pos    = 5    :   ^ */
/*      // mask   = 0xE0 : 11100000 */
/*      // ret    = 0x05 : 101 */
/*      uint8_t ret = PAH_GET_BITSLICE(0xA6, 5, 0xE0); */
/* */
#define PAH_GET_BITSLICE(var, pos, mask) \
        ((var & mask) >> pos)

#define PAH_UINT64_HIGH(var)        ((uint32_t)(var >> 32))
#define PAH_UINT64_LOW(var)         ((uint32_t)(var & UINT32_MAX))

#define PAH_UINT16_HIGH(var)        ((uint8_t)(var >> 8))
#define PAH_UINT16_LOW(var)         ((uint8_t)(var & UINT8_MAX))

#define PAH_UNUSED_VAR(var)         (void)(var)

#ifndef __FILENAME__
#define __FILENAME__ (strrchr(__FILE__, '\\') ? strrchr(__FILE__, '\\') + 1 : __FILE__)
#endif
