/*
 * Copyright (c) 2023, ASR micro Incorporated
 * All rights reserved.
 *
 * This is a low layer head file of pin peripheral which defines some private types about pin's MFPR register configuration.
 * It just shoulde be included in some necessary driver source(like pin_drv.c and low_power.c), rather than some head files to avoid exposing them.
 *
 */

#ifndef __PIN_MFPR_H__
#define __PIN_MFPR_H__

#include <stdint.h>

/*
   //22ULP, bit2 bit3 is reserved and invalid for craneW.
   bits    15..13  - Run Mode Pull State      ((pull) & 0x7) << 13
   bits    12..11  - Driver Strength          ((strength) & 0x3) << 11
   bit     10      - DRIVE[2]                 ((strength) & 0x4) << 8
   bits    09..08  - ST schmitter trigger     ((st) & 0x3) << 8
   bit     07      - SLE slew rate output     ((sle) & 0x1) << 7
   bits    06..04  - Edge Detection           ((edge) & 0x7) << 4
   bit     03      - SPU strong pull          (0 << 3)
   bit     02      - af[2]                    (0 << 2)
   bits    01..00  - Alt-fun select           (alt) & 0x3
 */
#define PIN_PULL_MODE_BIT_OFFSET      13
#define PIN_DRIVE_STRENGTH_BIT_OFFSET 10
#define PIN_ST_BIT_OFFSET             8
#define PIN_SLE_BIT_OFFSET            7
#define PIN_EDGE_BIT_OFFSET           4
#define PIN_SPU_OFFSET                3
#define PIN_ALT_FUNCTION_BIT_OFFSET   0

#define PIN_PULL_MODE_MASK      (0x7 << PIN_PULL_MODE_BIT_OFFSET)
#define PIN_DRIVE_STRENGTH_MASK (0x7 << PIN_DRIVE_STRENGTH_BIT_OFFSET)
#define PIN_ST_MASK             (0x3 << PIN_ST_BIT_OFFSET)
#define PIN_SLE_MASK            (0x1 << PIN_SLE_BIT_OFFSET)
#define PIN_EDGE_MASK           (0x7 << PIN_EDGE_BIT_OFFSET)
#define PIN_SPU_MASK            (0x1 << PIN_SPU_OFFSET)
#define PIN_ALT_FUNCTION_MASK   (0x3 << PIN_ALT_FUNCTION_BIT_OFFSET)


typedef enum {
    DrvStr0_Phy         = 0x0,  /*000 */
    DrvStr1_Phy         = 0x2,  /*010 */
    DrvStr2_Phy         = 0x4,  /*100 */
    DrvStr3_Phy         = 0x6,  /*110 */
    DrvStr4_Phy         = 0x1,  /*001 */
    DrvStr5_Phy         = 0x3,  /*011 */
    DrvStr6_Phy         = 0x5,  /*101 */
    DrvStr7_Phy         = 0x7,  /*111 */
    DrvStrDefault_Phy   = 0xF,
} DriveStrength_Phy;

typedef enum {
    PullNone_Phy        = 0x0,
    PullDown_Phy        = 0x5,
    PullUp_Phy          = 0x6,
    StrongPullUp_Phy    = 0x1,
    PullBoth_Phy        = 0x7,
    PullFloat_Phy       = 0x4,
    PullDefault_Phy     = 0xF,
} PullMode_Phy;

typedef enum {
    EdgeNone_Phy    = 0x4,
    EdgeRise_Phy    = 0x1,
    EdgeFall_Phy    = 0x2,
    EdgeBoth_Phy    = 0x3,
    EdgeDefault_Phy = 0xF,
} EdgeMode_Phy;

#endif
