/*
 * Copyright (c) 2021, ASR micro Incorporated
 * All rights reserved.
 */

#ifndef __PIN_DRV_H__
#define __PIN_DRV_H__

#include "sensor_board_private.h"

#define MFPR_SHB_BASE_ADDR 0x41207000
#define MFPR_SHB_OFFSET    0x78

#define MFPR_AON_BASE_ADDR 0x41004000

typedef uint32_t PinID;

typedef enum {
    Alt0,
    Alt1,
    Alt2,
    Alt3,
    AltDefault
} ALTx;

typedef enum {
    PullNone,
    PullDown,
    PullUp,
    StrongPullUp,
    PullBoth,
    PullFloat,
    PullDefault
} PullMode;

typedef enum {
    EdgeNone,
    EdgeRise,
    EdgeFall,
    EdgeBoth,
    EdgeDefault
} EdgeMode;

typedef enum {
    PinSleOff,
    PinSleOn,
    PinSleDefault
} PinSle;

typedef enum {
    PinSt0,
    PinSt1,
    PinSt2,
    PinSt3,
    PinStDefault
} PinST;

typedef enum {
    DrvStr0,    /* slow */
    DrvStr1,    /* slow */
    DrvStr2,    /* medium */
    DrvStr3,    /* fast */
    DrvStr4,
    DrvStr5,
    DrvStr6,
    DrvStr7,
    DrvStrDefault
} DriveStrength;

typedef void (*PinIsrCallbackFunc) (void);

typedef struct _PIN_CFG_INFO_TAG_ {
    PinID pin_id;
    ALTx pin_alt;
    PullMode pin_pull_mode;
    EdgeMode pin_edge;
    DriveStrength pin_drivestrength;
    PinIsrCallbackFunc pin_callback_func;
}PIN_CFG_INFO;


#define DrvMedium DrvStr2

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif
#endif /* __cplusplus */

int shub_drv_pin_cfg_function(PinID id, ALTx alt);

int shub_drv_pin_cfg(PinID id, ALTx alt, PullMode pull, EdgeMode edge, DriveStrength strength);

int shub_drv_pin_cfg_get(PinID id);

int shub_drv_pin_cfg_set(PinID id, unsigned int pin_reg_value);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif /* __cplusplus */

#endif
