#pragma once
/**
 * Copyright (c) 2020-2021 PixArt Imaging Inc.
 * All Rights Reserved.
 * Confidential and Proprietary - PixArt Imaging Inc.
 **/

#include "pah_plat.h"
#include "pah_reg.h"
#include "pah_ret.h"

/*============================================================================ */
/* Option */
/*============================================================================ */
#define ENABLE_PPG_SENSOR (1)
#define ENABLE_TOUCH_SENSOR (1)

#define ENABLE_CAP_TOUCH_DETECT (1)

#define ENABLE_CAP_CAL_MODE

/* 1: data ready interrupt */
/* 0: polling */
#define ENABLE_DRI_MODE (1)

#define POLLING_PERIOD_MS (300)

#define PPG_WATERMARK (20)
#define PPG_WATERMARK_SpO2 (25)
#define PPG_WATERMARK_HRV (25)
#define PPG_WATERMARK_RR (25)

#define ENABLE_PAH_815X_PRINT (0)

#define PPG_SAMPLE_POINTS  352

/* Cap parameter define-1 */
#if ENABLE_CAP_TOUCH_DETECT

#define CAP_TOUCH_RATIO (0.75f)
#define CAP_NOTOUCH_RATIO (0.25f)

#define CAP_DELTA_TOUCH_DIFF_VALUE (400)
#endif
/* Cap parameter define-2 */
#define CAP_WATERMARK (10)

/* Cap parameter define-3 */
/*#define FLASH_WRITE_ADDRESS NRF_FICR->CODEPAGESIZE* (NRF_FICR->CODESIZE - 1) */
#define FLASH_WRITE_ADDRESS 0
#define FLASH_CAP_DELTA_AIR_READY_FLAG_ADDRESS    FLASH_WRITE_ADDRESS
#define FLASH_CAP_DELTA_AIR_ADDRESS               FLASH_WRITE_ADDRESS + 4
#define FLASH_CAP_DELTA_TOUCH_READY_FLAG_ADDRESS  FLASH_WRITE_ADDRESS + 8
#define FLASH_CAP_DELTA_TOUCH_ADDRESS             FLASH_WRITE_ADDRESS + 16

#define PPG_IR_CH_NUM           0
//wenwen gsensor is +- 16G
#define ALG_GSENSOR_MODE        3   /* 0:2G, 1:4G, 2:8G, 3:16G */

#define PAH815X_PPG_BYTES_PER_SAMPLE       (4)
#define PAH815X_PPG_MAX_CH_NUM             (4)

/*******Lock sensor report Rate to target****** // */
#define Timing_Tuning

/*******Always Run PPG Mode****** // */
/*#define PPG_MODE_ONLY */

/*******Enable APIs of FIFO checksum****** // */
/*#define pah_815x_ENABLE_FIFO_CHECKSUM */

/*============================================================================
****** Demo PAH8series mode ******
   ============================================================================*/
#define ENABLE_PXI_ALG_SHRD

/* (1) HRD mode*/
/*#define demo_ppg_HR_dri_en_815x */
/*#define demo_ppg_HR_polling_en_815x */
/*#define demo_HRD_testpattern_en */
#define ENABLE_PXI_ALG_HRD
/*#define _WEAR_INDEX_EN */

/* (2) HRV mode*/
/*#define demo_ppg_HRV_dri_en_815x */
/*#define demo_ppg_HRV_polling_en_815x */
/*#define demo_HRV_testpattern_en */
#define ENABLE_PXI_ALG_HRV

/* (3) SPO2 mode*/
#define demo_ppg_SpO2_dri_en_815x
/*#define demo_ppg_SpO2_polling_en_815x */
/*#define demo_SPO2_testpattern_en */
#define ENABLE_PXI_ALG_SPO2
#define Optimize_SPO2_flow
#define PPG_BUF_MAX_SPO2 60

/* (4) RR_2 mode*/
/*#define demo_ppg_RR_2_dri_en_815x */
/*#define demo_ppg_RR_2_polling_en_815x */
/*#define demo_RR_2_testpattern_en */
#define ENABLE_PXI_ALG_RR_2

/* (5) Factory mode*/
/*#define demo_factory_test_en_815x */
/*#define demo_Cap_factory_test_en_815x */

/* (6) Touch mode// */
/*#define demo_touch_mode_dri_en_815x */
/*#define demo_touch_mode_polling_en_815x */

/* (7) One-key-measurement */
/*#define demo_one_key_measurement_2_dri_en_815x */
/*#define demo_one_key_measurement_2_polling_en_815x */
/*#define demo_one_key_measurement_2_testpattern_en */
/*#define ENABLE_PXI_ALG_One_Key_Measurement_2 */

/*============================================================================ */
/* Option */
/*============================================================================ */
/**
 * Enable the driver to print debug messages
 *
 * Allow the driver to print debug message, in addition to enable this
 * option, it's also required to give an instantiated function to the print field
 * of struct pah_plat_plrinter.
 *
 * Without enabled, it optimizes for speed and space slightly.
 **/
#define PAH_815X_ENABLE_DEBUG_PRINT

/**
 * Enable pah_815x_init() to initialize the state to zero
 *
 * The state must be zero-initialized. Enable this option, pah_815x_init()
 * uses standard function, memset, to initialize the state to zero.
 *
 * Some platforms ban the memset function. You have to disable this option, and
 * initialize the state to zero before pah_815x_init().
 **/
#define PAH_815X_ENABLE_ZERO_INIT

/**
 * Enable the driver set/cleared the SPI read/write bit
 *
 * If the pah_plat_comm is SPI and its given read/write callback function does
 * NOT set/clear for read/write bit. This option must be enabled, so that the
 * driver will do this for you.
 *
 * Otherwise, with this option enabled, there is no harm. Without enabled, it
 * optimizes for speed and space slightly.
 **/
//#define PAH_815X_ENABLE_SPI_READ_WRITE_BIT_CONTROL

/*============================================================================ */
/* Developer option */
/*============================================================================ */
/*#define PAH_815X_ENABLE_TRACE_FUNCTION */
#define PAH_815X_ENABLE_STRICT_CHECK_RET
