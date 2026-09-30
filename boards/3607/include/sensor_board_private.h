#ifndef __SENSOR_BOARD_PRIVATE_H__
#define __SENSOR_BOARD_PRIVATE_H__
#include "board_config.h"
#include "pin_drv.h"
#include "gpio_drv.h"
#include "sensorhub_private.h"

static const uint32_t sensor_mfp_cfg[SENSOR_MFP_CFG_SIZE][4] = {
    {
        MFP_REG(GSENSOR_INT1_GPIO) | MFP_AF0 | MFP_PULL_LOW | MFP_SLEEP_DIR | MFP_DRIVE_MEDIUM | MFP_LPM_EDGE_NONE,     // sensor_int1
        MFP_REG(GSENSOR_INT2_GPIO) | MFP_AF2 | MFP_PULL_LOW | MFP_SLEEP_DIR | MFP_DRIVE_MEDIUM | MFP_LPM_EDGE_NONE,     // sensor_int2
        MFP_EOC
    },
    {
        MFP_REG(HR_SENSOR_INT_GPIO) | MFP_AF0 | MFP_PULL_LOW | MFP_SLEEP_DIR | MFP_DRIVE_MEDIUM | MFP_LPM_EDGE_NONE,   // hr_sensor_int
        MFP_EOC
    },
    {
        MFP_REG(GPIO_74) | MFP_AF0 | MFP_DRIVE_MEDIUM | MFP_PULL_NONE | MFP_SLEEP_NONE | MFP_LPM_EDGE_NONE,
        MFP_REG(GPIO_53) | MFP_AF0 | MFP_DRIVE_MEDIUM | MFP_PULL_NONE | MFP_SLEEP_NONE | MFP_LPM_EDGE_NONE,
        MFP_EOC
    },
    {
        MFP_REG(GPIO_74) | MFP_AF0 | MFP_DRIVE_MEDIUM | MFP_PULL_NONE | MFP_SLEEP_NONE | MFP_LPM_EDGE_NONE,
        MFP_EOC
    },
};

typedef uint8_t i2c_t;
typedef lv_ll_t sensor_ll_t;
typedef FILE_ID SENSOR_FILE_ID;
typedef uint8_t sensor_mutex_t;
typedef void sensor_timer_t;
typedef hal_rtc_t sensor_rtc_time;
typedef uint32_t sensor_timer_cb_para_t;
typedef int sensor_user_event_id_t;
typedef uint32_t tick_t;

typedef void (*uos_timer_callback_t)(uint32_t);

#define SENSOR_INVALID_EVENT_ID             -1
#define SENSOR_USER_FLAG_AND                 5
#define SENSOR_USER_FLAG_AND_CLEAR           6
#define SENSOR_USER_FLAG_OR                  7
#define SENSOR_USER_FLAG_OR_CLEAR            8
#define SENSOR_USER_FLAG_WAIT_FOREVER        0xFFFFFFFF

#define SENSOR_INVALID_MUTEX_ID   INVALID_MUTEX_ID
#define SENSOR_ASSERT             assert
#define sensor_ll_mem_free        lv_mem_free
#define SENSOR_LL_READ            _LV_LL_READ
#define sensor_ll_init           _lv_ll_init
#define sensor_ll_ins_head       _lv_ll_ins_head
#define sensor_ll_remove         _lv_ll_remove
#define sensor_ll_is_empty       _lv_ll_is_empty
#define sensor_ll_get_head       _lv_ll_get_head
#define sensor_get_rtc_time      Hal_Rtc_Gettime

#define G_SENSOR_GPIO_INT1      GPIO20
#define G_SENSOR_GPIO_INT2      GPIO77
#define G_SENSOR_I2C_INDEX      I2C_MASTER_CI2C0

#define AG_SENSOR_GPIO_INT1     GPIO20
#define AG_SENSOR_GPIO_INT2     GPIO77
#define AG_SENSOR_I2C_INDEX     I2C_MASTER_CI2C0

#define HR_SENSOR_GPIO_INT1     GPIO74
#define HR_SENSOR_GPIO_INT2     GPIO74
#define HR_SENSOR_GPIO_ALT      Alt0
#define HR_SENSOR_I2C_INDEX     I2C_MASTER_CI2C3

//#define MSENSOR_GPIO_INT1     /* 地磁传感器没有中断脚 */
#define MSENSOR_I2C_INDEX       I2C_MASTER_CI2C0

//#define PSENSOR_GPIO_INT1
//#define PSENSOR_I2C_INDEX

//#define TEMP_SENSOR_GPIO_INT1
//#define TEMP_SENSOR_I2C_INDEX

//#define ALS_SNESOR_GPIO_INT1
//#define ALS_SENSOR_I2C_INDEX

//#define BARO_SENSOR_GPIO_INT1
//#define BARO_SENSOR_I2C_INDEX

//#define UV_SENSOR_GPIO_INT1
//#define UV_SENSOR_I2C_INDEX

#endif
