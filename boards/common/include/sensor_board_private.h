#ifndef __SENSOR_BOARD_PRIVATE_H__
#define __SENSOR_BOARD_PRIVATE_H__

/* sensor_board_private.h定义watchone与watchtwo的gpio,
 * 若watchone与watchtwo的gpio配置相同，则定义在sensor_board_private.h中。
 * 若watchone与watchtwo的gpio配置不同，则分别定义在项目对应的board_config_product.h中。
*/

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <stdint.h>
#include <ctype.h>
#include <math.h>
#include "board_config.h"
#include "sensorhub_private.h"
#include "sasos/ztimer.h"
#include "sasos/mutex.h"
#include "sasos/user_flags.h"
#include "sasos/cache.h"
#include "sasos/pin_id.h"
#include "pin_drv.h"

typedef uint8_t i2c_t;
typedef lv_ll_t sensor_ll_t;
typedef sasos_mutex_t sensor_mutex_t;
typedef sasos_ztimer_t sensor_timer_t;
typedef struct tm sensor_rtc_time;
typedef void *sensor_timer_cb_para_t;
typedef user_flags_id_t sensor_user_event_id_t;
typedef uint32_t tick_t;

typedef enum I2C_TYPE {
    SYS_I2C0,
    SYS_I2C1,
    SYS_I2C2,
    SYS_I2C3,
    SYS_I2C_MAX,
}I2C_UNIT;

typedef enum {
    SensorEdgeNone,
    SensorEdgeRise,
    SensorEdgeFall,
    SensorEdgeBoth,
    SensorEdgeDefault
} SensorEdgeMode;

#define SENSOR_INVALID_EVENT_ID              NULL
#define SENSOR_USER_FLAG_AND                 USER_FLAG_OP_WAIT_ALL | USER_FLAG_OP_NO_CLEAR
#define SENSOR_USER_FLAG_AND_CLEAR           USER_FLAG_OP_WAIT_ALL
#define SENSOR_USER_FLAG_OR                  USER_FLAG_OP_WAIT_ANY | USER_FLAG_OP_NO_CLEAR
#define SENSOR_USER_FLAG_OR_CLEAR            USER_FLAG_OP_WAIT_ANY
#define SENSOR_USER_FLAG_WAIT_FOREVER        USER_FLAG_WAIT_FOREVER

#define SENSOR_INVALID_MUTEX_ID   { 0 }
#define IOT_ERR_SUCCESS           IOT_ERR_S_SUCCESS
#define SENSOR_ASSERT             assert
#define sensor_ll_mem_free        free
#define SENSOR_LL_READ            _LV_LL_READ
#define sensor_ll_init           _lv_ll_init
#define sensor_ll_ins_head       _lv_ll_ins_head
#define sensor_ll_remove         _lv_ll_remove
#define sensor_ll_is_empty       _lv_ll_is_empty
#define sensor_ll_get_head       _lv_ll_get_head
#define sensor_get_rtc_time      sasos_rtc_get_time

/*
 * 默认都是400KHz i2c的工作模式。只有i2c出错的时候调试才临时可以换成100KHz测试
 * QSPI func CLK小于shub core freq时i2c speed set 400KHZ通信正常。
 * 可以在board_config_product.h中定义下面的宏控设置i2c的通信速率。
 * #define SYS_I2C0_SPEED          I2C_SPEED_NORMAL //100KHZ
 * #define SYS_I2C1_SPEED          I2C_SPEED_NORMAL //100KHZ
 * #define SYS_I2C2_SPEED          I2C_SPEED_NORMAL //100KHZ
 * #define SYS_I2C3_SPEED          I2C_SPEED_NORMAL //100KHZ
 * 如果不在board_config_product.h中定义下面的宏控，i2c的默认通信速率为400KHZ.
 */

//#define MSENSOR_GPIO_INT1     /* 地磁传感器没有中断脚 */
#define MSENSOR_I2C_INDEX       SYS_I2C1    /*I2C1*/

#define PSENSOR_GPIO_INT1       SASOS_AON_GPIO_01          /*GPIO_01 AON */
#ifndef PSENSOR_I2C_INDEX
#define PSENSOR_I2C_INDEX       SYS_I2C1    /*I2C1*/
#endif

#define _3IN1_SENSOR_GPIO_INT1   SASOS_AON_GPIO_01         /*GPIO_01 AON */
#ifndef _3IN1_SENSOR_I2C_INDEX
#define _3IN1_SENSOR_I2C_INDEX   SYS_I2C0   /*I2C0*/
#endif

#define ALS_SNESOR_GPIO_INT1    SASOS_AON_GPIO_01          /*GPIO_01 AON */
//asr3660 evb is different with custom, refer to board_config_product.h
#ifndef ALS_SENSOR_I2C_INDEX
#define ALS_SENSOR_I2C_INDEX    SYS_I2C0/*I2C0*/
#endif

#define BARO_SENSOR_GPIO_INT1   SASOS_AON_GPIO_10          /*GPIO_10 AON */
#ifndef BARO_SENSOR_I2C_INDEX
#define BARO_SENSOR_I2C_INDEX   SYS_I2C1    /*I2C1*/
#endif

#define UV_SENSOR_GPIO_INT1     SASOS_AON_GPIO_08          /*GPIO_08 AON */

#ifndef UV_SENSOR_I2C_INDEX
#define UV_SENSOR_I2C_INDEX     SYS_I2C1/*I2C1*/
#endif

#ifndef VAD_SENSOR_GPIO_INT
#define VAD_SENSOR_GPIO_INT     SASOS_AON_GPIO_15           /*GPIO_15 AON */
#endif

#ifndef VAD_SENSOR_I2C_INDEX
#define VAD_SENSOR_I2C_INDEX    SYS_I2C0
#endif

/* sensor_als_api.c */
/* evb板子的光感原始值对应的亮度等级 */
//#define LIGHT_LEVEL0    (unsigned short)(6400)
#ifndef LIGHT_LEVEL1
#define LIGHT_LEVEL1    (unsigned short)(12800)
#endif
#ifndef LIGHT_LEVEL2
#define LIGHT_LEVEL2    (unsigned short)(25600)
#endif
#ifndef LIGHT_LEVEL3
#define LIGHT_LEVEL3    (unsigned short)(38400)
#endif
#ifndef LIGHT_LEVEL4
#define LIGHT_LEVEL4    (unsigned short)(51200)
#endif
#ifndef LIGHT_LEVEL5
#define LIGHT_LEVEL5    (unsigned short)(65535)
#endif

#endif
