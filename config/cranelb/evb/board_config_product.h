#ifndef BOARD_CONIFIG_PRODUCT_H
#define BOARD_CONIFIG_PRODUCT_H

#include <stdint.h>
#include "sasos/pin_id.h"

#ifdef __cplusplus
extern "C" {
#endif

/* watchone与watchtwo的gpio区别在这里定义 */
#define HR_SENSOR_GPIO_INT1     SASOS_AON_GPIO_05          /*GPIO_05 AON */
#define HR_SENSOR_GPIO_INT2     SASOS_AON_GPIO_05          /*GPIO_05*/
#define HR_SENSOR_GPIO_ALT      Alt0
#ifndef HR_SENSOR_I2C_INDEX
#define HR_SENSOR_I2C_INDEX     SYS_I2C2    /*I2C2*/
#endif

#define AG_SENSOR_GPIO_INT1     SASOS_AON_GPIO_06          /*GPIO_06 AON */
#define AG_SENSOR_GPIO_INT2     SASOS_AON_GPIO_07          /*GPIO_07*/
#ifndef AG_SENSOR_I2C_INDEX
#define AG_SENSOR_I2C_INDEX     SYS_I2C3    /*I2C3*/
#endif

#define G_SENSOR_GPIO_INT1      SASOS_AON_GPIO_06          /*GPIO_06 AON */
#define G_SENSOR_GPIO_INT2      SASOS_AON_GPIO_07          /*GPIO_07*/
#ifndef G_SENSOR_I2C_INDEX
#define G_SENSOR_I2C_INDEX      SYS_I2C3    /*I2C3*/
#endif
//#define TEMP_SENSOR_GPIO_INT1 /* 温度传感器没有中断脚 */
#ifndef TEMP_SENSOR_I2C_INDEX
#define TEMP_SENSOR_I2C_INDEX   SYS_I2C1 /*I2C1*/
#endif

/*
 * sensor_board_private.h 定义了asr evb的pin和i2c。
 *
 * SYS_I2C0 defined in sensor_board_private.h, 是枚举类型.
 * board_config_product.h： #define ALS_SENSOR_I2C_INDEX    SYS_I2C1
 * 一个define的宏等于一个enum的值，在编译阶段是验证不了, 只有运行阶段才会被替换。
 * 临时可以再sensor_board_private.h的enum后面，补上 #define SYS_I2C1 1 ，临时代替enum定义，才可以编译阶段临时测试代码通路是否正确，验证过，就删除。
 */
/*=============================================================================
                                       global resolution configuration
   =============================================================================*/

/* craneLB no evb yet, TBD */
#if 0 /* sensor.c sensor_adjust_axis_direction set default value for asr evb */
#define GSENSOR_ADJUST_AXIS_BY_CUSTOM_DEFINED
#ifdef GSENSOR_ADJUST_AXIS_BY_CUSTOM_DEFINED
inline void gsensor_adjust_axis(uint16_t x_src, uint16_t y_src, uint16_t z_src,
                                int16_t *x_dst, int16_t *y_dst, int16_t *z_dst)
{
    *x_dst = -y_src;
    *y_dst = -x_src;
    *z_dst = z_src;
}
#endif
#endif

#define MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_0       0

#define MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_90      3

#define MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_180     2

#define MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_270     1

#ifdef __cplusplus
}
#endif

#endif
