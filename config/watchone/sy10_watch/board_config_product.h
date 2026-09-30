#ifndef BOARD_CONIFIG_PRODUCT_H
#define BOARD_CONIFIG_PRODUCT_H

#include <stdint.h>
#include "sasos/pin_id.h"

/*
 * sensor_board_private.h 定义了asr evb的pin和i2c。
 *
 * SYS_I2C0 defined in sensor_board_private.h, 是枚举类型.
 * board_config_product.h： #define ALS_SENSOR_I2C_INDEX    SYS_I2C1
 * 一个define的宏等于一个enum的值，在编译阶段是验证不了, 只有运行阶段才会被替换。
 * 临时可以再sensor_board_private.h的enum后面，补上 #define SYS_I2C1 1 ，临时代替enum定义，才可以编译阶段临时测试代码通路是否正确，验证过，就删除。
 */
#ifdef __cplusplus
extern "C" {
#endif

/* watchone与watchtwo的gpio区别在这里定义 */
#define HR_SENSOR_GPIO_INT1     SASOS_AON_GPIO_22        /*GPIO_22 AON */
#define HR_SENSOR_GPIO_INT2     SASOS_AON_GPIO_22        /*GPIO_22*/
#define HR_SENSOR_GPIO_ALT      Alt1
#define HR_SENSOR_GPIO_EN       SASOS_AON_GPIO_05        /*GPIO_05*/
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
#define TEMP_SENSOR_I2C_INDEX   SYS_I2C2 /*I2C2*/
#endif

/*=============================================================================
                                       global resolution configuration
   =============================================================================*/

/* epic的board原理图: shub的芯片没有连接下面sensor的中断引脚。不能配置成
   //sasos_gpio_init(BARO_SENSOR_GPIO_INT1, GPIO_IN_PU);
   als的int引脚
   Uv的int引脚
   _3IN1的int引脚

   比如als的int引脚在ASR的evb上接的gpio，我们的代码没有区分。配置这个shub的gpio为输入。
   查epi的原理图。shub的这个gpio接的是lcd 的reset，
   那么lcd reset的pin的变化就会变成shub的中断输入了。
   其实软件上没有当中断用。正常是中断的pin，可能软件会清空的。
   所以shub看到gpio中断不停来的问题。一般是gpio 的pin配置错误了。查原理图。

   dump信息：
   7_1_MCU_SYS_WDT_IRQn, Shub PC: 0x90028b8e, mtval:0
   Mcause:0x80000027, cur_instr:0x7110, watchdog_mcu_sys_irq_handler, 37

   User_IRQn_Type
   AON_GPIO_IRQn, 0x80000027表示这个中断一直来，
   shub芯片一直忙中断了，无法喂狗。
   原因就是epi的ALS，把lcd_reset的输出脚配置成了中断 gpioin

   中断不停来的bug，case
   1. 曾经一个sensor的中断gpio写错了，lcd还是touch的gpio给配置到shub里来了
      shub和mcu共享的gpio的配置。mcu管的外设不希望shub去配置。错误配置了
   2. als这次的问题
   3. 气压计两个供处理不太一样。气压计默认上电就工作。来中断。中断没有初始化配置好。会有问题。
      其他sensor大多数是上电不来中断的。每个sensor查手册要注意
 */
#define ALS_SENSOR_INT_UNCONNECT_ON_SHUB_CHIP
#define UV_SENSOR_INT_UNCONNECT_ON_SHUB_CHIP
#define _3IN1_SENSOR_UNCONNECT_ON_SHUB_CHIP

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

#define MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_0       1

#define MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_90      2

#define MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_180     3

#define MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_270     4

#ifdef __cplusplus
}
#endif

#endif
