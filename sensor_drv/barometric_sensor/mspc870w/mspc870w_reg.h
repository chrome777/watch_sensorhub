#ifndef __MSPC870W_REG_H__
#define __MSPC870W_REG_H__

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MSPC870W_SOFTWARE_RESET_DELAY_MS 5

#define MSP870W_MAX_FIFO_LEN             32  /* 支持的最大fifo深度 */

#define MSP870W_I2C_SLAVE_ADDR           0x65

/* msp reg info from spec */
#define MSP870W_SDO_ACTIVE_REG           0x00

#define MSP870W_ID_REG                   0x10
#define MSP870W_ID_VALUE                 0x07

#define MSP870W_SOFTWARE_SET_REG         0x50
#define MSP870W_SOFTWARE_SET_MASK        0x20

#define MSP870W_PRESSURE_DATA1_L_REG     0x55    /* bit16-bit23 */

#define MSP870W_PRESSURE_DATA0_H_REG     0x56    /* bit8-bit15 */

#define MSP870W_PRESSURE_DATA0_L_REG     0x57    /* bit0-bit7 */

#define MSP870W_TEMP_DATA0_H_REG         0x58    /* bit15-bit18 */

#define MSP870W_TEMP_DATA0_L_REG         0x59    /* bit0-bit7 */

#define MSP870W_MODE_SEL_REG             0x5A
#define MSP870W_MODE_SEL_MASK            0x30

#define MSP870W_ODR_SET_REG              0x5A
#define MSP870W_ODR_SET_MASK             0x07 /* bit0-bit2 */

#define MSP870W_START_MEASURE_REG        0x5B
#define MSP870W_START_MEASURE_MASK       0x80

#define MSP870W_OSR_P_SET_REG            0x5B
#define MSP870W_OSR_P_SET_MASK           0x38

#define MSP870W_OSR_T_SET_REG            0x5B
#define MSP870W_OSR_T_SET_MASK           0x07

#define MSP870W_FIFO_DATA_SEL_REG        0x5C
#define MSP870W_FIFO_DATA_SEL_MASK       0xC0

#define MSP870W_REG_5D                   0x5D

#define MSP870W_AUTO_REFP_ENABLE_REG     0x5D
#define MSP870W_AUTO_REFP_ENABLE_MASK    0x80

#define MSP870W_AUTO_REFP_RST_REG        0x5D
#define MSP870W_AUTO_REFP_RST_MASK       0x40

#define MSP870W_AUTO_ZERO_ENABLE_REG     0x5D
#define MSP870W_AUTO_ZERO_ENABLE_MASK    0x20

#define MSP870W_AUTO_ZERO_RST_REG        0x5D
#define MSP870W_AUTO_ZERO_RST_MASK       0x10

#define MSP870W_DIFF_EN_REG              0x5D
#define MSP870W_DIFF_EN_MASK             0x08

#define MSP870W_INT_LATCH_EN_REG         0x5D
#define MSP870W_INT_LATCH_MASK           0x04

#define MSP870W_THS_PRESSURE_H_REG       0x5E
#define MSP870W_THS_PRESSURE_L_REG       0x5F

#define MSP870W_REF_PRESSURE_H_REG       0x60
#define MSP870W_REF_PRESSURE_L_REG       0x61

#define MSP870W_FIFO_MODE_REG            0x62
#define MSP870W_FIFO_MODE_MASK           0xC0

#define MSP870W_FIFO_WATERMARK_REG       0x62
#define MSP870W_FIFO_WATERMARK_MASK      0x1F

#define MSP870W_FIFO_DATA_MODE_REG       0x63

#define MSP870W_FIFO_EMPTY_REG           0x63
#define MSP870W_FIFO_EMPTY_MASK          0x80

#define MSP870W_FIFO_NUMBER_REG          0x63
#define MSP870W_FIFO_NUMBER_MASK         0x3F

#define MSP870W_REG_64                   0x64

#define MSP870W_INT_LEVEL_SET_REG        0x64
#define MSP870W_INT_LEVEL_MASK           0x80

#define MSP870W_INT_MODE_SET_REG         0x64
#define MSP870W_INT_MODE_MASK            0x40

#define MSP870W_PL_INT_EN_REG            0x64
#define MSP870W_PL_INT_EN_MASK           0x20

#define MSP870W_PH_INT_EN_REG            0x64
#define MSP870W_PH_INT_EN_MASK           0x10

#define MSP870W_FIFO_FULL_INT_EN_REG     0x64
#define MSP870W_FIFO_FULL_INT_EN_MASK    0x08

#define MSP870W_FIFO_WTM_INT_EN_REG      0x64
#define MSP870W_FIFO_WTM_INT_EN_MASK     0x04

#define MSP870W_TDRDY_INT_EN_REG         0x64
#define MSP870W_TDRDY_INT_EN_MASK        0x02

#define MSP870W_PDRDY_INT_EN_REG         0x64
#define MSP870W_PDRDY_INT_EN_MASK        0x01

#define MSP870W_REG_65                   0x65
#define MSP870W_INT_FLAG_REG             0x65
#define MSP870W_PLORH_INT_FLAG_MASK      0x40
#define MSP870W_PL_INT_FLAG_MASK         0x20
#define MSP870W_PH_INT_FLAG_MASK         0x10
#define MSP870W_FIFO_FULL_INT_FLAG_MASK  0x08
#define MSP870W_FIFO_WTM_INT_FLAG_MASK   0x04
#define MSP870W_TDRDY_INT_FLAG_MASK      0x02
#define MSP870W_PDRDY_INT_FLAG_MASK      0x01

#define MSP870W_FIFO_DATA_REG            0xFF

#define MSP870W_OPT_REG_START           0x14 /* calibration coefficients register 0x14-0x29 */
/* msp reg info from spec  */

typedef enum {
    NEGATIVE_TEMPERATURE,   /* 温度零下 */
    POSITIVE_TEMPERATURE,   /* 温度零上 */
} msp870w_temperature_polarity_t;

typedef struct {
    uint8_t not_used_bit0 : 1;
    uint8_t not_used_bit1 : 1;
    uint8_t lir : 1;
    uint8_t diff_en : 1;
    uint8_t rst_az : 1;
    uint8_t auto_zero : 1;
    uint8_t rst_arp : 1;
    uint8_t auto_refp : 1;
} msp870w_reg_5d_value_t;

typedef enum {
    MSP870W_THREE_WIRE, /* spi 3线 */
    MSP870W_FOUR_WIRE,  /* spi 4线 */
} msp870w_spi_wire_mode_t;

typedef enum {
    MSP870W_SINGLE_TEMPERATURE,                 /* 单次转换温度 */
    MSP870W_SINGLE_PRESSURE,                    /* 单次转换气压 */
    MSP870W_SINGLE_TEMPERATURE_PRESSURE,        /* 单次转换温度和气压 */
    MSP870W_CONTINUOUS_TEMPPREATURE_PRESSURE,   /* 连续转换温度和气压 */
} msp870w_work_mode_t;

typedef enum {
    MSP870W_ODR_1HZ, /* 数据更新频率 */
    MSP870W_ODR_2HZ,
    MSP870W_ODR_4HZ,
    MSP870W_ODR_8HZ,
    MSP870W_ODR_16HZ,
    MSP870W_ODR_32HZ,
    MSP870W_ODR_64HZ,
    MSP870W_ODR_128HZ,
} msp870w_odr_t;

/* 过采样率
 * 参数主要是设置平均采样的数量的，若选择128x则采样128个数据算出平均值得出一个数据。
 * 若选择16384x则采样16384个原始数据算出平均值输出一个数据。
 * 选择的倍乘数越大，采样转换时间越长。
 * from spec 128x 1.5ms 256x 2.5ms 512x 3ms 1024x 4ms，其他的倍乘spec未给出典型值。
 *
 */
typedef enum {
    MSP870W_128x,
    MSP870W_256x,
    MSP870W_512x,
    MSP870W_1024x,
    MSP870W_2048x,
    MSP870W_4096x,
    MSP870W_8192x,
    MSP870W_16384x,
} msp870w_osr_p_t;

typedef msp870w_osr_p_t msp870w_osr_t_t; /* 温度的过采样率参数与压力一致 */

typedef enum {
    MSP870W_TEMPERATURE_PRESSURE,   /* fifo中同时读取温度和压力的数据 */
    MSP870W_ONLY_PRESSURE,          /* fifo只读取压力的数据 */
    MSP870W_ONLY_TEMPERATURE,       /* fifo中只读取温度的数据 */
} msp870w_fifo_data_mode_t;

typedef struct {
    uint8_t press_h;
    uint8_t press_l;
    uint8_t press_xl;
    uint8_t temp_h;
    uint8_t temp_l;
} msp870w_fifo_data_t;

typedef enum {
    MSP870W_BYPASS,
    MSP870W_FIFO,
    MSP870W_STREAM,
    MSP870W_TRIGGER,
} msp870w_fifo_mode_t;

typedef enum {
    MSP870W_LOW_LEVEL_TRIGGER,  /* 低电平触发中断 */
    MSP870W_HIGH_LEVEL_TRIGGER, /* 高电平触发中断 */
} msp870w_int_level_t;

typedef enum {
    MSP870W_OD_MODE,        /* 中断引脚选择开漏模式，只能输出低电平，高电平输出需要外接上拉电阻 */
    MSP870W_PUSH_PULL_MODE, /* 不外接上拉电阻的时候可以输出低电平或者高电平 */
} msp870w_int_pin_mode_t;

typedef struct {
    uint8_t pdrdy_int : 1;      /* 单个压力数据测量完成触发中断 */
    uint8_t tdrdy_int : 1;      /* 单个温度数据测量完成触发中断 */
    uint8_t fifo_wtm_int : 1;   /* fifo buf达到水位值触发中断使能 */
    uint8_t fifo_full_int : 1;  /* fifo buf满触发中断使能 */
    uint8_t ph_int_en : 1;      /* 气压高于阈值时触发中断使能 */
    uint8_t pl_int_en : 1;      /* 气压低于阈值时触发中断使能 */
    uint8_t int_od : 1;
    uint8_t int_lvl : 1;
} mspc870w_reg_64_value_t;

typedef struct {
    uint8_t pdrdy : 1;      /* 单个气压数据中断标志 */
    uint8_t tdrdy : 1;      /* 单个温度数据中断标志 */
    uint8_t fifo_wtm : 1;   /* fifo达到水位值中断标志 */
    uint8_t fifo_full : 1;  /* fifo满中断标志 */
    uint8_t ph : 1;         /* 正向阈值标志 */
    uint8_t pl : 1;         /* 反向阈值标志 */
    uint8_t plor_h : 1;     /* 正向或者反向超过阈值标志 */
} mspc870w_reg_65_value_t;

/* func:获取chip id*/
int mspc870w_read_chip_id(uint8_t *chip_id);

/* func:对芯片进行软复位 */
int mspc870w_software_reset(void);

/* func:设置sensor的工作模式 */
int mspc870w_work_mode_set(msp870w_work_mode_t mode);

/* func:设置sensor的数据更新频率 */
int mspc870w_work_odr_set(msp870w_odr_t odr);

/* func:开始测量
 * param1: mode选择开始测量的模式
 */
int mspc870w_start_measure(msp870w_work_mode_t mode);

/* func:设置sensor压力数据的过采样率*/
int mspc870w_osr_p_set(msp870w_osr_p_t osr_p);

/* func:设置sensor温度数据的过采样率*/
int mspc870w_osr_t_set(msp870w_osr_t_t osr_t);

/* func:选择sensor fifo模式下buf中存放数据的类型，温度或者气压以及两者都有 */
int mspc870w_fifo_data_mode_set(msp870w_fifo_data_mode_t data);

/* func:使能压力的自动参考功能 */
int mspc870w_auto_ref_p_enable(bool enable);

/* func:重置压力的自动参考 */
int mspc870w_auto_ref_p_reset(void);

/* func:使能自动归零功能 */
int mspc870w_auto_zero_enable(bool enable);

/* func:重置自动归零 */
int mspc870w_auto_zero_reset(void);

/* func:开启或关闭阈值比较功能 */
int mspc870w_diff_enable(bool enable);

/* func:使能或关闭中断标志的latch功能 */
int mspc870w_lir_enable(bool enable);

/* func:设置压力的阈值 */
int mspc870w_set_pressure_threshold_value(uint16_t value);

/* func:设置压力的参考阈值 */
int mspc870w_set_pressure_threshold_ref_value(uint16_t value);

/* func:设置fifo的工作模式 */
int mspc870w_set_fifo_mode(msp870w_fifo_mode_t fifo_mode);

/* func:设置fifo的水位值 */
int mspc870w_set_fifo_water_mark(uint8_t value);

/* func:获取fifo  buf中的数据个数 */
int mspc870w_get_fifo_buf_data_number(void);

/* func:配置中断功能 */
int mspc870w_int_func_config(mspc870w_reg_64_value_t value);

/* func:获取中断触发的标志位 */
int mspc870w_get_int_flag(mspc870w_reg_65_value_t *value);

/* func:获取fifo数据 */
int mspc870w_read_fifo_data(uint8_t *data, uint8_t len);

/* func:读取压力数据的原始值 */
int mspc870w_read_pressure_raw_data(uint32_t *data);

/* func:读取温度数据的原始值 */
int mspc870w_read_temperature_raw_data(uint16_t *temp_raw);

/* func:读取温度数据并转换为实际的摄氏温度 */
int mspc870w_read_temperature_data(msp870w_temperature_polarity_t *polarity, float *data);

/* func:读取sensor中的otp数据 */
int mspc870w_read_otp_cfg_data(uint8_t *data, uint8_t len);

/* func:dump sensor相关寄存器值信息用于debug */
void mspc870w_dump_reg(void);

#ifdef __cplusplus
}
#endif

#endif
