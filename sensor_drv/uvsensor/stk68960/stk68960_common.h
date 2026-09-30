#ifndef _STK68960_COMMON_H_
#define _STK68960_COMMON_H_

#include <stdint.h>
#include "sensor.h"

#define STK68960_I2C_ADDR_7BIT          0x47

#define STK68960_REG_STATE              0x00
#define STK68960_REG_ALS_DGAIN1         0x01
#define STK68960_REG_ALS_DGAIN2         0x02
#define STK68960_REG_ALS_DGAIN3         0x03
#define STK68960_REG_IT_ALS_H           0x04
#define STK68960_REG_IT_ALS_L           0x05
#define STK68960_REG_FLAG               0x10
#define STK68960_REG_DATA_ALS1_H        0x13
#define STK68960_REG_DATA_ALS1_L        0x14
#define STK68960_REG_DATA_ALS2_H        0x15
#define STK68960_REG_DATA_ALS2_L        0x16
#define STK68960_REG_DATA_ALS3_H        0x17
#define STK68960_REG_DATA_ALS3_L        0x18
#define STK68960_REG_DATA_ALS4_H        0x19
#define STK68960_REG_DATA_ALS4_L        0x1A
#define STK68960_REG_PID                0x3E
#define STK68960_REG_SOFT_RESET         0x80

#define STK68960_PID_VALUE              0x78

#define STK68960_STATE_EN_ALS           (1U << 1)
#define STK68960_STATE_EN_WAIT          (1U << 2)

#define STK68960_FLAG_ALS_DR            (1U << 7)
#define STK68960_FLAG_ALS_INT           (1U << 5)
#define STK68960_FLAG_ALS_SAT           (1U << 2)

#define STK68960_IT_UNIT_US             24U
#define STK68960_IT_MAX_CODE            0x3FFFU

typedef enum {
    STK68960_GAIN_X1    = 0x00,
    STK68960_GAIN_X2    = 0x01,
    STK68960_GAIN_X4    = 0x02,
    STK68960_GAIN_X8    = 0x03,
    STK68960_GAIN_X16   = 0x04,
    STK68960_GAIN_X32   = 0x05,
    STK68960_GAIN_X64   = 0x06,
    STK68960_GAIN_X128  = 0x07,
    STK68960_GAIN_X256  = 0x08,
    STK68960_GAIN_X512  = 0x09,
    STK68960_GAIN_X1024 = 0x0A,
    STK68960_GAIN_X2048 = 0x0B,
    STK68960_GAIN_X4096 = 0x0C,
} stk68960_gain_t;

typedef enum {
    STK68960_CH_UV     = 0,  /* ALS1 */
    STK68960_CH_CLEAR  = 1,  /* ALS2 */
    STK68960_CH_IR     = 2,  /* ALS3 */
    STK68960_CH_DUMMY  = 3,  /* ALS4 */
} stk68960_channel_t;

typedef struct {
    uint16_t uv;
    uint16_t clear;
    uint16_t ir;
    uint16_t dummy;
} stk68960_raw_data_t;

uint16_t stk68960_it_code_from_us(uint32_t it_us);
uint32_t stk68960_it_us_from_code(uint16_t it_code);
uint32_t stk68960_gain_multiple(stk68960_gain_t gain);

int32_t stk68960_read_reg(uint8_t reg, uint8_t *val);
int32_t stk68960_write_reg(uint8_t reg, uint8_t val);
int32_t stk68960_update_bits(uint8_t reg, uint8_t mask, uint8_t val);

int32_t stk68960_check_chip_id(void);
int32_t stk68960_soft_reset(void);
int32_t stk68960_enable_als(uint8_t enable);
int32_t stk68960_shutdown(void);
int32_t stk68960_config_continuous_mode(void);

int32_t stk68960_set_gain(stk68960_gain_t uv_gain,
                          stk68960_gain_t clear_gain,
                          stk68960_gain_t ir_gain,
                          stk68960_gain_t dummy_gain);

int32_t stk68960_set_gain_all(stk68960_gain_t gain);
int32_t stk68960_set_it(uint32_t it_us);

int32_t stk68960_common_init(uint32_t it_us, stk68960_gain_t gain);

int32_t stk68960_get_flag(uint8_t *flag);
int32_t stk68960_wait_data_ready(uint32_t timeout_ms);
int32_t stk68960_read_all_raw(stk68960_raw_data_t *raw);
int32_t stk68960_read_channel_raw(stk68960_channel_t ch, uint16_t *raw);

#ifdef USE_UV_SENSOR_STK68960_UV
extern SensorDevice stk68960_uv_sensor;
#endif

#endif
