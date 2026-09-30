#ifndef __STK71263_H__
#define __STK71263_H__

#include <stdint.h>
#include <stddef.h>
#include "sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

#define STK71263_I2C_ADDR_LOW      0x3A
#define STK71263_I2C_ADDR_HIGH     0x3B

#define STK71263_CHIP_ID_VALUE     0xA4

#define STK71263_FIFO_MAX_BYTES    576
#define STK71263_FIFO_FRAME_PT     6
#define STK71263_FIFO_FRAME_SINGLE 3

/* Registers */
#define STK71263_REG_CHIP_ID        0x00
#define STK71263_REG_ERR_MSG        0x02
#define STK71263_REG_STATUS         0x03
#define STK71263_REG_PRESS_XLSB     0x04
#define STK71263_REG_TEMP_XLSB      0x07
#define STK71263_REG_INT_STATUS     0x11
#define STK71263_REG_FIFO_LEN_0     0x12
#define STK71263_REG_FIFO_LEN_1     0x13
#define STK71263_REG_FIFO_DATA      0x14
#define STK71263_REG_FIFO_WM_0      0x15
#define STK71263_REG_FIFO_WM_1      0x16
#define STK71263_REG_FIFO_CFG_0     0x17
#define STK71263_REG_FIFO_CFG_1     0x18
#define STK71263_REG_INT_CTRL_0     0x19
#define STK71263_REG_IF_CONFIG      0x1A
#define STK71263_REG_PWR_CTRL       0x1B
#define STK71263_REG_OSR            0x1C
#define STK71263_REG_ODR            0x1D
#define STK71263_REG_INT_CTRL_1     0x1E
#define STK71263_REG_FILTER         0x1F
#define STK71263_REG_RESET          0x7E

/* Commands */
#define STK71263_RESET_CMD          0xB6

/* STATUS bits */
#define STK71263_STATUS_DRDY_PRESS  (1u << 5)
#define STK71263_STATUS_DRDY_TEMP   (1u << 6)

/* PWR_CTRL bits */
#define STK71263_PWR_PRESS_EN       (1u << 0)
#define STK71263_PWR_TEMP_EN        (1u << 1)
#define STK71263_PWR_MODE_SHIFT     4

/* FIFO_CONFIG_0 bits */
#define STK71263_FIFO_EN            (1u << 0)
#define STK71263_FIFO_MODE          (1u << 1)
#define STK71263_FIFO_PRESS_EN      (1u << 3)
#define STK71263_FIFO_TEMP_EN       (1u << 4)
#define STK71263_FIFO_DATA_ORDER    (1u << 5)
#define STK71263_MAX_FIFO_LEN       96

/* INT_CTRL_0 bits */
#define STK71263_INT_OD             (1u << 0)
#define STK71263_INT_LV             (1u << 1)
#define STK71263_FWTM_EN            (1u << 2)
#define STK71263_FFULL_EN           (1u << 3)
#define STK71263_DRDY_EN            (1u << 4)
#define STK71263_PRESS_H_EN         (1u << 5)
#define STK71263_PRESS_L_EN         (1u << 6)
#define STK71263_INT_TYPE           (1u << 7)

/* INT_STATUS bits */
#define STK71263_INT_STATUS_FWM     (1u << 0)
#define STK71263_INT_STATUS_FFULL   (1u << 1)
#define STK71263_INT_STATUS_DRDY    (1u << 4)

/**
 * @brief Force mode measurement timeout (ms)
 *
 * This timeout is used in:
 *  - stk71263_read_force()
 *
 * Recommended value:
 *  - 100ms for stable measurement
 */
#define STK71263_FORCE_TIMEOUT_MS    (100U)

typedef enum {
    STK71263_MODE_SLEEP  = 0,
    STK71263_MODE_FORCE  = 1,
    STK71263_MODE_NORMAL = 3,
} stk71263_mode_t;

typedef enum {
    STK71263_FIFO_BYPASS = 0,
    STK71263_FIFO_STREAM = 1,
    STK71263_FIFO_FIFO   = 2,
} stk71263_fifo_mode_t;

typedef enum {
    STK71263_OSR_X1  = 0,
    STK71263_OSR_X2  = 1,
    STK71263_OSR_X4  = 2,
    STK71263_OSR_X8  = 3,
    STK71263_OSR_X16 = 4,
    STK71263_OSR_X32 = 5,
    STK71263_OSR_X64 = 6,
} stk71263_osr_t;

typedef enum {
    STK71263_ODR_250HZ   = 0x00,
    STK71263_ODR_200HZ   = 0x02,
    STK71263_ODR_100HZ   = 0x08,
    STK71263_ODR_50HZ    = 0x0D,
    STK71263_ODR_25HZ    = 0x10,
    STK71263_ODR_10HZ    = 0x14,
    STK71263_ODR_5HZ     = 0x17,
    STK71263_ODR_1HZ     = 0x1C,
    STK71263_ODR_0_5HZ   = 0x1D,
    STK71263_ODR_0_25HZ  = 0x1E,
    STK71263_ODR_0_125HZ = 0x1F,
} stk71263_odr_t;

typedef struct {
    uint32_t pressure_pa;
    int32_t temperature_c;
} stk71263_data_t;

extern SensorDevice stk71263_sensor;

#ifdef __cplusplus
}
#endif

#endif

