#ifndef __W1160_H_
#define __W1160_H_

#include "sensor.h"

#ifndef BIT
#define BIT(n)                         (1U << (n))
#endif

/* W1160 I2C 7-bit slave address. */
#define W1160_I2C_ADDR                 0x48

/* W1160 register map. */
#define W1160_REG_STATE                0x00
#define W1160_REG_IT_FAST1             0x02
#define W1160_REG_IT_FAST2             0x03
#define W1160_REG_SAMPLE_FAST1         0x05
#define W1160_REG_SAMPLE_FAST2         0x06
#define W1160_REG_SAMPLE_SLOW1         0x07
#define W1160_REG_SAMPLE_SLOW2         0x08
#define W1160_REG_FLAG1                0x10
#define W1160_REG_DATA1_ALS            0x13
#define W1160_REG_DATA2_ALS            0x14
#define W1160_REG_DATA_GC              0x17
#define W1160_REG_POWER_MODE           0x3D
#define W1160_REG_PDT_ID               0x3E
#define W1160_REG_SAMPLE_FLK1          0x4E
#define W1160_REG_SAMPLE_FLK2          0x4F
#define W1160_REG_FSM_RESTART          0x5F
#define W1160_REG_FIFOCTRL1            0x60
#define W1160_REG_FIFO1_WM_LV          0x61
#define W1160_REG_FIFO2_WM_LV          0x62
#define W1160_REG_FIFOCTRL2            0x63
#define W1160_REG_FIFO_FCNT1           0x64
#define W1160_REG_FIFO_FCNT2           0x65
#define W1160_REG_FIFO_OUT             0x66
#define W1160_REG_FIFO_FLAG            0x67
#define W1160_REG_FIFOCTRL3            0x68
#define W1160_REG_FIFOCTRL4            0x69
#define W1160_REG_AGCCTRL1             0x6A
#define W1160_REG_MANUAL_GAIN_CTRL     0x6B
#define W1160_REG_AGCCTRL2             0x6C
#define W1160_REG_THD_SAT_GC           0x6D
#define W1160_REG_IT_SLOW1             0x6E
#define W1160_REG_IT_SLOW2             0x6F
#define W1160_REG_SOFT_RESET           0x80
#define W1160_REG_ALSCTRL              0xA4

/* STATE register bits. */
#define W1160_STATE_EN_ALS             BIT(1)

/* FLAG1 register bits. */
#define W1160_FLAG_ALS_DR              BIT(7)
#define W1160_FLAG_ALS_SAT             BIT(2)

/* POWER_MODE register bits. */
#define W1160_POWER_EN_FLK_REDUCTION   BIT(4)
#define W1160_POWER_ALS_POWER_MODE     BIT(0)  /* 0: slow mode, 1: fast mode */

/* DATA_GC register bits. */
#define W1160_GAIN_LEVEL_SHIFT         4
#define W1160_GAIN_LEVEL_MASK          0xF0

/* AGCCTRL1 register bits. */
#define W1160_EN_ALS_AUTO_GAIN         BIT(7)

/* MANUAL_GAIN_CTRL register bits. */
#define W1160_MANUAL_GAIN_MODE         BIT(0)

/* AGCCTRL2 register bits. */
#define W1160_AGC_12B_MODE             BIT(3)
#define W1160_AGC_SEL_MODE             BIT(2)  /* Datasheet says this bit must be set to 1. */

/* ALSCTRL register bits. */
#define W1160_DATA_FORMAT_SEL          BIT(2)  /* 0: 16-bit data, 1: 4-bit gain + 12-bit data. */
#define W1160_ALS_SAT_EN               BIT(1)

/* Product ID. */
#define W1160_PRODUCT_ID               0xE5

/*
 * Default configuration from datasheet typical 100 lux condition:
 *   GAIN_LEVEL       = LV9
 *   SAMPLE_TIME_SLOW = 0x12BF, about 480 ms
 *   IT_ALS_SLOW      = 0x00A9, about 16.830 ms
 */
#define W1160_DEFAULT_SAMPLE_SLOW    0x03FF  /* 102.4ms */
#define W1160_DEFAULT_IT_SLOW        0x00A9  /* 16.830ms */
#define W1160_ALS_READ_TIMEOUT_MS    200

#define W1160_DEFAULT_GAIN_LEVEL       9
#define W1160_MAX_GAIN_LEVEL           15

#define W1160_READ_TIMEOUT_MS          200
#define W1160_POLL_DELAY_MS            10

typedef struct {
    uint16_t raw;
    uint8_t gain_level;
    uint8_t saturated;
} w1160_als_data_t;

extern SensorDevice w1160_als_sensor;

#endif
