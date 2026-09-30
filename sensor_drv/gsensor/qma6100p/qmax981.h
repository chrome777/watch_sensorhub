#ifndef __QMAX981_H__
#define __QMAX981_H__

#include <stdint.h>
#include <string.h>
#include "sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

/******************************************************
    Motion sensor controller register macro define
 *******************************************************/
/*#define QMAX981_HAND_LIGHT */
#define QMAX981_STEPCOUNTER
/*#define QMA7981_HAND_UP_DOWN */
/*#define QMA7981_ANY_MOTION */
/*#define QMA7981_SIGNIFICANT_MOTION */
/*#define QMA7981_NO_MOTION */
/*#define QMA7981_HAND_UP_DOWN */
/*#define QMA7981_INT_LATCH */

#if defined(QMAX981_STEPCOUNTER)
/*#define QMAX981_STEP_COUNTER_USE_INT		// for qma6981 */
#define QMAX981_CHECK_ABNORMAL_DATA
#endif

/***********QST TEAM***************************************/
#define QMAX981_MAX_FIFO_LEN            64
#define QMAX981_SLAVE_ADDR              0x12 //0x13
#define M_G                             9.80665f

#define GRAVITY_1G                      9807

#define QMAX981_RANGE_2G                (1 << 0)
#define QMAX981_RANGE_4G                (1 << 1)
#define QMAX981_RANGE_8G                (1 << 2)
#define QMAX981_RANGE_16G               (1 << 3)
#define QMAX981_RANGE_32G               0x0f

#if defined(QMAX981_STEPCOUNTER)
#define QMAX981_OFFSET_X                0x60
#define QMAX981_OFFSET_Y                0x60
#define QMAX981_OFFSET_Z                0x60
#else
#define QMAX981_OFFSET_X                0x00
#define QMAX981_OFFSET_Y                0x00
#define QMAX981_OFFSET_Z                0x00
#endif

#define QMAX981_CHIP_ID                 0x00
#define QMAX981_CHIP_ID_MASK            0xF0
#define QMAX981_CHIP_ID_VALUE           0x90

#define QMAX981_XOUTL                   0x01    /* 4-bit output value X */
#define QMAX981_XOUTH                   0x02    /* 6-bit output value X */
#define QMAX981_YOUTL                   0x03
#define QMAX981_YOUTH                   0x04
#define QMAX981_ZOUTL                   0x05
#define QMAX981_ZOUTH                   0x06
#define QMAX981_STEP_CNT_L              0x07
#define QMAX981_STEP_CNT_M              0x08
#define QMAX981_STEP_CNT_H              0x09
#define QMAX981_STEP_REGISTER0          0x12
#define QMAX981_STEP_REGISTER1          0x13
#define QMAX981_STEP_REGISTER2          0x14
#define QMAX981_STEP_REGISTER3          0x15
#define QMAX981_STEP_SIG_THS            0x1D
#define QMAX981_STEP_CFG1               0x1E
#define QMAX981_STEP_CFG2               0x1F

#define QMAX981_RANGE                   0x0f
#define QMAX981_ODR                     0x10
#define QMAX981_MODE                    0x11

#define QMAX981_INT_EN_0                0x16
#define QMAX981_INT_EN_1                0x17
#define QMAX981_INT_MAP0                0x19    /* INT MAP */
#define QMAX981_INT_MAP1                0x1A
#define QMAX981_INT_STAT                0x0a    /*interrupt statues */
#define QMAX981_INT_PIN_CONFIG          0x20
#define QMAX981_INT_CONFIG              0x21
#define QMAX981_INT_STATUS0             0x09
#define QMAX981_INT_STATUS1             0x0A
#define QMAX981_INT_STATUS2             0x0B

#define QMAX981_OTP_DONE_MASK           0x05
#define QMAX981_INIT_RETRY_MAX          100
#define QMAX981_INIT_RETRY_DELAY_MS     5

#define QMAX981_MODE_ACTIVE             0x80
#define QMAX981_MODE_MCLK_51K           0x84

#define QMAX981_ODR_MASK                0x1F
#define QMAX981_ODR_KEEP_MASK           0xE0

#define QMAX981_CALIBRATION_COUNT       50

#define QMAX981_FIFO_WTMK               0x31    /* FIFO water mark level */
#define QMAX981_FIFO_CONFIG             0x3e    /* fifo configure */
#define QMAX981_FIFO_DATA               0x3f    /*fifo data out */
#define QMAX981_FIFO_STATE              0x0e
#define QMAX981_FRAME_SIZE              6
#define QMAX981_FIFO_MODE_BYPASS        0x00
#define QMAX981_FIFO_MODE_FIFO          0x40
#define QMAX981_FIFO_MODE_STREAM        0x80
#define QMAX981_FIFO_CH_XYZ             0x07
#define QMAX981_FIFO_STREAM_XYZ         (QMAX981_FIFO_MODE_STREAM | QMAX981_FIFO_CH_XYZ)

#define QMAX981_FIFO_INT_MASK           0x60  /* bit6: FIFO watermark, bit5: FIFO full */
#define QMAX981_FIFO_INT_KEEP           0x9F  /* clear bit6/bit5, keep other bits */

#define QMAX981_SELFTEST_REGISTER       0x32

#define QMAX981_INT_STEP_FLAG_POS       0x6
#define QMAX981_INT_STEP_FLAG_MASK      1 << 0x6

#define QMAX981_INT_STEP_INT_POS        0x3
#define QMAX981_INT_STEP_INT_MASK       1 << 0x3

#define QMAX981_INT_FIFO_WATERMARK_POS   0x6
#define QMAX981_INT_FIFO_WATERMARK_MASK  1 << 0x6

#define QMAX981_INT_FIFO_FULL_POS       0x5
#define QMAX981_INT_FIFO_FULL_MASK      1 << 0x5

#define QMAX981_SELFTEST_REG            0x32
#define QMAX981_SELFTEST_BIT            0x80
#define QMAX981_SELFTEST_SIGN           0x04

#define QMAX981_SELFTEST_DELAY_MS       50
#define QMAX981_SELFTEST_SAMPLE_COUNT   5

#define QMAX981_FIFO_FRAME_SIZE         6
#define QMAX981_FIFO_BURST_BUF_SIZE     (QMAX981_MAX_FIFO_LEN * QMAX981_FIFO_FRAME_SIZE)

/*
 * datasheet 没给 self-test pass/fail 的最小差值规格。
 * 这里先用 50mg 作为阈值。
 */
#define QMAX981_SELFTEST_MIN_DIFF_MG    50

/** @brief Interrupt definition
 */
typedef struct {
    uint8_t FIFO_THS;
    uint8_t FIFO_FULL;
    uint8_t STEP_FLAG;
    uint8_t STEP_DET;
} Qmax981_Interrupt_Status;

typedef enum {
    QMAX981_STEP_LPF_0          = (0x00 << 6),
    QMAX981_STEP_LPF_2          = (0x01 << 6),
    QMAX981_STEP_LPF_4          = (0x02 << 6),
    QMAX981_STEP_LPF_8          = (0x03 << 6),
    QMAX981_STEP_LPF_RESERVED   = 0xff
} Qmax981_Step_Lpf;

typedef enum {
    QMAX981_STEP_AXIS_ALL       = 0x00,
    QMAX981_STEP_AXIS_YZ        = 0x01,
    QMAX981_STEP_AXIS_XZ        = 0x02,
    QMAX981_STEP_AXIS_XY        = 0x03,
    QMAX981_STEP_AXIS_RESERVED  = 0xff
} Qmax981_Step_Axis;

typedef enum {
    QMAX981_STEP_START_0        = 0x00,
    QMAX981_STEP_START_4        = 0x20,
    QMAX981_STEP_START_8        = 0x40,
    QMAX981_STEP_START_12       = 0x60,
    QMAX981_STEP_START_16       = 0x80,
    QMAX981_STEP_START_24       = 0xa0,
    QMAX981_STEP_START_32       = 0xc0,
    QMAX981_STEP_START_40       = 0xe0,
    QMAX981_STEP_START_RESERVED = 0xff
} Qmax981_Step_Start_Cnt;

typedef enum {
    QMAX981_TYPE_UNKNOW,
    QMAX981_TYPE_6981,
    QMAX981_TYPE_7981,
    QMAX981_TYPE_6100,
    QMAX981_TYPE_MAX
}qmaX981_chip_type;

enum {
    QMAX981_AXIS_X      = 0,
    QMAX981_AXIS_Y      = 1,
    QMAX981_AXIS_Z      = 2,
    QMAX981_AXES_NUM    = 3
};

struct qmaX981_data {
    uint8_t chip_id;
    qmaX981_chip_type chip_type;
    uint8_t layout;
    uint16_t lsb_1g;
    uint32_t step;
#if defined(QMAX981_USE_INT1)
    uint8_t int1_no;
    uint8_t int1_level;
#endif
};

/* func: Write one byte to QMAX981 register through I2C */
int32_t Gsensor_I2C_ByteWrite(uint8_t WriteAddr, uint8_t pBuffer);

/* func: Read bytes from QMAX981 register through I2C */
int32_t Gsensor_I2C_BufferRead(uint8_t ReadAddr, uint8_t *pBuffer, uint16_t NumByteToRead);

uint8_t get_qmax981_has_inited(void);
void set_qmax981_has_inited(uint8_t flag);

/* func: get qmax981的硬件支持信息的结构体指针地址 */
gsensor_support_hardware_info_t *get_qmax981_hardware_info(void);

/* func: 根据设定的采样范围转换qmax981采样范围的寄存器数值 */
uint8_t get_qmax981_accel_sample_range(SensorDevice *dev);

/* 不同的c文件使用extern引用同一个硬件信息结构体节省空间，
 * 当编译静态库的时候需要注意结构体实体是否存在。
*/
extern SensorDevice qmax981_gsensor;
extern SensorDevice qmax981_step_sensor;
extern const SensorHardWareInfo qmax981_hw_info;

#ifdef __cplusplus
}
#endif
#endif
