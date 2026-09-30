#ifndef DA21X_HAL_GSENSOR_H
#define DA21X_HAL_GSENSOR_H

#include <stdint.h>
#include <string.h>
#include "sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

/*========================================================================================================
                                        D E F I N E
   ========================================================================================================*/
#ifdef _MOTION_SENSOR_CUSTOM_C_
#define _MOTION_SENSOR_CUSTOM_DEC_
#else
#define _MOTION_SENSOR_CUSTOM_DEC_ extern
#endif

#define DA217S_MAX_FIFO_LEN    32
#define SINGLE_TAP 1
#define DOUBLE_TAP 2

#define YZQ_ABS(X) ((X) < 0 ? (-1 * (X)) : (X))
#define DA217_SLAVE_ADDR        0x26
#define DA217_CHIP_ID           0x01

/*========================== Gsensor Da217/Da267 ==========================*/
#define MIR3DA_OFFSET_MAX                   200
#define MIR3DA_OFFSET_CUS                   130
#define MIR3DA_OFFSET_SEN                   1024
#define TEMP_CALIBRATE_STATIC_THRESHOLD     120
#define TEMP_CALIBRATE_STATIC_COUNT         12

#define mir3da_abs(x)          (((x) > 0) ? (x) : (-(x)))

/**************************** Da217/Da267 End *****************************/

/*******************************************************************************
   Macro definitions - Register define for Gsensor da215s
 ********************************************************************************/
#define DA215S_REG_CHIP_ID                 0x01
#define DA215S_REG_OUT_X_L                 0x02
#define DA215S_REG_OUT_X_H                 0x03
#define DA215S_REG_OUT_Y_L                 0x04
#define DA215S_REG_OUT_Y_H                 0x05
#define DA215S_REG_OUT_Z_L                 0x06
#define DA215S_REG_OUT_Z_H                 0x07
#define DA215S_REG_FIFO_STATUS             0x08
#define DA215S_REG_MOTION_FLAG             0x09
#define DA215S_REG_NEWDATA                 0x0A
#define DA215S_REG_STEPS_MSB               0x0D
#define DA215S_REG_STEPS_LSB               0x0E
#define DA215S_REG_G_RANGE                 0x0f
#define DA215S_REG_ODR_AXIS_DISABLE        0x10
#define DA215S_REG_POWERMODE_BW            0x11
#define DA215S_REG_SWAP_POLARITY           0x12
#define DA215S_REG_FIFO_CTRL               0x14
#define DA215S_REG_INT_SETTINGS0           0x15
#define DA215S_REG_INT_SETTINGS1           0x16
#define DA215S_REG_INT_SETTINGS2           0x17
#define DA215S_REG_INT_MAPPING1            0x19
#define DA215S_REG_INT_MAPPING2            0x1a
#define DA215S_REG_INT_MAPPING3            0x1b
#define DA215S_REG_INT_PIN_CONFIG          0x20
#define DA215S_REG_INT_LATCH               0x21
#define DA215S_REG_ACTIVE_DURATION         0x27
#define DA215S_REG_ACTIVE_THRESHOLD        0x28
#define DA215S_REG_TAP_DURATION            0x2A
#define DA215S_REG_TAP_THRESHOLD           0x2B
#define DA215S_REG_STEP_CONGIF1            0x2f
#define DA215S_REG_STEP_CONGIF2            0x30
#define DA215S_REG_STEP_CONGIF3            0x31
#define DA215S_REG_STEP_CONGIF4            0x32
#define DA215S_REG_STEP_FILTER             0x33

/*acc resolution definition */
#define DA215S_14BITS                      (0x00 << 2)
#define DA215S_12BITS                      (0x01 << 2)
#define DA215S_10BITS                      (0x02 << 2)
#define DA215S_8BITS                       (0x03 << 2)

/*acc full scale definition */
#define DA215S_ACC_G_2G                    0x00
#define DA215S_ACC_G_4G                    0x01
#define DA215S_ACC_G_8G                    0x02
#define DA215S_ACC_G_16G                   0x03

/*acc ODR definition */
#define DA215S_ACC_1HZ                     0x00
#define DA215S_ACC_1_95HZ                  0x01
#define DA215S_ACC_3_9HZ                   0x02
#define DA215S_ACC_7_81HZ                  0x03
#define DA215S_ACC_15_63HZ                 0x04
#define DA215S_ACC_31_25HZ                 0x05
#define DA215S_ACC_62_5HZ                  0x06
#define DA215S_ACC_125HZ                   0x07
#define DA215S_ACC_250HZ                   0x08
#define DA215S_ACC_500HZ                   0x09
#define DA215S_ACC_1000HZ                  0x0C

/*FIFO CTRL definition */
#define BYPASS_MODE        (0 << 6)
#define FIFO_MODE          (1 << 6)
#define STREAM_MODE        (2 << 6)
/* #define BYPASS_MODE		  (3 << 6) */

/*MODE BW definition */
#define NORMAL_MODE   (0 << 7)
#define SUSPEND_MODE  (1 << 7)
#define BW_0_5        (0 << 1)
#define BW_0_25       (1 << 1)
#define BW_0_1        (2 << 1)
#define AUTOSLEEP_EN  (1)

/*******************************************************************************
   Macro definitions - Register define for Gsensor asic
 ********************************************************************************/
#define NSA_REG_SPI_I2C                 0x00
#define NSA_REG_WHO_AM_I                0x01
#define NSA_REG_ACC_X_LSB               0x02
#define NSA_REG_ACC_X_MSB               0x03
#define NSA_REG_ACC_Y_LSB               0x04
#define NSA_REG_ACC_Y_MSB               0x05
#define NSA_REG_ACC_Z_LSB               0x06
#define NSA_REG_ACC_Z_MSB               0x07
#define NSA_REG_FIFO_STATUS             0x08
#define NSA_REG_MOTION_FLAG             0x09
#define NSA_REG_STEPS_MSB               0x0D
#define NSA_REG_STEPS_LSB               0x0E
#define NSA_REG_G_RANGE                 0x0f
#define NSA_REG_ODR_AXIS_DISABLE        0x10
#define NSA_REG_POWERMODE_BW            0x11
#define NSA_REG_SWAP_POLARITY           0x12
#define NSA_REG_FIFO_CTRL               0x14
#define NSA_REG_INTERRUPT_SETTINGS0     0x15
#define NSA_REG_INTERRUPT_SETTINGS1     0x16
#define NSA_REG_INTERRUPT_SETTINGS2     0x17
#define NSA_REG_INTERRUPT_MAPPING1      0x19
#define NSA_REG_INTERRUPT_MAPPING2      0x1a
#define NSA_REG_INTERRUPT_MAPPING3      0x1b
#define NSA_REG_INT_PIN_CONFIG          0x20
#define NSA_REG_INT_LATCH               0x21
#define NSA_REG_FREEFALL_DURATION       0x22
#define NSA_REG_FREEFALL_THRESHOLD      0x23
#define NSA_REG_FREEFALL_HYST           0x24
#define NSA_REG_ACTIVE_DURATION         0x27
#define NSA_REG_ACTIVE_THRESHOLD        0x28
#define NSA_REG_TAP_DURATION            0x2A
#define NSA_REG_TAP_THRESHOLD           0x2B
#define NSA_REG_RESET_STEP              0x2E
#define NSA_REG_STEP_CONGIF1            0x2F
#define NSA_REG_STEP_CONGIF2            0x30
#define NSA_REG_STEP_CONGIF3            0x31
#define NSA_REG_STEP_CONGIF4            0x32
#define NSA_REG_STEP_FILTER             0x33
#define NSA_REG_SM_THRESHOL             0x34
#define NSA_REG_CUSTOM_OFFSET_X         0x38
#define NSA_REG_CUSTOM_OFFSET_Y         0x39
#define NSA_REG_CUSTOM_OFFSET_Z         0x3a
#define NSA_REG_ENGINEERING_MODE        0x7f
#define NSA_REG_SENSITIVITY_TRIM_X      0x80
#define NSA_REG_SENSITIVITY_TRIM_Y      0x81
#define NSA_REG_SENSITIVITY_TRIM_Z      0x82
#define NSA_REG_COARSE_OFFSET_TRIM_X    0x83
#define NSA_REG_COARSE_OFFSET_TRIM_Y    0x84
#define NSA_REG_COARSE_OFFSET_TRIM_Z    0x85
#define NSA_REG_FINE_OFFSET_TRIM_X      0x86
#define NSA_REG_FINE_OFFSET_TRIM_Y      0x87
#define NSA_REG_FINE_OFFSET_TRIM_Z      0x88
#define NSA_REG_SENS_COMP               0x8c
#define NSA_REG_MEMS_OPTION             0x8f
#define NSA_REG_CHIP_INFO               0xc0
/*========================================================================================================
                                        T Y P E D E F
   ========================================================================================================*/
typedef struct {
    uint16_t X;
    uint16_t Y;
    uint16_t Z;
} SPARAMETERS;

typedef struct {
    short x,    /**< holds x-axis acceleration data sign extended. Range -512 to 511. */
          y,    /**< holds y-axis acceleration data sign extended. Range -512 to 511. */
          z;    /**< holds z-axis acceleration data sign extended. Range -512 to 511. */
} gsensor_dat_t;

typedef struct {
    void (*gsensor_init_fun)(void);
    void (*pwr_up_fun)(void);
    void (*pwr_down_fun)(void);
    void (*read_xyz_fun)(gsensor_dat_t *acc);
    void (*pedometer_start_fun)(void);
    void (*pedometer_stop_fun)(void);
    unsigned int (*pedometer_get_fun)(void);
    void (*eint_clear_fun)(void);
    void (*pp_onoff_fun)(unsigned char on);
} gsensor_fun_t;

typedef enum {
    SENSOR_NONE     = 0,
    SENSOR_QMA9851  = 1,
    SENSOR_DA217,
    SENSOR_DA267,
    SENSOR_SC7A22,
    SENSOR_QMA6100P,
    SENSOR_MAX
} Gsensor_Type;

/* Interrupt enum state for INT1, INT2, and IBI */
#define STEP_INT_EN        (1 << 0)
#define SM_INT_EN          (1 << 1)
#define FIFO_FULL_INT_EN   (1 << 2)
#define WATER_MARK_INT_EN  (1 << 3)
#define TILT_INT_EN        (1 << 4)

#define SM_INT1_MAP         (1 << 7)
#define TILT_INT1_MAP       (1 << 3)
#define STEP_INT1_MAP       (1 << 1)
#define WATER_MARK_INT1_MAP (1 << 1)
#define FIFO_FULL_INT1_MAP  (1 << 2)
#define FIFO_FULL_INT2_MAP  (1 << 5)
#define WATER_MARK_INT2_MAP (1 << 6)

#define FIFO_THS_INT_POS         0x07
#define FIFO_THS_INT_MASK        (0x1 << FIFO_THS_INT_POS)

#define FIFO_FULL_INT_POS         0x06
#define FIFO_FULL_INT_MASK        (0x1 << FIFO_FULL_INT_POS)

#define STEP_INT_POS              0x07
#define STEP_INT_MASK             (0x1 << STEP_INT_POS)

#define ORIENT_INT_POS            0x06
#define ORIENT_INT_MASK           (0x1 << ORIENT_INT_POS)

#define SM_INT_POS                0x03
#define SM_INT_MASK               (0x1 << SM_INT_POS)

#define ACTIVE_INT_POS            0x02
#define ACTIVE_INT_MASK           (0x1 << ACTIVE_INT_POS)

#define TILT_INT_POS              0x01
#define TILT_INT_MASK             (0x1 << TILT_INT_POS)

#define FREEFALL_INT_POS          0x0
#define FREEFALL_INT_MASK         (0x1 << FREEFALL_INT_POS)

typedef enum {
    INT_DISABLE = 0,
    INT_ENABLE
} Da21x_Interrupt_Flag;

/** @brief Interrupt definition
 */
typedef struct {
    Da21x_Interrupt_Flag FIFO_THS;
    Da21x_Interrupt_Flag FIFO_FULL;
    Da21x_Interrupt_Flag STEP_DET;
    Da21x_Interrupt_Flag ORIENT_DET;
    Da21x_Interrupt_Flag SM_INT;
    Da21x_Interrupt_Flag ACTIVE_DET;
    Da21x_Interrupt_Flag TILT_DET;
    Da21x_Interrupt_Flag FREEFALL_DET;
} Da21x_Interrupt_Status;

int Da2x7_chip_check(void);
Gsensor_Type get_da21x_sensor_type(void);
uint32_t da2x7_custom_get_step(SensorDevice *dev);
int da217_close_step_counter(void);
int da217_open_step_counter(SensorDevice *dev, void *func);
int gsensor_i2c_read_bytes_217(uint8_t reg_no, uint8_t *buffer_name, uint32_t length);
int gsensor_i2c_write_byte_217(uint8_t ucBufferIndex, uint8_t pucData);

/* func: 获取da215s的硬件支持信息结构体指针 */
gsensor_support_hardware_info_t *get_da215s_hardware_info(void);

/* 由于da21x_gsensor.c与da21x_step.c为两个不同的c文件，这里使用extern引用同一个硬件信息结构体节省空间，
 * 当编译静态库的时候需要注意结构体实体是否存在。
*/
extern SensorDevice da215s_gsensor;
extern SensorDevice da215s_step_sensor;
extern const SensorHardWareInfo da21x_hw_info;

/* func: 根据设定的采样范围转换da21x采样范围的寄存器数值 */
uint16_t get_da21x_accel_sample_range(SensorDevice *dev);

#ifdef __cplusplus
}
#endif

#endif
