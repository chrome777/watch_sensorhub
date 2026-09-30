#ifndef __QMI8658_H__
#define __QMI8658_H__

#include "sensor.h"

#ifdef __cpluplus
extern "C" {
#endif

#define QMI8658_GYRO_TEMP_BUF_SIZE   1024

#define QMI8658_FIFO_MAX             128    /* Sensor Fifo最大缓存128组数据 */

#define QMI8658_I2C_ADDR             0x6B   /* SA0=1; SA0=0 时改成 0x6B */

#define QMI8658_WHO_AM_I             0x00
#define QMI8658_REVISION_ID          0x01
#define QMI8658_CTRL1                0x02
#define QMI8658_CTRL2                0x03
#define QMI8658_CTRL3                0x04
#define QMI8658_CTRL5                0x06
#define QMI8658_CTRL7                0x08
#define QMI8658_STATUS0              0x2E

#define QMI8658_TEMP_L               0x33
#define QMI8658_AX_L                 0x35
#define QMI8658_GX_L                 0x3B

#define QMI8658_RESET                0x60

#define QMI8658_CHIP_ID              0x05

#define QMI8658_CTRL7_SYNC_SAMPLE     (1 << 7) /* 锁同步采样，使gyro和accel的采样频率一致 */

/* CTRL1 */
#define QMI8658_CTRL1_ADDR_AI        (1 << 6)  /* auto increment */
#define QMI8658_CTRL1_LITTLE_ENDIAN  (0 << 5)

/* CTRL2 accel: bit[6:4] FS, bit[3:0] ODR */
#define QMI8658_ACC_FS_2G            (0 << 4)
#define QMI8658_ACC_FS_4G            (1 << 4)
#define QMI8658_ACC_FS_8G            (2 << 4)
#define QMI8658_ACC_FS_16G           (3 << 4)

#define QMI8658_ACC_ODR_1000HZ       0x03
#define QMI8658_ACC_ODR_500HZ        0x04
#define QMI8658_ACC_ODR_250HZ        0x05
#define QMI8658_ACC_ODR_125HZ        0x06
#define QMI8658_ACC_ODR_62HZ         0x07
#define QMI8658_ACC_ODR_31HZ         0x08

#define QMI8658_ACC_ODR_LP_128HZ     0x0C
#define QMI8658_ACC_ODR_LP_21HZ      0x0D
#define QMI8658_ACC_ODR_LP_11HZ      0x0E
#define QMI8658_ACC_ODR_LP_3HZ       0x0F

/* CTRL3 gyro: bit[6:4] FS, bit[3:0] ODR */
#define QMI8658_GYRO_FS_16DPS        (0 << 4)
#define QMI8658_GYRO_FS_32DPS        (1 << 4)
#define QMI8658_GYRO_FS_64DPS        (2 << 4)
#define QMI8658_GYRO_FS_128DPS       (3 << 4)
#define QMI8658_GYRO_FS_256DPS       (4 << 4)
#define QMI8658_GYRO_FS_512DPS       (5 << 4)
#define QMI8658_GYRO_FS_1024DPS      (6 << 4)
#define QMI8658_GYRO_FS_2048DPS      (7 << 4)

#define QMI8658_GYRO_ODR_896HZ       0x03
#define QMI8658_GYRO_ODR_448HZ       0x04
#define QMI8658_GYRO_ODR_224HZ       0x05
#define QMI8658_GYRO_ODR_112HZ       0x06
#define QMI8658_GYRO_ODR_56HZ        0x07
#define QMI8658_GYRO_ODR_28HZ        0x08

/* CTRL7 */
#define QMI8658_CTRL7_GYRO_EN        (1 << 1)
#define QMI8658_CTRL7_ACC_EN         (1 << 0)

/* STATUS0 */
#define QMI8658_STATUS0_GYRO_READY   (1 << 1)
#define QMI8658_STATUS0_ACC_READY    (1 << 0)

/* FIFO */
#define QMI8658_FIFO_WTM_TH           0x13
#define QMI8658_FIFO_CTRL             0x14
#define QMI8658_STATUSINT             0x2D

#define QMI8658_FIFO_STATUS_WTM       (1 << 4)
#define QMI8658_FIFO_MAX_BYTES        1536

#define QMI8658_DVX_L                 0x51
#define QMI8658_DVX_H                 0x52
#define QMI8658_DVY_L                 0x53
#define QMI8658_DVY_H                 0x54
#define QMI8658_DVZ_L                 0x55
#define QMI8658_DVZ_H                 0x56

#define QMI8658_CTRL2_AST             (1 << 7)
#define QMI8658_CTRL3_GST             (1 << 7)

#define QMI8658_FIFO_MODE_BYPASS      0x00
#define QMI8658_FIFO_MODE_FIFO        0x01
#define QMI8658_FIFO_MODE_STREAM      0x02

#define QMI8658_FIFO_SIZE_16          (0 << 2)
#define QMI8658_FIFO_SIZE_32          (1 << 2)
#define QMI8658_FIFO_SIZE_64          (2 << 2)
#define QMI8658_FIFO_SIZE_128         (3 << 2)

#define QMI8658_FIFO_WTM_TH           0x13
#define QMI8658_FIFO_STATUS           0x16

#define QMI8658_CTRL9                 0x0A
#define QMI8658_FIFO_SMPL_CNT         0x15

#define QMI8658_FIFO_DATA             0x17

#define QMI8658_CMD_ACK               0x00
#define QMI8658_CMD_REQ_FIFO          0x05

#define QMI8658_STATUSINT_CMD_DONE    (1 << 7)
#define QMI8658_FIFO_STATUS_CNT_MSB   0x03
#define QMI8658_FIFO_CTRL_RD_MODE     (1 << 7)

#define QMI8658_CTRL1_FIFO_INT_SEL    (1 << 2)  /* 1: INT1, 0: INT2 */
#define QMI8658_CTRL1_INT1_EN         (1 << 3)
#define QMI8658_CTRL1_INT2_EN         (1 << 4)

#define QMI8658_STATUSINT_SELF_TEST_DONE  (1 << 0)
#define QMI8658_ABS(x)                ((x) < 0 ? -(x) : (x))
#define QMI8658_STATUSINT             0x2D

typedef struct {
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;
} qmi8658_fifo_frame_t;

typedef enum {
    QMI8658_16DPS,
    QMI8658_32DPS,
    QMI8658_64DPS,
    QMI8658_128DPS,
    QMI8658_256DPS,
    QMI8658_512DPS,
    QMI8658_1024DPS,
    QMI8658_2048DPS,
} qmi8658_gyro_fs_t;

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} qmi8658_xyz_t;

typedef struct {
    qmi8658_xyz_t acc_raw;
    qmi8658_xyz_t gyro_raw;
} qmi8658_data_t;

extern SensorDevice qmi8658_gyro_sensor;
extern SensorDevice qmi8658_accel_sensor;

#ifdef __cpluplus
}
#endif

#endif
