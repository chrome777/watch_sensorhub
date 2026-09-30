#include <stdint.h>
#include <string.h>
#include "qmi8658.h"

/* 用于保存当前的gsensor的采样率，gyro的采样率需要和gsensor的采样率保持一致 */
static uint32_t cur_gsensor_odr;

#define QMI8658_CALIBRATION_COUNT 100
static int16_t accel_offset_x;
static int16_t accel_offset_y;
static int16_t accel_offset_z;

static int16_t gyro_offset_x;
static int16_t gyro_offset_y;
static int16_t gyro_offset_z;

static char gyro_temp_data_buf[QMI8658_GYRO_TEMP_BUF_SIZE];
static tsrb_t gyro_temp_data_rb;

/* function declaration */
static int32_t qmi8658_read_accel(qmi8658_xyz_t *acc);
static int32_t qmi8658_read_gyro(qmi8658_xyz_t *gyro);

static gsensor_support_hardware_info_t qmi8658_hardware_info = {
    .support_hardware_step = (HW_STEP && HW_STEP_EN),
};

gsensor_support_hardware_info_t *get_qmi8658_hardware_info(void)
{
    return &qmi8658_hardware_info;
}

/**
 * @brief 从 QMI8658 指定寄存器开始读取连续数据
 *
 * @param reg  起始寄存器地址
 * @param buf  读取数据保存缓冲区
 * @param len  需要读取的字节数
 *
 * @return 0 表示成功，负值表示失败
 */
static int qmi8658_i2c_read(uint8_t reg, uint8_t *buf, uint32_t len)
{
    int ret = 0;

    if (buf == NULL || len == 0) {
        return IOT_ERR_S_FAILURE;
    }

#ifdef CONFIG_GSENSOR_USE_SPI
    /* SPI 读取：从 reg 开始读取 len 字节到 buf */
    ret = sensor_spi_read(gsensor_spi_info_get(), reg, buf, len);
#else
    /* I2C 读取：通过配置的 i2c_dev 和 slave_addr 读取寄存器数据 */
    ret = sensor_i2c_read(qmi8658_accel_sensor.info->hardware_info->i2c_dev,
                          qmi8658_accel_sensor.info->hardware_info->slave_addr,
                          reg, buf, len);
#endif

    return ret;
}

/**
 * @brief 向 QMI8658 指定寄存器写入 1 字节数据
 *
 * @param reg  目标寄存器地址
 * @param val  要写入的寄存器值
 *
 * @return 0 表示成功，负值表示失败
 */
static int qmi8658_i2c_write(uint8_t reg, uint8_t val)
{
    int ret = 0;

#ifdef CONFIG_GSENSOR_USE_SPI
    /* SPI 写入：向 reg 寄存器写入 val */
    ret = sensor_spi_write(gsensor_spi_info_get(), reg, &val, 1);
#else
    /* I2C 写入：通过配置的 i2c_dev 和 slave_addr 写 1 字节 */
    ret = sensor_i2c_write(qmi8658_accel_sensor.info->hardware_info->i2c_dev,
                           qmi8658_accel_sensor.info->hardware_info->slave_addr,
                           reg, &val, 1);
#endif

    return ret;
}

/**
 * @brief 将两个 8bit 数据组合成一个有符号 16bit 数据
 *
 * @param l 低 8 位数据
 * @param h 高 8 位数据
 *
 * @return int16_t 组合后的有符号 16bit 数据
 */
static int16_t qmi8658_get_s16(uint8_t l, uint8_t h)
{
    return (int16_t)((uint16_t)l | ((uint16_t)h << 8));
}

/**
 * @brief 修改指定寄存器中的部分 bit
 *
 * 先读取寄存器原值，然后只修改 mask 指定的 bit 位，
 * 其他 bit 保持不变，最后写回寄存器。
 *
 * @param reg  目标寄存器地址
 * @param mask 需要修改的 bit 掩码
 * @param val  需要写入的 bit 值
 *
 * @return IOT_ERR_SUCCESS 表示成功，IOT_ERR_S_FAILURE 表示失败
 */
static int32_t qmi8658_update_bits(uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t old_val;
    uint8_t new_val;

    if (qmi8658_i2c_read(reg, &old_val, 1) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    new_val = (old_val & ~mask) | (val & mask);

    if (qmi8658_i2c_write(reg, new_val) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

/**
 * @brief 从指定低字节寄存器读取一个有符号 16bit 数据
 *
 * 从 low_reg 开始连续读取 2 字节数据：
 * buf[0] 为低字节，buf[1] 为高字节。
 *
 * @param low_reg 低字节寄存器地址
 *
 * @return 成功返回 int16_t 数据，失败返回 IOT_ERR_SUCCESS
 */
static int16_t qmi8658_read_s16_reg(uint8_t low_reg)
{
    uint8_t buf[2];

    if (qmi8658_i2c_read(low_reg, buf, 2) != 0) {
        return IOT_ERR_SUCCESS;
    }

    return qmi8658_get_s16(buf[0], buf[1]);
}

/**
 * @brief Dump QMI8658 关键寄存器的当前值
 *
 * 该函数用于调试 QMI8658 初始化和运行状态，
 * 会依次读取并打印部分关键控制寄存器和 FIFO 相关寄存器。
 *
 * 打印内容包括：
 * - 芯片 ID（WHO_AM_I）
 * - CTRL1 ~ CTRL9 配置寄存器
 * - FIFO 配置与状态寄存器
 *
 * 当寄存器读取失败时，会打印错误日志并继续读取下一个寄存器。
 *
 * @note
 * 该函数仅用于调试，不影响正常功能。
 *
 * @note
 * __attribute__((unused)) 用于避免函数未被调用时产生编译告警。
 */
__attribute__((unused)) void qmi8658_dump_key_registers(void)
{
    uint8_t val;

    struct {
        uint8_t reg;
        const char *name;
    } regs[] = {

        {0x00, "WHO_AM_I"},
        {0x02, "CTRL1"},
        {0x03, "CTRL2"},
        {0x04, "CTRL3"},
        {0x05, "CTRL4"},
        {0x06, "CTRL5"},
        {0x07, "CTRL6"},
        {0x08, "CTRL7"},
        {0x09, "CTRL8"},
        {0x0A, "CTRL9"},

        {0x13, "FIFO_WTM_TH"},
        {0x14, "FIFO_CTRL"},
        {0x15, "FIFO_SMPL_CNT"},
        {0x16, "FIFO_STATUS"},
    };

    uint32_t i;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "========== QMI8658 KEY REG DUMP ==========");

    for (i = 0; i < sizeof(regs)/sizeof(regs[0]); i++) {

        if (qmi8658_i2c_read(regs[i].reg, &val, 1) != 0) {

            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                             "%s(0x%02X) read failed",
                             regs[i].name,
                             regs[i].reg);
            continue;
        }

        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                         "%-16s [0x%02X] = 0x%02X",
                         regs[i].name,
                         regs[i].reg,
                         val);
    }
}

/**
 * @brief 检查 QMI8658 芯片 ID 是否正确
 *
 * 读取 WHO_AM_I 寄存器，并与预期的 QMI8658_CHIP_ID 比较，
 * 用于确认当前连接的设备是否为 QMI8658。
 *
 * @return IOT_ERR_SUCCESS   芯片 ID 正确
 * @return IOT_ERR_S_FAILURE 读取失败或芯片 ID 不匹配
 */
static int qmi8658_check_id(void)
{
    uint8_t id = 0;

    if (qmi8658_i2c_read(QMI8658_WHO_AM_I, &id, 1) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    if (id != QMI8658_CHIP_ID) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "invalid chip id: 0x%02X", id);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

/**
 * @brief 使能或关闭 QMI8658 Sync Sample 功能
 *
 * 通过修改 CTRL7 寄存器中的 SYNC_SAMPLE bit，
 * 控制 QMI8658 是否启用同步采样功能。
 *
 * @param enable
 *        1 : 使能同步采样
 *        0 : 关闭同步采样
 *
 * @return IOT_ERR_SUCCESS   配置成功
 * @return IOT_ERR_S_FAILURE 读写寄存器失败
 */
static int32_t qmi8658_set_sync_sample(uint8_t enable)
{
    return qmi8658_update_bits(QMI8658_CTRL7,
                               QMI8658_CTRL7_SYNC_SAMPLE,
                               enable ? QMI8658_CTRL7_SYNC_SAMPLE : 0);
}

/**
 * @brief 控制 QMI8658 加速度计电源使能状态
 *
 * @param dev  SensorDevice 设备句柄，当前未使用
 * @param on   1：使能加速度计；0：关闭加速度计
 *
 * @return IOT_ERR_SUCCESS   成功
 * @return IOT_ERR_S_FAILURE 失败
 */
static int32_t qmi8658_accel_set_power(SensorDevice *dev, uint8_t on)
{
    (void)dev;

    return qmi8658_update_bits(QMI8658_CTRL7,
                               QMI8658_CTRL7_ACC_EN,
                               on ? QMI8658_CTRL7_ACC_EN : 0);
}

/**
 * @brief 配置 QMI8658 加速度计量程
 *
 * 根据 dev->info->sample_range 配置 CTRL2 中的加速度计量程 bit，
 * 同时更新对应的灵敏度系数 sensitive。
 *
 * @param dev SensorDevice 设备句柄
 *
 * @return IOT_ERR_SUCCESS   配置成功
 * @return IOT_ERR_S_FAILURE 参数非法或寄存器配置失败
 */
static int32_t qmi8658_accel_set_range(SensorDevice *dev)
{
    uint8_t fs;
    uint32_t sensitive;

    if (!dev || !dev->info) {
        return IOT_ERR_S_FAILURE;
    }

    switch (dev->info->sample_range) {
    case SAMPLE_RANGE_4G:
        fs = QMI8658_ACC_FS_2G;
        sensitive = 16384;
        break;

    case SAMPLE_RANGE_8G:
        fs = QMI8658_ACC_FS_4G;
        sensitive = 8192;
        break;

    case SAMPLE_RANGE_16G:
        fs = QMI8658_ACC_FS_8G;
        sensitive = 4096;
        break;

    case SAMPLE_RANGE_32G:
        fs = QMI8658_ACC_FS_16G;
        sensitive = 2048;
        break;

    default:
        return IOT_ERR_S_FAILURE;
    }

    if (qmi8658_update_bits(QMI8658_CTRL2, 0x70, fs) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    dev->info->senstive = sensitive;

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief 配置 QMI8658 加速度计输出数据率 ODR
 *
 * 根据 dev->info->odr 配置 CTRL2 中的加速度计 ODR bit。
 *
 * @param dev SensorDevice 设备句柄
 *
 * @return IOT_ERR_SUCCESS   配置成功
 * @return IOT_ERR_S_FAILURE 参数非法或寄存器配置失败
 */
static int32_t qmi8658_accel_set_odr(SensorDevice *dev)
{
    uint8_t reg_odr = 0;

    if (!dev || !dev->info) {
        return IOT_ERR_S_FAILURE;
    }

    switch (dev->info->odr) {
    case SENSOR_SAMPLING_FREQUENCY_100HZ:
        reg_odr = QMI8658_ACC_ODR_125HZ;
        break;

    case SENSOR_SAMPLING_FREQUENCY_50HZ:
        reg_odr = QMI8658_ACC_ODR_62HZ;
        break;

    case SENSOR_SAMPLING_FREQUENCY_25HZ:
        reg_odr = QMI8658_ACC_ODR_31HZ;
        break;

    case SENSOR_SAMPLING_FREQUENCY_10HZ:
        reg_odr = QMI8658_ACC_ODR_31HZ;
        break;

    default:
        return IOT_ERR_S_FAILURE;
    }

    if (qmi8658_update_bits(QMI8658_CTRL2, 0x0F, reg_odr) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

/**
 * @brief 配置 QMI8658 加速度计 FIFO 模式
 *
 * 配置内容包括：
 * 1. 设置 FIFO watermark 阈值
 * 2. 设置 FIFO 大小和 FIFO 工作模式
 * 3. 配置 FIFO watermark 中断路由到 INT1
 *
 * @param sensor SensorDevice 设备句柄
 *
 * @return IOT_ERR_SUCCESS   配置成功
 * @return IOT_ERR_S_FAILURE 参数非法或寄存器读写失败
 */
static int32_t qmi8658_accel_set_fifo_mode(SensorDevice *sensor)
{
    int32_t ret = 0;
    uint8_t ctrl1 = 0;

    if (!sensor || !sensor->info) {
        return IOT_ERR_S_FAILURE;
    }

    /* 1. 设置 FIFO watermark */
    ret = qmi8658_i2c_write(QMI8658_FIFO_WTM_TH, sensor->info->fifo_wm);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "qmi8658 write FIFO_WTM_TH failed ret=0x%x", ret);
        return IOT_ERR_S_FAILURE;
    }

    /* 2. 设置 FIFO mode, stream mode */
    ret = qmi8658_i2c_write(QMI8658_FIFO_CTRL,
                            QMI8658_FIFO_SIZE_128 |
                            QMI8658_FIFO_MODE_STREAM);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "qmi8658 write FIFO_CTRL failed ret=0x%x", ret);
        return IOT_ERR_S_FAILURE;
    }

    /* 3. 配置 FIFO watermark interrupt route 到 INT1 */
    ret = qmi8658_i2c_read(QMI8658_CTRL1, &ctrl1, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "qmi8658 read CTRL1 failed ret=0x%x", ret);
        return IOT_ERR_S_FAILURE;
    }

    /*
     * CTRL1.bit2 = 1 : FIFO watermark interrupt route to INT1
     * CTRL1.bit3 = 1 : enable INT1 output
     */
    ctrl1 |= QMI8658_CTRL1_FIFO_INT_SEL;
    ctrl1 |= QMI8658_CTRL1_INT1_EN;

    ret = qmi8658_i2c_write(QMI8658_CTRL1, ctrl1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "qmi8658 write CTRL1 failed ret=0x%x", ret);
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief 配置 QMI8658 加速度计工作模式
 *
 * 根据 dev->info->work_mode 配置加速度计工作模式：
 *
 * SENSOR_POLLING_MODE:
 *     使用普通轮询模式，关闭 FIFO。
 *
 * SENSOR_FIFO_MODE:
 *     使用 FIFO 模式，开启 FIFO 并配置 watermark。
 *
 * @param dev SensorDevice 设备句柄
 *
 * @return IOT_ERR_SUCCESS   配置成功
 * @return IOT_ERR_S_FAILURE 参数非法或配置失败
 */
static int32_t qmi8658_accel_set_mode(SensorDevice *dev)
{
    int ret = IOT_ERR_S_SUCCESS;

    if (!dev || !dev->info) {
        return IOT_ERR_S_FAILURE;
    }

    switch (dev->info->work_mode) {
    case SENSOR_POLLING_MODE:
        ret = qmi8658_i2c_write(QMI8658_FIFO_CTRL, QMI8658_FIFO_MODE_BYPASS);
        break;

    case SENSOR_FIFO_MODE:
        ret = qmi8658_accel_set_fifo_mode(dev);
        break;

    default:
        return IOT_ERR_S_FAILURE;
    }

    return ret;
}

static int32_t qmi8658_accel_exec_calibration(SensorDevice *dev, void *arg)
{
    qmi8658_xyz_t temp_xyz = { 0 };
    uint8_t i = 0;
    int16_t xyz[3];
    int32_t totalx = 0, totaly = 0, totalz = 0;
    int ret = 0;
    uint8_t last_work_mode = SENSOR_FIFO_MODE;

    //int16_t offset_array[3];

    /* use 100 counter data to caculate offset */
    uint8_t read_data_count = QMI8658_CALIBRATION_COUNT;
    Sensor_Calibration_Data sensor_calibration_data;
    /* x_mg y_mg z_mg be used for compare calibration successed is or not*/
    uint32_t x_mg = 0;
    uint32_t y_mg = 0;
    uint32_t z_mg = 0;

    accel_offset_x = 0;
    accel_offset_y = 0;
    accel_offset_z = 0;

    /* 判断dev->state是否是open状态还是close状态 */
    if (dev->state & SENSOR_OPEN) {
        if (dev->info->work_mode == SENSOR_POLLING_MODE) {
            last_work_mode = SENSOR_POLLING_MODE;
            goto read_data;
        }
        else if (dev->info->work_mode == SENSOR_FIFO_MODE) {
            //切换成polling模式，同时关闭3S的监控定时器
            last_work_mode = SENSOR_FIFO_MODE;
            dev->info->work_mode = SENSOR_POLLING_MODE;
            qmi8658_accel_set_mode(dev);
            gsensor_monitor_timer_stop();
            goto read_data;
        }
    }

    /* open qmi8658 sensor and get sensistive start */
    qmi8658_accel_set_power(dev, 1);
    qmi8658_accel_set_range(dev);
    qmi8658_accel_set_odr(dev);
    /* open qmi8658 sensor and get sensistive end */
read_data:
    for (i = 0; i < QMI8658_CALIBRATION_COUNT; i++) {
        ret = qmi8658_read_accel(&temp_xyz);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"%s read i2c failed\n", __func__);
            goto error;
        }

        /* if read data is invalid, drop the data*/
        if (!temp_xyz.z) {
            read_data_count--;
            sensor_delay_ms(20);
            continue;
        }

        totalx += (int32_t)temp_xyz.x;
        totaly += (int32_t)temp_xyz.y;
        totalz += (int32_t)temp_xyz.z;

        sensor_delay_ms(20);
    }
    accel_offset_x = (int16_t)(totalx / read_data_count - 0);
    accel_offset_y = (int16_t)(totaly / read_data_count - 0);

    if (totalz > 0) {
        accel_offset_z = (int16_t)(totalz / read_data_count - dev->info->senstive);
    }
    else {
        accel_offset_z = (int16_t)(totalz / read_data_count + dev->info->senstive);
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"%s offset_x = %d, offset_y = %d, offset_z = %d\n", __func__, accel_offset_x, accel_offset_y, accel_offset_z);

    sensor_calibration_data.offset_x = accel_offset_x;
    sensor_calibration_data.offset_y = accel_offset_y;
    sensor_calibration_data.offset_z = accel_offset_z;

    ret = qmi8658_read_accel(&temp_xyz);
    xyz[0] = temp_xyz.x;
    xyz[1] = temp_xyz.y;
    xyz[2] = temp_xyz.z;
    xyz[0] -= accel_offset_x;
    xyz[1] -= accel_offset_y;
    xyz[2] -= accel_offset_z;
    //printf("%s xyz[0] %d, xyz[1] %d, xyz[2] %d\n", __func__, xyz[0], xyz[1], xyz[2]);
    x_mg = abs(xyz[0]) * 1000 / dev->info->senstive;
    y_mg = abs(xyz[1]) * 1000 / dev->info->senstive;
    z_mg = abs(xyz[2]) * 1000 / dev->info->senstive;

    sensor_calibration_data.x = xyz[0] * 9.80665 / dev->info->senstive;
    sensor_calibration_data.y = xyz[1] * 9.80665 / dev->info->senstive;
    sensor_calibration_data.z = xyz[2] * 9.80665 / dev->info->senstive;

    /* allow ±250mg */
    if ((x_mg < 250) && (y_mg < 250) && (z_mg < 1050) && (z_mg > 955)) {
        sensor_calibration_data.success_flag = 1;
    }
    else {
        sensor_calibration_data.success_flag = 0;
    }

    if (arg) {
        memcpy(arg, &sensor_calibration_data, sizeof(sensor_calibration_data));
    }

    /* 恢复sensor之前的工作模式 */
    if (dev->state & SENSOR_OPEN) {
        dev->info->work_mode = last_work_mode;
        qmi8658_accel_set_mode(dev);
    }

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t qmi8658_accel_set_calibration_data(SensorDevice *dev, void *arg)
{
    (void)dev;
    Sensor_Calibration_Data *data = (Sensor_Calibration_Data *)arg;
    if (data) {
        accel_offset_x = data->offset_x;
        accel_offset_y = data->offset_y;
        accel_offset_z = data->offset_z;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658_accel set calibration data,x = %d, y = %d, z = %d\n", accel_offset_x, accel_offset_y, accel_offset_z);

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief QMI8658 加速度计自检函数
 *
 * 该函数用于执行 QMI8658 加速度计（Accelerometer）自检。
 *
 * 自检原理：
 * 芯片内部会对 MEMS 加速度计结构施加一个固定静电激励，
 * 然后读取自检前后的原始数据变化量（delta），
 * 并根据 datasheet 要求判断传感器是否工作正常。
 *
 * 自检流程：
 * 1. 保存当前 sensor 工作模式
 * 2. 如当前为 FIFO 模式，则临时切换为 polling 模式
 * 3. 打开 accel 并配置 range / odr
 * 4. 读取 normal 模式下的 accel 原始数据
 * 5. 使能 accel self-test
 * 6. 等待 SELF_TEST_DONE 完成
 * 7. 读取 self-test 模式下的 accel 原始数据
 * 8. 计算 delta = self_raw - normal_raw
 * 9. 判断 delta 是否满足 datasheet 阈值要求
 * 10. 恢复原工作模式
 *
 * accel self-test 参数：
 * - 灵敏度：0.5 mg/LSB
 * - datasheet 要求：self-test response > 200 mg
 * - 换算后阈值：400 LSB
 *
 * PASS 条件：
 * abs(delta_x/y/z) >= 400 LSB
 *
 * @param[in]  dev
 *     Sensor 设备对象指针
 *
 * @param[out] arg
 *     自检结果输出结构体
 *     类型：Sensor_Self_Test_Result
 *
 * @return
 * @retval IOT_ERR_S_SUCCESS
 *     自检流程执行成功
 *
 * @retval IOT_ERR_S_FAILURE
 *     自检失败或通信异常
 */
static int32_t qmi8658_accel_self_test(SensorDevice *dev, void *arg)
{
    uint8_t old_ctrl2 = 0;
    uint8_t status = 0;
    qmi8658_xyz_t normal_xyz;
    qmi8658_xyz_t self_xyz;
    int32_t delta_x = 0;
    int32_t delta_y = 0;
    int32_t delta_z = 0;
    int i = 0;
    int32_t ret = IOT_ERR_S_FAILURE;
    uint8_t last_work_mode;
    Sensor_Self_Test_Result result = { QMI8658_CHIP_ID, 0 };
    const uint32_t self_test_timeout_cnt = 200;
    const uint32_t self_test_delay_ms = 5;
    const int32_t self_test_threshold_lsb = 400;

    if (dev == NULL || dev->info == NULL || arg == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "qmi8658 accel self test invalid param, dev=%p, arg=%p",
                         dev, arg);
        return IOT_ERR_S_FAILURE;
    }

    last_work_mode = dev->info->work_mode;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "qmi8658 accel self test start, state=0x%x, work_mode=%d",
                     dev->state, dev->info->work_mode);

    if (dev->state & SENSOR_OPEN) {
        if (dev->info->work_mode == SENSOR_POLLING_MODE) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                             "qmi8658 accel already in polling mode");
            goto read_normal_data;
        } else if (dev->info->work_mode == SENSOR_FIFO_MODE) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                             "qmi8658 accel switch fifo mode to polling mode for self test");

            dev->info->work_mode = SENSOR_POLLING_MODE;
            qmi8658_accel_set_mode(dev);
            gsensor_monitor_timer_stop();

            goto read_normal_data;
        }
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "qmi8658 accel not open, power on and config range/odr");

    if (qmi8658_accel_set_power(dev, 1) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "qmi8658 accel set power failed");
        goto error;
    }

    if (qmi8658_accel_set_range(dev) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "qmi8658 accel set range failed");
        goto error;
    }

    if (qmi8658_accel_set_odr(dev) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "qmi8658 accel set odr failed");
        goto error;
    }

read_normal_data:
    /*
     * 先读取 normal 模式下的 accel 原始值。
     * self-test 判断必须使用 self-test 数据减去 normal 数据。
     */
    if (qmi8658_read_accel(&normal_xyz) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"qmi8658 read accel normal xyz failed");
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "qmi8658 accel normal raw: x=%d, y=%d, z=%d",
                     normal_xyz.x, normal_xyz.y, normal_xyz.z);

    if (qmi8658_i2c_read(QMI8658_CTRL2, &old_ctrl2, 1) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "qmi8658 read CTRL2 failed");
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "qmi8658 old CTRL2=0x%02x", old_ctrl2);
    /*
     * 置位 AST，启动 accel self-test。
     * 注意保留 CTRL2 原来的 ODR/FS 配置。
     */
    if (qmi8658_i2c_write(QMI8658_CTRL2,
                          old_ctrl2| QMI8658_CTRL2_AST) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "qmi8658 enable accel self test failed, old_ctrl2=0x%02x",
                         old_ctrl2);
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "qmi8658 accel self test enabled, CTRL2=0x%02x",
                     old_ctrl2 | QMI8658_CTRL2_AST);

    for (i = 0; i < self_test_timeout_cnt; i++) {
        if (qmi8658_i2c_read(QMI8658_STATUSINT, &status, 1) != 0) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                             "qmi8658 read STATUSINT failed, i=%d", i);
            goto restore_ctrl2;
        }

        if (status & QMI8658_STATUSINT_SELF_TEST_DONE) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                             "qmi8658 accel self test done, i=%d, status=0x%02x",
                             i, status);
            break;
        }

        sensor_delay_ms(self_test_delay_ms);
    }

restore_ctrl2:
    /*
     * 读取 self-test 后的 accel 原始值。
     */
    if (qmi8658_read_accel(&self_xyz) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"qmi8658 read accel normal xyz failed");
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658 accel self raw: x=%d, y=%d, z=%d",
         self_xyz.x, self_xyz.y, self_xyz.z);

    /*
     * 退出 accel self-test，恢复 CTRL2。
     */
    if (qmi8658_i2c_write(QMI8658_CTRL2,
                          old_ctrl2 & (~QMI8658_CTRL2_AST)) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "qmi8658 disable accel self test failed");
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "qmi8658 accel self test disabled, restore CTRL2=0x%02x",
                     old_ctrl2 & (~QMI8658_CTRL2_AST));

    if (i >= self_test_timeout_cnt) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "qmi8658 accel self test timeout, last status=0x%02x",
                         status);
        goto error;
    }

    delta_x = (int32_t)self_xyz.x - (int32_t)normal_xyz.x;
    delta_y = (int32_t)self_xyz.y - (int32_t)normal_xyz.y;
    delta_z = (int32_t)self_xyz.z - (int32_t)normal_xyz.z;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "qmi8658 accel self delta: x=%ld, y=%ld, z=%ld, abs_x=%ld, abs_y=%ld, abs_z=%ld",
                     delta_x, delta_y, delta_z,
                     QMI8658_ABS(delta_x),
                     QMI8658_ABS(delta_y),
                     QMI8658_ABS(delta_z));

    /*
     * accel self-test 分辨率：0.5 mg/LSB
     * datasheet 要求三轴 self-test response > 200 mg
     *
     * 200 mg / 0.5 mg = 400 LSB
     *
     * 判断标准：
     * abs(self_test_raw - normal_raw) >= 400
     */
    if ((QMI8658_ABS(delta_x) < self_test_threshold_lsb) ||
        (QMI8658_ABS(delta_y) < self_test_threshold_lsb) ||
        (QMI8658_ABS(delta_z) < self_test_threshold_lsb)) {

        result.success = 0;

        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "qmi8658 accel self test fail, threshold=400, delta_x=%ld, delta_y=%ld, delta_z=%ld",
                         delta_x, delta_y, delta_z);
    } else {

        result.success = 1;

        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                         "qmi8658 accel self test pass, threshold=400");
    }

    memcpy(arg, (void *)&result, sizeof(Sensor_Self_Test_Result));

    ret = IOT_ERR_S_SUCCESS;
    goto out;

error:

    result.success = 0;

    memcpy(arg, (void *)&result, sizeof(Sensor_Self_Test_Result));

    ret = IOT_ERR_S_FAILURE;

out:

    /*
     * 恢复 self-test 前的工作模式。
     */
    if (dev->state & SENSOR_OPEN) {
        if (dev->info->work_mode != last_work_mode) {

            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                             "qmi8658 accel restore work mode: %d -> %d",
                             dev->info->work_mode,
                             last_work_mode);

            dev->info->work_mode = last_work_mode;

            qmi8658_accel_set_mode(dev);
        }
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "qmi8658 accel self test end, ret=%ld, success=%d",
                     ret, result.success);

    return ret;
}

/**
 * @brief 控制 QMI8658 陀螺仪计电源使能状态
 *
 * @param dev  SensorDevice 设备句柄，当前未使用
 * @param on   1：使能陀螺仪计；0：关闭陀螺仪计
 *
 * @return IOT_ERR_SUCCESS   成功
 * @return IOT_ERR_S_FAILURE 失败
 */
static int32_t qmi8658_gyro_set_power(SensorDevice *dev, uint8_t on)
{
    (void)dev;
    uint8_t ctrl7 = 0;

    if (qmi8658_i2c_read(QMI8658_CTRL7, &ctrl7, 1) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    if (on) {
        ctrl7 |= QMI8658_CTRL7_GYRO_EN;
    } else {
        ctrl7 &= ~QMI8658_CTRL7_GYRO_EN;
    }

    if (qmi8658_i2c_write(QMI8658_CTRL7, ctrl7) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    /*
     * 由于datasheet上关于accel和gyro的采样频率不一致，
     * 设置同步采样之后accel与gyro的数据将一对应。
     * 实际采样频率按照两者最小值执行。
     * 关闭gyro的时候关闭同步采样设置，否则accel将不输出值。
    */

    if (qmi8658_set_sync_sample(0) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief 配置 QMI8658 陀螺仪量程
 *
 * 根据 dev->info->sample_range 配置 CTRL3 中的陀螺仪量程 bit，
 * 同时更新对应的灵敏度 sensitive。
 *
 * 灵敏度单位：
 *     LSB/dps
 *
 * 例如：
 *     ±16dps  -> 2048 LSB/dps
 *     ±32dps  -> 1024 LSB/dps
 *     ±64dps  -> 512  LSB/dps
 *
 * @param dev SensorDevice 设备句柄
 *
 * @return IOT_ERR_SUCCESS   配置成功
 * @return IOT_ERR_S_FAILURE 参数非法或寄存器配置失败
 */
static int32_t qmi8658_gyro_set_range(SensorDevice *dev)
{
    uint8_t fs;
    uint32_t sensitive;

    if (!dev || !dev->info) {
        return IOT_ERR_S_FAILURE;
    }

    switch (dev->info->sample_range) {
    case QMI8658_16DPS:
        fs = QMI8658_GYRO_FS_16DPS;
        sensitive = 2048;
        break;

    case QMI8658_32DPS:
        fs = QMI8658_GYRO_FS_32DPS;
        sensitive = 1024;
        break;

    case QMI8658_64DPS:
        fs = QMI8658_GYRO_FS_64DPS;
        sensitive = 512;
        break;

    case QMI8658_128DPS:
        fs = QMI8658_GYRO_FS_128DPS;
        sensitive = 256;
        break;

    case QMI8658_256DPS:
        fs = QMI8658_GYRO_FS_256DPS;
        sensitive = 128;
        break;

    case QMI8658_512DPS:
        fs = QMI8658_GYRO_FS_512DPS;
        sensitive = 64;
        break;

    case QMI8658_1024DPS:
        fs = QMI8658_GYRO_FS_1024DPS;
        sensitive = 32;
        break;

    case QMI8658_2048DPS:
        fs = QMI8658_GYRO_FS_2048DPS;
        sensitive = 16;
        break;

    default:
        return IOT_ERR_S_FAILURE;
    }

    if (qmi8658_update_bits(QMI8658_CTRL3, 0x70, fs) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    dev->info->senstive = sensitive;

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief 配置 QMI8658 陀螺仪输出数据率 ODR
 *
 * 根据 dev->info->odr 配置 CTRL3 中的陀螺仪 ODR bit，
 * 并开启 sync sample 功能，使 accel/gyro 数据同步输出。
 *
 * @param dev SensorDevice 设备句柄
 *
 * @return IOT_ERR_SUCCESS   配置成功
 * @return IOT_ERR_S_FAILURE 参数非法或寄存器配置失败
 */
static int32_t qmi8658_gyro_set_odr(SensorDevice *dev)
{
    uint8_t reg_odr;

    if (!dev || !dev->info) {
        return IOT_ERR_S_FAILURE;
    }

    switch (dev->info->odr) {
    case SENSOR_SAMPLING_FREQUENCY_100HZ:
        reg_odr = QMI8658_GYRO_ODR_112HZ;
        break;

    case SENSOR_SAMPLING_FREQUENCY_50HZ:
        reg_odr = QMI8658_GYRO_ODR_56HZ;
        break;

    case SENSOR_SAMPLING_FREQUENCY_25HZ:
        reg_odr = QMI8658_GYRO_ODR_28HZ;
        break;

    case SENSOR_SAMPLING_FREQUENCY_10HZ:
        reg_odr = QMI8658_GYRO_ODR_28HZ;
        break;

    default:
        return IOT_ERR_S_FAILURE;
    }

    if (qmi8658_update_bits(QMI8658_CTRL3, 0x0F, reg_odr) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    /*
     * 由于datasheet上关于accel和gyro的采样频率不一致，
     * 设置同步采样之后accel与gyro的数据将一对应。
     * 实际采样频率按照两者最小值执行。
    */
    if (qmi8658_set_sync_sample(1) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief 配置 QMI8658 陀螺仪工作模式
 *
 * 根据 dev->info->work_mode 配置陀螺仪工作模式：
 *
 * SENSOR_POLLING_MODE:
 *     使用普通轮询模式，关闭 FIFO。
 *
 * SENSOR_FIFO_MODE:
 *     使用 FIFO 模式，并配置 FIFO watermark。
 *
 * @param dev SensorDevice 设备句柄
 *
 * @return IOT_ERR_SUCCESS   配置成功
 * @return IOT_ERR_S_FAILURE 参数非法或配置失败
 */
static int32_t qmi8658_gyro_set_mode(SensorDevice *dev)
{
    int ret = 0;

    if (!dev || !dev->info) {
        return IOT_ERR_S_FAILURE;
    }

    switch (dev->info->work_mode) {
    case SENSOR_POLLING_MODE:
        ret = qmi8658_i2c_write(QMI8658_FIFO_CTRL, QMI8658_FIFO_MODE_BYPASS);
        break;

    case SENSOR_FIFO_MODE:
        /*
         * watermark 单位是 sample：
         * 只开 accel 或 gyro：1 sample = 6 bytes
         * accel + gyro 都开：1 sample = 12 bytes
         */
        ret = qmi8658_i2c_write(QMI8658_FIFO_WTM_TH, dev->info->fifo_wm * 2);
        break;
    default:
        return IOT_ERR_S_FAILURE;
    }

    return ret;
}

static int32_t qmi8658_gyro_exec_calibration(SensorDevice *dev, void *arg)
{
    qmi8658_xyz_t temp_xyz = { 0 };
    uint8_t i = 0;
    int16_t xyz[3];
    int32_t totalx = 0, totaly = 0, totalz = 0;
    int ret = 0;
    uint8_t last_work_mode = SENSOR_FIFO_MODE;
    //int16_t offset_array[3];

    /* use 100 counter data to caculate offset */
    uint8_t read_data_count = QMI8658_CALIBRATION_COUNT;
    Sensor_Calibration_Data sensor_calibration_data;

    gyro_offset_x = 0;
    gyro_offset_y = 0;
    gyro_offset_z = 0;

    /* 判断dev->state是否是open状态还是close状态 */
    if (dev->state & SENSOR_OPEN) {
        if (dev->info->work_mode == SENSOR_POLLING_MODE) {
            last_work_mode = SENSOR_POLLING_MODE;
            goto read_data;
        }
        else if (dev->info->work_mode == SENSOR_FIFO_MODE) {
            //切换成polling模式,关闭3S监控定时器
            last_work_mode = SENSOR_FIFO_MODE;
            dev->info->work_mode = SENSOR_POLLING_MODE;
            qmi8658_gyro_set_mode(dev);
            gsensor_monitor_timer_stop();
            goto read_data;
        }
    }

    /* open qmi8658 sensor and get sensistive start */
    qmi8658_gyro_set_power(dev, 1);
    qmi8658_gyro_set_range(dev);
    qmi8658_gyro_set_odr(dev);
    /* open qmi8658 sensor and get sensistive end */
read_data:
    for (i = 0; i < QMI8658_CALIBRATION_COUNT; i++) {
        ret = qmi8658_read_gyro(&temp_xyz);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"%s read i2c failed\n", __func__);
            goto error;
        }

        /* if read data is invalid, drop the data*/
        if (!temp_xyz.z) {
            read_data_count--;
            sensor_delay_ms(20);
            continue;
        }

        totalx += (int32_t)temp_xyz.x;
        totaly += (int32_t)temp_xyz.y;
        totalz += (int32_t)temp_xyz.z;

        sensor_delay_ms(20);
    }
    gyro_offset_x = (int16_t)(totalx / read_data_count);
    gyro_offset_y = (int16_t)(totaly / read_data_count);
    gyro_offset_z = (int16_t)(totalz / read_data_count);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"%s offset_x = %d, offset_y = %d, offset_z = %d\n", __func__, gyro_offset_x, gyro_offset_y, gyro_offset_z);

    sensor_calibration_data.offset_x = gyro_offset_x;
    sensor_calibration_data.offset_y = gyro_offset_y;
    sensor_calibration_data.offset_z = gyro_offset_z;

    ret = qmi8658_read_gyro(&temp_xyz);
    xyz[0] = temp_xyz.x;
    xyz[1] = temp_xyz.y;
    xyz[2] = temp_xyz.z;
    xyz[0] -= gyro_offset_x;
    xyz[1] -= gyro_offset_y;
    xyz[2] -= gyro_offset_z;

    if (arg) {
        memcpy(arg, &sensor_calibration_data, sizeof(Sensor_Calibration_Data));
    }

    /* 恢复sensor之前的工作模式 */
    if (dev->state & SENSOR_OPEN) {
        dev->info->work_mode = last_work_mode;
        qmi8658_gyro_set_mode(dev);
    }

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t qmi8658_gyro_set_calibration_data(SensorDevice *dev, void *arg)
{
    (void)dev;
    Sensor_Calibration_Data *data = (Sensor_Calibration_Data *)arg;
    if (data) {
        gyro_offset_x = data->offset_x;
        gyro_offset_y = data->offset_y;
        gyro_offset_z = data->offset_z;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658_gyro set calibration data,x = %d, y = %d, z = %d\n", gyro_offset_x, gyro_offset_y, gyro_offset_z);

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief QMI8658 陀螺仪自检函数
 *
 * 该函数用于执行 QMI8658 Gyroscope（陀螺仪）自检。
 *
 * 自检原理：
 * 芯片内部会对 MEMS Gyro 结构施加一个固定静电激励，
 * 模拟固定角速度输入，
 * 然后读取 self-test 前后的原始数据变化量（delta），
 * 并根据 datasheet 要求判断 gyro 是否工作正常。
 *
 * 自检流程：
 * 1. 保存当前 sensor 工作模式
 * 2. 如当前为 FIFO 模式，则临时切换为 polling 模式
 * 3. 打开 gyro 并配置 range / odr
 * 4. 读取 normal 模式下的 gyro 原始数据
 * 5. 使能 gyro self-test
 * 6. 等待 SELF_TEST_DONE 完成
 * 7. 读取 self-test 模式下的 gyro 原始数据
 * 8. 计算 delta = self_raw - normal_raw
 * 9. 判断 delta 是否满足 datasheet 阈值要求
 * 10. 恢复原工作模式
 *
 * gyro self-test 参数：
 * - 灵敏度：62.5 mdps/LSB
 * - datasheet 要求：self-test response > 300 dps
 * - 换算后阈值：4800 LSB
 *
 * PASS 条件：
 * abs(delta_x/y/z) >= 4800 LSB
 *
 * @param[in]  dev
 *     Sensor 设备对象指针
 *
 * @param[out] arg
 *     自检结果输出结构体
 *     类型：Sensor_Self_Test_Result
 *
 * @return
 * @retval IOT_ERR_S_SUCCESS
 *     自检流程执行成功
 *
 * @retval IOT_ERR_S_FAILURE
 *     自检失败或通信异常
 */
static int32_t qmi8658_gyro_self_test(SensorDevice *dev, void *arg)
{
    uint8_t old_ctrl3 = 0;
    uint8_t status = 0;
    qmi8658_xyz_t normal_xyz;
    qmi8658_xyz_t self_xyz;
    int16_t delta_x = 0;
    int16_t delta_y = 0;
    int16_t delta_z = 0;
    int i = 0;
    uint8_t last_work_mode;
    int32_t ret = IOT_ERR_S_FAILURE;
    Sensor_Self_Test_Result result = { QMI8658_CHIP_ID, 0 };
    const uint32_t self_test_timeout_cnt = 200;
    const uint32_t self_test_delay_ms = 5;
    const int32_t self_test_threshold_lsb = 4800;

    if (dev == NULL || dev->info == NULL || arg == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"qmi8658 gyro self test invalid param, dev=%p, arg=%p", dev, arg);
        return IOT_ERR_S_FAILURE;
    }

    last_work_mode = dev->info->work_mode;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658 gyro self test start, state=0x%x, work_mode=%d",
         dev->state, dev->info->work_mode);

    if (dev->state & SENSOR_OPEN) {
        if (dev->info->work_mode == SENSOR_POLLING_MODE) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658 gyro already in polling mode");
            goto read_normal_data;
        } else if (dev->info->work_mode == SENSOR_FIFO_MODE) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658 gyro switch fifo mode to polling mode for self test");

            dev->info->work_mode = SENSOR_POLLING_MODE;
            qmi8658_gyro_set_mode(dev);
            gsensor_monitor_timer_stop();

            goto read_normal_data;
        }
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658 gyro not open, power on and config range/odr");

    if (qmi8658_gyro_set_power(dev, 1) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"qmi8658 gyro set power failed");
        goto error;
    }

    if (qmi8658_gyro_set_range(dev) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"qmi8658 gyro set range failed");
        goto error;
    }

    if (qmi8658_gyro_set_odr(dev) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"qmi8658 gyro set odr failed");
        goto error;
    }

read_normal_data:
    /*
     * 先读取 normal 模式下的 gyro 原始值。
     * 后面 self-test 数据需要减去 normal 数据，得到真正的 self-test response。
     */
    if (qmi8658_read_gyro(&normal_xyz) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"qmi8658 read gyro normal xyz failed");
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658 gyro normal raw: x=%d, y=%d, z=%d",
         normal_xyz.x, normal_xyz.y, normal_xyz.z);

    if (qmi8658_i2c_read(QMI8658_CTRL3, &old_ctrl3, 1) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"qmi8658 read CTRL3 failed");
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658 old CTRL3=0x%02x", old_ctrl3);

    /*
     * 置位 GST，启动 gyro self-test。
     */
    if (qmi8658_i2c_write(QMI8658_CTRL3, old_ctrl3 | QMI8658_CTRL3_GST) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"qmi8658 enable gyro self test failed, old_ctrl3=0x%02x", old_ctrl3);
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658 gyro self test enabled, CTRL3=0x%02x",
         old_ctrl3 | QMI8658_CTRL3_GST);

    for (i = 0; i < self_test_timeout_cnt; i++) {
        if (qmi8658_i2c_read(QMI8658_STATUSINT, &status, 1) != 0) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"qmi8658 read STATUSINT failed, i=%d", i);
            goto restore_ctrl3;
        }

        if (status & QMI8658_STATUSINT_SELF_TEST_DONE) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658 gyro self test done, i=%d, status=0x%02x",
                 i, status);
            break;
        }

        sensor_delay_ms(self_test_delay_ms);
    }

restore_ctrl3:
    /*
     * 读取 self-test 模式后的 gyro 原始值。
     */
    if (qmi8658_read_gyro(&self_xyz) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"qmi8658 read normal xyz failed");
        goto error;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658 gyro self raw: x=%d, y=%d, z=%d",
         self_xyz.x, self_xyz.y, self_xyz.z);

    /*
     * 退出 gyro self-test。
     */
    if (qmi8658_i2c_write(QMI8658_CTRL3, old_ctrl3 & (~QMI8658_CTRL3_GST)) != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"qmi8658 disable gyro self test failed");
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658 gyro self test disabled, restore CTRL3=0x%02x",
         old_ctrl3 & (~QMI8658_CTRL3_GST));

    if (i >= self_test_timeout_cnt) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"qmi8658 gyro self test timeout, last status=0x%02x", status);
        goto error;
    }

    delta_x = self_xyz.x - normal_xyz.x;
    delta_y = self_xyz.y - normal_xyz.y;
    delta_z = self_xyz.z - normal_xyz.z;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658 gyro self delta: x=%d, y=%d, z=%d, abs_x=%d, abs_y=%d, abs_z=%d",
         delta_x, delta_y, delta_z,
         QMI8658_ABS(delta_x), QMI8658_ABS(delta_y), QMI8658_ABS(delta_z));

    /*
     * gyro self-test 分辨率：62.5 mdps/LSB
     * datasheet 要求三轴 self-test response > 300 dps
     *
     * 300 dps = 300000 mdps
     * 300000 / 62.5 = 4800 LSB
     *
     * 判断标准：
     * abs(self_test_raw - normal_raw) >= 4800
     */
    if ((QMI8658_ABS(delta_x) < self_test_threshold_lsb) ||
        (QMI8658_ABS(delta_y) < self_test_threshold_lsb) ||
        (QMI8658_ABS(delta_z) < self_test_threshold_lsb)) {
        result.success = 0;

        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"qmi8658 gyro self test fail, threshold=4800, delta_x=%d, delta_y=%d, delta_z=%d",
             delta_x, delta_y, delta_z);
    } else {
        result.success = 1;

        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658 gyro self test pass, threshold=4800");
    }

    memcpy(arg, (void *)&result, sizeof(Sensor_Self_Test_Result));

    ret = IOT_ERR_S_SUCCESS;
    goto out;

error:
    result.success = 0;

    if (arg != NULL) {
        memcpy(arg, (void *)&result, sizeof(Sensor_Self_Test_Result));
    }

    ret = IOT_ERR_S_FAILURE;

out:
    /*
     * 恢复 self-test 前的工作模式。
     */
    if ((dev != NULL) && (dev->state & SENSOR_OPEN)) {
        if (dev->info->work_mode != last_work_mode) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658 gyro restore work mode: %d -> %d",
                 dev->info->work_mode, last_work_mode);

            dev->info->work_mode = last_work_mode;
            qmi8658_gyro_set_mode(dev);
        }
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"qmi8658 gyro self test end, ret=%d, success=%d",
         ret, result.success);

    return ret;
}

static int32_t qmi8658_init(struct SensorDevice_S *dev)
{
    int ret = 0;

    (void)dev;

    if (qmi8658_check_id() != 0) {
        return IOT_ERR_S_FAILURE;
    }

    /*
     * CTRL1:
     * bit6 = 1: 地址自动递增，方便一次读 AX~GZ 多个寄存器
     * bit5 = 0: little endian
     */
    ret = qmi8658_i2c_write(QMI8658_CTRL1, QMI8658_CTRL1_ADDR_AI);
    if (ret) {
        goto error;
    }

    /*
     * CTRL5:
     * 先关闭 LPF，低通滤波器
     */
    ret = qmi8658_i2c_write(QMI8658_CTRL5, 0x00);
    if (ret) {
        goto error;
    }
    tsrb_init(&gyro_temp_data_rb, gyro_temp_data_buf, QMI8658_GYRO_TEMP_BUF_SIZE);

    return IOT_ERR_S_SUCCESS;

error:
    return IOT_ERR_S_FAILURE;
}

static int32_t qmi8658_read_accel(qmi8658_xyz_t *acc)
{
    uint8_t buf[6];

    if (qmi8658_i2c_read(QMI8658_AX_L, buf, sizeof(buf)) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    acc->x = qmi8658_get_s16(buf[0], buf[1]);
    acc->y = qmi8658_get_s16(buf[2], buf[3]);
    acc->z = qmi8658_get_s16(buf[4], buf[5]);

    return IOT_ERR_S_SUCCESS;
}

static int32_t qmi8658_read_gyro(qmi8658_xyz_t *gyro)
{
    uint8_t buf[6];

    if (qmi8658_i2c_read(QMI8658_GX_L, buf, sizeof(buf)) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    gyro->x = qmi8658_get_s16(buf[0], buf[1]);
    gyro->y = qmi8658_get_s16(buf[2], buf[3]);
    gyro->z = qmi8658_get_s16(buf[4], buf[5]);

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief 等待 QMI8658 CTRL9 命令执行完成
 *
 * 轮询 STATUSINT 寄存器中的 CMD_DONE 标志位。
 * 每次轮询间隔 1ms，最多等待约 100ms。
 *
 * @return IOT_ERR_SUCCESS   命令完成
 * @return IOT_ERR_S_FAILURE 读寄存器失败或等待超时
 */
static int32_t qmi8658_wait_cmd_done(void)
{
    uint8_t status;
    int i;

    for (i = 0; i < 100; i++) {
        if (qmi8658_i2c_read(QMI8658_STATUSINT, &status, 1) != 0) {
            return IOT_ERR_S_FAILURE;
        }

        if (status & QMI8658_STATUSINT_CMD_DONE) {
            return 0;
        }

        sensor_delay_ms(1);
    }

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief 向 QMI8658 发送 CTRL9 命令
 *
 * 先向 CTRL9 写入命令，然后等待 CMD_DONE，
 * 最后写入 ACK 命令确认本次 CTRL9 命令已处理完成。
 *
 * @param cmd 要发送的 CTRL9 命令
 *
 * @return IOT_ERR_SUCCESS   命令发送并执行完成
 * @return IOT_ERR_S_FAILURE 写寄存器失败、等待完成失败或 ACK 失败
 */
static int32_t qmi8658_send_ctrl9_cmd(uint8_t cmd)
{
    if (qmi8658_i2c_write(QMI8658_CTRL9, cmd) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    if (qmi8658_wait_cmd_done() != 0) {
        return IOT_ERR_S_FAILURE;
    }

    /* ACK CTRL9 command */
    if (qmi8658_i2c_write(QMI8658_CTRL9, QMI8658_CMD_ACK) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief 获取 QMI8658 FIFO 中当前缓存的数据字节数
 *
 * FIFO_SMPL_CNT 保存 FIFO sample count 低 8 位，
 * FIFO_STATUS bit[1:0] 保存 FIFO sample count 高 2 位。
 *
 * @param fifo_bytes 输出 FIFO 当前缓存的数据字节数
 *
 * @return IOT_ERR_SUCCESS   获取成功
 * @return IOT_ERR_S_FAILURE 参数非法或寄存器读取失败
 */
static int32_t qmi8658_get_fifo_bytes(uint16_t *fifo_bytes)
{
    uint8_t cnt_lsb = 0;
    uint8_t status = 0;
    uint16_t word_cnt = 0;

    if (!fifo_bytes) {
        return IOT_ERR_S_FAILURE;
    }

    if (qmi8658_i2c_read(QMI8658_FIFO_SMPL_CNT, &cnt_lsb, 1) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    if (qmi8658_i2c_read(QMI8658_FIFO_STATUS, &status, 1) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    word_cnt = (((uint16_t)(status & 0x03)) << 8) | cnt_lsb;

    *fifo_bytes = word_cnt * 2;

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief 获取 QMI8658 单帧 FIFO 数据大小
 *
 * 根据 CTRL7 中 ACC_EN / GYRO_EN 判断当前 FIFO 中一帧数据包含哪些轴数据。
 *
 * 加速度计开启：AX/AY/AZ，共 3 轴，每轴 2 bytes，总共 6 bytes。
 * 陀螺仪开启：GX/GY/GZ，共 3 轴，每轴 2 bytes，总共 6 bytes。
 *
 * @return 当前单帧 FIFO 数据大小，单位 bytes；读取失败返回 0
 */
static uint8_t qmi8658_get_fifo_frame_size(void)
{
    uint8_t ctrl7 = 0;
    uint8_t frame_size = 0;

    if (qmi8658_i2c_read(QMI8658_CTRL7, &ctrl7, 1) != 0) {
        return 0;
    }

    if (ctrl7 & QMI8658_CTRL7_ACC_EN) {
        frame_size += 6;   /* AX AY AZ，每轴 2 bytes */
    }

    if (ctrl7 & QMI8658_CTRL7_GYRO_EN) {
        frame_size += 6;   /* GX GY GZ，每轴 2 bytes */
    }

    return frame_size;
}

/**
 * @brief 将 QMI8658 陀螺仪原始数据转换为 dps（degree per second）
 *
 * QMI8658 陀螺仪输出为有符号 16bit 原始数据，
 * 需要根据当前量程 fs_dps 转换为实际角速度值。
 *
 * 转换公式：
 *
 * dps = raw * fs_dps / 32768
 *
 * 其中：
 * - raw     : 原始 int16_t 数据
 * - fs_dps  : 当前陀螺仪满量程（例如 256/512/1024/2048）
 * - 32768   : int16_t 最大量化范围
 *
 * @param raw     陀螺仪原始数据
 * @param fs_dps  当前陀螺仪满量程（单位 dps）
 *
 * @return 转换后的角速度值（单位 dps）
 */
static float qmi8658_gyro_raw_to_dps(int16_t raw, uint16_t fs_dps)
{
    return ((float)raw * (float)fs_dps) / 32768.0f;
}

static int32_t qmi8658_fifo_read_raw(SensorDevice *dev)
{
    uint64_t cur_time_ns = 0;
    uint16_t frame_cnt = 0;
    uint16_t fifo_bytes = 0;
    uint8_t fifo_status = 0;
    uint8_t fifo_ctrl = 0;
    uint8_t frame_size = 0;
    uint8_t ctrl7 = 0;
    uint8_t has_accel = 0;
    uint8_t has_gyro = 0;
    uint16_t i = 0;
    uint8_t *p = NULL;
    qmi8658_xyz_t temp_accel_data;
    qmi8658_xyz_t temp_gyro_data;
    struct sensor_dat_point_t *dst_buf = NULL;
    int32_t ret = 0;

    if (!dev || !dev->data_buf) {
        return IOT_ERR_S_FAILURE;
    }

    dev->data_len = 0;

    if (qmi8658_i2c_read(QMI8658_FIFO_STATUS, &fifo_status, 1) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    if (!(fifo_status & QMI8658_FIFO_STATUS_WTM)) {
        return IOT_ERR_S_FAILURE;
    }

    if (qmi8658_get_fifo_bytes(&fifo_bytes) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    if (fifo_bytes == 0 || fifo_bytes > QMI8658_FIFO_MAX_BYTES) {
        return IOT_ERR_S_FAILURE;
    }

    if (qmi8658_i2c_read(QMI8658_CTRL7, &ctrl7, 1) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    has_accel = !!(ctrl7 & QMI8658_CTRL7_ACC_EN);
    has_gyro  = !!(ctrl7 & QMI8658_CTRL7_GYRO_EN);

    frame_size = 0;

    if (has_accel) {
        frame_size += 6;
    }

    if (has_gyro) {
        frame_size += 6;
    }

    if (frame_size == 0) {
        return IOT_ERR_S_FAILURE;
    }

    frame_cnt = fifo_bytes / frame_size;

    if (frame_cnt == 0) {
        return IOT_ERR_S_FAILURE;
    }

    if (frame_cnt > QMI8658_FIFO_MAX) {
        frame_cnt = QMI8658_FIFO_MAX;
    }

    fifo_bytes = frame_cnt * frame_size;

    size_t size = round_up(fifo_bytes, __DMA_ALIGNED_LINE_SIZE);
    uint8_t raw_buf[size] __attribute__((aligned(32)));

    memset(raw_buf, 0, size);

    if (qmi8658_send_ctrl9_cmd(QMI8658_CMD_REQ_FIFO) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    if (qmi8658_i2c_read(QMI8658_FIFO_DATA, raw_buf, fifo_bytes) != 0) {
        goto exit_fifo_mode;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG,
                     "fifo_status=0x%02x fifo_bytes=%u frame_size=%u frame_cnt=%u raw=%02x %02x %02x %02x %02x %02x",
                     fifo_status,
                     fifo_bytes,
                     frame_size,
                     frame_cnt,
                     raw_buf[0], raw_buf[1], raw_buf[2],
                     raw_buf[3], raw_buf[4], raw_buf[5]);

    update_sensor_dev_interval_time(dev, frame_cnt);

    cur_time_ns = dev->new_timestamp - frame_cnt * dev->interval_time;

    dst_buf = (struct sensor_dat_point_t *)dev->data_buf;

    for (i = 0; i < frame_cnt; i++) {
        p = &raw_buf[i * frame_size];

        cur_time_ns += dev->interval_time;

        if (has_accel) {
            gsensor_adjust_axis_direction(TAG_ACCEL, qmi8658_get_s16(p[0], p[1]) - accel_offset_x, qmi8658_get_s16(p[2], p[3]) - accel_offset_y, qmi8658_get_s16(p[4], p[5]) - accel_offset_z,
                                      &temp_accel_data.x, &temp_accel_data.y, &temp_accel_data.z);
            dst_buf->timestamp = cur_time_ns;
            dst_buf->axis = TripleAxisSensorEvent;
            dst_buf->x = temp_accel_data.x;
            dst_buf->y = temp_accel_data.y;
            dst_buf->z = temp_accel_data.z;
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG,"accel timestamp = %lld, dst_buf->axis = %d, x = %f, y = %f, z = %f\n", dst_buf->timestamp, TripleAxisSensorEvent, dst_buf->x, dst_buf->y, dst_buf->z);

            p += 6;
            dst_buf++;
            dev->data_len++;
        }

        if (has_gyro) {
            gsensor_adjust_axis_direction(TAG_GYRO, qmi8658_get_s16(p[0], p[1]) - gyro_offset_x, qmi8658_get_s16(p[2], p[3]) - gyro_offset_y, qmi8658_get_s16(p[4], p[5]) - gyro_offset_z,
                                      &temp_gyro_data.x, &temp_gyro_data.y, &temp_gyro_data.z);
#ifdef A_G_DATA_ALTERNATING_INPUT
            dst_buf->timestamp = cur_time_ns;
            dst_buf->axis = TripleAxisGyroscope;
            dst_buf->x = qmi8658_gyro_raw_to_dps(temp_gyro_data.x, 2048);
            dst_buf->y = qmi8658_gyro_raw_to_dps(temp_gyro_data.y, 2048);
            dst_buf->z = qmi8658_gyro_raw_to_dps(temp_gyro_data.z, 2048);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG,"gyro timestamp = %lld, dst_buf->axis = %d, x = %f, y = %f, z = %f\n", dst_buf->timestamp, TripleAxisGyroscope, dst_buf->x, dst_buf->y, dst_buf->z);

            dst_buf++;
            dev->data_len++;
#else
            struct sensor_dat_point_t gyro_points;
            gyro_points.x = qmi8658_gyro_raw_to_dps(temp_gyro_data.x, 2048);
            gyro_points.y = qmi8658_gyro_raw_to_dps(temp_gyro_data.y, 2048);
            gyro_points.z = qmi8658_gyro_raw_to_dps(temp_gyro_data.z, 2048);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Angular rate [mdps]:%4f\t%4f\t%4f",
                             gyro_points.x, gyro_points.y, gyro_points.z);

            gyro_points.timestamp = cur_time_ns;
            gyro_points.axis = TripleAxisGyroscope;

            tsrb_add(&gyro_temp_data_rb, (const char *)&gyro_points, sizeof(struct sensor_dat_point_t));
#endif

        }
    }

    dev->old_timestamp = cur_time_ns;

exit_fifo_mode:
    if (qmi8658_i2c_read(QMI8658_FIFO_CTRL, &fifo_ctrl, 1) == 0) {
        fifo_ctrl &= ~QMI8658_FIFO_CTRL_RD_MODE;
        qmi8658_i2c_write(QMI8658_FIFO_CTRL, fifo_ctrl);
    }

    return ret;
}

static int32_t qmi8658_accel_polling_read_data(SensorDevice *dev)
{
    uint8_t status = 0;
    qmi8658_xyz_t data;
    qmi8658_xyz_t temp_data;
    struct sensor_dat_point_t *dst_buf = NULL;

    if (dev == NULL || dev->data_buf == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    dst_buf = (struct sensor_dat_point_t *)dev->data_buf;

    qmi8658_i2c_read(QMI8658_STATUS0, &status, 1);

    data.x = 0;
    data.y = 0;
    data.z = 0;

    if (status & QMI8658_STATUS0_ACC_READY) {
        qmi8658_read_accel(&data);
    }

    gsensor_adjust_axis_direction(TAG_ACCEL, data.x - accel_offset_x, data.y - accel_offset_y, data.z - accel_offset_z, &temp_data.x, &temp_data.y, &temp_data.z);

    dst_buf->timestamp = sensor_get_ms();
    dst_buf->axis = TripleAxisSensorEvent;
    dst_buf->x = temp_data.x;
    dst_buf->y = temp_data.y;
    dst_buf->z = temp_data.z;
    dev->data_len = 1;

    return IOT_ERR_S_SUCCESS;
}

static int32_t qmi8658_gyro_polling_read_data(SensorDevice *dev)
{
    uint8_t status = 0;
    qmi8658_xyz_t data;
    qmi8658_xyz_t temp_data;
    struct sensor_dat_point_t *dst_buf = NULL;

    if (dev == NULL || dev->data_buf == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    dst_buf = (struct sensor_dat_point_t *)dev->data_buf;

    qmi8658_i2c_read(QMI8658_STATUS0, &status, 1);

    data.x = 0;
    data.y = 0;
    data.z = 0;

    if (status & QMI8658_STATUS0_GYRO_READY) {
        qmi8658_read_gyro(&data);
    }
    gsensor_adjust_axis_direction(TAG_ACCEL, data.x - gyro_offset_x, data.y - gyro_offset_y, data.z - gyro_offset_z, &temp_data.x, &temp_data.y, &temp_data.z);

    dst_buf->timestamp = sensor_get_ms();
    dst_buf->axis = TripleAxisGyroscope;
    dst_buf->x = qmi8658_gyro_raw_to_dps(temp_data.x, 2048);
    dst_buf->y = qmi8658_gyro_raw_to_dps(temp_data.y, 2048);
    dst_buf->z = qmi8658_gyro_raw_to_dps(temp_data.z, 2048);
    dev->data_len = 1;

    return IOT_ERR_S_SUCCESS;
}

static int32_t qmi8658_accel_io_read_data(SensorDevice *dev)
{
    int ret = 0;
    if (dev == NULL || dev->data_buf == NULL) {
        goto error;
    }

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = qmi8658_accel_polling_read_data(dev);
            break;
        case SENSOR_FIFO_MODE:
            ret = qmi8658_fifo_read_raw(dev);
            break;
        case SENSOR_ANYMOTION_INT:
            break;
        default:
            break;
    }

    return ret;
error:

    return ret;
}

static int32_t qmi8658_gyro_io_read_data(struct SensorDevice_S *dev)
{
    int ret = 0;
    uint32_t gyro_data_count = 0;
    struct sensor_dat_point_t *gyro_data_buf = NULL;
    struct sensor_dat_point_t *p = NULL;

    if (dev == NULL || dev->data_buf == NULL) {
        goto error;
    }

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = qmi8658_gyro_polling_read_data(dev);
            break;
        case SENSOR_FIFO_MODE:
            gyro_data_count = tsrb_avail(&gyro_temp_data_rb) / sizeof(struct sensor_dat_point_t);
            if (gyro_data_count == 0) {
                goto error;
            }
            gyro_data_buf = SENSOR_MALLOC(gyro_data_count * sizeof(struct sensor_dat_point_t));
            if (gyro_data_buf == NULL) {
                goto error;
            }
            tsrb_get(&gyro_temp_data_rb, (char *)gyro_data_buf, gyro_data_count * sizeof(struct sensor_dat_point_t));
            if (gyro_data_count <= QMI8658_FIFO_MAX) {
                memcpy(dev->data_buf, gyro_data_buf, gyro_data_count * sizeof(struct sensor_dat_point_t));
                dev->data_len = gyro_data_count;
            }
            p = gyro_data_buf;
            for (uint32_t i = 0; i < gyro_data_count; i++) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, " real Angular rate [mdps]:%4f\t%4f\t%4f  data_count = %d\n",
                                 p->x, p->y, p->z, gyro_data_count);
                p += 1;
            }
            SENSOR_FREE(gyro_data_buf);

            break;

        case SENSOR_ANYMOTION_INT:

            break;
        default:
            break;
    }

    return ret;
error:

    return ret;
}

static int32_t qmi8658_accel_control(struct SensorDevice_S *dev, int cmd, void *arg)
{
    int32_t ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    switch (cmd) {
        case SENSOR_CTRL_GET_ID:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            *((uint8_t *)arg) = dev->info->hardware_info->chip_id;
            break;
        case SENSOR_CTRL_SET_RANGE:
            ret = qmi8658_accel_set_range(dev);
            break;
        case SENSOR_CTRL_SET_ODR:
            /* sensor_open函数调用的时候gsensor_dynamic_adjustment_odr_and_fifo_watermark函数已经选择了最优的odr配置 */
            cur_gsensor_odr = dev->info->odr;
            ret = qmi8658_accel_set_odr(dev);
            break;
        case SENSOR_CTRL_SET_MODE:
            ret = qmi8658_accel_set_mode(dev);
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = qmi8658_accel_set_power(dev, *(uint8_t *)arg);
            break;
        case SENSOR_CTRL_SELF_TEST:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = qmi8658_accel_self_test(dev, arg);
            break;
        case SENSOR_CTRL_GET_INT_STATUS:
            break;
        case SENSOR_CTRL_CLEAR_INT_STATUS:
            break;
        case SENSOR_CTRL_ALGO_INIT:
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            break;
        case SENSOR_CTRL_ALGO_PROCESS:
            break;
        case SENSOR_CTRL_SET_FUNC:
            break;
        case SENSOR_CTRL_EXEC_CALIBRATION:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = qmi8658_accel_exec_calibration(dev, arg);
            break;
        case SENSOR_CTRL_SET_CALIBRATION_DATA:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = qmi8658_accel_set_calibration_data(dev, arg);
            break;
        case SENSOR_CTRL_SUSPEND:
            break;
        default:
            break;
    }

    return ret;
}

static int32_t qmi8658_gyro_control(struct SensorDevice_S *dev, int cmd, void *arg)
{
    int32_t ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    switch (cmd) {
        case SENSOR_CTRL_GET_ID:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            *((uint8_t *)arg) = dev->info->hardware_info->chip_id;
            break;
        case SENSOR_CTRL_SET_RANGE:
            ret = qmi8658_gyro_set_range(dev);
            break;
        case SENSOR_CTRL_SET_ODR:
            dev->info->odr = cur_gsensor_odr; /* gyro的采样率需要和gsensor的采样率保持一致 */
            ret = qmi8658_gyro_set_odr(dev);
            break;
        case SENSOR_CTRL_SET_MODE:
            ret = qmi8658_gyro_set_mode(dev);
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = qmi8658_gyro_set_power(dev, *(uint8_t *)arg);
            break;
        case SENSOR_CTRL_SELF_TEST:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = qmi8658_gyro_self_test(dev, arg);
            break;
        case SENSOR_CTRL_GET_INT_STATUS:
            break;
        case SENSOR_CTRL_CLEAR_INT_STATUS:
            break;
        case SENSOR_CTRL_ALGO_INIT:
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            break;
        case SENSOR_CTRL_ALGO_PROCESS:
            break;
        case SENSOR_CTRL_SET_FUNC:
            break;
        case SENSOR_CTRL_EXEC_CALIBRATION:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = qmi8658_gyro_exec_calibration(dev, arg);
            break;
        case SENSOR_CTRL_SET_CALIBRATION_DATA:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = qmi8658_gyro_set_calibration_data(dev, arg);
            break;
        case SENSOR_CTRL_SUSPEND:
            break;
        default:
            break;
    }

    return ret;
}

static const SensorOps qmi8658_accel_ops = {
    .init = qmi8658_init,
    .io_read_data = qmi8658_accel_io_read_data,
    .control = qmi8658_accel_control,
};

static const SensorOps qmi8658_gyro_ops = {
    .init = qmi8658_init,
    .io_read_data = qmi8658_gyro_io_read_data,
    .control = qmi8658_gyro_control,
};

const SensorHardWareInfo qmi8658_hw_info = {
    .i2c_dev = G_SENSOR_I2C_INDEX,
    .slave_addr = QMI8658_I2C_ADDR,
    .gpio_irq_1 = G_SENSOR_GPIO_INT1,
    .gpio_irq_2 = G_SENSOR_GPIO_INT2,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = QMI8658_FIFO_MAX,
    .chip_id = QMI8658_CHIP_ID,
};

static SensorInfo qmi8658_accel_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = SAMPLE_RANGE_32G,
    .senstive = 2048,
    .hardware_info = &qmi8658_hw_info,
};

static SensorInfo qmi8658_gyro_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = QMI8658_2048DPS,
    .senstive = 16,
    .hardware_info = &qmi8658_hw_info,
};

SensorDevice qmi8658_accel_sensor = {
    .ops = &qmi8658_accel_ops,
    .name = "qmi8658_accel",
    .tag = TAG_ACCEL,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &qmi8658_accel_info,
    .polling_timer = NULL,
    .polling_period = 0,
    .polling_timer_callback = NULL,
    .hardware_info = (void *)get_qmi8658_hardware_info,
};

SensorDevice qmi8658_gyro_sensor = {
    .ops = &qmi8658_gyro_ops,
    .name = "qmi8658_gyro",
    .tag = TAG_GYRO,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &qmi8658_gyro_info,
    .polling_timer = NULL,
    .polling_period = 0,
    .polling_timer_callback = NULL,
    .hardware_info = (void *)get_qmi8658_hardware_info,
};

