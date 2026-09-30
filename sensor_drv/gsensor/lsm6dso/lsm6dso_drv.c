#include "lsm6dso_drv.h"
#include "lsm6dso_reg.h"

#ifdef CONFIG_GSENSOR_USE_SPI
#include "accel_sensor_list.h"
#endif

#ifdef USE_GSENSOR_LSM6DSO

#define LSM6DSO_CALIBRATION_COUNT 100
static int16_t accel_offset_x = 0;
static int16_t accel_offset_y = 0;
static int16_t accel_offset_z = 0;

static int16_t gyro_offset_x = 0;
static int16_t gyro_offset_y = 0;
static int16_t gyro_offset_z = 0;

#define GYRO_TEMP_BUF_SIZE  1024

static stmdev_ctx_t dev_ctx;
static uint8_t lsm6dso_has_init = 0;

/* 用于保存当前的gsensor的采样率，gyro的采样率需要和gsensor的采样率保持一致 */
static uint32_t cur_gsensor_odr;

//static float angular_rate_mdps[3];

//static axis3bit16_t fifo_data_raw_acceleration;
//static axis3bit16_t fifo_data_raw_angular_rate;

#undef LOG_TAG
#define LOG_TAG "lsm6dso"

static char gyro_temp_data_buf[GYRO_TEMP_BUF_SIZE];
static tsrb_t gyro_temp_data_rb;

static gsensor_support_hardware_info_t lsm6dso_hardware_info = {
    .support_hardware_step = (HW_STEP && HW_STEP_EN),
    .support_hardware_orientation = (HW_ORIENTATION && HW_ORIENTATION_EN),
};

//#define MAGIC_GUARD_CHECK_FUNCTION_ENABLE           /* 使能“魔数”检测功能，如果不需要使能可以将此宏控关闭 */
#define GSENSOR_DMA_BUF_USE_STACK_MEMORY_REGION   /* 使用栈内空间接收DMA数据，若注释掉该宏控则使用全局数组接收DMA数据 */

#ifdef MAGIC_GUARD_CHECK_FUNCTION_ENABLE
#define GUARD_MAGIC       0xAA /* “魔数”检测，debug查看栈内容是否在i2c dma传输之后被破坏，抓住“第一现场” */
#define STACK_GUARD_SIZE  64   /* 默认检测64 bytes size guard值 */
#endif

#ifndef GSENSOR_DMA_BUF_USE_STACK_MEMORY_REGION
#define ACC_BUF_LEN       LSM6DSO_FIFO_MAX * 7  /* 一组原始数据占用7个字节 */
static uint8_t raw_buf[ACC_BUF_LEN] __attribute__((aligned(32)));
#endif

gsensor_support_hardware_info_t *get_lsm6dso_hardware_info(void)
{
    return &lsm6dso_hardware_info;
}

stmdev_ctx_t *get_stmdev_ctx(void)
{
    return &dev_ctx;
}

/*------------------------------------------------------------------------------------*/
/** driver private interface functions **/
int32_t lsm6dso_write(void *handle, uint8_t reg, const uint8_t *bufp,
                             uint16_t len)
{
    int ret = 0;

    (void)handle;
#ifdef CONFIG_GSENSOR_USE_SPI
    ret = sensor_spi_write(gsensor_spi_info_get(), reg, bufp, len);
#else
    ret = sensor_i2c_write(lsm6dso_accel_sensor.info->hardware_info->i2c_dev, LSM6DSO_FORWARD_SLAVE_ADDR, reg, (uint8_t *)bufp, len);
#endif

    return ret;
}

int32_t lsm6dso_read(void *handle, uint8_t reg, uint8_t *bufp,
                            uint16_t len)
{
    int ret = 0;

    (void)handle;
#ifdef CONFIG_GSENSOR_USE_SPI
    ret = sensor_spi_read(gsensor_spi_info_get(), reg, bufp, len);
#else
    ret = sensor_i2c_read(lsm6dso_accel_sensor.info->hardware_info->i2c_dev, LSM6DSO_FORWARD_SLAVE_ADDR, reg, (uint8_t *)bufp, len);
#endif

    return ret;
}

uint8_t get_l6smdso_has_inited(void)
{
    return lsm6dso_has_init;
}

uint16_t get_lsm6dso_accel_sample_range(SensorDevice *dev)
{
    uint16_t sample_range = LSM6DSOX_16g;

    if (!dev) {
        return sample_range;
    }

    /* SAMPLE_RANGE_4G表示从正2G到负2G的范围值, LSM6DSOX_2g表示±2G */
    switch (dev->info->sample_range) {
        case SAMPLE_RANGE_4G:
            sample_range = LSM6DSOX_2g;
            break;
        case SAMPLE_RANGE_8G:
            sample_range = LSM6DSOX_4g;
            break;
        case SAMPLE_RANGE_16G:
            sample_range = LSM6DSOX_8g;
            break;
        case SAMPLE_RANGE_32G:
            sample_range = LSM6DSOX_16g; /* 当寄存器设置为±16G时，对应采样范围值为32G */
            break;
        default:
            break;
    }

    return sample_range;
}

static uint32_t lsm6so_fifo_read(SensorDevice *dev)
{
    uint64_t cur_time_ns = 0;
    int32_t ret = 0;
    uint16_t data_number = 0;
    uint16_t i = 0; /* i与data_number应为同类型数据，当data_number等于256时，如果i为uint8_t类型最大值为255将在下面的for循环进行无限循环 */
    SensorDevice *gyro_dev = NULL;
    uint16_t expected_data_num = 0;

    struct sensor_dat_point_t *accel_dst_buf = NULL;
    axis3bit16_t fifo_data_temp;
    uint8_t reg_tag = 0;

    ret = lsm6dsox_fifo_data_level_get(&dev_ctx, &data_number);
    if (ret || (0 == data_number)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_data_level_get failed ret = 0x%x", ret);
        return IOT_ERR_S_FAILURE;
    }

    //watermark 10/20/30 <= 256组数据, 过了水线会来中断。如果不及时读走。硬件也可以继续填充数据。haps测试，cpu是实际板子的1/10， 如果device的采样比较高。fifo来不及读走。
    if (data_number > LSM6DSO_FIFO_MAX - 1) {
        ret = lsm6dsox_reset_set(&dev_ctx, 1);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_data lsm6dsox_reset_set failed\n");
        }

        return IOT_ERR_S_FAILURE;
    }

    /* accel目前可能设置的fifo水位值为10,20,30。gyro可能设置的fifo水位值也为10,20,30。
     * 由于accel的数据和gyro的数据都同时存到fifo中。理论上一次中断触发时fifo中存储的数据组数会达到60。
     * 每组数据大小为7byte。那一次性读取数据的byte会达到60 * 7 = 420。将raw_buf空间大小变为2倍size为了避免可能出现的i2c dma刷cache导致栈内数据被破坏的问题。
     */
    int data_size = data_number * sizeof(lsm6dso_fifo_data_t);
#ifdef GSENSOR_DMA_BUF_USE_STACK_MEMORY_REGION
    int buf_size = round_up(data_size, __DMA_ALIGNED_LINE_SIZE);
    uint8_t raw_buf[buf_size] __attribute__((aligned(32))); /* byte0:tag byte1 -byte7 is x, y, z data */
#endif
    lsm6dso_fifo_data_t *data_p = (lsm6dso_fifo_data_t *)raw_buf;

#ifdef MAGIC_GUARD_CHECK_FUNCTION_ENABLE
    memset(raw_buf, GUARD_MAGIC, sizeof(raw_buf)); /* 将raw_buf内数据全部初始化为“魔数”值0xAA */
#endif

    accel_dst_buf = dev->data_buf;
    dev->data_len = 0;
    update_sensor_dev_interval_time(dev, data_number);

    /* fifo必须一次命令读完数据,    不要一个个读，会增加醒来的时间，增加功耗。性能提升要减少i2c的命令 */
    ret = lsm6dsox_read_reg(&dev_ctx, LSM6DSOX_FIFO_DATA_OUT_TAG, raw_buf, data_size);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_data LSM6DSOX_FIFO_DATA_OUT_TAG failed\n");
        return IOT_ERR_S_FAILURE;
    }

#ifdef MAGIC_GUARD_CHECK_FUNCTION_ENABLE
    uint8_t *p = raw_buf;
    p += data_size;
    /* 检测raw_buf内i2c数据后面的数据是否被改写，如果申请的buf剩余空间大于64就使用64，如果小于64就使用实际剩余buf空间大小  */
    uint32_t remain_buf_size = sizeof(raw_buf) - data_size;
    uint32_t check_count = remain_buf_size > STACK_GUARD_SIZE ? STACK_GUARD_SIZE : remain_buf_size;
    for (uint8_t i = 0; i < check_count; i++) {
        if (*p != GUARD_MAGIC) {
            assert(0);
        }
        p++;
    }
#endif

    cur_time_ns = dev->new_timestamp - data_number * dev->interval_time;

    /* 如果data_number小于理论设置的水线值，表明可能存在提前中断的情况，重置interval_time为理论值 */
    gyro_dev = get_sensor_device(TAG_GYRO);
    if (sensor_is_open_or_close(gyro_dev)) {
        expected_data_num = dev->info->fifo_wm * 2;
    } else {
        expected_data_num = dev->info->fifo_wm;
    }
    if (data_number < expected_data_num) {
        if (dev->tag == TAG_ACCEL) {
            /* accel实际的频率为26HZ 52HZ*/
            dev->interval_time = 1000000000 / (dev->info->odr + dev->info->odr / 25); /* 单位ns */
        }
        else {
            dev->interval_time = 1000000000 / dev->info->odr; /* 单位ns */
        }
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "lsm6dso %llu %u %u %lu %llu %llu\n",
                                                 cur_time_ns,
                                                 data_number,
                                                 expected_data_num,
                                                 dev->info->fifo_wm,
                                                 dev->interval_time,
                                                 dev->new_timestamp);
    }

    for (i = 0; i < data_number; i++) {
        reg_tag = (data_p->reg_tag & FIFO_DATA_OUT_TAG_MASK) >> 3;

        switch (reg_tag) {
            case LSM6DSOX_XL_NC_TAG:
                //转换轴向，贴片的位置有时候不正。
                gsensor_adjust_axis_direction(TAG_ACCEL, data_p->x - accel_offset_x, data_p->y - accel_offset_y, \
                                              data_p->z - accel_offset_z, \
                                              &fifo_data_temp.i16bit[0], &fifo_data_temp.i16bit[1], &fifo_data_temp.i16bit[2]);

                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Acceleration [mg]:%f\t%f\t%f",
                                 fifo_data_temp.i16bit[0], fifo_data_temp.i16bit[1], fifo_data_temp.i16bit[2]);

                accel_dst_buf->timestamp = cur_time_ns;
                accel_dst_buf->axis = TripleAxisSensorEvent;
                accel_dst_buf->x = (float)fifo_data_temp.i16bit[0];
                accel_dst_buf->y = (float)fifo_data_temp.i16bit[1];
                accel_dst_buf->z = (float)fifo_data_temp.i16bit[2];

                accel_dst_buf++;
                dev->data_len++;
                cur_time_ns += dev->interval_time;
                break;

            case LSM6DSOX_GYRO_NC_TAG:

                gsensor_adjust_axis_direction(TAG_GYRO, \
                                              data_p->x - gyro_offset_x, data_p->y - gyro_offset_y, data_p->z - gyro_offset_z, \
                                              &fifo_data_temp.i16bit[0], &fifo_data_temp.i16bit[1], &fifo_data_temp.i16bit[2]);

#ifdef A_G_DATA_ALTERNATING_INPUT
                //目前不用
                accel_dst_buf->x = lsm6dsox_from_fs2000_to_rad(fifo_data_temp.i16bit[0]);
                accel_dst_buf->y = lsm6dsox_from_fs2000_to_rad(fifo_data_temp.i16bit[1]);
                accel_dst_buf->z = lsm6dsox_from_fs2000_to_rad(fifo_data_temp.i16bit[2]);
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Angular rate [mdps]:%4f\t%4f\t%4f",
                                 accel_dst_buf->x, accel_dst_buf->y, accel_dst_buf->z);

                accel_dst_buf->timestamp = cur_time_ns;
                accel_dst_buf->axis = TripleAxisGyroscope;

                accel_dst_buf++;
                dev->data_len++;
#else
                struct sensor_dat_point_t gyro_points;
                gyro_points.x = lsm6dsox_from_fs2000_to_rad(fifo_data_temp.i16bit[0]);
                gyro_points.y = lsm6dsox_from_fs2000_to_rad(fifo_data_temp.i16bit[1]);
                gyro_points.z = lsm6dsox_from_fs2000_to_rad(fifo_data_temp.i16bit[2]);
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Angular rate [mdps]:%4f\t%4f\t%4f",
                                 gyro_points.x, gyro_points.y, gyro_points.z);

                gyro_points.timestamp = cur_time_ns;
                gyro_points.axis = TripleAxisGyroscope;

                tsrb_add(&gyro_temp_data_rb, (const char *)&gyro_points, sizeof(struct sensor_dat_point_t));
#endif
                break;
            case LSM6DSOX_TEMPERATURE_TAG:
                break;
        }
        data_p++;
    }
    dev->old_timestamp = cur_time_ns;

    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dso_accel_set_power(SensorDevice *dev, uint8_t on)
{
    (void)dev;
    int ret = 0;

    if (on) {

        ret = lsm6dsox_reset_set(&dev_ctx, 1);
        if (ret) {
            return IOT_ERR_S_FAILURE;
        }

        /* low power 模式 gsensor只支持12HZ-52HZ区间的odr配置 normal mode支持到104Hz-208HZ */
        /* high-performance mode support 12.5hz- 6.66khz */
        ret = lsm6dsox_xl_power_mode_set(&dev_ctx, LSM6DSOX_LOW_NORMAL_POWER_MD);

        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dsox_xl_power_mode_set failed ret = 0x%x", ret);
            return IOT_ERR_S_FAILURE;
        }
    }
    else {
        dev->old_timestamp = 0;
        ret = lsm6dsox_xl_data_rate_set(&dev_ctx, LSM6DSOX_XL_ODR_OFF);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_xl_data_rate_set failed ret = 0x%x", ret);
            return IOT_ERR_S_FAILURE;
        }
        ret = lsm6dsox_fifo_xl_batch_set(&dev_ctx, LSM6DSOX_XL_NOT_BATCHED);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_xl_batch_set failed ret = 0x%x", ret);
            return IOT_ERR_S_FAILURE;
        }
    }

    return IOT_ERR_SUCCESS;
}

static int32_t lsm6dso_set_polling_mode(SensorDevice *sensor)
{
    (void)sensor;
    int ret = 0;

    ret = lsm6dsox_fifo_mode_set(&dev_ctx, LSM6DSOX_BYPASS_MODE);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_mode_set failed ret = 0x%x", ret);
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dso_accel_set_fifo_mode(SensorDevice *sensor)
{
    int ret = 0;
    lsm6dsox_pin_int1_route_t int1_route;

    memset(&int1_route, 0x0, sizeof(lsm6dsox_pin_int1_route_t));

    ret = lsm6dsox_fifo_mode_set(&dev_ctx, LSM6DSOX_FIFO_MODE);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_mode_set failed ret = 0x%x", ret);
        return IOT_ERR_S_FAILURE;
    }

    ret = lsm6dsox_fifo_watermark_set(&dev_ctx, sensor->info->fifo_wm); /* accel + gyro */
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_write_reg LSM6DSO_FIFO_CTRL1 failed ret = 0x%x", ret);
        return IOT_ERR_S_FAILURE;
    }
    ret = lsm6dsox_pin_int1_route_get(&dev_ctx, &int1_route);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_write_reg lsm6dso_pin_int1_route_get failed ret = 0x%x\n", ret);
        return IOT_ERR_S_FAILURE;
    }

    int1_route.fifo_th = 1;
    int1_route.fifo_full = 1;
    int1_route.fifo_ovr = 1;
    ret = lsm6dsox_pin_int1_route_set(&dev_ctx, int1_route);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_write_reg LSM6DSO_INT1_CTRL failed ret = 0x%x", ret);
        return IOT_ERR_S_FAILURE;
    }

    ret = lsm6dsox_pin_polarity_set(&dev_ctx, LSM6DSOX_ACTIVE_HIGH);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_write_reg LSM6DSO_CTRL3_C failed ret = 0x%x", ret);
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dso_accel_set_mode(SensorDevice *sensor)
{
    int ret = 0;

    switch (sensor->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = lsm6dso_set_polling_mode(sensor);
            break;
        case SENSOR_FIFO_MODE:
            ret = lsm6dso_accel_set_fifo_mode(sensor);
            break;
        case SENSOR_ANYMOTION_INT:

            break;
        default:
            break;
    }

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso accel set mode error");
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t lsm6dso_accel_set_range(SensorDevice *sensor)
{
    int ret = 0;

    /* Set full scale */
    ret = lsm6dsox_xl_full_scale_set(&dev_ctx, get_lsm6dso_accel_sample_range(sensor));

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_xl_full_scale_set failed ret = 0x%x", ret);
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t lsm6dso_accel_set_odr(SensorDevice *sensor)
{
    int ret = 0;

    /* Set Output Data Rate */
    switch (sensor->info->odr) {
        case SENSOR_SAMPLING_FREQUENCY_10HZ:
            ret = lsm6dsox_xl_data_rate_set(&dev_ctx, LSM6DSOX_XL_ODR_12Hz5);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_xl_data_rate_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }

            ret = lsm6dsox_fifo_xl_batch_set(&dev_ctx, LSM6DSOX_XL_BATCHED_AT_12Hz5);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_xl_batch_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }
            break;

        case SENSOR_SAMPLING_FREQUENCY_25HZ:
            ret = lsm6dsox_xl_data_rate_set(&dev_ctx, LSM6DSOX_XL_ODR_26Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_xl_data_rate_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }

            ret = lsm6dsox_fifo_xl_batch_set(&dev_ctx, LSM6DSOX_XL_BATCHED_AT_26Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_xl_batch_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }
            break;
        case SENSOR_SAMPLING_FREQUENCY_50HZ:
            ret = lsm6dsox_xl_data_rate_set(&dev_ctx, LSM6DSOX_XL_ODR_52Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_xl_data_rate_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }

            ret = lsm6dsox_fifo_xl_batch_set(&dev_ctx, LSM6DSOX_XL_BATCHED_AT_52Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_xl_batch_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }
            break;
        case SENSOR_SAMPLING_FREQUENCY_100HZ:
            ret = lsm6dsox_xl_data_rate_set(&dev_ctx, LSM6DSOX_XL_ODR_104Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_xl_data_rate_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }

            ret = lsm6dsox_fifo_xl_batch_set(&dev_ctx, LSM6DSOX_XL_BATCHED_AT_104Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_xl_batch_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }
            break;
        default:
            ret = lsm6dsox_xl_data_rate_set(&dev_ctx, LSM6DSOX_XL_ODR_26Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_xl_data_rate_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }

            ret = lsm6dsox_fifo_xl_batch_set(&dev_ctx, LSM6DSOX_XL_BATCHED_AT_26Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_xl_batch_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }
            break;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t lsm6dso_accel_exec_calibration(SensorDevice *dev, void *arg)
{
    int16_t tmp_data[3] = { 0 };
    uint8_t i = 0;
    int16_t xyz[3];
    int32_t totalx = 0, totaly = 0, totalz = 0;
    int ret = 0;
    uint8_t last_work_mode = SENSOR_FIFO_MODE;

    //int16_t offset_array[3];

    /* use 100 counter data to caculate offset */
    uint8_t read_data_count = LSM6DSO_CALIBRATION_COUNT;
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
            lsm6dso_accel_set_mode(dev);
            gsensor_monitor_timer_stop();
            goto read_data;
        }
    }

    /* open lsm6dso sensor and get sensistive start */
    lsm6dso_accel_set_power(dev, 1);
    lsm6dso_accel_set_range(dev);
    lsm6dso_accel_set_odr(dev);
    /* open lsm6dso sensor and get sensistive end */
read_data:
    for (i = 0; i < LSM6DSO_CALIBRATION_COUNT; i++) {
        ret = lsm6dsox_acceleration_raw_get(&dev_ctx, tmp_data);
        if (ret) {
            printf("%s read i2c failed\n", __func__);
            goto error;
        }

        /* if read data is invalid, drop the data*/
        if (!tmp_data[2]) {
            read_data_count--;
            sensor_delay_ms(20);
            continue;
        }

        totalx += (int32_t)tmp_data[0];
        totaly += (int32_t)tmp_data[1];
        totalz += (int32_t)tmp_data[2];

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

    printf("%s offset_x = %d, offset_y = %d, offset_z = %d", __func__, accel_offset_x, accel_offset_y, accel_offset_z);
    //offset_array[0] = accel_offset_x;
    //offset_array[1] = accel_offset_y;
    //offset_array[2] = accel_offset_z;

    sensor_calibration_data.offset_x = accel_offset_x;
    sensor_calibration_data.offset_y = accel_offset_y;
    sensor_calibration_data.offset_z = accel_offset_z;

    ret = lsm6dsox_acceleration_raw_get(&dev_ctx, tmp_data);
    xyz[0] = tmp_data[0];
    xyz[1] = tmp_data[1];
    xyz[2] = tmp_data[2];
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
        lsm6dso_accel_set_mode(dev);
    }

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t lsm6dso_accel_exec_selftest(SensorDevice *dev, void *arg)
{
    int16_t front_data[3] = { 0 };
    int16_t back_data[3] = { 0 };
    int ret = 0;
    uint8_t last_work_mode = SENSOR_FIFO_MODE;
    Sensor_Self_Test_Result result = {LSM6DSO_ID, 0};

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
            lsm6dso_accel_set_mode(dev);
            gsensor_monitor_timer_stop();
            goto read_data;
        }
    }

    /* open lsm6dso sensor and get sensistive start */
    lsm6dso_accel_set_power(dev, 1);
    lsm6dso_accel_set_range(dev);
    lsm6dso_accel_set_odr(dev);
    /* open lsm6dso sensor and get sensistive end */
read_data:
    ret = lsm6dsox_acceleration_raw_get(&dev_ctx, front_data);
    if (ret) {
        printf("%s read i2c failed\n", __func__);
        goto error;
    }
    printf("accel selftest positive front x = %d, y = %d, z = %d\n", front_data[0], front_data[1], front_data[2]);

    ret = lsm6dsox_xl_self_test_set(&dev_ctx, LSM6DSOX_XL_ST_POSITIVE);
    if (ret) {
        printf("%s lsm6dsox_xl_self_test_set i2c failed\n", __func__);
        goto error;
    }
    sensor_delay_ms(100);

    ret = lsm6dsox_acceleration_raw_get(&dev_ctx, back_data);
    if (ret) {
        printf("%s read i2c failed\n", __func__);
        goto error;
    }
    printf("accel selftest positive back x = %d, y = %d, z = %d\n", back_data[0], back_data[1], back_data[2]);

    if ((back_data[0] > front_data[0]) && (back_data[1] > front_data[1]) && (back_data[2] > front_data[2])) {
        result.success = 1;
    }
    else {
        goto error;
    }

    ret = lsm6dsox_acceleration_raw_get(&dev_ctx, front_data);
    if (ret) {
        printf("%s read i2c failed\n", __func__);
        goto error;
    }
    printf("accel selftest negative front x = %d, y = %d, z = %d\n", front_data[0], front_data[1], front_data[2]);

    ret = lsm6dsox_xl_self_test_set(&dev_ctx, LSM6DSOX_XL_ST_NEGATIVE);
    if (ret) {
        printf("%s lsm6dsox_xl_self_test_set i2c failed\n", __func__);
        goto error;
    }
    sensor_delay_ms(100);

    ret = lsm6dsox_acceleration_raw_get(&dev_ctx, back_data);
    if (ret) {
        printf("%s read i2c failed\n", __func__);
        goto error;
    }
    printf("accel selftest negative back x = %d, y = %d, z = %d\n", back_data[0], back_data[1], back_data[2]);

    if ((back_data[0] < front_data[0]) && (back_data[1] < front_data[1]) && (back_data[2] < front_data[2])) {
        result.success = 1;
    }
    else {
        goto error;
    }
    memcpy(arg, (void *)&result, sizeof(Sensor_Self_Test_Result));

    ret = lsm6dsox_xl_self_test_set(&dev_ctx, LSM6DSOX_XL_ST_DISABLE);
    if (ret) {
        printf("%s lsm6dsox_xl_self_test_set disable i2c failed\n", __func__);
    }

    /* 恢复sensor之前的工作模式 */
    if (dev->state & SENSOR_OPEN) {
        dev->info->work_mode = last_work_mode;
        lsm6dso_accel_set_mode(dev);
    }

    return IOT_ERR_SUCCESS;
error:

    ret = lsm6dsox_xl_self_test_set(&dev_ctx, LSM6DSOX_XL_ST_DISABLE);
    if (ret) {
        printf("%s lsm6dsox_xl_self_test_set disable i2c failed\n", __func__);
    }

    result.success = 0;
    memcpy(arg, (void *)&result, sizeof(Sensor_Self_Test_Result));

    /* 恢复sensor之前的工作模式 */
    if (dev->state & SENSOR_OPEN) {
        dev->info->work_mode = last_work_mode;
        lsm6dso_accel_set_mode(dev);
    }

    return IOT_ERR_S_FAILURE;
}

static int32_t lsm6dso_accel_set_calibration_data(SensorDevice *dev, void *arg)
{
    (void)dev;
    Sensor_Calibration_Data *data = (Sensor_Calibration_Data *)arg;
    if (data) {
        accel_offset_x = data->offset_x;
        accel_offset_y = data->offset_y;
        accel_offset_z = data->offset_z;
    }
    printf("lsm6dso_accel set calibration data,x = %d, y = %d, z = %d\n", accel_offset_x, accel_offset_y, accel_offset_z);

    return 0;
}

static int32_t lsm6dso_gyro_set_fifo_mode(SensorDevice *sensor)
{
    int ret = 0;

    ret = lsm6dsox_fifo_watermark_set(&dev_ctx, sensor->info->fifo_wm * 2); /* accel + gyro */
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_write_reg LSM6DSO_FIFO_CTRL1 failed ret = 0x%x", ret);
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dso_gyro_set_power(SensorDevice *dev, uint8_t on)
{
    int ret = 0;

    if (on) {
        /* low power 模式 gyro sensor只支持12HZ-52HZ区间的odr配置, normal mode支持到104Hz-208HZ  */
        /* high-performance mode support 12.5hz- 6.66khz */
        ret = lsm6dsox_gy_power_mode_set(&dev_ctx, LSM6DSOX_GY_NORMAL);

        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dsox_gy_power_mode_set failed ret = 0x%x", ret);
            return IOT_ERR_S_FAILURE;
        }
    }
    else {
        ret = lsm6dsox_gy_data_rate_set(&dev_ctx, LSM6DSOX_GY_ODR_OFF);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_gy_data_rate_set failed ret = 0x%x", ret);
            return IOT_ERR_S_FAILURE;
        }

        ret = lsm6dsox_fifo_gy_batch_set(&dev_ctx, LSM6DSOX_GY_NOT_BATCHED);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_gy_batch_set failed ret = 0x%x", ret);
            return IOT_ERR_S_FAILURE;
        }

        ret = lsm6dsox_fifo_watermark_set(&dev_ctx, dev->info->fifo_wm); /* only accel */
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_write_reg LSM6DSO_FIFO_CTRL1 failed ret = 0x%x", ret);
            return IOT_ERR_S_FAILURE;
        }

        return IOT_ERR_S_SUCCESS;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t lsm6dso_gyro_set_mode(SensorDevice *sensor)
{
    int ret = 0;

    switch (sensor->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = lsm6dso_set_polling_mode(sensor);
            break;
        case SENSOR_FIFO_MODE:
            ret = lsm6dso_gyro_set_fifo_mode(sensor);
            break;
        case SENSOR_ANYMOTION_INT:

            break;
        default:
            break;
    }

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso gyro set mode error");
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t lsm6dso_gyro_set_range(SensorDevice *sensor)
{
    int ret = 0;

    ret = lsm6dsox_gy_full_scale_set(&dev_ctx, sensor->info->sample_range);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_gy_full_scale_set failed ret = 0x%x", ret);
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t lsm6dso_gyro_set_odr(SensorDevice *sensor)
{
    int ret = 0;

    switch (sensor->info->odr) {
        case SENSOR_SAMPLING_FREQUENCY_10HZ:
            ret = lsm6dsox_gy_data_rate_set(&dev_ctx, LSM6DSOX_GY_ODR_12Hz5);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_gy_data_rate_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }

            ret = lsm6dsox_fifo_gy_batch_set(&dev_ctx, LSM6DSOX_GY_BATCHED_AT_12Hz5);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_gy_batch_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }
            break;
        case SENSOR_SAMPLING_FREQUENCY_25HZ:
            ret = lsm6dsox_gy_data_rate_set(&dev_ctx, LSM6DSOX_GY_ODR_26Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_gy_data_rate_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }

            ret = lsm6dsox_fifo_gy_batch_set(&dev_ctx, LSM6DSOX_GY_BATCHED_AT_26Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_gy_batch_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }
            break;
        case SENSOR_SAMPLING_FREQUENCY_50HZ:
            ret = lsm6dsox_gy_data_rate_set(&dev_ctx, LSM6DSOX_GY_ODR_52Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_gy_data_rate_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }

            ret = lsm6dsox_fifo_gy_batch_set(&dev_ctx, LSM6DSOX_GY_BATCHED_AT_52Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_gy_batch_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }
            break;
        case SENSOR_SAMPLING_FREQUENCY_100HZ:
            ret = lsm6dsox_gy_data_rate_set(&dev_ctx, LSM6DSOX_GY_ODR_104Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_gy_data_rate_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }

            ret = lsm6dsox_fifo_gy_batch_set(&dev_ctx, LSM6DSOX_GY_BATCHED_AT_104Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_gy_batch_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }
            break;
        default:
            ret = lsm6dsox_gy_data_rate_set(&dev_ctx, LSM6DSOX_GY_ODR_26Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_gy_data_rate_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }

            ret = lsm6dsox_fifo_gy_batch_set(&dev_ctx, LSM6DSOX_GY_BATCHED_AT_26Hz);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_fifo_gy_batch_set failed ret = 0x%x", ret);
                return IOT_ERR_S_FAILURE;
            }
            break;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t lsm6dso_gyro_exec_calibration(SensorDevice *dev, void *arg)
{
    int16_t tmp_data[3] = { 0 };
    uint8_t i = 0;
    int16_t xyz[3];
    int32_t totalx = 0, totaly = 0, totalz = 0;
    int ret = 0;
    uint8_t last_work_mode = SENSOR_FIFO_MODE;
    //int16_t offset_array[3];

    /* use 100 counter data to caculate offset */
    uint8_t read_data_count = LSM6DSO_CALIBRATION_COUNT;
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
            lsm6dso_gyro_set_mode(dev);
            gsensor_monitor_timer_stop();
            goto read_data;
        }
    }

    /* open lsm6dso sensor and get sensistive start */
    lsm6dso_gyro_set_power(dev, 1);
    lsm6dso_gyro_set_range(dev);
    lsm6dso_gyro_set_odr(dev);
    /* open lsm6dso sensor and get sensistive end */
read_data:
    for (i = 0; i < LSM6DSO_CALIBRATION_COUNT; i++) {
        ret = lsm6dsox_angular_rate_raw_get(&dev_ctx, tmp_data);
        if (ret) {
            printf("%s read i2c failed\n", __func__);
            goto error;
        }

        /* if read data is invalid, drop the data*/
        if (!tmp_data[2]) {
            read_data_count--;
            sensor_delay_ms(20);
            continue;
        }

        totalx += (int32_t)tmp_data[0];
        totaly += (int32_t)tmp_data[1];
        totalz += (int32_t)tmp_data[2];

        sensor_delay_ms(20);
    }
    gyro_offset_x = (int16_t)(totalx / read_data_count);
    gyro_offset_y = (int16_t)(totaly / read_data_count);
    gyro_offset_z = (int16_t)(totalz / read_data_count);

    printf("%s offset_x = %d, offset_y = %d, offset_z = %d", __func__, gyro_offset_x, gyro_offset_y, gyro_offset_z);
    //offset_array[0] = gyro_offset_x;
    //offset_array[1] = gyro_offset_y;
    //offset_array[2] = gyro_offset_z;

    sensor_calibration_data.offset_x = gyro_offset_x;
    sensor_calibration_data.offset_y = gyro_offset_y;
    sensor_calibration_data.offset_z = gyro_offset_z;

    ret = lsm6dsox_angular_rate_raw_get(&dev_ctx, tmp_data);
    xyz[0] = tmp_data[0];
    xyz[1] = tmp_data[1];
    xyz[2] = tmp_data[2];
    xyz[0] -= gyro_offset_x;
    xyz[1] -= gyro_offset_y;
    xyz[2] -= gyro_offset_z;

    if (arg) {
        memcpy(arg, &sensor_calibration_data, sizeof(Sensor_Calibration_Data));
    }

    /* 恢复sensor之前的工作模式 */
    if (dev->state & SENSOR_OPEN) {
        dev->info->work_mode = last_work_mode;
        lsm6dso_gyro_set_mode(dev);
    }

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t lsm6dso_gyro_exec_selftest(SensorDevice *dev, void *arg)
{
    int16_t front_data[3] = { 0 };
    int16_t back_data[3] = { 0 };
    int ret = 0;
    uint8_t last_work_mode = SENSOR_FIFO_MODE;
    Sensor_Self_Test_Result result = {LSM6DSO_ID, 0};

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
            lsm6dso_gyro_set_mode(dev);
            gsensor_monitor_timer_stop();
            goto read_data;
        }
    }

    /* open lsm6dso sensor and get sensistive start */
    lsm6dso_gyro_set_power(dev, 1);
    lsm6dso_gyro_set_range(dev);
    lsm6dso_gyro_set_odr(dev);
    /* open lsm6dso sensor and get sensistive end */
read_data:
    ret = lsm6dsox_angular_rate_raw_get(&dev_ctx, front_data);
    if (ret) {
        printf("%s read i2c failed\n", __func__);
        goto error;
    }
    printf("gyro selftest positive front x = %d, y = %d, z = %d\n", front_data[0], front_data[1], front_data[2]);

    ret = lsm6dsox_gy_self_test_set(&dev_ctx, LSM6DSOX_GY_ST_POSITIVE);
    if (ret) {
        printf("%s lsm6dsox_gy_self_test_set i2c failed\n", __func__);
        goto error;
    }
    sensor_delay_ms(100);

    ret = lsm6dsox_angular_rate_raw_get(&dev_ctx, back_data);
    if (ret) {
        printf("%s read i2c failed\n", __func__);
        goto error;
    }
    printf("gyro selftest positive back x = %d, y = %d, z = %d\n", back_data[0], back_data[1], back_data[2]);

    if ((back_data[0] > front_data[0]) && (back_data[1] > front_data[1]) && (back_data[2] > front_data[2])) {
        result.success = 1;
    }
    else {
        goto error;
    }

    ret = lsm6dsox_angular_rate_raw_get(&dev_ctx, front_data);
    if (ret) {
        printf("%s read i2c failed\n", __func__);
        goto error;
    }
    printf("gyro selftest negative front x = %d, y = %d, z = %d\n", front_data[0], front_data[1], front_data[2]);

    ret = lsm6dsox_gy_self_test_set(&dev_ctx, LSM6DSOX_GY_ST_NEGATIVE);
    if (ret) {
        printf("%s lsm6dsox_gy_self_test_set i2c failed\n", __func__);
        goto error;
    }
    sensor_delay_ms(100);

    ret = lsm6dsox_angular_rate_raw_get(&dev_ctx, back_data);
    if (ret) {
        printf("%s read i2c failed\n", __func__);
        goto error;
    }
    printf("gyro selftest negative back x = %d, y = %d, z = %d\n", back_data[0], back_data[1], back_data[2]);
    if ((back_data[0] < front_data[0]) && (back_data[1] < front_data[1]) && (back_data[2] < front_data[2])) {
        result.success = 1;
    }
    else {
        goto error;
    }
    memcpy(arg, (void *)&result, sizeof(Sensor_Self_Test_Result));

    /* 关闭self test配置 */
    ret = lsm6dsox_gy_self_test_set(&dev_ctx, LSM6DSOX_GY_ST_DISABLE);
    if (ret) {
        printf("%s lsm6dsox_gy_self_test_set disable i2c failed\n", __func__);
    }

    /* 恢复sensor之前的工作模式 */
    if (dev->state & SENSOR_OPEN) {
        dev->info->work_mode = last_work_mode;
        lsm6dso_gyro_set_mode(dev);
    }

    return IOT_ERR_SUCCESS;
error:

    /* 关闭self test配置 */
    ret = lsm6dsox_gy_self_test_set(&dev_ctx, LSM6DSOX_GY_ST_DISABLE);
    if (ret) {
        printf("%s lsm6dsox_gy_self_test_set disable i2c failed\n", __func__);
    }

    result.success = 0;
    memcpy(arg, (void *)&result, sizeof(Sensor_Self_Test_Result));

    /* 恢复sensor之前的工作模式 */
    if (dev->state & SENSOR_OPEN) {
        dev->info->work_mode = last_work_mode;
        lsm6dso_gyro_set_mode(dev);
    }

    return IOT_ERR_S_FAILURE;
}

static int32_t lsm6dso_gyro_set_calibration_data(SensorDevice *dev, void *arg)
{
    (void)dev;
    Sensor_Calibration_Data *data = (Sensor_Calibration_Data *)arg;
    if (data) {
        gyro_offset_x = data->offset_x;
        gyro_offset_y = data->offset_y;
        gyro_offset_z = data->offset_z;
    }
    printf("lsm6dso_gyro set calibration data,x = %d, y = %d, z = %d\n", gyro_offset_x, gyro_offset_y, gyro_offset_z);

    return 0;
}

static int32_t lsm6dso_accel_io_read_data(SensorDevice *dev)
{
    int ret = IOT_ERR_S_FAILURE;

    if (!dev) {
        return ret;
    }

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:

            break;
        case SENSOR_FIFO_MODE:
            ret = lsm6so_fifo_read(dev);
            break;
        case SENSOR_ANYMOTION_INT:

            break;
        default:
            break;
    }

    return ret;
}

static int32_t lsm6dso_gyro_io_read_data(SensorDevice *dev)
{
    int ret = 0;
    uint32_t gyro_data_count = 0;
    struct sensor_dat_point_t *gyro_data_buf = NULL;
    struct sensor_dat_point_t *p = NULL;

    if (!dev) {
        goto error;
    }

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:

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
            if (gyro_data_count <= LSM6DSO_FIFO_MAX) {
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

    return IOT_ERR_S_FAILURE;
}

static int32_t lsm6dso_accel_control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;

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
            ret = lsm6dso_accel_set_range(dev);
            dev->info->senstive = 2048;
            break;
        case SENSOR_CTRL_SET_ODR:
            /* sensor_open函数调用的时候gsensor_dynamic_adjustment_odr_and_fifo_watermark函数已经选择了最优的odr配置 */
            cur_gsensor_odr = dev->info->odr;
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_WARNING, "lsm6dso accel odr = %d \n", dev->info->odr);
            ret = lsm6dso_accel_set_odr(dev);
            break;
        case SENSOR_CTRL_SET_MODE:
            ret = lsm6dso_accel_set_mode(dev);
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = lsm6dso_accel_set_power(dev, *(uint8_t *)arg);
            break;
        case SENSOR_CTRL_SELF_TEST:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = lsm6dso_accel_exec_selftest(dev, arg);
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
            ret = lsm6dso_accel_exec_calibration(dev, arg);
            break;
        case SENSOR_CTRL_SET_CALIBRATION_DATA:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = lsm6dso_accel_set_calibration_data(dev, arg);
            break;
        case SENSOR_CTRL_SUSPEND:
            break;
        default:
            break;
    }

    return ret;
}

static int32_t lsm6dso_gyro_control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;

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
            (void)arg;
            ret = lsm6dso_gyro_set_range(dev);
            break;
        case SENSOR_CTRL_SET_ODR:
            dev->info->odr = cur_gsensor_odr; /* gyro的采样率需要和gsensor的采样率保持一致 */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_WARNING, "lsm6dso gyro odr = %d \n", dev->info->odr);
            ret = lsm6dso_gyro_set_odr(dev);
            break;
        case SENSOR_CTRL_SET_MODE:
            ret = lsm6dso_gyro_set_mode(dev);
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = lsm6dso_gyro_set_power(dev, *(uint8_t *)arg);
            break;
        case SENSOR_CTRL_SELF_TEST:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = lsm6dso_gyro_exec_selftest(dev, arg);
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
            ret = lsm6dso_gyro_exec_calibration(dev, arg);
            break;
        case SENSOR_CTRL_SET_CALIBRATION_DATA:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = lsm6dso_gyro_set_calibration_data(dev, arg);
            break;
        case SENSOR_CTRL_SUSPEND:
            break;
        default:
            break;
    }

    return ret;
}

static int32_t lsm6dso_init(SensorDevice *dev)
{
    int ret = 0;
    uint8_t retry = 3;
    uint8_t whoamI = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    dev_ctx.write_reg = lsm6dso_write;
    dev_ctx.read_reg = lsm6dso_read;
    dev_ctx.handle = NULL;

    if (lsm6dso_has_init) {
        return IOT_ERR_S_SUCCESS;
    }

    /* Check device ID */
    while (retry--) {
        lsm6dsox_device_id_get(&dev_ctx, &whoamI);
        if (whoamI == LSM6DSO_ID) {
            break;
        }
    }

    if (whoamI != LSM6DSO_ID) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso init fail, id = %d\n", whoamI);
        return IOT_ERR_S_FAILURE;
    }
    lsm6dso_has_init = 1;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_WARNING, "lsm6dso init success, id = %d\n", whoamI);

    ret = lsm6dsox_reset_set(&dev_ctx, 1);
    if (ret) {
        goto error;
    }

    /* Disable I3C interface */
    ret = lsm6dsox_i3c_disable_set(&dev_ctx, LSM6DSOX_I3C_DISABLE);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_i3c_disable_set failed ret = 0x%x", ret);
        goto error;
    }

    /* Enable Block Data Update */
    ret = lsm6dsox_block_data_update_set(&dev_ctx, PROPERTY_ENABLE);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_block_data_update_set failed ret = 0x%x", ret);
        goto error;
    }
    tsrb_init(&gyro_temp_data_rb, gyro_temp_data_buf, GYRO_TEMP_BUF_SIZE);

    return IOT_ERR_S_SUCCESS;

error:

    return IOT_ERR_S_FAILURE;
}

static const SensorOps lsm6dso_accel_ops = {
    .init = lsm6dso_init,
    .io_read_data = lsm6dso_accel_io_read_data,
    .control = lsm6dso_accel_control,
};

static const SensorOps lsm6dso_gyro_ops = {
    .init = lsm6dso_init,
    .io_read_data = lsm6dso_gyro_io_read_data,
    .control = lsm6dso_gyro_control,
};

const SensorHardWareInfo lsm6dso_hw_info = {
    .i2c_dev = G_SENSOR_I2C_INDEX,
    .slave_addr = LSM6DSO_FORWARD_SLAVE_ADDR,
    .pin_conf_index = 0,
    .gpio_irq_1 = G_SENSOR_GPIO_INT1,
    .gpio_irq_2 = G_SENSOR_GPIO_INT2,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = LSM6DSO_FIFO_MAX,
    .chip_id = LSM6DSO_ID,
};

static SensorInfo lsm6dso_accel_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = SAMPLE_RANGE_32G,
    .senstive = 2048,//resolution 16 bit,±16g,senstive = 2048
    .hardware_info = &lsm6dso_hw_info,
    //.algo_init_param = NULL, /* NULL, refer to  algo_init_for_all_sensors */
};

/*if need support more sports function, sensor odr set 35hz*/
static SensorInfo lsm6dso_gyro_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = LSM6DSOX_2000dps,
    .hardware_info = &lsm6dso_hw_info,
};

SensorDevice lsm6dso_accel_sensor = {
    .ops = &lsm6dso_accel_ops,
    .name = "lsm6dso_accel",
    .tag = TAG_ACCEL,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &lsm6dso_accel_info,
    .polling_timer = NULL,
    .polling_period = 0,/*ms */
    .polling_timer_callback = NULL,
    .hardware_info = (void *)get_lsm6dso_hardware_info,
};

SensorDevice lsm6dso_gyro_sensor = {
    .ops = &lsm6dso_gyro_ops,
    .name = "lsm6dso_gyro",
    .tag = TAG_GYRO,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &lsm6dso_gyro_info,
    .polling_timer = NULL,
    .polling_period = 0,/*ms */
    .polling_timer_callback = NULL,
};

#endif
