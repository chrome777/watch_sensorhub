#include "da21x_gsensor.h"

#ifdef USE_GSENSOR_DA217
#include "sensor_activity_recognizer_api.h"

static float sleep_algo_peak_param[] = {
    0.15f,
};

static sensor_algo_init_param_t algo_init_for_sensor[] = {
    { AsrActiRecog, sensor_algo_activity_set_sleep_peak_detection_threshold, sleep_algo_peak_param, sizeof(sleep_algo_peak_param) / sizeof(float) },/* 睡眠算法参数设置 */
    { Invalid_, NULL, NULL, 0 },
    /* 可以继续扩展其他算法的参数配置 */
};

//#define DA21X_DATA_FILTER_ENABLE /* 打开开启滤波*/

#define DA21X_CALIBRATION_DATA_COUNT   50   /* 使用多少个gsensor的原始值进行校准 */
#define DA21X_Z_MAX                    1025 /* 允许的最大的值mg 1.025 * 9.80665 = 10.05 */
#define DA21X_Z_MIN                    975  /* 允许的最小的值mg 0.975 * 9.80665 = 9.56 */
#define DA21X_X_MAX                    25   /* 允许的最大的值mg 0.025 * 9.80665 = 0.24 */
#define DA21X_Y_MAX                    25   /* 允许的最大的值mg 0.025 * 9.80665 = 0.24 */

static uint8_t gsensor_chip_type = SENSOR_NONE;
static int16_t z_offset = 0;
static uint16_t da21x_sensitivity = 0;
static uint8_t da21x_data_shift = 0;
static int16_t offset_x = 0;
static int16_t offset_y = 0;
static int16_t offset_z = 0;
static uint32_t da215s_get_int_status(Da21x_Interrupt_Status *status);
static uint32_t da215s_clear_latch(SensorDevice *dev);
static uint32_t da215s_set_power(SensorDevice *dev, uint8_t on);
static uint32_t da215s_range_selection(SensorDevice *dev);
static uint32_t da215s_set_odr(SensorDevice *dev);
static uint32_t da215s_set_mode(SensorDevice *dev);
__attribute__ ((unused))static uint32_t da215s_set_non_latch(SensorDevice *dev);
__attribute__ ((unused))static uint32_t da215s_set_latch(SensorDevice *dev);

static gsensor_support_hardware_info_t da215s_hardware_info = {
    .support_hardware_step = (HW_STEP && HW_STEP_EN),
    .support_hardware_orientation = (HW_ORIENTATION && HW_ORIENTATION_EN),
};

gsensor_support_hardware_info_t *get_da215s_hardware_info(void)
{
    return &da215s_hardware_info;
}

uint16_t get_da21x_accel_sample_range(SensorDevice *dev)
{
    uint16_t sample_range = DA215S_ACC_G_16G;

    if (!dev) {
        return sample_range;
    }

    /* SAMPLE_RANGE_4G表示从正2G到负2G的范围值, DA215S_ACC_G_2G表示±2G */
    switch (dev->info->sample_range) {
        case SAMPLE_RANGE_4G:
            sample_range = DA215S_ACC_G_2G;
            break;
        case SAMPLE_RANGE_8G:
            sample_range = DA215S_ACC_G_4G;
            break;
        case SAMPLE_RANGE_16G:
            sample_range = DA215S_ACC_G_8G;
            break;
        case SAMPLE_RANGE_32G:
            sample_range = DA215S_ACC_G_16G;
            break;
        default:
            break;
    }

    return sample_range;
}

/*DA217 IIC*/
int gsensor_i2c_read_bytes_217(uint8_t reg_no, uint8_t *buffer_name, uint32_t length)
{
    /*int i = 0; */
    int ret = 0;

    /*for (i = 0; i < length; i++) { */
    ret = sensor_i2c_read(da215s_gsensor.info->hardware_info->i2c_dev, DA217_SLAVE_ADDR, (uint16_t)(reg_no), buffer_name, length);
    if (ret < 0) {
        return ret;
    }
    /*} */

    return 0;
}

int gsensor_i2c_write_byte_217(uint8_t ucBufferIndex, uint8_t pucData)
{
    int ret = 0;

    ret = sensor_i2c_write(da215s_gsensor.info->hardware_info->i2c_dev, DA217_SLAVE_ADDR, (uint16_t)ucBufferIndex, &pucData, 1);
    if (ret < 0) {
        return ret;
    }

    return 0;
}

/*end*/
Gsensor_Type get_da21x_sensor_type(void)
{
    return (Gsensor_Type)gsensor_chip_type;
}

__attribute__ ((unused))static BOOL da217_set_mode(BOOL mode)
{
    BOOL bResult = FALSE;

#if 0
    if ((1 == get_walk_work_flag()) && (1 == get_pedometer_function_flag())) {
        mode = TRUE;
    }
#endif
    if (mode == TRUE) {
        if (SENSOR_DA267 == gsensor_chip_type) {
            bResult = gsensor_i2c_write_byte_217(NSA_REG_POWERMODE_BW, 0x00);
        }
        else {
            bResult = gsensor_i2c_write_byte_217(NSA_REG_POWERMODE_BW, 0x02);
        }
    }
    else {
        bResult = gsensor_i2c_write_byte_217(NSA_REG_POWERMODE_BW, 0x80);
    }

    return bResult;
}

int squareRoot(int val)
{
    int r = 0;
    int shift = 0;

    if (val < 0) {
        return 0;
    }

    for (shift = 0; shift < 32; shift += 2) {
        int x = 0x40000000l >> shift;
        if (x + r <= val) {
            val -= x + r;
            r = (r >> 1) | x;
        }
        else {
            r = r >> 1;
        }
    }
    return r;
}

int mir3da_detect_static(short x, short y, short z)
{
    static unsigned char is_first = 0;
    static unsigned int pos = 0;
    static short temp_x[TEMP_CALIBRATE_STATIC_COUNT] = { 0 };
    static short temp_y[TEMP_CALIBRATE_STATIC_COUNT] = { 0 };
    static short temp_z[TEMP_CALIBRATE_STATIC_COUNT] = { 0 };
    static short max_x = 0, max_y = 0, max_z = 0;
    static short min_x = 0, min_y = 0, min_z = 0;
    int i = 0, delta_sum = 0;

    temp_x[pos] = x;
    temp_y[pos] = y;
    temp_z[pos] = z;
    pos++;

    if (pos >= TEMP_CALIBRATE_STATIC_COUNT) {
        is_first = 1;
    }

    for (i = 0; i < TEMP_CALIBRATE_STATIC_COUNT; i++) {
        max_x = (max_x > temp_x[i]) ? max_x : temp_x[i];
        max_y = (max_y > temp_y[i]) ? max_y : temp_y[i];
        max_z = (max_z > temp_z[i]) ? max_z : temp_z[i];
        min_x = (min_x < temp_x[i]) ? min_x : temp_x[i];
        min_y = (min_y < temp_y[i]) ? min_y : temp_y[i];
        min_z = (min_z < temp_z[i]) ? min_z : temp_z[i];
    }

    if (is_first) {
        pos %= TEMP_CALIBRATE_STATIC_COUNT;
        delta_sum = mir3da_abs(max_x - min_x) + mir3da_abs(max_y - min_y) + mir3da_abs(max_z - min_z);

        if (delta_sum < TEMP_CALIBRATE_STATIC_THRESHOLD) {
            return 1;
        }
    }
    return 0;
}

int da2x7_mir3da_filter(int16_t *x, int16_t *y, int16_t *z)
{
    uint16_t tem_z = 0;
    uint16_t lz_offset = 0;
    uint16_t cus = MIR3DA_OFFSET_MAX - MIR3DA_OFFSET_CUS;
    int is_static = 0;

    if ((NULL == x) || (NULL == y) || (NULL == z)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s: Parameter is null\n", __func__);
        return -1;
    }

    if ((*x == 0) && (*y == 0) && (*z == 0)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s: data is 0\n", __func__);
        return 0;
    }

    *z = *z + z_offset;
    lz_offset = (*z) % 10;

    if ((mir3da_abs(*x) < MIR3DA_OFFSET_MAX) && (mir3da_abs(*y) < MIR3DA_OFFSET_MAX)) {
        is_static = mir3da_detect_static(*x, *y, *z - z_offset);
        tem_z = squareRoot(MIR3DA_OFFSET_SEN * MIR3DA_OFFSET_SEN - (*x) * (*x) - (*y) * (*y)) + lz_offset;
        if (z_offset == 0) {
            if (is_static == 1) {
                z_offset = (*z >= 0) ? (tem_z - *z) : (-tem_z - *z);
            }
            *z = ((*z >= 0) ? (1) : (-1)) * tem_z;
        }
        else if (is_static) {
            if (mir3da_abs(mir3da_abs(*z) - MIR3DA_OFFSET_SEN) > MIR3DA_OFFSET_CUS) {
                *z = ((*z >= 0) ? (1) : (-1)) * tem_z;
                z_offset = 0;
            }
        }
        *x = (*x) * MIR3DA_OFFSET_CUS / MIR3DA_OFFSET_MAX;
        *y = (*y) * MIR3DA_OFFSET_CUS / MIR3DA_OFFSET_MAX;
    }
    else if ((mir3da_abs((mir3da_abs(*x) - MIR3DA_OFFSET_SEN)) < MIR3DA_OFFSET_MAX) && (mir3da_abs(*y) < MIR3DA_OFFSET_MAX) && (z_offset)) {
        if (mir3da_abs(*x) > MIR3DA_OFFSET_SEN) {
            *x = (*x > 0) ? (*x - (mir3da_abs(*x) - MIR3DA_OFFSET_SEN) * cus / MIR3DA_OFFSET_MAX) : (*x + (mir3da_abs(*x) - MIR3DA_OFFSET_SEN) * cus / MIR3DA_OFFSET_MAX);
        }
        else {
            *x = (*x > 0) ? (*x + (MIR3DA_OFFSET_SEN - mir3da_abs(*x)) * cus / MIR3DA_OFFSET_MAX) : (*x - (MIR3DA_OFFSET_SEN - mir3da_abs(*x)) * cus / MIR3DA_OFFSET_MAX);
        }
        *y = (*y) * MIR3DA_OFFSET_CUS / MIR3DA_OFFSET_MAX;
    }
    else if ((mir3da_abs((mir3da_abs(*y) - MIR3DA_OFFSET_SEN)) < MIR3DA_OFFSET_MAX) && (mir3da_abs(*x) < MIR3DA_OFFSET_MAX) && (z_offset)) {
        if (mir3da_abs(*y) > MIR3DA_OFFSET_SEN) {
            *y = (*y > 0) ? (*y - (mir3da_abs(*y) - MIR3DA_OFFSET_SEN) * cus / MIR3DA_OFFSET_MAX) : (*y + (mir3da_abs(*y) - MIR3DA_OFFSET_SEN) * cus / MIR3DA_OFFSET_MAX);
        }
        else {
            *y = (*y > 0) ? (*y + (MIR3DA_OFFSET_SEN - mir3da_abs(*y)) * cus / MIR3DA_OFFSET_MAX) : (*y - (MIR3DA_OFFSET_SEN - mir3da_abs(*y)) * cus / MIR3DA_OFFSET_MAX);
        }
        *x = (*x) * MIR3DA_OFFSET_CUS / MIR3DA_OFFSET_MAX;
    }
    else if (z_offset == 0) {
        if ((mir3da_abs(*x) < MIR3DA_OFFSET_MAX) && (mir3da_abs((*y > 0) ? (MIR3DA_OFFSET_SEN - *y) : (MIR3DA_OFFSET_SEN + *y)) < MIR3DA_OFFSET_MAX)) {
            *z = ((*z >= 0) ? (1) : (-1)) * mir3da_abs(*x) * MIR3DA_OFFSET_CUS / MIR3DA_OFFSET_MAX;
        }
        else if ((mir3da_abs(*y) < MIR3DA_OFFSET_MAX) && (mir3da_abs((*x > 0) ? (MIR3DA_OFFSET_SEN - *x) : (MIR3DA_OFFSET_SEN + *x)) < MIR3DA_OFFSET_MAX)) {
            *z = ((*z >= 0) ? (1) : (-1)) * mir3da_abs(*y) * MIR3DA_OFFSET_CUS / MIR3DA_OFFSET_MAX;
        }
        else {
            tem_z = squareRoot(MIR3DA_OFFSET_SEN * MIR3DA_OFFSET_SEN - (*x) * (*x) - (*y) * (*y)) + lz_offset;
            *z = ((*z >= 0) ? (1) : (-1)) * tem_z;
        }
    }

    if (z_offset) {
        return 0;
    }
    else {
        return -1;
    }
}

void da217_read_xyz(gsensor_dat_t *acc)
{
#if 0
    int32_t data_acc[3] = { 0 };

    da217_get_raw_data(data_acc);
    acc->x = (((int16_t)data_acc[0]) >> 5);
    acc->y = (((int16_t)data_acc[1]) >> 5);
    acc->z = (((int16_t)data_acc[2]) >> 5);

#else
    BOOL bResult = FALSE;
    uint8_t databuf[6] = { 0 };
    int16_t tmp_x = 0, tmp_y = 0, tmp_z = 0;

    bResult = gsensor_i2c_read_bytes_217(NSA_REG_ACC_X_LSB, databuf, 6);
    /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s: databuf{%x, %x, %x, %x, %x, %x}\n", */
    /*__FUNCTION__, databuf[0],databuf[1],databuf[2],databuf[3],databuf[4],databuf[5]); */
    if (FALSE == bResult) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[E]----[%s]: get data fail!\r\n", __func__);
        return;
    }

    if (SENSOR_DA267 == gsensor_chip_type) {
        tmp_x = ((int16_t)(databuf[1] << 8 | databuf[0])) >> 3; /*2G>>4 4G>>3 */
        tmp_y = ((int16_t)(databuf[3] << 8 | databuf[2])) >> 3; /*2G>>4 4G>>3 */
        tmp_z = ((int16_t)(databuf[5] << 8 | databuf[4])) >> 3; /*2G>>4 4G>>3 */
    }
    else {
        tmp_x = ((int16_t)(databuf[1] << 8 | databuf[0])) >> 4;
        tmp_y = ((int16_t)(databuf[3] << 8 | databuf[2])) >> 4;
        tmp_z = ((int16_t)(databuf[5] << 8 | databuf[4])) >> 4;
    }

    da2x7_mir3da_filter(&tmp_x, &tmp_y, &tmp_z);
    /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s: mir3da_filter -> x=%d, y=%d, z=%d\n", __FUNCTION__, tmp_x, tmp_y, tmp_z); */

    acc->x = tmp_x;
    acc->y = tmp_y;
    acc->z = tmp_z;
#endif
}

/*close active interrupt */
void da217_close_active_interrupt(void)
{
    uint32_t ret = 0;
    uint8_t temp_data = 0;

    ret |= gsensor_i2c_read_bytes_217(NSA_REG_INTERRUPT_SETTINGS0, &temp_data, 1);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "enter before %s NSA_REG_INTERRUPT_SETTINGS0 = %x", __func__, temp_data);
    temp_data &= ~(WATER_MARK_INT_EN | FIFO_FULL_INT_EN);
    ret |= gsensor_i2c_write_byte_217(NSA_REG_INTERRUPT_SETTINGS0, temp_data);
    ret |= gsensor_i2c_read_bytes_217(NSA_REG_INTERRUPT_SETTINGS0, &temp_data, 1);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "enter after %s NSA_REG_INTERRUPT_SETTINGS0 = %x", __func__, temp_data);
    ret |= gsensor_i2c_read_bytes_217(NSA_REG_INTERRUPT_MAPPING2, &temp_data, 1);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "enter before %s NSA_REG_INTERRUPT_MAPPING2 = %x", __func__, temp_data);
    temp_data &= ~(WATER_MARK_INT1_MAP | FIFO_FULL_INT1_MAP);
    ret |= gsensor_i2c_write_byte_217(NSA_REG_INTERRUPT_MAPPING2, temp_data);
    ret |= gsensor_i2c_read_bytes_217(NSA_REG_INTERRUPT_MAPPING2, &temp_data, 1);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "enter after %s NSA_REG_INTERRUPT_MAPPING2 = %x", __func__, temp_data);
}

static uint8_t da217_get_fifo_data_cnt(void)
{
    uint8_t data_cnt = 0;

    gsensor_i2c_read_bytes_217(NSA_REG_FIFO_STATUS, &data_cnt, 1);
    data_cnt = data_cnt & 0x3f;

    return data_cnt;
}

static void da215s_register_mask_write(uint8_t addr, uint8_t mask, uint8_t data)
{
    uint8_t tmp_data;

    gsensor_i2c_read_bytes_217(addr, &tmp_data, 1);

    tmp_data &= ~mask;
    tmp_data |= data & mask;
    gsensor_i2c_write_byte_217(addr, tmp_data);

    return;
}

static void da217_set_engineering_mode(void)
{
    /*Engineering mode */
    gsensor_i2c_write_byte_217(NSA_REG_ENGINEERING_MODE, 0x83);
    gsensor_i2c_write_byte_217(NSA_REG_ENGINEERING_MODE, 0x69);
    gsensor_i2c_write_byte_217(NSA_REG_ENGINEERING_MODE, 0xBD);
}

__attribute__ ((unused)) static uint32_t da215s_read_polling_data(SensorDevice *dev)
{
    uint8_t tmp_data[6] = { 0 };
    float x = 0;
    float y = 0;
    float z = 0;
    int16_t xyz[3];

    if (gsensor_i2c_read_bytes_217(NSA_REG_ACC_X_LSB, tmp_data, 6) != 0) {
        return IOT_ERR_S_FAILURE;
    }

    xyz[0] = ((tmp_data[1] << 8 | tmp_data[0])) >> da21x_data_shift;
    xyz[1] = ((tmp_data[3] << 8 | tmp_data[2])) >> da21x_data_shift;
    xyz[2] = ((tmp_data[5] << 8 | tmp_data[4])) >> da21x_data_shift;

    x = xyz[0] * 9.80665 / da21x_sensitivity;
    y = (-1) * xyz[1] * 9.80665 / da21x_sensitivity;
    z = xyz[2] * 9.80665 / da21x_sensitivity;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s x = %f,y = %f, z = %f\n", __func__, x, y, z);

    return IOT_ERR_SUCCESS;
}

static uint32_t da215s_exec_calibration(SensorDevice *dev, void *arg)
{
    uint8_t tmp_data[6] = { 0 };//for read gsensor raw data
    uint8_t i = 0;
    int16_t xyz[3];
    int32_t totalx = 0, totaly = 0, totalz = 0;
    int ret = 0;
    uint8_t last_work_mode = SENSOR_FIFO_MODE;

    /* use 100 counter data to caculate offset */
    uint8_t read_data_count = DA21X_CALIBRATION_DATA_COUNT;
    Sensor_Calibration_Data sensor_calibration_data;
    /* x_mg y_mg z_mg be used for compare calibration successed is or not*/
    uint32_t x_mg = 0;
    uint32_t y_mg = 0;
    uint32_t z_mg = 0;

    offset_x = 0;
    offset_y = 0;
    offset_z = 0;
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
            da215s_set_mode(dev);
            gsensor_monitor_timer_stop();
            goto read_data;
        }
    }

    /* open gsensor and set sensitivity start*/
    da215s_set_power(dev, 1);
    da215s_range_selection(dev);
    da217_set_mode(1);
    /* open gsensor and set sensitivity end*/
read_data:
    for (i = 0; i < DA21X_CALIBRATION_DATA_COUNT; i++) {
        ret = gsensor_i2c_read_bytes_217(NSA_REG_ACC_X_LSB, &tmp_data[0], 6);
        if (ret) {
            printf("%s read i2c failed\n", __func__);
            read_data_count--;
            sensor_delay_ms(20);
            continue;
        }
        xyz[0] = ((tmp_data[1] << 8 | tmp_data[0]));
        xyz[0] >>= da21x_data_shift;
        xyz[1] = ((tmp_data[3] << 8 | tmp_data[2]));
        xyz[1] >>= da21x_data_shift;
        xyz[2] = ((tmp_data[5] << 8 | tmp_data[4]));
        xyz[2] >>= da21x_data_shift;

        /* if read data is invalid, drop the data*/
        if (!xyz[2]) {
            read_data_count--;
            sensor_delay_ms(20);
            continue;
        }

        totalx += (int32_t)xyz[0];
        totaly += (int32_t)xyz[1];
        totalz += (int32_t)xyz[2];
        sensor_delay_ms(20);
    }
    offset_x = (int16_t)(totalx / read_data_count - 0);
    offset_y = (int16_t)(totaly / read_data_count - 0);

    if (totalz > 0) {
        offset_z = (int16_t)(totalz / read_data_count - da21x_sensitivity);
    }
    else {
        offset_z = (int16_t)(totalz / read_data_count + da21x_sensitivity);
    }

    printf("%s offset_x = %d, offset_y = %d, offset_z = %d", __func__, offset_x, offset_y, offset_z);

    sensor_calibration_data.offset_x = offset_x;
    sensor_calibration_data.offset_y = offset_y;
    sensor_calibration_data.offset_z = offset_z;

    /* read gsensor raw data and use offset value to check gsensor data is true*/
    ret = gsensor_i2c_read_bytes_217(NSA_REG_ACC_X_LSB, &tmp_data[0], 6);
    if (ret) {
        printf("%s read i2c failed\n", __func__);
        goto error;
    }
    xyz[0] = ((tmp_data[1] << 8 | tmp_data[0]));
    xyz[0] >>= da21x_data_shift;
    xyz[1] = ((tmp_data[3] << 8 | tmp_data[2]));
    xyz[1] >>= da21x_data_shift;
    xyz[2] = ((tmp_data[5] << 8 | tmp_data[4]));
    xyz[2] >>= da21x_data_shift;
    xyz[0] -= offset_x;
    xyz[1] -= offset_y;
    xyz[2] -= offset_z;
    x_mg = abs(xyz[0]) * 1000 / da21x_sensitivity;
    y_mg = abs(xyz[1]) * 1000 / da21x_sensitivity;
    z_mg = abs(xyz[2]) * 1000 / da21x_sensitivity;
    sensor_calibration_data.x = (float)xyz[0] * 9.80665f / da21x_sensitivity;
    sensor_calibration_data.y = (-1) * (float)xyz[1] * 9.80665f / da21x_sensitivity;
    sensor_calibration_data.z = (float)xyz[2] * 9.80665f / da21x_sensitivity;

    /* allow ±25mg */
    if ((x_mg <= DA21X_X_MAX) && (y_mg <= DA21X_Y_MAX) && (z_mg <= DA21X_Z_MAX) && (z_mg >= DA21X_Z_MIN)) {
        sensor_calibration_data.success_flag = 1;
    }
    else {
        sensor_calibration_data.success_flag = 0;
    }
    if (arg) {
        memcpy(arg, &sensor_calibration_data, sizeof(Sensor_Calibration_Data));
    }

    /* 恢复sensor之前的工作模式 */
    if (dev->state & SENSOR_OPEN) {
        dev->info->work_mode = last_work_mode;
        da215s_set_mode(dev);
    }

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t da215s_set_calibration_data(SensorDevice *dev, void *arg)
{
    (void)dev;
    Sensor_Calibration_Data *data = (Sensor_Calibration_Data *)arg;
    if (data) {
        accel_offset_x = data->offset_x;
        accel_offset_y = data->offset_y;
        accel_offset_z = data->offset_z;
    }
    printf("da215s set calibration data,x = %d, y = %d, z = %d\n", accel_offset_x, accel_offset_y, accel_offset_z);

    return 0;
}

static uint32_t da215s_read_fifo_data(SensorDevice *dev)
{
    uint64_t cur_time_ns = 0;
    uint8_t count = 0;
    uint8_t fifo_data[6];
    uint8_t i = 0;
    int16_t xyz[3];
    struct sensor_dat_point_t points;
    struct sensor_dat_point_t *dst_buf = NULL;

    memset(&points, 0x00, sizeof(struct sensor_dat_point_t));
    dev->data_len = 0;
    dst_buf = (struct sensor_dat_point_t *)(dev->data_buf);

    memset(fifo_data, 0x00, sizeof(fifo_data));
    count = da217_get_fifo_data_cnt();
    if (count >= DA217S_MAX_FIFO_LEN) {
        count = DA217S_MAX_FIFO_LEN;
    }

    if (dev->info->work_mode == SENSOR_FIFO_POLLING) {
        dev->info->fifo_wm = count;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "enter %s count = %d,shift = %d", __func__, count, da21x_data_shift);
    update_sensor_dev_interval_time(dev, count);

    cur_time_ns = dev->new_timestamp - count * dev->interval_time;

    for (i = 0; i < count; i++) {
        gsensor_i2c_read_bytes_217(NSA_REG_ACC_X_LSB, &(fifo_data[0]), 6);
        xyz[0] = (fifo_data[1] << 8 | fifo_data[0]);
        xyz[0] >>= da21x_data_shift;
        xyz[1] = (fifo_data[3] << 8 | fifo_data[2]);
        xyz[1] >>= da21x_data_shift;
        xyz[2] = (fifo_data[5] << 8 | fifo_data[4]);
        xyz[2] >>= da21x_data_shift;
        /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "i = %d, fifo_data[0] = %x,fifo_data[1] = %x",i, fifo_data[0],fifo_data[1]); */
        /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "i = %d, fifo_data[2] = %x,fifo_data[3] = %x",i, fifo_data[2],fifo_data[3]); */
        /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "i = %d, fifo_data[4] = %x,fifo_data[5] = %x",i, fifo_data[4],fifo_data[5]); */

        xyz[0] -= offset_x;
        xyz[1] -= offset_y;
        xyz[2] -= offset_z;

        xyz[1] = (-1) * xyz[1];                     //3g device y axis data need covert
        points.timestamp = cur_time_ns;
        points.axis = TripleAxisSensorEvent;
        points.x = xyz[0];
        points.y = xyz[1];
        points.z = xyz[2];
        memcpy(dst_buf, (void *)(&points), sizeof(struct sensor_dat_point_t));
        cur_time_ns += dev->interval_time;
        dst_buf++;
        dev->data_len++;
        if (dev->data_len >= DA217S_MAX_FIFO_LEN) {
            dev->data_len = 0;
        }
    }
    dev->old_timestamp = cur_time_ns;

    return 0;
}

static uint32_t da215s_enable_fifo_mode(SensorDevice *dev)
{
    uint32_t ret = 0;
    uint8_t temp_data = 0;

    /*da217 enable fifo */
    if (gsensor_chip_type == DA217_CHIP_ID) {
        da217_set_engineering_mode();
    }
    ret |= gsensor_i2c_write_byte_217(NSA_REG_FIFO_CTRL, 0x80 | dev->info->fifo_wm);

    ret |= gsensor_i2c_read_bytes_217(NSA_REG_INTERRUPT_SETTINGS0, &temp_data, 1);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "enter before %s NSA_REG_INTERRUPT_SETTINGS0 = %x", __func__, temp_data);
    temp_data |= WATER_MARK_INT_EN | FIFO_FULL_INT_EN;
    ret |= gsensor_i2c_write_byte_217(NSA_REG_INTERRUPT_SETTINGS0, temp_data);
    ret |= gsensor_i2c_read_bytes_217(NSA_REG_INTERRUPT_SETTINGS0, &temp_data, 1);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "enter after %s NSA_REG_INTERRUPT_SETTINGS0 = %x", __func__, temp_data);
    ret |= gsensor_i2c_read_bytes_217(NSA_REG_INTERRUPT_MAPPING2, &temp_data, 1);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "enter before %s NSA_REG_INTERRUPT_MAPPING2 = %x", __func__, temp_data);
    temp_data |= WATER_MARK_INT1_MAP | FIFO_FULL_INT1_MAP;
    ret |= gsensor_i2c_write_byte_217(NSA_REG_INTERRUPT_MAPPING2, temp_data);
    ret |= gsensor_i2c_read_bytes_217(NSA_REG_INTERRUPT_MAPPING2, &temp_data, 1);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "enter after %s NSA_REG_INTERRUPT_MAPPING2 = %x", __func__, temp_data);


    return ret;
}

static uint32_t da215s_enable_fifo_polling_mode(SensorDevice *dev)
{
    uint32_t ret = 0;
    uint8_t temp_data = 0;

    /*da217 enable fifo */
    if (gsensor_chip_type == DA217_CHIP_ID) {
        da217_set_engineering_mode();
    }
    ret |= gsensor_i2c_write_byte_217(NSA_REG_FIFO_CTRL, 0x80 | dev->info->fifo_wm);

    return ret;
}

static uint32_t da215s_enable_polling_mode(SensorDevice *dev)
{
    uint32_t ret = 0;

    /*da217 disable fifo 但是不使能中断模式 */
    if (gsensor_chip_type == DA217_CHIP_ID) {
        da217_set_engineering_mode();
    }
    ret |= gsensor_i2c_write_byte_217(NSA_REG_FIFO_CTRL, 0x00);

    return ret;
}

int Da2x7_chip_check(void)
{
    uint8_t chip_id = 0;
    int result = 0, i = 3;

    do{
        result = gsensor_i2c_read_bytes_217(DA217_CHIP_ID, &chip_id, 1);
        if (0x13 == chip_id) {
            break;
        }
    }while (i--);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s result=%d chip_id=0x%x\n", __func__, result, chip_id);/*e0  -- e7 */

    if (0x13 != chip_id) {
        gsensor_chip_type = SENSOR_NONE;
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s this is not da2xx gsensor\n", __func__);
        goto Da2xx_Check_Exit;
    }

    /*Engineering mode */
    gsensor_i2c_write_byte_217(NSA_REG_ENGINEERING_MODE, 0x83);
    gsensor_i2c_write_byte_217(NSA_REG_ENGINEERING_MODE, 0x69);
    gsensor_i2c_write_byte_217(NSA_REG_ENGINEERING_MODE, 0xBD);
    mdelay(50);

    gsensor_i2c_read_bytes_217(NSA_REG_CHIP_INFO, &chip_id, 1);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s: read 0x%02X -> 0x%02X ", __func__, NSA_REG_CHIP_INFO, chip_id);

    chip_id = (chip_id & 0x38) >> 3;
    if (0x02 == chip_id) {
        gsensor_chip_type = SENSOR_DA217;
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s this is da217 gsensor\n", __func__);
    }
    else if (0x04 == chip_id) {
        gsensor_chip_type = SENSOR_DA267;
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s this is da267 gsensor\n", __func__);
    }
    else {
        gsensor_chip_type = SENSOR_NONE;
    }

Da2xx_Check_Exit:
    return gsensor_chip_type;
}

uint8_t get_da2x7_chip_type(void)
{
    return gsensor_chip_type;
}

static int32_t da215s_init(SensorDevice *dev)
{
    Gsensor_Type type = SENSOR_NONE;

    type = (Gsensor_Type)Da2x7_chip_check();
    if (type == SENSOR_NONE) {
        goto error;
    }
    da215s_register_mask_write(0x8c, 0x40, 0x00);

    return IOT_ERR_SUCCESS;

error:

    return IOT_ERR_S_FAILURE;
}

static uint32_t da215s_range_selection(SensorDevice *dev)
{
    uint32_t bResult = 0;
    uint8_t temp_data = 0;
    uint16_t sample_range = 0;

    bResult |= gsensor_i2c_read_bytes_217(DA215S_REG_G_RANGE, &temp_data, 1);
    bResult |= 0x40;
    sample_range = get_da21x_accel_sample_range(dev);
    temp_data |= sample_range;
    bResult = gsensor_i2c_write_byte_217(DA215S_REG_G_RANGE, temp_data);
    bResult |= gsensor_i2c_read_bytes_217(DA215S_REG_G_RANGE, &temp_data, 1);
    temp_data &= 0x03;
    if (temp_data == 0x00) {
        da21x_sensitivity = 4096;
    }
    else if (temp_data == 0x01) {
        da21x_sensitivity = 2048;
    }
    else if (temp_data == 0x02) {
        da21x_sensitivity = 1024;
    }
    else if (temp_data == 0x03) {
        da21x_sensitivity = 512;
    }
    else {
        da21x_sensitivity = 512;
    }
    da21x_data_shift = 2;

    return bResult;
}

static uint32_t da215s_set_odr_35hz(void)
{
    int res = 0;
    uint8_t data_m = 0;

    da217_set_engineering_mode();
    res |= gsensor_i2c_write_byte_217(0x10, 0x05);// low power mode type 12uA, normal 180uA
    res |= gsensor_i2c_read_bytes_217(0x8e, &data_m, 1);
    if ((data_m >> 4) > 4 && (data_m >> 4) < 8) {
        res |= gsensor_i2c_write_byte_217(0x8e, (data_m - 0x50));
    }
    else if ((data_m >> 4) < 5) {
        res |= gsensor_i2c_write_byte_217(0x8e, 0x60);
    }
    else if ((data_m >> 4) > 13 && (data_m >> 4) < 15) {
        res |= gsensor_i2c_write_byte_217(0x8e, (data_m - 0x50));
    }
    else {
        res |= gsensor_i2c_write_byte_217(0x8e, 0x80);
    }

    return res;
}

static uint32_t da21x_set_odr_100hz(void)
{
    int res = 0;
    uint8_t data_m = 0;

    if (gsensor_chip_type == SENSOR_DA267) {
        res |= gsensor_i2c_read_bytes_217(0x10, &data_m, 1);
        data_m &= 0x00;// low power mode type 12uA, normal 180uA
#ifdef DA21X_DATA_FILTER_ENABLE
        data_m |= 0xB7;
#else
        data_m |= 0x07;
#endif
        res |= gsensor_i2c_write_byte_217(0x10, data_m);
    }
    else {
        da217_set_engineering_mode();
        gsensor_i2c_write_byte_217(NSA_REG_ODR_AXIS_DISABLE, 0x07);          /*ODR = 125hz */
    }

    return res;
}

static uint32_t da21x_set_odr_50hz(void)
{
    int res = 0;
    uint8_t data_m = 0;

    if (gsensor_chip_type == SENSOR_DA267) {
        res |= gsensor_i2c_read_bytes_217(0x10, &data_m, 1);
        data_m &= 0x00;// low power mode type 12uA, normal 180uA
#ifdef DA21X_DATA_FILTER_ENABLE
        data_m |= 0xB6;
#else
        data_m |= 0x06;
#endif
        res |= gsensor_i2c_write_byte_217(0x10, data_m);
    }
    else {
        da217_set_engineering_mode();
        res |= gsensor_i2c_write_byte_217(0x10, 0x06);
        res |= gsensor_i2c_read_bytes_217(0x8e, &data_m, 1);
        if ((data_m >> 4) > 4 && (data_m >> 4) < 8) {
            res |= gsensor_i2c_write_byte_217(0x8e, (data_m - 0x50));
        }
        else if ((data_m >> 4) < 5) {
            res |= gsensor_i2c_write_byte_217(0x8e, 0xF0 + data_m - 0x40);
        }
        else if ((data_m >> 4) > 13 && (data_m >> 4) < 15) {
            res |= gsensor_i2c_write_byte_217(0x8e, (data_m - 0x50));
        }
        else {
            res |= gsensor_i2c_write_byte_217(0x8e, 0x80);
        }
    }

    return res;
}

static uint32_t da21x_set_odr_25hz(void)
{
    int res = 0;
    uint8_t data_m = 0;

    if (gsensor_chip_type == SENSOR_DA267) {
        res |= gsensor_i2c_read_bytes_217(0x10, &data_m, 1);
        data_m &= 0x00;// low power mode type 12uA, normal 180uA
#ifdef DA21X_DATA_FILTER_ENABLE
        data_m |= 0xB5;
#else
        data_m |= 0x05;
#endif
        res |= gsensor_i2c_write_byte_217(0x10, data_m);
    }
    else {
        da217_set_engineering_mode();

        res |= gsensor_i2c_write_byte_217(0x10, 0x05);
        res |= gsensor_i2c_read_bytes_217(0x8e, &data_m, 1);
        if ((data_m >> 4) > 4 && (data_m >> 4) < 8) {
            res |= gsensor_i2c_write_byte_217(0x8e, (data_m - 0x50));
        }
        else if ((data_m >> 4) < 5) {
            res |= gsensor_i2c_write_byte_217(0x8e, 0xF0 + data_m - 0x40);
        }
        else if ((data_m >> 4) > 13 && (data_m >> 4) < 15) {
            res |= gsensor_i2c_write_byte_217(0x8e, (data_m - 0x50));
        }
        else {
            res |= gsensor_i2c_write_byte_217(0x8e, 0x80);
        }
    }

    return res;
}

static uint32_t da21x_set_odr_10hz(void) //12.5HZ
{
    int res = 0;
    uint8_t data_m = 0;

    if (gsensor_chip_type == SENSOR_DA267) {
        res |= gsensor_i2c_read_bytes_217(0x10, &data_m, 1);
        data_m &= 0x00;// low power mode type 12uA, normal 180uA
#ifdef DA21X_DATA_FILTER_ENABLE
        data_m |= 0xB4;
#else
        data_m |= 0x04;
#endif
        res |= gsensor_i2c_write_byte_217(0x10, data_m);
    }
    else {
        da217_set_engineering_mode();
        res = gsensor_i2c_write_byte_217(NSA_REG_ODR_AXIS_DISABLE, 0x03);          /*ODR = 7.8hz */
    }

    return res;
}

static uint32_t da21x_set_odr(SensorDevice *dev)
{
    uint32_t bResult = 0;

    da217_set_mode(1);

    switch (dev->info->odr) {
        case SENSOR_SAMPLING_FREQUENCY_10HZ:
            bResult = da21x_set_odr_10hz();      /*ODR = 12.5hz */
            break;
        case SENSOR_SAMPLING_FREQUENCY_25HZ:
            bResult = da21x_set_odr_25hz();      /*ODR = 25hz */
            break;
        case SENSOR_SAMPLING_FREQUENCY_35HZ:
            bResult = da215s_set_odr_35hz();      /*ODR = 35hz da267 not support */
            break;
        case SENSOR_SAMPLING_FREQUENCY_50HZ:
            bResult = da21x_set_odr_50hz();      /*ODR = 50hz */
            break;
        case SENSOR_SAMPLING_FREQUENCY_100HZ:
            bResult = da21x_set_odr_100hz();      /*ODR = 100hz */
            break;
        default:
            break;
    }
    return bResult;
}

static uint32_t da215s_set_mode(SensorDevice *dev)
{
    int ret = 0;

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = da215s_enable_polling_mode(dev);
            break;
        case SENSOR_FIFO_MODE:
            ret = da215s_enable_fifo_mode(dev);
            break;
        case SENSOR_FIFO_POLLING:
            ret = da215s_enable_fifo_polling_mode(dev);
            break;
        case SENSOR_ANYMOTION_INT:

            break;
        default:
            break;
    }

    return ret;
}

/********************************************************************************************
* before:
* da215s_set_power function be used for da215s close and open
* now:
* bacause da215s have hardware step counter,hardware step counter working with gsensor
*         so gsensor not disable,only switch fifo mode is bypass and close fifo int mode
********************************************************************************************/
static uint32_t da215s_set_power(SensorDevice *dev, uint8_t on)
{
    uint32_t ret = 0;

    if (on) {
        da215s_clear_latch(dev);
        da217_set_engineering_mode();
    }
    else {
        dev->old_timestamp = 0;
        ret |= gsensor_i2c_write_byte_217(NSA_REG_FIFO_CTRL, 0x00);//set fifo mode is bypass
        da217_close_active_interrupt();
        //ret = da217_set_mode(0);//step is always on,don't set mode 0
    }

    return ret;
}

static uint32_t da215s_selftest(void)
{
    int ret = 0;

    ret = Da2x7_chip_check();
    if (!ret) {
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static uint32_t da215s_soft_reset(void)
{
    int ret;
    uint8_t data = 0;

    ret = gsensor_i2c_read_bytes_217(NSA_REG_SPI_I2C, &data, 1);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    data |= 0x22;

    ret = gsensor_i2c_write_byte_217(NSA_REG_SPI_I2C, data);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

__attribute__ ((unused))static uint32_t da215s_set_non_latch(SensorDevice *dev)
{
    (void)dev;
    int ret = 0;
    uint8_t temp_data = 0;

    ret = gsensor_i2c_write_byte_217(NSA_REG_INT_LATCH, temp_data);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

__attribute__ ((unused))static uint32_t da215s_set_latch(SensorDevice *dev)
{
    (void)dev;
    int ret = 0;
    uint8_t temp_data = 0;

    ret = gsensor_i2c_read_bytes_217(NSA_REG_INT_LATCH, &temp_data, 1);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }
    temp_data |= 0x07;/*latched */
    ret = gsensor_i2c_write_byte_217(NSA_REG_INT_LATCH, temp_data);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static uint32_t da215s_clear_latch(SensorDevice *dev)
{
    (void)dev;
    int ret = 0;
    uint8_t temp_data;

    ret = gsensor_i2c_read_bytes_217(NSA_REG_INT_LATCH, &temp_data, 1);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }
    temp_data |= 0x80;                                              /*reset bit set 1 */
    ret = gsensor_i2c_write_byte_217(NSA_REG_INT_LATCH, temp_data); /*clear int status */
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static uint32_t da215s_get_int_status(Da21x_Interrupt_Status *status)
{
    int ret = 0;
    uint8_t temp_data = 0;

    ret |= gsensor_i2c_read_bytes_217(NSA_REG_FIFO_STATUS, &temp_data, 1);
    status->FIFO_THS = (Da21x_Interrupt_Flag)((temp_data & FIFO_THS_INT_MASK) >> FIFO_THS_INT_POS);
    status->FIFO_FULL = (Da21x_Interrupt_Flag)((temp_data & FIFO_FULL_INT_MASK) >> FIFO_FULL_INT_POS);

    return ret;
}

static int32_t da215s_io_read_data(SensorDevice *dev)
{
    Da21x_Interrupt_Status status;
    uint32_t ret = 0;

    if (!dev) {
        goto error;
    }

    memset(&status, 0, sizeof(Da21x_Interrupt_Status));
    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = da215s_read_polling_data(dev);
            if (ret) {
                goto error;
            }
            break;
        case SENSOR_FIFO_POLLING:
        case SENSOR_FIFO_MODE:
            ret |= da215s_get_int_status(&status);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "da21x fifo_full status = %d, fifo_ths = %d, step_det = %d", status.FIFO_FULL, status.FIFO_THS, status.STEP_DET);
            //if ((status.FIFO_FULL) || (status.FIFO_THS)) {
            ret |= da215s_read_fifo_data(dev);
            //}
            break;
        case SENSOR_ANYMOTION_INT:
            break;
    }

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t da215s_control(SensorDevice *dev, int cmd, void *arg)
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
            ret = da215s_range_selection(dev);
            dev->info->senstive = da21x_sensitivity;
            break;
        case SENSOR_CTRL_SET_ODR:
            ret = da21x_set_odr(dev);
            break;
        case SENSOR_CTRL_SET_MODE:
            ret = da215s_set_mode(dev);
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            ret = da215s_set_power(dev, *(uint32_t *)arg);
            break;
        case SENSOR_CTRL_SELF_TEST:
            ret = da215s_selftest();
            break;
        case SENSOR_CTRL_GET_INT_STATUS:
            break;
        case SENSOR_CTRL_CLEAR_INT_STATUS:
            ret = da215s_clear_latch(dev);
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

            ret = da215s_exec_calibration(dev, arg);
            break;
        case SENSOR_CTRL_SET_CALIBRATION_DATA:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            ret = da215s_set_calibration_data(dev, arg);
            break;
        case SENSOR_CTRL_SUSPEND:
            ret = da217_set_mode(0);//set mode 0
            break;
        case SENSOR_CTRL_SOFT_RESET:
            ret = (int)da215s_soft_reset();
            break;
        default:
            break;
    }

    return ret;
}

static void da21x_gsensor_timer_callback(uint32_t para)
{
    (void)para;
    SensorDevice *sensor = get_sensor_device(TAG_ACCEL);

    if (sensor) {
        sensor->new_timestamp = sensor_get_ms();
        sensor_irq_cb_set_flag(sensor);
    }
}

static const SensorOps da215s_ops = {
    .init = da215s_init,
    .io_read_data = da215s_io_read_data,
    .control = da215s_control,
};

const SensorHardWareInfo da21x_hw_info = {
    .i2c_dev = GSENSOR_I2C_INDEX,
    .slave_addr = DA217_SLAVE_ADDR,
    .pin_conf_index = 0,
    .gpio_irq_1 = G_SENSOR_GPIO_INT1,
    .gpio_irq_2 = G_SENSOR_GPIO_INT2,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = DA217S_MAX_FIFO_LEN,
    .chip_id = 0x13,
};

/*if need support more sports function, sensor odr set 35hz*/
static SensorInfo da215s_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = SAMPLE_RANGE_32G,
    .senstive = 512,
    .algo_init_param = algo_init_for_sensor,
    .hardware_info = &da21x_hw_info,
};

SensorDevice da215s_gsensor = {
    .ops = &da215s_ops,
    .name = "da215s",
    .tag = TAG_ACCEL,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &da215s_info,
    .polling_timer = NULL,
    .polling_period = 400,/*ms */
    .polling_timer_callback = da21x_gsensor_timer_callback,
    .hardware_info = (void *)get_da215s_hardware_info,
};
#endif
