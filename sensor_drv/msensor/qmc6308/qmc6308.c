#include "qmc6308.h"

#ifdef USE_MSENSOR_QMC6308

#include "ICAL_GDF30X.h"
#include "ICFG_GDF30X.h"

#undef LOG_TAG
#define LOG_TAG "m_sensor qmc6308"

#define MSENSOR_TIMER_PERIOD  20 //20ms

static SensorStatusInfo qmc6308_power_info;

SensorDevice qmc6308_msensor;

static qmc6308_map c_map;

static qmc6308_data_t p_mag;

static Sensor_Calibration_Data compass_calibration_data;

static uint8_t qmc6308_need_calibrated;

/* Soft-iron calibration matrix provided by the magnetic sensor vendor. */

static const float qst_softpara[3][3] =
{
    {0.9840f,  0.0114f,  0.0298f},
    {0.0334f,  0.8582f, -0.0075f},
    {0.0789f, -0.0294f,  0.9486f},
};

static void qmc6308_set_layout(int layout);
int qmc6308_enable(int en);

void qmc6308_set_compass_calibration_data(void *data)
{
    if (data) {
        Sensor_Calibration_Data *calibration_data = (Sensor_Calibration_Data *)data;
        compass_calibration_data.mag_offset_x = calibration_data->mag_offset_x;
        compass_calibration_data.mag_offset_y = calibration_data->mag_offset_y;
        compass_calibration_data.mag_offset_z = calibration_data->mag_offset_z;
        compass_calibration_data.radius = calibration_data->radius;
    }
}

void qmc6308_get_compass_calibration_data(void *data)
{
    if (data) {
        memcpy(data, &compass_calibration_data, sizeof(compass_calibration_data));
    }
}

static bool msensor_power_on(int ctl)
{
    if (ctl) {
#ifndef SENSOR_HUB_APP
        pmic_sensor_power_set(POWER_ON, SENSOR_TYPE_COMPASS);
#else
        qmc6308_power_info.on = 1;
        qmc6308_power_info.sensor_tag = TAG_MAG;
#endif
        /* set ic layout,Avoid changing the display direction of the UI during use  it is necessary to reset it here */
        switch (sensor_get_ui_rotate_degree_value()) {
            case UI_ROTATE_0:
                qmc6308_set_layout(MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_0);
                break;
            case UI_ROTATE_90:
                qmc6308_set_layout(MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_90);
                break;
            case UI_ROTATE_180:
                qmc6308_set_layout(MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_180);
                break;
            case UI_ROTATE_270:
                qmc6308_set_layout(MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_270);
                break;
            default:
                qmc6308_set_layout(MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_0);
                break;
        }
    }
    else {
#ifndef SENSOR_HUB_APP
        pmic_sensor_power_set(POWER_OFF, SENSOR_TYPE_COMPASS);
#else
        qmc6308_power_info.on = 0;
        qmc6308_power_info.sensor_tag = TAG_MAG;
#endif
    }

    return true;
}

static int qmc6308_read_block(uint8_t addr, uint8_t *data, uint8_t len)
{
    int ret = 0;

    ret = sensor_i2c_read(qmc6308_msensor.info->hardware_info->i2c_dev, QMC6308_IIC_ADDR, addr, data, len);

    return ret;
}

static int qmc6308_write_reg(uint8_t addr, uint8_t data)
{
    int ret = 0;

    ret = sensor_i2c_write(qmc6308_msensor.info->hardware_info->i2c_dev, QMC6308_IIC_ADDR, addr, &data, 1);

    return ret;
}

static void qmc6308_set_layout(int layout)
{
    if (layout == 0) {
        c_map.sign[AXIS_X] = 1;
        c_map.sign[AXIS_Y] = 1;
        c_map.sign[AXIS_Z] = 1;
        c_map.map[AXIS_X] = AXIS_X;
        c_map.map[AXIS_Y] = AXIS_Y;
        c_map.map[AXIS_Z] = AXIS_Z;
    }
    else if (layout == 1) {
        c_map.sign[AXIS_X] = -1;
        c_map.sign[AXIS_Y] = 1;
        c_map.sign[AXIS_Z] = 1;
        c_map.map[AXIS_X] = AXIS_Y;
        c_map.map[AXIS_Y] = AXIS_X;
        c_map.map[AXIS_Z] = AXIS_Z;
    }
    else if (layout == 2) {
        c_map.sign[AXIS_X] = -1;
        c_map.sign[AXIS_Y] = -1;
        c_map.sign[AXIS_Z] = 1;
        c_map.map[AXIS_X] = AXIS_X;
        c_map.map[AXIS_Y] = AXIS_Y;
        c_map.map[AXIS_Z] = AXIS_Z;
    }
    else if (layout == 3) {
        c_map.sign[AXIS_X] = 1;
        c_map.sign[AXIS_Y] = -1;
        c_map.sign[AXIS_Z] = 1;
        c_map.map[AXIS_X] = AXIS_Y;
        c_map.map[AXIS_Y] = AXIS_X;
        c_map.map[AXIS_Z] = AXIS_Z;
    }
    else if (layout == 4) {
        c_map.sign[AXIS_X] = -1;
        c_map.sign[AXIS_Y] = 1;
        c_map.sign[AXIS_Z] = -1;
        c_map.map[AXIS_X] = AXIS_X;
        c_map.map[AXIS_Y] = AXIS_Y;
        c_map.map[AXIS_Z] = AXIS_Z;
    }
    else if (layout == 5) {
        c_map.sign[AXIS_X] = 1;
        c_map.sign[AXIS_Y] = 1;
        c_map.sign[AXIS_Z] = -1;
        c_map.map[AXIS_X] = AXIS_Y;
        c_map.map[AXIS_Y] = AXIS_X;
        c_map.map[AXIS_Z] = AXIS_Z;
    }
    else if (layout == 6) {
        c_map.sign[AXIS_X] = 1;
        c_map.sign[AXIS_Y] = -1;
        c_map.sign[AXIS_Z] = -1;
        c_map.map[AXIS_X] = AXIS_X;
        c_map.map[AXIS_Y] = AXIS_Y;
        c_map.map[AXIS_Z] = AXIS_Z;
    }
    else if (layout == 7) {
        c_map.sign[AXIS_X] = -1;
        c_map.sign[AXIS_Y] = -1;
        c_map.sign[AXIS_Z] = -1;
        c_map.map[AXIS_X] = AXIS_Y;
        c_map.map[AXIS_Y] = AXIS_X;
        c_map.map[AXIS_Z] = AXIS_Z;
    }
    else {
        c_map.sign[AXIS_X] = -1;
        c_map.sign[AXIS_Y] = 1;
        c_map.sign[AXIS_Z] = -1;
        c_map.map[AXIS_X] = AXIS_X;
        c_map.map[AXIS_Y] = AXIS_Y;
        c_map.map[AXIS_Z] = AXIS_Z;
    }
}

static int32_t qmc6308_get_chipid(void)
{
    int ret = 0;
    int i;
    unsigned char chip_id = 0x00;

    for (i = 0; i < 10; i++) {
        ret = qmc6308_read_block(QMC6308_CHIP_ID_REG, &chip_id, 1);
        if (ret == 0) {
            break;
        }
    }

    if (chip_id == QMC6308_ID) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "qmc6308 get_chipid chipid = 0x%x\n", chip_id);

        return IOT_ERR_SUCCESS;
    }
    else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "qmc6308 get_chipid fail chipid = 0x%x\n", chip_id);

        return IOT_ERR_S_FAILURE;
    }
}

void qmc6308_init_para(void)
{
    p_mag.slave_addr = QMC6308_IIC_ADDR;

    p_mag.ctrl1.bit.mode = QMC6308_MODE_CONTINUOUS;
    p_mag.ctrl1.bit.odr = 0;    /*QMC6308_ODR_10HZ; */
    p_mag.ctrl1.bit.osr1 = QMC6308_OSR1_8;
    p_mag.ctrl1.bit.osr2 = QMC6308_OSR2_8;

    p_mag.ctrl2.bit.setrst = QMC6308_SET_RESET_ON;
    p_mag.ctrl2.bit.range = QMC6308_RNG_30G;
    p_mag.ctrl2.bit.selftest = 0;
    p_mag.ctrl2.bit.softrst = 0;

    switch (p_mag.ctrl2.bit.range) {
        case QMC6308_RNG_30G:
            p_mag.ssvt = 1000;
            break;
        case QMC6308_RNG_12G:
            p_mag.ssvt = 2500;
            break;
        case QMC6308_RNG_8G:
            p_mag.ssvt = 3750;
            break;
        case QMC6308_RNG_2G:
            p_mag.ssvt = 15000;
            break;
        default:
            p_mag.ssvt = 1000;
            break;
    }
}

__attribute__ ((unused)) void qmc6308_soft_reset(void)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "qmc6308_soft_reset\n");
    qmc6308_write_reg(QMC6308_CTL_REG_TWO, 0x80);
    //sensor_delay_ms(10);
    qmc6308_write_reg(QMC6308_CTL_REG_TWO, 0x00);
    //sensor_delay_ms(2);
}

/* set odr , mode, */
__attribute__ ((unused)) int qmc6308_config_mode(unsigned char mode)
{
    int ret = 0;

    p_mag.ctrl1.bit.mode = mode;
    ret = qmc6308_write_reg(QMC6308_CTL_REG_ONE, p_mag.ctrl1.value);
    //sensor_delay_ms(1);

    return ret;
}

__attribute__ ((unused)) int qmc6308_config_odr(unsigned char odr)
{
    int ret = 0;

    p_mag.ctrl1.bit.odr = odr;
    ret = qmc6308_write_reg(QMC6308_CTL_REG_ONE, p_mag.ctrl1.value);
    //sensor_delay_ms(1);

    return ret;
}

/* set range , set/reset */
__attribute__ ((unused)) int qmc6308_config_range(unsigned char range)
{
    int ret = 0;

    p_mag.ctrl2.bit.range = range;
    ret = qmc6308_write_reg(QMC6308_CTL_REG_TWO, p_mag.ctrl2.value);

    return ret;
}

__attribute__ ((unused)) int qmc6308_config_setrst(unsigned char setrst)
{
    int ret = 0;

    p_mag.ctrl2.bit.setrst = setrst;
    ret = qmc6308_write_reg(QMC6308_CTL_REG_TWO, p_mag.ctrl2.value);

    return ret;
}

int qmc6308_config_selftest(unsigned char selftest)
{
    int ret = 0;

    if (selftest) {
        p_mag.ctrl2.bit.selftest = 1;
    }
    else {
        p_mag.ctrl2.bit.selftest = 0;
    }

    ret = qmc6308_write_reg(QMC6308_CTL_REG_TWO, p_mag.ctrl2.value);

    return ret;
}

static int qmc6308_selftest(SensorDevice *dev, void *arg)
{
    int ret = 0;
    uint8_t front_mag_data[6] = {0};
    uint8_t back_mag_data[6] = {0};
    Sensor_Self_Test_Result result = {QMC6308_ID, 0};

    if (dev->state & SENSOR_OPEN) {
        goto read_data;
    }

    qmc6308_init_para();
    qmc6308_enable(1);

read_data:

    ret = qmc6308_read_block(QMC6308_DATA_OUT_X_LSB_REG, front_mag_data, sizeof(front_mag_data));
    if (ret) {
        goto error;
    }
    printf("mag selftest front x = %d, y = %d, z = %d\n", front_mag_data[0], front_mag_data[1], front_mag_data[2]);

    ret = qmc6308_config_selftest(1);
    if (ret) {
        goto error;
    }
    sensor_delay_ms(50);
    ret = qmc6308_read_block(QMC6308_DATA_OUT_X_LSB_REG, back_mag_data, sizeof(back_mag_data));
    if (ret) {
        goto error;
    }
    printf("mag selftest back x = %d, y = %d, z = %d\n", back_mag_data[0], back_mag_data[1], back_mag_data[2]);

    if ((back_mag_data[0] != front_mag_data[0]) && (back_mag_data[1] != front_mag_data[1]) && (back_mag_data[2] != front_mag_data[2])) {
        result.success = 1;
    }
    else {
        goto error;
    }
    memcpy(arg, (void *)&result, sizeof(Sensor_Self_Test_Result));

    /* 关闭qmc6308 self test */
    ret = qmc6308_config_selftest(0);
    if (ret) {
        printf("qmc6308_config_selftest disable failed\n");
    }

    if (dev->state & SENSOR_CLOSE) {
        qmc6308_enable(0);
    }

    return IOT_ERR_SUCCESS;

error:
    /* 关闭qmc6308 self test */
    ret = qmc6308_config_selftest(0);
    if (ret) {
        printf("qmc6308_config_selftest disable failed\n");
    }

    result.success = 0;
    memcpy(arg, (void *)&result, sizeof(Sensor_Self_Test_Result));

    if (dev->state & SENSOR_CLOSE) {
        qmc6308_enable(0);
    }

    return IOT_ERR_S_FAILURE;
}

int qmc6308_enable(int en)
{
    int ret = 0;
    uint8_t value = 0;
    uint8_t count = 0;

    if (en) {
        do {
            ret |= qmc6308_write_reg(QMC6308_CTL_REG_THREE, 0x40);
            ret |= qmc6308_read_block(QMC6308_CTL_REG_THREE, &value, 1);
            count++;
        } while (value != 0x40 && count < 3);

        value = 0;
        count = 0;

        do {
            ret |= qmc6308_write_reg(QMC6308_CTL_REG_TWO, p_mag.ctrl2.value);
            ret |= qmc6308_read_block(QMC6308_CTL_REG_TWO, &value, 1);
            count++;
        } while (value != p_mag.ctrl2.value && count < 3);

        value = 0;
        count = 0;
        do {
            ret |= qmc6308_write_reg(QMC6308_CTL_REG_ONE, p_mag.ctrl1.value);
            ret |= qmc6308_read_block(QMC6308_CTL_REG_ONE, &value, 1);
            count++;
        } while (value != p_mag.ctrl1.value && count < 3);

    }
    else {
        ret = qmc6308_write_reg(QMC6308_CTL_REG_ONE, 0x00);
    }

    return ret;
}

__attribute__ ((unused)) int qmc6308_odr(unsigned int odr)
{
    int ret = QMC6308_OK;
    unsigned char odr_set = QMC6308_ODR_100HZ;

    if (p_mag.ctrl1.bit.mode == QMC6308_MODE_NORMAL) {
        ret = qmc6308_enable(0);

        if (odr <= 10) {
            odr_set = QMC6308_ODR_10HZ;
        }
        else if (odr <= 50) {
            odr_set = QMC6308_ODR_50HZ;
        }
        else if (odr <= 100) {
            odr_set = QMC6308_ODR_100HZ;
        }
        else if (odr <= 200) {
            odr_set = QMC6308_ODR_200HZ;
        }
        else {
            odr_set = QMC6308_ODR_100HZ;
        }

        ret = qmc6308_config_odr(odr_set);
        ret = qmc6308_enable(1);
    }

    return ret;
}


#if defined(QMC6308_MODE_SWITCH)
void qmc6308_setrst_auto_mode(short hw_d[3])
{
    if (p_mag.set_ctl.mode == 0) {/* set reset on */
        if ((QMC6308_ABS(hw_d[0]) > 6000) || (QMC6308_ABS(hw_d[1]) > 8000)) {
            p_mag.set_ctl.count++;
            if (p_mag.set_ctl.count >= 2) {
                qmc6308_write_reg(QMC6308_CTL_REG_ONE, 0x00);
                qmc6308_config_mode(QMC6308_MODE_SUSPEND);
                qmc6308_config_setrst(QMC6308_SET_ON);
                qmc6308_write_reg(QMC6308_CTL_REG_ONE, p_mag.ctrl1.value);
                qmc6308_config_mode(QMC6308_MODE_CONTINUOUS);
                p_mag.set_ctl.mode = 1;
                p_mag.set_ctl.count = 0;
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "qmc6308 mode switch to set only\n");
            }
        }
        else {
            p_mag.set_ctl.count = 0;
        }
    }
    else {  /* set only */
        int force_switch = 0;
        p_mag.set_ctl.count++;

        if (p_mag.set_ctl.count >= 50) {
            p_mag.set_ctl.count = 0;
            force_switch = 1;
        }
        if (((QMC6308_ABS(hw_d[0]) < 4000) && (QMC6308_ABS(hw_d[1]) < 6000)) || force_switch) {
            qmc6308_write_reg(QMC6308_CTL_REG_ONE, 0x00);
            qmc6308_config_mode(QMC6308_MODE_SUSPEND);
            qmc6308_config_setrst(QMC6308_SET_RESET_ON);
            qmc6308_write_reg(QMC6308_CTL_REG_ONE, p_mag.ctrl1.value);
            qmc6308_config_mode(QMC6308_MODE_CONTINUOUS);
            p_mag.set_ctl.mode = 0;
            p_mag.set_ctl.count = 0;
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "qmc6308 mode switch to set reset force:%d\n", force_switch);
        }
    }
}
#endif

static int qmc6308_read_mag_xyz(SensorDevice *dev)
{
    int res = 0;
    unsigned char mag_data[6];
    short hw_d[3] = { 0 };
    int t1 = 0;
    unsigned char rdy = 0;
    struct sensor_dat_point_t *points = (struct sensor_dat_point_t *)(dev->data_buf);

    /* Check status register for data availability */
    while (!(rdy & 0x01) && (t1 < 5)) {
        rdy = QMC6308_STATUS_REG;
        res = qmc6308_read_block(QMC6308_STATUS_REG, &rdy, 1);

        if (res) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read QMC6308_STATUS_REG error,ret=0x%x", __func__, res);
            break;
        }
        t1++;
    }
    res = qmc6308_read_block(QMC6308_DATA_OUT_X_LSB_REG, &mag_data[0], 6);

    if (res) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read QMC6308_DATA_OUT_X_LSB_REG error! ret=0x%x", __func__, res);

        return IOT_ERR_S_FAILURE;
    }
    hw_d[0] = (short)(((mag_data[1]) << 8) | mag_data[0]);
    hw_d[1] = (short)(((mag_data[3]) << 8) | mag_data[2]);
    hw_d[2] = (short)(((mag_data[5]) << 8) | mag_data[4]);
    //Unit:mG  1G = 100uT = 1000mG

    dev->data_len = 1;
    points->axis = TripleAxisSensorEvent;
    points->timestamp = (uint64_t)(sensor_get_ms());
    points->x = (float)c_map.sign[AXIS_X] * hw_d[c_map.map[AXIS_X]] / 10;
    points->y = (float)c_map.sign[AXIS_Y] * hw_d[c_map.map[AXIS_Y]] / 10;
    points->z = (float)c_map.sign[AXIS_Z] * hw_d[c_map.map[AXIS_Z]] / 10;

    return IOT_ERR_SUCCESS;
}

__attribute__ ((unused)) static void qmc6308_dump_reg(void)
{
    unsigned char ctrl_value;
    unsigned char wafer_id;
    unsigned char die_id[2];

    qmc6308_read_block(0x37, &wafer_id, 1);
    printf("qmc6308  wafer id:0x%x \n", wafer_id & 0x1f);
    qmc6308_read_block(0x38, die_id, 2);
    printf("qmc6308  die id:0x%x \n", (die_id[1] << 8) | die_id[0]);

    qmc6308_read_block(QMC6308_CTL_REG_ONE, &ctrl_value, 1);
    printf("qmc6308  0x%x=0x%x \n", QMC6308_CTL_REG_ONE, ctrl_value);
    qmc6308_read_block(QMC6308_CTL_REG_TWO, &ctrl_value, 1);
    printf("qmc6308  0x%x=0x%x \n", QMC6308_CTL_REG_TWO, ctrl_value);
    qmc6308_read_block(0x0d, &ctrl_value, 1);
    printf("qmc6308  0x%x=0x%x \n", 0x0d, ctrl_value);
}

static int32_t qmc6308_set_power(SensorDevice *dev, uint8_t on)
{
    (void)dev;
    int ret = 0;

    if (on) {
        msensor_power_on(1);
        qmc6308_enable(1);
    }
    else {
        msensor_power_on(0);
        qmc6308_enable(0);
    }

    return ret;
}

static int32_t qmc6308_init(SensorDevice *dev)
{
    int32_t ret = 0;

    (void)dev;
    memset(&qmc6308_power_info, 0x0, sizeof(qmc6308_power_info));
    memset(&compass_calibration_data, 0x0, sizeof(compass_calibration_data));

    msensor_power_on(1);

    ret = qmc6308_get_chipid();
    if (ret) {
        msensor_power_on(0);

        return IOT_ERR_S_FAILURE;
    }
    qmc6308_init_para();

    //set ic layout
    switch (sensor_get_ui_rotate_degree_value()) {
        case UI_ROTATE_0:
            qmc6308_set_layout(MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_0);
            break;
        case UI_ROTATE_90:
            qmc6308_set_layout(MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_90);
            break;
        case UI_ROTATE_180:
            qmc6308_set_layout(MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_180);
            break;
        case UI_ROTATE_270:
            qmc6308_set_layout(MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_270);
            break;
        default:
            qmc6308_set_layout(MSENSOR_QMC6308_LAYOUT_DIRECTION_ROTATE_0);
            break;
    }
    //msensor_power_on(MSENSOR_POWER_OFF);

    return IOT_ERR_SUCCESS;
}

static int32_t qmc6308_io_read_data(SensorDevice *dev)
{
    uint32_t ret = 0;

    if (!dev) {
        goto error;
    }

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret |= qmc6308_read_mag_xyz(dev);
            break;
        case SENSOR_FIFO_MODE:
            break;
        case SENSOR_ANYMOTION_INT:
            break;
    }

    return ret;
error:

    return ret;
}

static int32_t qmc6308_algo_init(SensorDevice *dev)
{
    float mag_offset[6] = {0};

    (void)dev;

    mag_offset[0] = compass_calibration_data.mag_offset_x;
    mag_offset[1] = compass_calibration_data.mag_offset_y;
    mag_offset[2] = compass_calibration_data.mag_offset_z;
    mag_offset[3] = compass_calibration_data.radius;

    qmc6308_need_calibrated = 0;
    if ((mag_offset[0] == 0.0f) && (mag_offset[1] == 0.0f) && (mag_offset[2] == 0.0f)) {
        qmc6308_need_calibrated = 1;
    }

    qst_ical_init(mag_offset);

    return IOT_ERR_SUCCESS;
}

static int32_t qmc6308_algo_process(SensorDevice *dev, void *arg)
{
    Sensor_Compass_Algo_Data *algo_data;
    struct sensor_dat_point_t *mag_raw_data;
    Sensor_Calibration_Data calibration_data;
    float accel_buf[3];
    float mag_calibrated_buf[3];
    REAL result_buf[3];
    REAL offset_buf[3];
    REAL radius;
    float yaw_result = 0.0f;
    int8_t accuracy_result = 0;

    if ((dev == NULL) || (arg == NULL) || (dev->data_buf == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    algo_data = (Sensor_Compass_Algo_Data *)arg;
    mag_raw_data = (struct sensor_dat_point_t *)dev->data_buf;

    memset(&calibration_data, 0, sizeof(calibration_data));
    algo_data->calibration_updated = 0;

    mag_calibrated_buf[0] =
        (float)(mag_raw_data->x * qst_softpara[0][0] +
                mag_raw_data->y * qst_softpara[0][1] +
                mag_raw_data->z * qst_softpara[0][2]);
    mag_calibrated_buf[1] =
        (float)(mag_raw_data->x * qst_softpara[1][0] +
                mag_raw_data->y * qst_softpara[1][1] +
                mag_raw_data->z * qst_softpara[1][2]);
    mag_calibrated_buf[2] =
        (float)(mag_raw_data->x * qst_softpara[2][0] +
                mag_raw_data->y * qst_softpara[2][1] +
                mag_raw_data->z * qst_softpara[2][2]);

    accel_buf[0] = -algo_data->accel_x;
    accel_buf[1] = algo_data->accel_y;
    accel_buf[2] = algo_data->accel_z;

    convert_magnetic(mag_calibrated_buf, result_buf, offset_buf, &radius, &accuracy_result);

    if ((accuracy_result == 3) && qmc6308_need_calibrated) {
        calibration_data.mag_offset_x = offset_buf[0];
        calibration_data.mag_offset_y = offset_buf[1];
        calibration_data.mag_offset_z = offset_buf[2];
        calibration_data.radius = radius;

        qmc6308_set_compass_calibration_data(&calibration_data);
        qmc6308_need_calibrated = 0;

        memcpy(&algo_data->calibration_data, &calibration_data, sizeof(calibration_data));
        algo_data->calibration_updated = 1;
    }

    /* accuracy_result == 3 means calibration is complete.  A value of 2
     * means calibration is still in progress.  Strong magnetic interference
     * may also make the accuracy fall from 3 to 2.
     */

    QST_ORI_progress(accel_buf, result_buf, &yaw_result, &accuracy_result);

    algo_data->yaw = yaw_result;
    algo_data->accuracy = (uint8_t)accuracy_result;

    return IOT_ERR_SUCCESS;
}

static int32_t qmc6308_algo_clean_up(SensorDevice *dev)
{
    (void)dev;
    return IOT_ERR_SUCCESS;
}

static int32_t qmc6308_control(SensorDevice *dev, int cmd, void *arg)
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
            break;
        case SENSOR_CTRL_SET_ODR:
            break;
        case SENSOR_CTRL_SET_MODE:
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = qmc6308_set_power(dev, *(uint8_t *)(arg));
            break;
        case SENSOR_CTRL_SELF_TEST:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            ret = qmc6308_selftest(dev, arg);
            break;
        case SENSOR_CTRL_ALGO_INIT:
            ret = qmc6308_algo_init(dev);
            break;
        case SENSOR_CTRL_ALGO_PROCESS:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = qmc6308_algo_process(dev, arg);
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            ret = qmc6308_algo_clean_up(dev);
            break;
        case SENSOR_CTRL_GET_POWER_INFO:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            memcpy(arg, &qmc6308_power_info, sizeof(qmc6308_power_info));
            break;
        case SENSOR_CTRL_SET_CALIBRATION_DATA:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            qmc6308_set_compass_calibration_data(arg);
            break;
        default:
            break;
    }

    return ret;
}

static void qmc6308_irq_handler(sensor_timer_cb_para_t arg)
{
    (void)arg;
    sensor_irq_cb_set_flag(&qmc6308_msensor);
}

static const SensorOps qmc6308_ops = {
    .init = qmc6308_init,
    .io_read_data = qmc6308_io_read_data,
    .control = qmc6308_control,
};

static const SensorHardWareInfo qmc6308_hw_info = {
    .i2c_dev = MSENSOR_I2C_INDEX,
    .slave_addr = QMC6308_IIC_ADDR,
    .pin_conf_index = 0,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = 20,//qmc6308 not support fifo mode,set fifo max = 20
    .chip_id = 0x80,
};

static SensorInfo qmc6308_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_50HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_POLLING_MODE,
    .sample_range = 30,//default 30G
    .hardware_info = &qmc6308_hw_info,
};

SensorDevice qmc6308_msensor = {
    .ops = &qmc6308_ops,
    .name = "qmc6308",
    .tag = TAG_MAG,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_MSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &qmc6308_info,
    .polling_timer = NULL,
    .polling_period = MSENSOR_TIMER_PERIOD,
    .polling_timer_callback = qmc6308_irq_handler,
};
#endif
