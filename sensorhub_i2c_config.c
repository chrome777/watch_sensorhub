#include "sensorhub_i2c_config.h"

/* watch1 sensorhub的i2c外部上拉电阻都没接，使用的是pin内部的spu模式，为避免漏电，sensor i2c的配置应遵守如下规则
   1 若sensor所使用的电源为长供电，其连接的i2c pin一直配置为spu模式。
   2 若sensor所使用的电源可开关，其连接的i2c pin在sensor open的时候配置为spu模式，在sensor close的时候关闭spu模式
   配置为pull_down模式。
 **watch1 sensorhub的gsensor为长供电，使用i2c3,i2c3不配置为pull_down模式。
 **watch1 sensorhub的佩戴检测需要一直使能，心率使用的是i2c2,i2c2不配置为pull down模式。
 */
I2C_UNIT get_sensor_i2c_index(SensorTag tag)
{
    switch (tag) {
        case TAG_ACCEL:
        case TAG_GYRO:
        case TAG_STEP:
        case TAG_ORIENTATION:
        case TAG_WAKEUP:
            return AG_SENSOR_I2C_INDEX;
#ifdef USE_PPG_ACCEL
        case TAG_PPG_ACCEL:
            return G_SENSOR_I2C_INDEX;
#endif
        case TAG_HEART:
        case TAG_SPO2:
        case TAG_RRI:
        case TAG_OFFBODY:
        case TAG_PRESSURE:
        case TAG_HRV:
        case TAG_GLU:
        case TAG_ME:
        case TAG_BP:
        case TAG_RR:
        case TAG_COMBINE:
        case TAG_HR_CALIBRATE:
        case TAG_HR_LEAK:
        case TAG_HR_IR:
        case TAG_HR_BIO:
            return HR_SENSOR_I2C_INDEX;

        case TAG_UV:
            return UV_SENSOR_I2C_INDEX;

        case TAG_ALS:
            return ALS_SENSOR_I2C_INDEX;

        case TAG_3IN1:
            return _3IN1_SENSOR_I2C_INDEX;

        case TAG_TEMPERATURE:
            return TEMP_SENSOR_I2C_INDEX;

        case TAG_PS:
            return PSENSOR_I2C_INDEX;

        case TAG_BAROMETER:
            return BARO_SENSOR_I2C_INDEX;

        case TAG_MAG:
            return MSENSOR_I2C_INDEX;

        case TAG_VAD:
            return VAD_SENSOR_I2C_INDEX;

        default:
            return SYS_I2C_MAX;
    }
}

#if 0
//sasos write和read的时候会查询如果i2c pin没有上电。会i2c_reset给上电, 初始化时候，sensorhub不需要自己保证给i2c gpio上电。
/**
 * @brief 初始化 Sensor I2C 引脚配置。
 * 开机后默认将 I2C0 I2C1 引脚配置为 Pull-down，避免无设备订阅或使用 I2C 时，
 * 引脚处于悬空状态而产生漏电。
 *
 * @note 本函数在整个系统运行期间只能调用一次，禁止重复初始化。
 */
void sensor_i2c_pin_init(void)
{
    /* 配置i2c */
    shub_drv_pin_cfg(SASOS_SHB_GPIO_00, Alt1, PullDown, EdgeNone, DrvStrDefault);    //i2c0 scl
    shub_drv_pin_cfg(SASOS_SHB_GPIO_01, Alt1, PullDown, EdgeNone, DrvStrDefault);    //i2c0 sda

    shub_drv_pin_cfg(SASOS_SHB_GPIO_02, Alt1, PullDown, EdgeNone, DrvStrDefault);    //i2c1 scl
    shub_drv_pin_cfg(SASOS_SHB_GPIO_03, Alt1, PullDown, EdgeNone, DrvStrDefault);    //i2c1 sda

    shub_drv_pin_cfg(SASOS_SHB_GPIO_08, Alt2, StrongPullUp, EdgeNone, DrvStrDefault);    //i2c2 scl
    shub_drv_pin_cfg(SASOS_SHB_GPIO_09, Alt2, StrongPullUp, EdgeNone, DrvStrDefault);    //i2c2 sda

    /* gsensor使用i2c3, gsensor在watch1上是长供电，i2c3一直配置为StrongPullUp 模式 */
    shub_drv_pin_cfg(SASOS_SHB_GPIO_10, Alt2, StrongPullUp, EdgeNone, DrvStrDefault);    //i2c3 scl
    shub_drv_pin_cfg(SASOS_SHB_GPIO_11, Alt2, StrongPullUp, EdgeNone, DrvStrDefault);    //i2c3 sda
}
#endif

#if 0
/**
 * @brief I2C0 引脚复位回调，是sensor_run_loop_init初始化一次注册给sasos，sasos必须在有i2c锁保护（且不允许shub sleep）的期间，做i2c reset的时候先重新上下电i2c的gpio。
 * sensorhub不可以调用。给sasos调用的
 */
void sensor_i2c0_pin_reset(void)
{
    shub_drv_pin_cfg(SASOS_SHB_GPIO_00, Alt1, PullDown, EdgeNone, DrvStrDefault);    //i2c0 scl
    shub_drv_pin_cfg(SASOS_SHB_GPIO_01, Alt1, PullDown, EdgeNone, DrvStrDefault);    //i2c0 sda
    sensor_delay_ms(1);
    shub_drv_pin_cfg(SASOS_SHB_GPIO_00, Alt1, StrongPullUp, EdgeNone, DrvStrDefault);    //i2c0 scl
    shub_drv_pin_cfg(SASOS_SHB_GPIO_01, Alt1, StrongPullUp, EdgeNone, DrvStrDefault);    //i2c0 sda
}

/**
 * @brief I2C1 引脚复位回调，是sensor_run_loop_init初始化一次注册给sasos，sasos必须在有i2c锁保护（且不允许shub sleep）的期间，做i2c reset的时候先重新上下电i2c的gpio。
 * sensorhub不可以调用。给sasos调用的
 */
void sensor_i2c1_pin_reset(void)
{
    shub_drv_pin_cfg(SASOS_SHB_GPIO_02, Alt1, PullDown, EdgeNone, DrvStrDefault);    //i2c1 scl
    shub_drv_pin_cfg(SASOS_SHB_GPIO_03, Alt1, PullDown, EdgeNone, DrvStrDefault);    //i2c1 sda
    sensor_delay_ms(1);
    shub_drv_pin_cfg(SASOS_SHB_GPIO_02, Alt1, StrongPullUp, EdgeNone, DrvStrDefault);    //i2c1 scl
    shub_drv_pin_cfg(SASOS_SHB_GPIO_03, Alt1, StrongPullUp, EdgeNone, DrvStrDefault);    //i2c1 sda
}

/**
 * @brief I2C2 引脚复位回调，是sensor_run_loop_init初始化一次注册给sasos，sasos必须在有i2c锁保护（且不允许shub sleep）的期间，做i2c reset的时候先重新上下电i2c的gpio。
 * sensorhub不可以调用。给sasos调用的
 */
void sensor_i2c2_pin_reset(void)
{
    shub_drv_pin_cfg(SASOS_SHB_GPIO_08, Alt2, PullDown, EdgeNone, DrvStrDefault);    //i2c2 scl
    shub_drv_pin_cfg(SASOS_SHB_GPIO_09, Alt2, PullDown, EdgeNone, DrvStrDefault);    //i2c2 sda
    sensor_delay_ms(1);
    shub_drv_pin_cfg(SASOS_SHB_GPIO_08, Alt2, StrongPullUp, EdgeNone, DrvStrDefault);    //i2c2 scl
    shub_drv_pin_cfg(SASOS_SHB_GPIO_09, Alt2, StrongPullUp, EdgeNone, DrvStrDefault);    //i2c2 sda
}

/**
 * @brief I2C3 引脚复位回调，是sensor_run_loop_init初始化一次注册给sasos，sasos必须在有i2c锁保护（且不允许shub sleep）的期间，做i2c reset的时候先重新上下电i2c的gpio。
 * sensorhub不可以调用。给sasos调用的
 */
void sensor_i2c3_pin_reset(void)
{
    shub_drv_pin_cfg(SASOS_SHB_GPIO_10, Alt2, PullDown, EdgeNone, DrvStrDefault);   //i2c3 scl
    shub_drv_pin_cfg(SASOS_SHB_GPIO_11, Alt2, PullDown, EdgeNone, DrvStrDefault);   //i2c3 sda
    sensor_delay_ms(1);
    shub_drv_pin_cfg(SASOS_SHB_GPIO_10, Alt2, StrongPullUp, EdgeNone, DrvStrDefault);//i2c3 scl
    shub_drv_pin_cfg(SASOS_SHB_GPIO_11, Alt2, StrongPullUp, EdgeNone, DrvStrDefault);//i2c3 sda
}
#endif

/*
 * sensor如果i2c write或者read失败，可以通过强制i2c pin下电，再上电后重新初始化i2c，恢复i2c的读写。
 * sensor.c中gsensor_monitor_timer_start是监控gsenosr中断不来做的恢复。如果i2c_write失败导致中断状态寄存器没有复位，是会出现gsensor中断不来情况。所以可以先做i2c的恢复，如果中断还是异常，再走中断异常处理。
 */
void sensor_i2c_recovery(SensorTag tag)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : sensor tag : %d!", __func__, tag);

    I2C_UNIT index = get_sensor_i2c_index(tag);
    if (index == SYS_I2C_MAX) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : invalid sensor tag : %d!", __func__, tag);
        return;
    }
    sensor_i2c_reset((i2c_t)index);
}

/*
 * sensor close的时候获取i2c index对应的pin直接pull down，防止漏电，在i2c read或者write的时候先读一下pin状态，如果pull down就调用i2c reset，恢复上电。
 * 有sensor 共用i2c，但是sensor_i2c_reset， sensor_i2c_pin_set_level， sensor_i2c_write, sensor_i2c_read都是i2c mutex保护。
 * 所以i2c 读写中不会发生别别的线程强制关闭了i2c的gpio
 */
void sensor_open_i2c_pin_config_func(SensorTag tag, uint8_t on)
{
    I2C_UNIT index = get_sensor_i2c_index(tag);

    if (index == SYS_I2C_MAX) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : invalid sensor tag : %d!", __func__, tag);
        return;
    }

    /*
     * sasos_i2c_reset() 内部会完成 I2C SCL/SDA 引脚的拉低、拉高操作。
     * 当需要 Strong Pull-up 时，直接调用 sensor_i2c_reset() 即可，
     * 无需额外配置 I2C 引脚。
     */
    if (on) {
        sensor_i2c_reset(index);
    } else {
        sensor_i2c_pin_set_level(index, 0);
    }
}
