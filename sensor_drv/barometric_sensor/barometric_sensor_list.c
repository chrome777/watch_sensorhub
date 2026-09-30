#include "barometric_sensor_list.h"
#include <math.h>
#ifdef USE_BARO_SENSOR_LPS22HHTR
#include "LPS22HHTR_reg.h"
#endif

#ifdef USE_BARO_SENSOR_MSPC110
#include "mspc110_drv.h"
#endif

#ifdef USE_BARO_SENSOR_MSPC870W
#include "mspc870w_drv.h"
#endif

#ifdef USE_BARO_SENSOR_STK71263
#include "stk71263.h"
#endif

#undef LOG_TAG
#define LOG_TAG "baro_drv"

static SensorStatusInfo barometer_power_info;
static SensorDevice *baro_sensor;

static air_pressure_info_t pr_info;

static int32_t baro_offset_value; /* 存放整机校准时气压的offset值 */

/****************************************************************************************
 * lps22hhtr use fifo + int mode, watermark set 10, odr is 25HZ
 * msp110 no int gpio, use fifo + polling mode, odr is 25HZ，but sensor only support 33HZ
 * Subsequent algorithms can reduce frequency as needed
 * 通过i2c 1次性从fifo中读取10组数据耗时约1.8543ms
 *****************************************************************************************/

static SensorDevice *baro_sensor_arr[] = {
#ifdef USE_BARO_SENSOR_LPS22HHTR
    &lps22hhtr_sensor,
#endif

#ifdef USE_BARO_SENSOR_MSPC110
    &msp110_sensor,
#endif

#ifdef USE_BARO_SENSOR_MSPC870W
    &msp870w_sensor,
#endif

#ifdef USE_BARO_SENSOR_STK71263
    &stk71263_sensor,
#endif

    NULL,
};

bool barosensor_power_on(int ctl)
{
    if (ctl) {
#ifndef SENSOR_HUB_APP
        pmic_sensor_power_set(POWER_ON, SENSOR_TYPE_BAROMETRIC);
#else
        barometer_power_info.on = 1;
        barometer_power_info.sensor_tag = TAG_BAROMETER;
#endif
    }
    else {
#ifndef SENSOR_HUB_APP
        pmic_sensor_power_set(POWER_OFF, SENSOR_TYPE_BAROMETRIC);
#else
        barometer_power_info.on = 0;
        barometer_power_info.sensor_tag = TAG_BAROMETER;
#endif
    }

    return true;
}

void barosensor_get_power_info(void *arg)
{
    if (arg) {
        memcpy(arg, &barometer_power_info, sizeof(barometer_power_info));
    }
}

int32_t get_baro_offset_value(void)
{
    return baro_offset_value;
}

void set_baro_offset_value(int32_t value)
{
    baro_offset_value = value;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "%s baro_offset_value = %d\n", __func__, baro_offset_value);
}

int32_t calculate_baro_offset_value(SensorDevice *dev, uint32_t ambient_air_pressure, void *arg)
{
    uint32_t average_value = 0;
    uint32_t total_value = 0;
    struct sensor_dat_point_t *dst_buf = NULL;
    uint8_t retry_count = 0;
    Sensor_Calibration_Data data;
    memset(&data, 0, sizeof(data));

    if (!dev) {
        goto error;
    }

retry:
    /* 更新dev->buf中存放的有效数据 */
    sensor_delay_ms(dev->info->fifo_wm * 1000 / dev->info->odr); /* 确保sensor传感器已产生一组数据 */
    dev->ops->io_read_data(dev);

    if (dev->data_len) {
        dst_buf = (struct sensor_dat_point_t *)(dev->data_buf);
        for (uint8_t i = 0; i < dev->data_len; i++) {
            dst_buf->x -= baro_offset_value;
            total_value += dst_buf->x;
            dst_buf++;
        }
        average_value = total_value / dev->data_len; /* 计算sensor数据的平均值 */
        baro_offset_value = ambient_air_pressure - average_value;
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "%s baro_offset_value = %d\n", __func__, baro_offset_value);
    }
    else {
        /* dev->buf中未存放有效数据，调用一次read函数获取sensor原始数据 */
        retry_count++;
        if (retry_count < BAROMETER_CALIBRATE_RETRY_COUNT) {
            goto retry;
        }
    }

    /* 始终未获取到sensor的原始数据 */
    if (retry_count == BAROMETER_CALIBRATE_RETRY_COUNT) {
        goto error;
    }

    /* 校准之后的结果保存到arg指向的内存空间 */
    data.baro_offset_value = baro_offset_value;
    data.baro_success_flag = 1;
    if (arg) {
        memcpy(arg, &data, sizeof(data));
    }

    return IOT_ERR_S_SUCCESS;

error:
    data.baro_success_flag = 0;
    if (arg) {
        memcpy(arg, &data, sizeof(data));
    }

    return IOT_ERR_S_FAILURE;
}

/* 更新当地的标准气压值 */
void sensorhub_update_air_pressure_value(rpc_shub_air_pressure_data_t *data)
{
    if (!data) {
        return;
    }
    pr_info.timestamp = data->info.timestamp;
    pr_info.status = data->info.status;
    pr_info.value = data->info.value;
}

/* 判断获取的当地标准气压值是否过期，如果已经超过1天则为过期数据 */
void judge_standard_air_pressure_data_expired(void)
{
    uint64_t cur_utc_s = sasos_pmic_rtc_get_utc_sec();
    if ((cur_utc_s - pr_info.timestamp) > ONE_DAY_S) {
        pr_info.status = PRESSURE_INVALID;
    }
}

/* p: 当前气压，单位 hPa
 * p0: 海平面气压，单位 hPa
 * 常数 44330 是根据标准大气模型推导出来的
 */
float barosensor_calculate_altitude(float p)
{
    judge_standard_air_pressure_data_expired();

    if (p <= 0) {
        return 0.0f;
    }

    float standard_p0 = pr_info.status ? SEA_LEVEL_PRESSURE_VALUE_DEFAULT : pr_info.value;

    return 44330.0f * (1.0f - powf(p / standard_p0, 1.0f / 5.256f));
}

static void baro_sensor_irq_handler(void)
{
    if (!baro_sensor) {
        return;
    }
    baro_sensor->new_timestamp = sensor_get_ms();
    sensor_irq_cb_set_flag(baro_sensor);
}

int baro_sensor_drv_init(void)
{
    /* 赋初值 */
    pr_info.timestamp = sasos_pmic_rtc_get_utc_sec();
    pr_info.status = PRESSURE_INVALID;
    pr_info.value = SEA_LEVEL_PRESSURE_VALUE_DEFAULT;

    baro_offset_value = 0;

    memset(&barometer_power_info, 0x0, sizeof(barometer_power_info));

    baro_sensor = sensor_register(baro_sensor_arr);
    if (baro_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    if (baro_sensor->info->work_mode == SENSOR_FIFO_MODE) {
        sensor_set_gpio_direction(baro_sensor->info->hardware_info->gpio_irq_1, 0);//input
        sensor_gpio_register_handler(baro_sensor->info->hardware_info->gpio_irq_1, baro_sensor->info->hardware_info->int_polarity, (Sensor_Int_Handler)baro_sensor_irq_handler);
    }

    return IOT_ERR_SUCCESS;
}
