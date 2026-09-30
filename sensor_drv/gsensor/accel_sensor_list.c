#include "accel_sensor_list.h"
#ifdef USE_GSENSOR_STK8321
#include "stk8321.h"
#endif
#ifdef USE_GSENSOR_ICM42670
#include "inv_imu_driver.h"
#endif
#ifdef USE_GSENSOR_LSM6DSO
#include "lsm6dso_drv.h"
#include "lsm6dso_step.h"
#include "lsm6dso_orientation.h"
#endif
#ifdef USE_LSM6DSO_WAKEUP
#include "lsm6dso_wakeup.h"
#endif
#ifdef USE_GSENSOR_QMAX981
#include "qmax981.h"
#endif
#ifdef USE_GSENSOR_DA217
#include "da21x_gsensor.h"
#endif

#ifdef USE_GSENSOR_QMI8658
#include "qmi8658.h"
#endif

#ifdef USE_GSENSOR_QMAX981
#include "qmax981.h"
#endif

#ifdef USE_GSENSOR_LSM6DSV
#include "lsm6dsv_drv.h"
#endif

#ifdef ALGO_SUPPORT_STEP_FUNC
#include "common_step_counter_api.h"
#endif

#ifdef ALGO_SUPPORT_ORIENTATION_FUNC
#include "sensor_orientation_api.h"
#endif

#ifdef ALGO_SUPPORT_WAKEUP_FUNC
#include "sensor_wakeup_api.h"
#endif

#ifdef USE_PPG_ACCEL_KX122
#include "kx122_drv.h"
#endif

static SensorDevice *sensor;
static SensorDevice *step_sensor;
static SensorDevice *orientation_sensor;
static SensorDevice *wakeup_sensor;
static SensorDevice *accel_sensor;
static SensorDevice *gyro_sensor;
#ifdef USE_PPG_ACCEL
static SensorDevice *ppg_accel_sensor;
#endif
/**********************************************************************************************
   gsensor    gyro     step    handup      work current(uA)      driver_code_name
   stk8321     N        N       N             N                    stk8321(USE_GSENSOR_STK8321)
   icm42670    Y        N       N             N                    icm42670(USE_GSENSOR_ICM42670)
   da215s      N        Y       N             N                    da215s(USE_GSENSOR_DA217)
   da267       N        Y       N             N                    da215s(USE_GSENSOR_DA217)
   qmx981      N        Y       Y(bug)        N                    qma6100p(USE_GSENSOR_QMAX981)
   qm6001p     N        Y       Y(bug)        N                    qma6100p(USE_GSENSOR_QMAX981)
   lsm6dso     Y        Y       Y          16.37                   lsm6dso(USE_GSENSOR_LSM6DSO)
 ***********************************************************************************************/

/***********************************************************************************************
   watchone A0 XIP方式(未开启cache) i2c read 10组gsensor数据耗时约32ms左右。
   watchone Z1 sram i2c read 10组gsensor数据耗时约8ms左右。
***********************************************************************************************/

static SensorDevice *accel_sensor_arr[] = {

#ifdef USE_GSENSOR_LSM6DSO
    &lsm6dso_accel_sensor,
#endif

#ifdef USE_GSENSOR_ICM42670
    &icm42670_accel_sensor,
#endif

#ifdef USE_GSENSOR_STK8321
    &stk8321_gsensor,
#endif

#ifdef USE_GSENSOR_DA217
    &da215s_gsensor,
#endif

#ifdef USE_GSENSOR_QMAX981
    &qmax981_gsensor,
#endif

#ifdef USE_GSENSOR_QMI8658
    &qmi8658_accel_sensor,
#endif

#ifdef USE_GSENSOR_LSM6DSV
    &lsm6dsv_accel_sensor,
#endif

    NULL,
};

static SensorDevice *gyro_sensor_arr[] = {

#ifdef USE_GSENSOR_LSM6DSO
    &lsm6dso_gyro_sensor,
#endif

#ifdef USE_GSENSOR_ICM42670
    &icm42670_gyro_sensor,
#endif

#ifdef USE_GSENSOR_QMI8658
    &qmi8658_gyro_sensor,
#endif

#ifdef USE_GSENSOR_LSM6DSV
    &lsm6dsv_gyro_sensor,
#endif

    NULL,
};

static SensorDevice *step_sensor_arr[] = {

#ifdef USE_GSENSOR_LSM6DSO
    &lsm6dso_step_sensor,
#endif

#ifdef USE_GSENSOR_ICM42670
    &icm42670_step_sensor,
#endif

#ifdef USE_GSENSOR_DA217
    &da215s_step_sensor,
#endif

#ifdef USE_GSENSOR_QMAX981
    &qmax981_step_sensor,
#endif
    NULL,
};

static SensorDevice *wakeup_sensor_arr[] = {

#ifdef USE_LSM6DSO_WAKEUP
    &lsm6dso_wakeup_sensor,
#endif

    NULL,
};

static SensorDevice *orientation_sensor_arr[] = {

#ifdef USE_LSM6DSO_ORIENTATION
    &lsm6dso_orientation_sensor,
#endif

    NULL,
};

#ifdef USE_PPG_ACCEL
static SensorDevice *ppg_accel_sensor_arr[] = {

#ifdef USE_PPG_ACCEL_KX122
    &kx122_accel_sensor,
#endif

    NULL,
};
#endif

#ifdef CONFIG_GSENSOR_USE_SPI
/*******************************************************************************
* lsm6dso支持最大的SPI速率为10MHZ
* SPI_BUS_SSP1表示DMA模式
* SPI_BUS_SSP1_IRQ表示irq+fifo模式
* SPI_BUS_SSP1_POLL表示polling模式
* 测试组合如下:
* 1 SPI_BUS_SSP1, SPI_CLK_6500KHZ,逻辑分析仪实测CLK 3.33MHZ。
* 2 SPI_BUS_SSP1_IRQ, SPI_CLK_6500KHZ,逻辑分析仪上实测CLK 3.33MHZ。
* 3 SPI_BUS_SSP1_POLL, SPI_CLLK_6500KHZ。
*******************************************************************************/
const sensor_spi_info_t gsensor_spi_info = {
    .bus = SPI_BUS_SSP1,
    .clk = SPI_CLK_6500KHZ,
    .work_mode = SPI_MODE_3,
    .wire_mode = SPI_4_WIRE_MODE,
    .cs = SASOS_SHB_GPIO_05,
};

sensor_spi_info_t *gsensor_spi_info_get(void)
{
    return &gsensor_spi_info;
}
#endif

static void accel_sensor_irq_handler(void)
{
    if (accel_sensor) {
        accel_sensor->new_timestamp = sensor_get_ms();
    }

    if (gyro_sensor) {
        gyro_sensor->new_timestamp = sensor_get_ms();
    }

    if (step_sensor) {
        step_sensor->new_timestamp = sensor_get_ms();
    }

    if (step_sensor) {
        wakeup_sensor->new_timestamp = sensor_get_ms();
    }

    sensor_irq_cb_set_flag(sensor);
}

#if defined(USE_LSM6DSO_ORIENTATION) && defined(LSM6DSO_ORIENTATION_EVENT_MAP_INT2)
static void accel_sensor_irq_2_handler(void)
{
    orientation_sensor->new_timestamp = sensor_get_ms();
    sensor_irq_cb_set_flag(orientation_sensor);
}
#endif

int accel_sensor_drv_init(void)
{
    gsensor_support_hardware_info_t *hardware_info = NULL;

    accel_sensor = sensor_register(accel_sensor_arr);
    if (accel_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    accel_sensor->irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG;
    sensor_set_gpio_direction(accel_sensor->info->hardware_info->gpio_irq_1, 0);//input
    sensor_gpio_register_handler(accel_sensor->info->hardware_info->gpio_irq_1, accel_sensor->info->hardware_info->int_polarity, (Sensor_Int_Handler)accel_sensor_irq_handler);

    /* 如果gsensor支持硬件计步将不调用common_step_counter_device_register函数，common_step_counter_api.c里面的local_dev为空表示使用软计步 */
    hardware_info = (gsensor_support_hardware_info_t *)(accel_sensor->hardware_info);
    if ((hardware_info == NULL) || (hardware_info->support_hardware_step == 0)) {
#ifdef ALGO_SUPPORT_STEP_FUNC
        common_step_counter_device_register(accel_sensor);
#endif
    }

    /* 如果gsensor支持硬件orientation将不调用sensor_orientation_device_register函数，sensor_orientation_api.c里面的local_dev为空表示使用软件方法计算orientation */
    if ((hardware_info == NULL) || (hardware_info->support_hardware_orientation == 0)) {
#ifdef ALGO_SUPPORT_ORIENTATION_FUNC
        sensor_orientation_device_register(accel_sensor);
#endif
    }

    sensor = accel_sensor;

    return IOT_ERR_SUCCESS;
}

int gyro_sensor_drv_init(void)
{
    gyro_sensor = sensor_register(gyro_sensor_arr);
    if (gyro_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    gyro_sensor->irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG;
    sensor_set_gpio_direction(gyro_sensor->info->hardware_info->gpio_irq_1, 0);//input
    sensor_gpio_register_handler(gyro_sensor->info->hardware_info->gpio_irq_1, gyro_sensor->info->hardware_info->int_polarity, (Sensor_Int_Handler)accel_sensor_irq_handler);
    sensor = gyro_sensor;

    return IOT_ERR_SUCCESS;
}

int step_sensor_drv_init(void)
{
    step_sensor = sensor_register(step_sensor_arr);
    if (step_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    step_sensor->irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG;
    sensor_set_gpio_direction(step_sensor->info->hardware_info->gpio_irq_1, 0);//input
    sensor_gpio_register_handler(step_sensor->info->hardware_info->gpio_irq_1, step_sensor->info->hardware_info->int_polarity, (Sensor_Int_Handler)accel_sensor_irq_handler);
#ifdef ALGO_SUPPORT_STEP_FUNC
    common_step_counter_device_register(step_sensor);
#endif
    sensor = step_sensor;

    return IOT_ERR_SUCCESS;
}

int orientation_sensor_drv_init(void)
{
    orientation_sensor = sensor_register(orientation_sensor_arr);
    if (orientation_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }

#if defined(USE_LSM6DSO_ORIENTATION) && defined(LSM6DSO_ORIENTATION_EVENT_MAP_INT2)
    orientation_sensor->irq_cb_flag = SENSOR_GSENSOR_ORIENTATION_IRQ_FLAG;
    sensor_set_gpio_direction(orientation_sensor->info->hardware_info->gpio_irq_2, 0);//input
    sensor_gpio_register_handler(orientation_sensor->info->hardware_info->gpio_irq_2, orientation_sensor->info->hardware_info->int_polarity, (Sensor_Int_Handler)accel_sensor_irq_2_handler);
#endif

#ifdef ALGO_SUPPORT_ORIENTATION_FUNC
    sensor_orientation_device_register(orientation_sensor);
#endif

    return IOT_ERR_SUCCESS;
}

int wakeup_sensor_drv_init(void)
{
    wakeup_sensor = sensor_register(wakeup_sensor_arr);
    if (wakeup_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    wakeup_sensor->irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG;
    sensor_set_gpio_direction(wakeup_sensor->info->hardware_info->gpio_irq_1, 0);//input
    sensor_gpio_register_handler(wakeup_sensor->info->hardware_info->gpio_irq_1, wakeup_sensor->info->hardware_info->int_polarity, (Sensor_Int_Handler)accel_sensor_irq_handler);
#ifdef ALGO_SUPPORT_WAKEUP_FUNC
    sensor_wakeup_device_register(wakeup_sensor);
#endif
    sensor = wakeup_sensor;

    return IOT_ERR_SUCCESS;
}

#ifdef USE_PPG_ACCEL
int ppg_accel_sensor_drv_init(void)
{
    ppg_accel_sensor = sensor_register(ppg_accel_sensor_arr);
    if (ppg_accel_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}
#endif
