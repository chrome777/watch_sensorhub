#include "sensor_compass_api.h"
#include "sensor_algo_api.h"
#ifdef SENSOR_HUB_APP
#include "sensorhub_rpc_client.h"
#else
#include "sensor_algo_data.h"
#include "ap_file.h"
#endif

#ifdef ALGO_SUPPORT_COMPASS_FUNC

#define COMPASS_BUF_SIZE_MAX    64 /* Allow two cached data records */

static char compass_buf[COMPASS_BUF_SIZE_MAX];
static tsrb_t compass_rb;
static struct sensor_dat_point_t compass_yaw_data;
struct sensor_dat_point_t compass_raw_data;

void sensor_algo_compass_callback(float yaw, uint8_t accuracy)
{
    Sensor_Item *item = NULL;
    SensorItemInfo *node = NULL;
    SensorDevice *local_dev = NULL;

    compass_yaw_data.axis = SingleAxisSensorEvent;
    compass_yaw_data.ix = accuracy;
    compass_yaw_data.y = yaw;

    local_dev = get_sensor_device(TAG_MAG);
    if (local_dev == NULL) {
        return;
    }

    SENSOR_LL_READ(local_dev->algo_list, node) {
        if (AsrCompass == node->type) {
            item = get_sensor_item(AsrCompass);
            if (item) {
                add_algo_data_to_ring_buf(item, (char *)&compass_yaw_data, 1);
                sensor_item_exec_callback(item);
            }
        }
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "asr compass yaw = %f, accuarcy = %d\n ", yaw, accuracy);
}

void sensor_algo_compass_init_api(SensorType type)
{
    SensorDevice *local_dev;
    int ret;

    (void)type;

    local_dev = get_sensor_device(TAG_MAG);
    if (local_dev == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "compass get TAG_MAG device failed\n");
        return;
    }

    ret = sensor_control(local_dev, SENSOR_CTRL_ALGO_INIT, NULL);
    if (ret != IOT_ERR_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "compass algo init failed, ret=%d\n", ret);
    }
}

void sensor_algo_compass_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&compass_rb, &(compass_buf[0]), COMPASS_BUF_SIZE_MAX);
    item->rb = &compass_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_compass_clean_up_api(SensorType type)
{
    SensorDevice *local_dev;
    int ret;

    (void)type;

    local_dev = get_sensor_device(TAG_MAG);
    if (local_dev == NULL) {
        return;
    }

    ret = sensor_control(local_dev, SENSOR_CTRL_ALGO_CLEAN_UP, NULL);
    if (ret != IOT_ERR_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "compass algo clean up failed, ret=%d\n", ret);
    }
}

void sensor_algo_compass_process_api(SensorType type, void *data, uint32_t size)
{
    Sensor_Compass_Algo_Data algo_data;
    SensorDevice *local_dev;
    sensor_data_t *sensor_data;
    int ret;

    (void)type;
    (void)size;

    if (data == NULL) {
        return;
    }

    local_dev = get_sensor_device(TAG_MAG);
    if (local_dev == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "compass get TAG_MAG device failed\n");
        return;
    }

    sensor_data = (sensor_data_t *)data;
    memset(&algo_data, 0, sizeof(algo_data));

    /* Pass the accelerometer sample to the selected magnetic-sensor driver.
     * The concrete magnetic sensor algorithm is implemented by the driver's
     * SENSOR_CTRL_ALGO_PROCESS handler.
     */

    algo_data.accel_x = sensor_data->x;
    algo_data.accel_y = sensor_data->y;
    algo_data.accel_z = sensor_data->z;

    ret = sensor_control(local_dev, SENSOR_CTRL_ALGO_PROCESS, &algo_data);
    if (ret != IOT_ERR_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "compass algo process failed, ret=%d\n", ret);
        return;
    }

    if (algo_data.calibration_updated) {
#ifdef SENSOR_HUB_APP
        sensorhub_rpc_send_compass_calibration_data(&algo_data.calibration_data);
#else
        ret = compass_sensor_calibrate_write((void *)&algo_data.calibration_data, sizeof(algo_data.calibration_data));
        if (ret == sizeof(algo_data.calibration_data)) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "compass sensor_calibrate_write success!\n");
        }
#endif
    }

    sensor_algo_compass_callback(algo_data.yaw, algo_data.accuracy);
}
#endif
