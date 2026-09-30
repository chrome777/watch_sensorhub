
#include "sensorhub.h"
#include "sensor_orientation_api.h"

#ifdef ALGO_SUPPORT_ORIENTATION_FUNC

/* 由于角度值不需要缓存，这里设置ringbuf size允许最大暂存2组数据 */
#define ORIENTATION_BUF_SIZE_MAX    64
static char orientation_buf[ORIENTATION_BUF_SIZE_MAX];
static tsrb_t orientation_rb;

static SensorDevice *local_dev;     /* 为空表示使用软件方式计算orientation角度值, 不为空表示使用硬件方式检测orientation角度值 */
static SensorType cur_sensor_type;
static uint32_t last_orientation;   /* 记录上一次的orientation角度值，避免相同的角度值反复调用callback函数 */

/* 供accel和hardware orientation init的时候调用 */
void sensor_orientation_device_register(SensorDevice *dev)
{
    local_dev = dev;
}

void sensor_algo_orientation_event_out(void *data)
{
    Sensor_Item *item = NULL;

    struct sensor_dat_point_t *orientation = (struct sensor_dat_point_t *)data;

    if (!orientation) {
        return;
    }

    if (last_orientation == (uint32_t)(orientation->idata)) {
        return;
    }

    /* 旋转事件需要立即上报 */
    item = get_sensor_item(cur_sensor_type);
    if (!item) {
        return;
    }

    add_algo_data_to_ring_buf(item, (char *)orientation, 1);
    sensor_item_exec_callback(item);
    last_orientation = orientation->idata;
}

void sensor_algo_orientation_init(SensorType type)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "entry sensor_algo_orientation_init\n");

    if ((local_dev) && (local_dev->tag == TAG_ORIENTATION) && (type == AsrOrientation)) {
        /*
         * sensor驱动的sensorDevice的support_hardware_orientation
         */
        sensor_control(local_dev, SENSOR_CTRL_ALGO_INIT, NULL);
    }
    else {
        /* 软件实现的orientation进行初始化,从汪晖晖提供的计算公式看不需要进行初始化 */
    }
    cur_sensor_type = type;
    last_orientation = 0;
}

void sensor_algo_orientation_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&orientation_rb, &(orientation_buf[0]), ORIENTATION_BUF_SIZE_MAX);
    item->rb = &orientation_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_orientation_clean_up(SensorType type)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "entry orientation_cleanup\n ");
    if ((local_dev) && (local_dev->tag == TAG_ORIENTATION) && (type == AsrOrientation)) {
        sensor_control(local_dev, SENSOR_CTRL_ALGO_CLEAN_UP, NULL);
    }
    else {
        /* 软件算法的cleanup，汪晖晖提供的计算公式看不需要进行cleanup */
    }

    last_orientation = 0;

}

void sensor_algo_orientation_process(SensorType type, void *data, uint32_t size)
{
    struct sensor_dat_point_t *orientation_data = get_orientation_data();
    sensor_data_t *accel_data = (sensor_data_t *)data;

    (void)size;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "entry start_orientation_process\n ");

    if ((local_dev) && (local_dev->tag == TAG_ORIENTATION) && (type == AsrOrientation)) {
        /* */
        (void)data;

        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "sensor_algo_orientation_process get hardware orientation = %d\n", orientation_data->idata);
    }
    else {
        if (!accel_data) {
            return;
        }
        /* 软件计算角度,从汪晖晖提供的代码移植过来*/
        float magnitude = accel_data->x * accel_data->x + accel_data->y * accel_data->y;
        if (magnitude * 4 >= accel_data->z * accel_data->z) {
            float orientation_angle = 90 - atan2f(accel_data->y, accel_data->x) * 57.29577957855f;
            if (orientation_angle > 360) {
                orientation_angle -= 360;
            }
            else if (orientation_angle < 0) {
                orientation_angle += 360;
            }

            if (orientation_angle > 350 || orientation_angle < 10) {
                orientation_data->idata = 0;
            }
            else if (orientation_angle > 80 && orientation_angle < 100) {
                orientation_data->idata = 90;
            }
            else if (orientation_angle > 170 && orientation_angle < 190) {
                orientation_data->idata = 180;
            }
            else if (orientation_angle > 260 && orientation_angle < 290) {
                orientation_data->idata = 270;
            }
        }
    }
    sensor_algo_orientation_event_out(orientation_data);
}
#endif
