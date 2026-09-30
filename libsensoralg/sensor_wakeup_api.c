#include "sensor_wakeup_api.h"

#ifdef ALGO_SUPPORT_WAKEUP_FUNC

/* 由于wakeup事件是立即上报不缓存,这里只设置数组的数量为2组 */
#define WAKEUP_BUF_SIZE_MAX    64
static char wakeup_buf[WAKEUP_BUF_SIZE_MAX];
static tsrb_t wakeup_rb;

static SensorDevice *local_dev; /* 如果local_dev为空表示使用软件的方式得到wakeup的事件ֵ */
static SensorType cur_sensor_type;

void sensor_wakeup_device_register(SensorDevice *dev)
{
    local_dev = dev;
}

void sensor_algo_wakeup_event_out(void *data)
{
    Sensor_Item *item = NULL;

    struct sensor_dat_point_t *wakeup_event = (struct sensor_dat_point_t *)data;

    if (!wakeup_event) {
        return;
    }

    item = get_sensor_item(cur_sensor_type);
    if (!item) {
        return;
    }

    add_algo_data_to_ring_buf(item, (char *)wakeup_event, 1);
    sensor_item_exec_callback(item);

    wakeup_event->idata = 0; /* 一次唤醒事件上报之后将数据清零，避免重复上报 */
}

void sensor_algo_wakeup_init(SensorType type)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "entry sensor_algo_wakeup_init\n");

    if ((local_dev) && (local_dev->tag == TAG_WAKEUP) && (type == AsrWakeup)) {
        sensor_control(local_dev, SENSOR_CTRL_ALGO_INIT, NULL);
    }
    else {}
    cur_sensor_type = type;
}

void sensor_algo_wakeup_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&wakeup_rb, &(wakeup_buf[0]), WAKEUP_BUF_SIZE_MAX);
    item->rb = &wakeup_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_wakeup_clean_up(SensorType type)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "entry wakeup_cleanup\n ");
    if ((local_dev) && (local_dev->tag == TAG_WAKEUP) && (type == AsrWakeup)) {
        sensor_control(local_dev, SENSOR_CTRL_ALGO_CLEAN_UP, NULL);
    }
    else {}
}

void sensor_algo_wakeup_process(SensorType type, void *data, uint32_t size)
{
    struct sensor_dat_point_t *wakeup_event = get_wakeup_event();
    sensor_data_t *accel_data = (sensor_data_t *)data;

    (void)size;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "entry start_wakeup_process\n ");

    if ((local_dev) && (local_dev->tag == TAG_WAKEUP) && (type == AsrWakeup)) {
        /* */
        (void)data;

        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "sensor_algo_wakeup_process get hardware wakeup event = %d\n", wakeup_event->idata);
    }
    else {
        if (!accel_data) {
            return;
        }
        /* 后续对接软件判断wakeup的接口 */
    }
    sensor_algo_wakeup_event_out(wakeup_event);
}
#endif
