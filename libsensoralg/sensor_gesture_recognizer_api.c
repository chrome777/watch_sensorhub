
#include "sensor_gesture_recognizer_api.h"
#include "sensor_algo_api.h"
#ifndef SENSOR_HUB_APP
#include "sensor_algo_data.h"
#include "gesture_recognizer_algo_api.h"
#endif
#ifdef ALGO_SUPPORT_GESTURE_RECOGNIZER_FUNC

#define GESTURE_BUF_SIZE_MAX    64 /* 最多缓存两组数组 */
#define ALGO_FAST_TEST 0

static char gesture_buf[GESTURE_BUF_SIZE_MAX];
static tsrb_t gesture_rb;
static struct sensor_dat_point_t gesture_data;
static SensorDevice *local_dev;
gesture_recognizer_algo_context_t gesture_recognizer_algo_context;

static uint32_t last_state;
//extern void asr_printf(const char *fmt, ...);

void sensor_algo_gesture_recognizer_callback(gesture_type_t flag)
{
    Sensor_Item *item = NULL;
    SensorItemInfo *node = NULL;

    gesture_data.axis = SingleAxisSensorEvent;
    if (flag >= GESTURE_TYPE_LIFT) {
        flag = GESTURE_TYPE_OTHER;
    }
    gesture_data.idata = (int32_t)flag;

    if (last_state == (uint32_t)(gesture_data.idata)) {
        return;
    }
    last_state = gesture_data.idata;

    local_dev = get_sensor_device(TAG_ACCEL);
    SENSOR_LL_READ(local_dev->algo_list, node) {
        if (AsrGesRecog == node->type) {
            item = get_sensor_item(AsrGesRecog);
            if (item) {
                add_algo_data_to_ring_buf(item, (char *)&gesture_data, 1);
                sensor_item_exec_callback(item);
            }
        }
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "this_is_gesture : %d\n ", flag);
}

void sensor_algo_gesture_recognizer_init_api(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "sensor_algo_gesture_recognizer_init_api()\n");

    last_state = 0;

    gesture_recognizer_algo_context.context.log_print = printf;
    gesture_recognizer_algo_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
    sensor_algo_gesture_recognizer_context_set_default_value(&gesture_recognizer_algo_context);
    /* It is easy to produce results using the following parameter fall detection algorithm */
    gesture_recognizer_algo_context.operation_cache = malloc(sensor_algo_gesture_recognizer_get_operation_cache_size(&gesture_recognizer_algo_context));

    sensor_algo_gesture_recognizer_init(&gesture_recognizer_algo_context);
}

void sensor_algo_gesture_recognizer_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&gesture_rb, &(gesture_buf[0]), GESTURE_BUF_SIZE_MAX);
    item->rb = &gesture_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_gesture_recognizer_clean_up_api(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "sensor_algo_gesture_recognizer_clean_up_api() \n");
    free(gesture_recognizer_algo_context.operation_cache);
    memset(&gesture_recognizer_algo_context, 0, sizeof(gesture_recognizer_algo_context));
}

void sensor_algo_gesture_recognizer_process_api(SensorType type, void *data, uint32_t size)
{
    (void)type;
    (void)size;
    sensor_data_t *sensordataf = (sensor_data_t *)data;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s() %u %f %f %f\n", __func__, sensordataf->timestamp, sensordataf->x, sensordataf->y, sensordataf->z);
    sensor_algo_gesture_recognizer_process(&gesture_recognizer_algo_context, data, sensor_algo_gesture_recognizer_callback);
}
#endif
