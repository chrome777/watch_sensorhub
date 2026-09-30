#include "sensor_handwashing_detection_api.h"
#include "sensor_algo_api.h"
#include "libsensoralg_rom.h"


#ifdef ALGO_SUPPORT_HANDWASHING_DETECTION_FUNC

#define HANDWASHING_BUF_SIZE_MAX    64

static char handwashing_buf[HANDWASHING_BUF_SIZE_MAX];
static tsrb_t handwashing_rb;
static struct sensor_dat_point_t handwashing_data;
static SensorDevice *local_dev = NULL;
handwashing_detect_context_t handwashing_detection_algo_context;
handwashing_detection_3_axis_algo_context_t handwashing_detection_3_axis_algo_context;

char *operation_cache;

static void sensor_algo_handwashing_detection_callback(handwashing_imu_status_t status)
{
    Sensor_Item *item = NULL;
    SensorItemInfo *node = NULL;

    handwashing_data.axis = SingleAxisSensorEvent;
    handwashing_data.idata = (int32_t)status;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "handwashing_status is:%d\n ", status);

    local_dev = get_sensor_device(TAG_ACCEL);
    SENSOR_LL_READ(local_dev->algo_list, node) {
        if (AsrHandwashing == node->type) {
            item = get_sensor_item(AsrHandwashing);
            if (item) {
                add_algo_data_to_ring_buf(item, (char *)&handwashing_data, 1);
                sensor_item_exec_callback(item);
            }
        }
    }
}

static void sensor_algo_handwashing_detection_set(handwashing_detect_context_t *context, handwashing_detect_type_t selected_algo)
{
    if (context == NULL) {
        return;
    }
    context->selected_algo = selected_algo;
    if (context->selected_algo == HASDWASHING_DETECT_TYPE_3_AXIS) {
        context->handwashing_context = &handwashing_detection_3_axis_algo_context;
    }
}

void sensor_algo_handwashing_detection_init_api(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s()\n", __func__);

    sensor_algo_handwashing_detection_set(&handwashing_detection_algo_context, HASDWASHING_DETECT_TYPE_3_AXIS);
    uint32_t algo_size = sensor_algo_handwashing_detection_get_operation_cache_size(&handwashing_detection_algo_context);
    operation_cache = malloc(algo_size);
    if(handwashing_detection_algo_context.selected_algo == HASDWASHING_DETECT_TYPE_3_AXIS) {
        handwashing_detection_3_axis_algo_context.operation_cache = operation_cache;
        handwashing_detection_3_axis_algo_context.start_repeat_times = 3;
        handwashing_detection_3_axis_algo_context.classifier_context.min_max_range = 50;
        handwashing_detection_3_axis_algo_context.classifier_context.peak_num_threshold = 3;
    }

    sensor_algo_handwashing_detection_init(&handwashing_detection_algo_context);
    sensor_algo_handwashing_detection_context_set_default_value(&handwashing_detection_algo_context);
}

void sensor_algo_handwashing_detection_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&handwashing_rb, &(handwashing_buf[0]), HANDWASHING_BUF_SIZE_MAX);
    item->rb = &handwashing_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_handwashing_detection_clean_up_api(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s()\n", __func__);
    free(operation_cache);
    operation_cache = NULL;
}

void sensor_algo_handwashing_detection_process_api(SensorType type, void *data, uint32_t size)
{
    (void)type;
    (void)size;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s()\n", __func__);
    sensor_algo_handwashing_detection_process(&handwashing_detection_algo_context, data, sensor_algo_handwashing_detection_callback);
}

#endif  // CONFIG_ALG_HANDWASHING_DETECTION
