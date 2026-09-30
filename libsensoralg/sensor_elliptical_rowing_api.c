#include "sensor_elliptical_rowing_api.h"
#include "libsensoralg_rom.h"
#include "sensorhub_task.h"


#ifdef ALGO_SUPPORT_ELLIPTICAL_ROWING_FUNC

#define ELLIPTICAL_ROWING_BUF_SIZE_MAX    64

static char elliptical_rowing_buf[ELLIPTICAL_ROWING_BUF_SIZE_MAX];
static tsrb_t elliptical_rowing_rb;
static struct sensor_dat_point_t elliptical_rowing_data;
static SensorDevice *local_dev = NULL;
static exercise_algo_context_t elliptical_rowing_algo_context;
static exercise_type_t last_type = EXERCISE_TYPE_UNDEFINED;

static void exec_exercise_callback(struct sensor_dat_point_t *data)
{
    SensorItemInfo *node = NULL;
    Sensor_Item *item = NULL;

    local_dev = get_sensor_device(TAG_ACCEL);
    SENSOR_LL_READ(local_dev->algo_list, node) {
        if (AsrEllipRow == node->type) {
            item = get_sensor_item(AsrEllipRow);
            if (item) {
                add_algo_data_to_ring_buf(item, (char *)data, 1);
                sensor_item_exec_callback(item);
            }
        }
    }
}

static void sensor_algo_elliptical_rowing_callback(exercise_info_t *res)
{
    static float drive_time = 0;
    static float recovery_time = 0;

    if (res->motion_times < 0) {
        return;
    }

    // 锻炼开始
    if (last_type == EXERCISE_TYPE_UNDEFINED && res->exercise_type != EXERCISE_TYPE_UNDEFINED) {
        elliptical_rowing_data.axis = TripleAxisSensorEvent;
        elliptical_rowing_data.utc_time = (uint64_t)(pmic_rtc_get_utc_sec() - 15) * 100000;
        elliptical_rowing_data.ix = res->exercise_type;
        elliptical_rowing_data.iy = res->motion_times;
        if (res->exercise_type == EXERCISE_TYPE_ROWING) {
            drive_time = res->rowing_drive_time;
            recovery_time = res->rowing_recovery_time;
        }
    }
    // 锻炼持续
    else if (last_type == res->exercise_type && last_type != EXERCISE_TYPE_UNDEFINED) {
        elliptical_rowing_data.iy += res->motion_times;
        if (res->exercise_type == EXERCISE_TYPE_ROWING) {
            drive_time += res->rowing_drive_time;
            recovery_time += res->rowing_recovery_time;
        }
    }
    // 锻炼正常结束
    else if (last_type != EXERCISE_TYPE_UNDEFINED && res->exercise_type == EXERCISE_TYPE_UNDEFINED) {
        uint32_t duration = (uint64_t)pmic_rtc_get_utc_sec() - elliptical_rowing_data.utc_time / 100000;
        elliptical_rowing_data.utc_time += duration;
        if (last_type == EXERCISE_TYPE_ROWING) {
            elliptical_rowing_data.iz = (uint32_t)((float)drive_time * 1000.0f / elliptical_rowing_data.iy) * 10000 + (uint32_t)((float)recovery_time * 1000.0f / elliptical_rowing_data.iy);
        }
        exec_exercise_callback(&elliptical_rowing_data);
    }
    // 极短时间内发生了锻炼类型的切换
    else if (last_type != res->exercise_type) {
        // 上一个锻炼收尾
        uint32_t duration = (uint64_t)pmic_rtc_get_utc_sec() - elliptical_rowing_data.utc_time / 100000;
        elliptical_rowing_data.utc_time += duration;
        if (last_type == EXERCISE_TYPE_ROWING) {
            elliptical_rowing_data.iz = (uint32_t)((float)drive_time * 1000.0f / elliptical_rowing_data.iy) * 10000 + (uint32_t)((float)recovery_time * 1000.0f / elliptical_rowing_data.iy);
        }
        exec_exercise_callback(&elliptical_rowing_data);

        // 当前锻炼开始
        elliptical_rowing_data.utc_time = (uint64_t)(pmic_rtc_get_utc_sec() - 15) * 100000;
        elliptical_rowing_data.ix = res->exercise_type;
        elliptical_rowing_data.iy = res->motion_times;
        if (res->exercise_type == EXERCISE_TYPE_ROWING) {
            drive_time = res->rowing_drive_time;
            recovery_time = res->rowing_recovery_time;
        }
    }
    last_type = res->exercise_type;
}

void sensor_algo_elliptical_rowing_init_api(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s()\n", __func__);

    sensor_algo_elliptical_rowing_context_set_default_value(&elliptical_rowing_algo_context);
    uint32_t algo_size = sensor_algo_elliptical_rowing_get_operation_cache_size(&elliptical_rowing_algo_context);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s, algo_size:%d\n", __func__, algo_size);
    elliptical_rowing_algo_context.operation_cache = malloc(algo_size);
    sensor_algo_elliptical_rowing_init(&elliptical_rowing_algo_context);
}

void sensor_algo_elliptical_rowing_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&elliptical_rowing_rb, &(elliptical_rowing_buf[0]), ELLIPTICAL_ROWING_BUF_SIZE_MAX);
    item->rb = &elliptical_rowing_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_elliptical_rowing_clean_up_api(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s()\n", __func__);
    free(elliptical_rowing_algo_context.operation_cache);
    elliptical_rowing_algo_context.operation_cache = NULL;
}

void sensor_algo_elliptical_rowing_process_api(SensorType type, void *data, uint32_t size)
{
    (void)type;
    (void)size;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s()\n", __func__);
    sensor_algo_elliptical_rowing_process(&elliptical_rowing_algo_context, (sensor_data_t *)data, sensor_algo_elliptical_rowing_callback);
}

#endif  // ALGO_SUPPORT_ELLIPTICAL_ROWING_FUNC
