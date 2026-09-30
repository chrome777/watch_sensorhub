

#include "sensor_fall_detection_api.h"
#include "sensor_algo_api.h"
#ifndef SENSOR_HUB_APP
#include "sensor_algo_data.h"
#include "fall_detection_algo_api.h"
#endif

#ifdef SAVE_DATASET
#include "component/include/circular_dataset.h"
#endif
#ifdef CONFIG_ALG_FALL_DETECTION

#define FALL_BUF_SIZE_MAX    64 /* 最多缓存两组数组 */
#define ALGO_FAST_TEST 0

static char fall_buf[FALL_BUF_SIZE_MAX];
static tsrb_t fall_rb;
static struct sensor_dat_point_t fall_data;
static SensorDevice *local_dev;
fall_detect_context_t fall_detection_context;
fall_detection_6_axis_algo_context_t fall_detection_6_axis_algo_context;
fall_detection_algo_context_t fall_detection_algo_context;

//extern void asr_printf(const char *fmt, ...);

void sensor_algo_fall_detection_callback(fall_result_type_t flag)
{
    Sensor_Item *item = NULL;
    SensorItemInfo *node = NULL;

    fall_data.axis = SingleAxisSensorEvent;
    fall_data.idata = (int32_t)flag;
    uint32_t utc_time = pmic_rtc_get_utc_sec();
    fall_data.utc_time = (uint64_t)utc_time;

#ifdef SAVE_DATASET
    if (fall_data.idata != 1) {
        return;
    }
    if (get_sensortype_allow_to_save_or_not((uint32_t)AsrFallDetect) == OPEN_TYPE) {
        trigger_save_fall_detection_sensor_data(utc_time);
    }
#endif

    local_dev = get_sensor_device(TAG_ACCEL);
    SENSOR_LL_READ(local_dev->algo_list, node) {
        if (AsrFallDetect == node->type) {
            item = get_sensor_item(AsrFallDetect);
            if (item) {
                add_algo_data_to_ring_buf(item, (char *)&fall_data, 1);
                sensor_item_exec_callback(item);
            }
        }
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "this_is_fall : %d\n ", flag);
}

static void sensor_algo_fall_detection_set(fall_detect_context_t *context, fall_detect_algo_t selected_algo)
{
    if (context == NULL) {
        return;
    }
    context->selected_algo = selected_algo;
    if (context->selected_algo == FALL_DETECT_TYPE_3_AXIS) {
        context->algo_context = &fall_detection_algo_context;
    }
    else if (context->selected_algo == FALL_DETECT_TYPE_6_AXIS) {
        context->algo_context = &fall_detection_6_axis_algo_context;
    }
}

/*
 * 默认使用FALL_DETECT_3_AXIS_ALGO，以下两种算法不可同时使用
 * FALL_DETECT_3_AXIS_ALGO：三轴跌倒检测算法适用于仅支持三轴加速度计的场景
 * FALL_DETECT_6_AXIS_ALGO：六轴跌倒检测算法适用于支持加速度计和陀螺仪的场景
 * 注意如果使用FALL_DETECT_6_AXIS_ALGO但是不提供陀螺仪数据输入，则算法将无法通过callback获得任何结果
 */
void sensor_algo_fall_detection_init_api(SensorType type)
{
    (void)type;
    sensor_algo_fall_detection_set(&fall_detection_context, FALL_DETECT_TYPE_3_AXIS); //选择三轴跌倒检测算法
    sensor_algo_fall_detection_context_set_default_value(&fall_detection_context);
    if (fall_detection_context.selected_algo == FALL_DETECT_TYPE_3_AXIS) {
        /* It is easy to produce results using the following parameter fall detection algorithm */
#if ALGO_FAST_TEST
        //fall_detection_algo_context.fall_detec_acc_rate;
        //fall_detection_algo_context.gravity_accelration;
        fall_detection_algo_context.weightlessness_acc_min = 5.0f;
        fall_detection_algo_context.min_weightlessness_grad = 0.0f;
        fall_detection_algo_context.max_weightlessness_grad = 100.0f;
        fall_detection_algo_context.max_peak_threshold = 10.0f;
        fall_detection_algo_context.max_fake_peak_threshold = 1.0f;
        fall_detection_algo_context.peak_grad = 0.0f;
        fall_detection_algo_context.std_xyz_threshold = 0.0f;
        fall_detection_algo_context.avg_static_threshold = 1000.0f;
        fall_detection_algo_context.std_static_threshold = 1000.0f;
        fall_detection_algo_context.max_pitch_static_threshold = 90.0f;
        //fall_detection_algo_context.std_activity_threshold;
        //fall_detection_algo_context.avg_x_activity_threshold;
        //fall_detection_algo_context.input_judge_win_size;
        //fall_detection_algo_context.peak_detect_win_size;
        fall_detection_algo_context.max_fake_peak_num = 1000;
        fall_detection_algo_context.first_fall_detec_time = 1;
        fall_detection_algo_context.last_fall_detec_time = 1;
        //fall_detection_algo_context.activity_detec_time;
#endif
        fall_detection_algo_context.operation_cache = malloc(sensor_algo_fall_detection_get_operation_cache_size(&fall_detection_context));
        fall_detection_algo_context.context.log_print = printf;
        fall_detection_algo_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
    }
    else if (fall_detection_context.selected_algo == FALL_DETECT_TYPE_6_AXIS) {
#if ALGO_FAST_TEST
        //fall_detection_6_axis_algo_context->fall_detec_acc_rate = FALL_DETEC_ACC_RATE;
        //fall_detection_6_axis_algo_context->fall_detec_gyro_rate = FALL_DETEC_GYRO_RATE;
        //fall_detection_6_axis_algo_context->gravity_accelration = GRAVITY_ACCELERATION;
        fall_detection_algo_context.weightlessness_acc_min = 100.0f;
        fall_detection_algo_context.min_weightlessness_grad = 0.0f;
        fall_detection_algo_context.max_weightlessness_grad = 100.0f;
        fall_detection_algo_context.max_peak_threshold = 100.0f;
        fall_detection_algo_context.max_fake_peak_threshold = 1.0f;
        fall_detection_algo_context.peak_grad = 0.0f;
        fall_detection_6_axis_algo_context.avg_static_threshold = 1000;
        fall_detection_6_axis_algo_context.std_static_threshold = 1000;
        fall_detection_6_axis_algo_context.std_activity_threshold = 1000;
        fall_detection_6_axis_algo_context.avg_x_activity_threshold = 1000;
        //fall_detection_6_axis_algo_context.input_judge_win_size = INPUT_JUDGE_WIN_SIZE;
        //fall_detection_6_axis_algo_context.peak_detect_win_size = PEAK_DETECT_WIN_SIZE;
        fall_detection_6_axis_algo_context.max_fake_peak_num = 1000;
        fall_detection_6_axis_algo_context.first_fall_detec_time = 1;
        fall_detection_6_axis_algo_context.last_fall_detec_time = 1;
        //fall_detection_6_axis_algo_context.activity_detec_time = ACTIVITY_DETEC_TIME;
        //fall_detection_6_axis_algo_context.Kp = KP;
        //fall_detection_6_axis_algo_context.Ki = KI;
        fall_detection_6_axis_algo_context.min_peak_point_roll = -1000;
        fall_detection_6_axis_algo_context.eliminate_boxing_roll = 0.0001f;
#endif
        fall_detection_6_axis_algo_context.operation_cache = malloc(sensor_algo_fall_detection_get_operation_cache_size(&fall_detection_context));
        fall_detection_6_axis_algo_context.context.log_print = printf;
        fall_detection_6_axis_algo_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
    }
    sensor_algo_fall_detection_init(&fall_detection_context);
}

void sensor_algo_fall_detection_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&fall_rb, &(fall_buf[0]), FALL_BUF_SIZE_MAX);
    item->rb = &fall_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_fall_detection_cleanup_api(SensorType type)
{
    (void)type;
    if (fall_detection_context.selected_algo == FALL_DETECT_TYPE_3_AXIS) {
        if (fall_detection_algo_context.operation_cache) {
            free(fall_detection_algo_context.operation_cache);
        }
        memset(&fall_detection_algo_context, 0, sizeof(fall_detection_algo_context));
    }
    else if (fall_detection_context.selected_algo == FALL_DETECT_TYPE_6_AXIS) {
        if (fall_detection_6_axis_algo_context.operation_cache) {
            free(fall_detection_6_axis_algo_context.operation_cache);
        }
        memset(&fall_detection_6_axis_algo_context, 0, sizeof(fall_detection_6_axis_algo_context));
    }
    memset(&fall_detection_context, 0, sizeof(fall_detection_context));
}

void sensor_algo_fall_detection_process_api(SensorType type, void *data, uint32_t size)
{
    (void)type;
    (void)size;
    sensor_algo_fall_detection_process(&fall_detection_context, data, sensor_algo_fall_detection_callback);
}

//当前asr跌倒检测算法不需要订阅气压计
uint32_t sensor_algo_fall_detection_need_barometer(void)
{
    return 0;
}
#endif
