#include "sensor_activity_recognizer_api.h"
#include "sensor_algo_api.h"
#ifndef SENSOR_HUB_APP
#include "sensor_algo_data.h"
#include "activity_recognizer_algo_api.h"
#endif
#include "sleep/sleep.h"

#ifdef CONFIG_ALG_ACTIVITY_RECOGNIZER

static sensor_algo_activity_recognizer_external_ops_t activity_recognizer_external_ops;

static void sensor_algo_activity_recognizer_handle_sleep_rri_event(uint32_t value)
{
    if (activity_recognizer_external_ops.handle_sleep_rri_event) {
        activity_recognizer_external_ops.handle_sleep_rri_event(value);
    }
}

static uint32_t sensor_algo_activity_recognizer_get_sleep_input_data_flag(void)
{
    if (activity_recognizer_external_ops.get_sleep_input_data_flag) {
        return activity_recognizer_external_ops.get_sleep_input_data_flag();
    }

    return 0;
}

static void sensor_algo_activity_recognizer_send_sleep_input_data(uint32_t data_size, char *data)
{
    if (activity_recognizer_external_ops.send_sleep_input_data) {
        activity_recognizer_external_ops.send_sleep_input_data(data_size, data);
    }
}

void sensor_algo_activity_recognizer_register_external_ops(const sensor_algo_activity_recognizer_external_ops_t *ops)
{
    if (ops == NULL) {
        memset(&activity_recognizer_external_ops, 0, sizeof(activity_recognizer_external_ops));
        return;
    }

    activity_recognizer_external_ops = *ops;
}

/*
 * 睡眠算法选择
 * 0 ：SLEEP_ALGO_TYPE_COUNTER方法
 * COUNTER方法可以在gsensor误差正负80mg下工作，入睡和醒来会晚一些
 *
 * 2:  SLEEP_ALGO_TYPE_V3方法 (ACC+RRI双模型)
 */
#define SLEEP_USE_V3_ALGO 1  /* Default to V3 for test */

#define ACTIVITY_BUF_SIZE_MAX    256

static char activity_buf[ACTIVITY_BUF_SIZE_MAX];
static tsrb_t activity_rb;
static struct sensor_dat_point_t activity_data;
static SensorDevice *local_dev;
activity_recognizer_algo_context_t activity_recognizer_context;
static uint32_t current_motion_state;

static const sleep_algo_type_t DEFAULT_SLEEP_ALGO =
#if SLEEP_USE_V3_ALGO
    SLEEP_ALGO_TYPE_V3;
#else
    SLEEP_ALGO_TYPE_COUNTER;
#endif

union sleep_context_u {
    sleep_analyzer_algo_context_t counter;      /* version 1 */
    sleep_detector_algo_context_t v3;           /* version 3 */
} sleep_context_union;

#if !SLEEP_USE_V3_ALGO
static float peak_detection_threshold = 0.15f;
#endif

void open_rri()
{
    sensor_algo_activity_recognizer_handle_sleep_rri_event(1);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "%s cccc open rri\n", __func__);
}

void close_rri()
{
#ifdef SLEEP_INPUT_DATA_SAVE_ENABLE
    if(!sensor_algo_activity_recognizer_get_sleep_input_data_flag()) {
#endif
        sensor_algo_activity_recognizer_handle_sleep_rri_event(0);
#ifdef SLEEP_INPUT_DATA_SAVE_ENABLE
    }
#endif

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "%s cccc close rri\n", __func__);
}

static void set_motion_state(uint32_t state)
{
    current_motion_state = state;
}

bool is_static_motion_state(void)
{
    bool ret = false;

    if (current_motion_state == ACTIVITY_TYPE_IDLE       ||
        current_motion_state == ACTIVITY_TYPE_STATIC     ||
        current_motion_state == ACTIVITY_TYPE_AWAKE      ||
        current_motion_state == ACTIVITY_TYPE_REM        ||
        current_motion_state == ACTIVITY_TYPE_LIGHTSLEEP ||
        current_motion_state == ACTIVITY_TYPE_DEEPSLEEP) {
        ret = true;
    }

    return ret;
}

void sensor_algo_activity_recognizer_callback(activity_rec_res_t *algoresult)
{
    Sensor_Item *item = NULL;
    SensorItemInfo *node = NULL;
    __attribute__((unused))bool ret = true;

    activity_data.axis = SingleAxisSensorEvent;
    uint32_t activity_state = (uint32_t)algoresult->type;
    activity_data.fdata = (float)activity_state;
    set_motion_state(activity_state);

#ifdef CONFIG_ALG_SLEEP_INTEGRATION
    ret = wt_update_motion_state(&activity_data);

    if (ret && !is_sleep_status(activity_state)) {
        local_dev = get_sensor_device(TAG_ACCEL);
        SENSOR_LL_READ(local_dev->algo_list, node) {
            if (AsrActiRecog == node->type) {
                item = get_sensor_item(AsrActiRecog);
                if (item) {
                    add_algo_data_to_ring_buf(item, (char *)&activity_data, 1);
                    sensor_item_exec_callback(item);
                }
            }
        }
    }
#else
    local_dev = get_sensor_device(TAG_ACCEL);
    if (local_dev) {
        SENSOR_LL_READ(local_dev->algo_list, node) {
            if (AsrActiRecog == node->type) {
                item = get_sensor_item(AsrActiRecog);
                if (item) {
                    add_algo_data_to_ring_buf(item, (char *)&activity_data, 1);
                    sensor_item_exec_callback(item);
                }
            }
        }
    }
#endif

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "this_is_activity : %d ret %d\n", activity_state, ret);
    if (is_sleep_status(activity_state)) {
        open_rri();
    } else {
        close_rri();
    }
}

static void sensor_algo_activity_recognizer_set_sleep_algo(activity_recognizer_algo_context_t *context, sleep_algo_type_t sleep_algo)
{
    if (context == NULL) {
        return;
    }
    context->selected_sleep_algo = sleep_algo;
    context->sleep_context = &sleep_context_union;
}

void sensor_algo_activity_recognizer_init_api(SensorType type)
{
    (void)type;
    sensor_algo_activity_recognizer_set_sleep_algo(&activity_recognizer_context, DEFAULT_SLEEP_ALGO);

    sensor_algo_activity_recognizer_context_set_default_value(&activity_recognizer_context);
    activity_recognizer_context.operation_cache = malloc(sensor_algo_activity_recognizer_get_operation_cache_size(&activity_recognizer_context));
    activity_recognizer_context.context.log_print = printf;
    activity_recognizer_context.context.effective_level = ALGO_LOG_LEVEL_OFF;

    /* allow_activity_process 可设置为0/1/2，默认设置为0也减少不必要的计算量
     * 0：不允许运行activity recognizer cnn process()
     * 1：根据is_sleeping状态，判断是否允许运行activity recognizer cnn process()
     * 2：允许运行activity recognizer cnn process()
     */
    if (sensor_get_auto_pause_enable_for_bike()) {
        activity_recognizer_context.activity_recognizer_cnn_context.biking_stable_repeat_times = 1;
        activity_recognizer_context.activity_recognizer_cnn_context.state_stable_repeat_times_min = 1;
        activity_recognizer_context.activity_recognizer_cnn_context.swim_stable_repeat_times = 1;
        activity_recognizer_context.allow_activity_process = ALLOW_ACTIVITY_CNN;
    } else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s auto detect %u actirecog %u\n", __func__, sensor_get_auto_detect_enable(), sensor_get_activity_recognizer_enable());
        activity_recognizer_context.activity_recognizer_cnn_context.biking_stable_repeat_times = 7;
        activity_recognizer_context.allow_activity_process = (sensor_get_auto_detect_enable() || sensor_get_activity_recognizer_enable());
    }
    if (activity_recognizer_context.operation_cache == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "activity_recognizer_context.operation_cache malloc failed! size : %d\n ",
                         sensor_algo_activity_recognizer_get_operation_cache_size(&activity_recognizer_context));
        return;
    }
    /* param set: 仅 COUNTER 算法需要设置峰值阈值 */
#if !SLEEP_USE_V3_ALGO
    sleep_context_union.counter.peak_detection_threshold = peak_detection_threshold;
#endif

    sensor_algo_activity_recognizer_init(&activity_recognizer_context, sensor_algo_activity_recognizer_callback);
    activity_recognizer_context.cur_is_worn = true;
}

void sensor_algo_activity_recognizer_reset_api(SensorType type)
{
    (void)type;
    sensor_algo_activity_recognizer_init(&activity_recognizer_context, sensor_algo_activity_recognizer_callback);
    activity_recognizer_context.cur_is_worn = true;
}

void sensor_algo_activity_recognizer_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&activity_rb, &(activity_buf[0]), ACTIVITY_BUF_SIZE_MAX);
    item->rb = &activity_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_activity_recognizer_cleanup_api(SensorType type)
{
    (void)type;
    if (activity_recognizer_context.operation_cache != NULL) {
        free(activity_recognizer_context.operation_cache);
    }
    reset_last_time_postureval();
    memset(&sleep_context_union, 0, sizeof(sleep_context_union));
    memset(&activity_recognizer_context, 0, sizeof(activity_recognizer_context));
}

#ifdef SLEEP_INPUT_DATA_SAVE_ENABLE
typedef struct __attribute__((packed)) {
    uint64_t utc_time;
    uint64_t timestamp;
    float x;
    float y;
    float z;
    float rri;
    int offwrist;
} sleep_input_data_t;

#define INPUT_DATA_BUF_LEN 100
static uint32_t input_data_index;
static sleep_input_data_t *input_data_buf = NULL;

static void reset_input_data_buf(void)
{
    if (input_data_buf) {
        memset(input_data_buf, 0, INPUT_DATA_BUF_LEN * sizeof(sleep_input_data_t));
    }
    input_data_index = 0;
}

static void start_input_data_save(void)
{
    if (input_data_buf == NULL)
    {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s[%d]", __func__, __LINE__);
        input_data_buf = (sleep_input_data_t *)malloc(INPUT_DATA_BUF_LEN * sizeof(sleep_input_data_t));
        reset_input_data_buf();
    }
}

static void end_input_data_save(void)
{
    reset_input_data_buf();
    if (input_data_buf)
    {
        free(input_data_buf);
        input_data_buf = NULL;
    }
}
#endif

void sensor_algo_activity_recognizer_process_api(SensorType type, void *data, uint32_t size)
{
    (void)type;
    (void)size;
    if (data == NULL) {
        return;
    }

    static float rri = 0;
    sensor_data_t *sleep_data = (sensor_data_t *)data;
    if (sleep_data->type == SensorAxisAccelerometer) {
        activity_recognizer_context.cur_is_worn = true;
        sensor_algo_activity_recognizer_process(&activity_recognizer_context, data);

#ifdef SLEEP_INPUT_DATA_SAVE_ENABLE
        if(sensor_algo_activity_recognizer_get_sleep_input_data_flag())
        {
            start_input_data_save();
            if (input_data_buf) {
                if (input_data_index < INPUT_DATA_BUF_LEN) {
                    float x_unit_g = (float)(sleep_data->x/GRAVITY);
                    float y_unit_g = (float)(sleep_data->y/GRAVITY);
                    float z_unit_g = (float)(sleep_data->z/GRAVITY);
                    sleep_input_data_t sleep_input_data = {(uint64_t)pmic_rtc_get_utc_sec(), sleep_data->timestamp, x_unit_g, y_unit_g, z_unit_g, rri, 0};
                    input_data_buf[input_data_index] = sleep_input_data;
                    input_data_index++;
                    rri = 0.0f;
                }
                if (input_data_index >= INPUT_DATA_BUF_LEN-2) {
                    sensor_algo_activity_recognizer_send_sleep_input_data(sizeof(sleep_input_data_t) * INPUT_DATA_BUF_LEN, (char *)input_data_buf);
                    reset_input_data_buf();
                }
            }
        } else {
            end_input_data_save();
        }
#endif
    } else if (sleep_data->type == SensorAxisRRI) {
        /* RRI 数据放在 sleep_data->x 中，单位 ms，通过 algo API 存入 */
        sensor_algo_activity_recognizer_push_rri(&activity_recognizer_context, sleep_data->x);
        rri = (float)sleep_data->x;
    }
}

/**
 * 不同的gsensor传感器配置睡眠阈值，此函数调用在sensor_algo_activity_recognizer_init_api之前所以此处不生效
 * 目前不同传感器阈值一样，如果后面出现了阈值不一样的传感器，可以通过此函数获得阈值，在context设置默认阈值以后传入设置的阈值
 */
void sensor_algo_activity_set_sleep_peak_detection_threshold(SensorType type, float *param, uint32_t param_num)
{
    if (param_num != 1) {
        printf("[%s] type = %d, param_num = %d is not right.\n", __func__, type, (int)param_num);
        return;
    }

#if !SLEEP_USE_V3_ALGO
    /*调用算法提供的函数将参数设置下去，param是按照顺序和算法那边一对应起来 */
    peak_detection_threshold = param[0];
#else
    (void)param;
#endif
}

bool get_sensor_algo_activity_recognizer_is_sleeping(void)
{
    bool is_sleeping = false;

    if (activity_recognizer_context.operation_cache) {
        ActivityRecognizer *recognizer = (ActivityRecognizer *)activity_recognizer_context.operation_cache;
        is_sleeping = recognizer->is_sleeping;
    }
    return is_sleeping;
}

#endif /* CONFIG_ALG_ACTIVITY_RECOGNIZER */
