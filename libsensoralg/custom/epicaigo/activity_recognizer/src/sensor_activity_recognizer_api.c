#include "sensor_activity_recognizer_api.h"
#include "sensor_algo_api.h"
#ifndef SENSOR_HUB_APP
#include "sensor_algo_data.h"
#include "activity_recognizer_algo_api.h"
#endif
#include "sleep/sleep.h"
#include "asr_sleep_interface.h"

#ifdef CONFIG_ALG_ACTIVITY_RECOGNIZER_EPICAIGO

#define ACTIVITY_BUF_SIZE_MAX    256

static char activity_buf[ACTIVITY_BUF_SIZE_MAX];
static tsrb_t activity_rb;
static struct sensor_dat_point_t activity_data;
static SensorDevice *local_dev;
static activity_recognizer_algo_context_t activity_recognizer_context;
//epi算法需要的空间
static char ctx_buffer[4096];
static SleepAlgoContext *ctx = NULL;
static uint32_t current_motion_state;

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

#define INPUT_DATA_BUF_LEN 200
static uint32_t input_data_index;
static sleep_input_data_t *input_data_buf = NULL;
#endif

#define RRI_BUF_LEN 5  //accel的fifo中断最多1200ms上报一次，1200ms一般最多3次rri数据
typedef struct {
    uint64_t timestamp[RRI_BUF_LEN];
    uint32_t rri[RRI_BUF_LEN];
    uint8_t  rd;
    uint8_t  wr;
} rri_queue_t;
static rri_queue_t rq;

static  void rri_push(uint64_t timestamp, uint32_t rri)
{
    rq.timestamp[rq.wr]  = timestamp;
    rq.rri[rq.wr] = rri;
    rq.wr = (rq.wr + 1) % RRI_BUF_LEN;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%d %llu %u %u %u\n", __LINE__, timestamp, rri, rq.wr, rq.rd);
    // 如果队列满就直接丢最早的数据
    if (rq.wr == rq.rd) {
        rq.rd = (rq.rd + 1) % RRI_BUF_LEN;
    }
}

static  uint32_t rri_take(uint64_t gsensor_ts)
{
    //buff没数据或者rri buf最小时间戳都大于gsensor的时间戳，直接return
    if (rq.rd == rq.wr || gsensor_ts < rq.timestamp[rq.rd])
        return 0;
    uint32_t rri_data = rq.rri[rq.rd];
    rq.rd = (rq.rd + 1) % RRI_BUF_LEN;
    return rri_data;
}

#ifdef SLEEP_INPUT_DATA_SAVE_ENABLE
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

static void sensor_algo_activity_recognizer_callback(activity_rec_res_t *algoresult)
{
    Sensor_Item *item = NULL;
    SensorItemInfo *node = NULL;
    bool ret = true;

    activity_data.axis = SingleAxisSensorEvent;
    activity_data.fdata = (uint8_t)algoresult->type;
    set_motion_state((uint32_t)algoresult->type);

#ifdef CONFIG_ALG_SLEEP_INTEGRATION
    ret = wt_update_motion_state(&activity_data);

    if (ret && !is_sleep_status((uint32_t)algoresult->type)) {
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
    SENSOR_LL_READ(local_dev->algo_list, node) {
        if (AsrActiRecog == node->type) {
            item = get_sensor_item(AsrActiRecog);
            if (item) {
                add_algo_data_to_ring_buf(item, (char *)&activity_data, 1);
                sensor_item_exec_callback(item);
            }
        }
    }
#endif

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "this_is_activity : %d ret %d\n", algoresult->type, ret);
}

/*
 * shub睡眠算法通知ap睡眠结束的方法，在is_sleeping == 1的时候：
 * 1、sleep_analysis_callback返回7-10以外的状态，一般是发送4给ap，这个耗时较长，需要几分钟到十几分钟
 * 2、计步算法认定退出睡眠状态，发送96给ap，这个耗时较短，需要几十秒，但仅针对走路场景
 */
static void sleep_analysis_callback(int timediff, int sleep_state)
{
/*
    返回睡眠状态：
    0：非睡眠状态；
    4：退出睡眠；
    6：进入睡眠通知；
    7：睡眠中的清醒状态；
    8：快速眼动期；
    9：浅睡眠；
    10：深度睡眠
    99：未定义的状态（等同0，都是非睡眠状态）
*/
    // 只打印睡眠相关状态 (7, 8, 9, 10)
    if (activity_recognizer_context.operation_cache == NULL) {
        return;
    }
    activity_rec_res_t algoresult = {0};
    ActivityRecognizer *recognizer = (ActivityRecognizer *)activity_recognizer_context.operation_cache;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "%s time %d sleep_state %d last_type %d is_sleeping %d\n", __func__, timediff, sleep_state, recognizer->last_type, recognizer->is_sleeping);
    if (sleep_state >= 7 && sleep_state <= 10) {
        // sleep algo判断为睡眠状态，则立刻请求activity_recognizer_callback上报状态，此时is_sleeping置为1。
        if (recognizer->is_sleeping == 0) {
            recognizer->is_sleeping = 1;
            sensor_algo_activity_recognizer_handle_sleep_rri_event(1);
            memset(&rq, 0, sizeof(rq));
        }
        if (recognizer->last_type != sleep_state) {
            recognizer->last_type = sleep_state;
            algoresult.timestamp = timediff;
            algoresult.type = sleep_state;
            sensor_algo_activity_recognizer_callback(&algoresult);
        }
    } else {
        if (recognizer->is_sleeping == 1) {
            recognizer->is_sleeping = 0;
            sensor_algo_activity_recognizer_handle_sleep_rri_event(0);
            memset(&rq, 0, sizeof(rq));
            if (recognizer->last_type != sleep_state) {
                recognizer->last_type = sleep_state;
                algoresult.timestamp = timediff;
                algoresult.type = sleep_state;
                sensor_algo_activity_recognizer_callback(&algoresult);
            }
        }
    }
}

void sensor_algo_activity_recognizer_init_api(SensorType type)
{
    (void)type;
    // sleep algo init
    const char *version = epochai_sleep_get_version();
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "%s sleep version %s\n", __func__, version);

    ctx = (SleepAlgoContext *)ctx_buffer;
    memset(ctx, 0, epochai_sleep_analysis_context_size());
    epochai_sleep_analysis_init(ctx, sleep_analysis_callback);

    // activity recognizer init
    activity_recognizer_context.sleep_context = NULL;
    // 允许设置初始值，只要保证sleep_context == NULL，sleep相关函数会自动return，get size函数返回0

    sensor_algo_activity_recognizer_context_set_default_value(&activity_recognizer_context);
    activity_recognizer_context.operation_cache = malloc(sensor_algo_activity_recognizer_get_operation_cache_size(&activity_recognizer_context));
    activity_recognizer_context.context.log_print = printf;
    activity_recognizer_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s[%d] %u\n", __func__, __LINE__, sensor_algo_activity_recognizer_get_operation_cache_size(&activity_recognizer_context));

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

    sensor_algo_activity_recognizer_init(&activity_recognizer_context, sensor_algo_activity_recognizer_callback);

    memset(&rq, 0, sizeof(rq));
}

void sensor_algo_activity_recognizer_reset_api(SensorType type)
{
    (void)type;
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
    // sleep algo cleanup
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s[%d]\n", __func__, __LINE__);
    epochai_sleep_analysis_cleanup(ctx);
    memset(&rq, 0, sizeof(rq));
    sensor_algo_activity_recognizer_handle_sleep_rri_event(0);
#ifdef SLEEP_INPUT_DATA_SAVE_ENABLE
    end_input_data_save();
#endif
    // activity recognizer cleanup
    if (activity_recognizer_context.operation_cache != NULL) {
        free(activity_recognizer_context.operation_cache);
    }
    reset_last_time_postureval();
    memset(&activity_recognizer_context, 0, sizeof(activity_recognizer_context));
}

/*
 * acticity recognizer算法使用asr算法库
 * sleep算法使用epi算法库
 */
void sensor_algo_activity_recognizer_process_api(SensorType type, void *data, uint32_t size)
{
    (void)type;
    (void)size;
    if (ctx == NULL || data == NULL) {
        return;
    }

    // sleep process
    float x_unit_g = 0.0f;
    float y_unit_g = 0.0f;
    float z_unit_g = 0.0f;
    int rri = 0;
    int offwrist = 1;  //离腕场景：rri不上报，睡眠ui也会屏蔽睡眠状态，算法内部不需要重复判断，设置1即可
    sensor_data_t *sleep_data = (sensor_data_t *)data;

    if (sleep_data->type == SensorAxisAccelerometer) {
        rri = rri_take(sleep_data->timestamp);
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%d %llu %f %f %f %d\n", __LINE__, sleep_data->timestamp, sleep_data->x, sleep_data->y, sleep_data->z, rri);
        x_unit_g = (float)(sleep_data->x/GRAVITY);
        y_unit_g = (float)(sleep_data->y/GRAVITY);
        z_unit_g = (float)(sleep_data->z/GRAVITY);

#ifdef SLEEP_INPUT_DATA_SAVE_ENABLE
        if(sensor_algo_activity_recognizer_get_sleep_input_data_flag())
        {
            start_input_data_save();
            if (input_data_buf) {
                if (input_data_index < INPUT_DATA_BUF_LEN) {
                    sleep_input_data_t sleep_input_data = {(uint64_t)pmic_rtc_get_utc_sec(), sleep_data->timestamp, x_unit_g, y_unit_g, z_unit_g, (float)rri, offwrist};
                    input_data_buf[input_data_index] = sleep_input_data;
                    input_data_index++;
                }
                if (input_data_index >= INPUT_DATA_BUF_LEN) {
                    sensor_algo_activity_recognizer_send_sleep_input_data(sizeof(sleep_input_data_t) * INPUT_DATA_BUF_LEN, (char *)input_data_buf);
                    reset_input_data_buf();
                }
            }
        } else {
            end_input_data_save();
        }
#endif
        epochai_sleep_analysis_process(ctx, sleep_data->timestamp, x_unit_g, y_unit_g, z_unit_g, (float)rri, offwrist);
    } else if (sleep_data->type == SensorAxisRRI) {
        rri_push(sleep_data->timestamp, sleep_data->x);
    }

    // activity recognizer process
    activity_recognizer_context.cur_is_worn = true;
    sensor_algo_activity_recognizer_process(&activity_recognizer_context, data);
}

void sensor_algo_activity_set_sleep_peak_detection_threshold(SensorType type, float *param, uint32_t param_num)
{
    (void)type;
    (void)param;
    (void)param_num;
    return;
}

bool get_sensor_algo_activity_recognizer_is_sleeping(void)
{
    bool is_sleeping = false;

    if (activity_recognizer_context.operation_cache) {
        ActivityRecognizer *recognizer = (ActivityRecognizer *)activity_recognizer_context.operation_cache;
        is_sleeping =  recognizer->is_sleeping;
    }
    return is_sleeping;
}

#endif
