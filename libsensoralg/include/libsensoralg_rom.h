#ifndef __LIBSENSORALG_ROM_H__
#define __LIBSENSORALG_ROM_H__

#include <stdint.h>
#include <string.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif
/******************************************************************************
 * Lib system
 *****************************************************************************/
/*
 * libsensoralg rom initialize
 *
 * return:
 *   0 -> success, otherwise -> failed
 */
int libsensoralg_rom_init(void *base);

/*
 * Get libsensoralg rom version string
 *
 * return:
 *   the printable version string
 */
const char *libsensoralg_rom_version_get_string(void);

/*
 * Check if address is in code area
 */
bool libsensoralg_rom_address_in_code(uintptr_t address);

/* sensor_algo_data.h */
/* same as sensor_service.h */
/* The address of each member is algned by its size of struct, so timestamp u64 must at the first to pack data as one byte aligned */
typedef enum {
    /* same as sensor_axis_type_t in libwatch sensor_service.h */
    SENSOR_TYPE_AXIS_INVALID,                                                   /* 0 无效类型 */
    SENSOR_TYPE_SINGLE_AXIS_FLOAT_SENSOR_EVENT,                                 /* 1 单轴的浮点型数据 */
    SENSOR_TYPE_SINGLE_AXIS_INT_SENSOR_EVENT,                                   /* 2 单轴的整型数据 */
    SENSOR_TYPE_TRIPLE_AXIS_FLOAT_SENSOR_EVENT,                                 /* 3 三轴的浮点型数据*/
    SENSOR_TYPE_COMPRESSED_TRIPLE_AXIS_SENSOR_EVENT,                            /* 4 三轴的整型数据，可以解压运算成浮点型数据 */
    SENSOR_TYPE_TRIPLE_AXIS_FLOAT_GYROSCOPE,                                    /* 5 三轴的浮点型陀螺仪数据*/

    SENSOR_TYPE_ACCELEROMETER   = SENSOR_TYPE_TRIPLE_AXIS_FLOAT_SENSOR_EVENT,   /* 3 三轴加速度数据        */
    SENSOR_TYPE_GYROSCOPE       = SENSOR_TYPE_TRIPLE_AXIS_FLOAT_GYROSCOPE,      /* 5 三轴陀螺仪数据        */

    SENSOR_TYPE_MAGNETIC_FIELD,                                                 /* 6 仅在算法测试时说明数据类型，未实际使用 */
    SENSOR_TYPE_GRAVITY,                                                        /* 7 仅在算法测试时说明数据类型，未实际使用 */
    SENSOR_TYPE_LINEAR_ACCELERATION,                                            /* 8 仅在算法测试时说明数据类型，未实际使用 */
    SENSOR_TYPE_ROTATION_VECTOR                                                 /* 9 仅在算法测试时说明数据类型，未实际使用 */
} sensor_type_t;

typedef struct __attribute__((packed)) {
    uint64_t timestamp;
    int16_t type;    //sensor_type_t type; same as sensor_axis_type_t
    union {
        struct {
            union {
                float x;
                int32_t ix;
            };
            union {
                float y;
                int32_t iy;
            };
            union {
                float z;
                int32_t iz;
            };
        };
        union {
            float fdata;
            int32_t idata;
        };
    };
} sensor_data_t;

typedef enum {
    ALGO_LOG_LEVEL_VERBOSE,
    ALGO_LOG_LEVEL_DEBUG,
    ALGO_LOG_LEVEL_INFO,
    ALGO_LOG_LEVEL_WARN,
    ALGO_LOG_LEVEL_ERROR,
    ALGO_LOG_LEVEL_FATAL,
    ALGO_LOG_LEVEL_OFF,
} algo_log_level_t;

typedef struct {
    int (*log_print)(const char *fmt, ...);
    algo_log_level_t effective_level;
} algo_context_t;

typedef struct {
    algo_context_t *parent;
    char *operation_cache;
    void *params;
} common_algo_context_t;

typedef struct {
    algo_context_t *parent;
    char *operation_cache;
    float rate_min;
    uint32_t interval_ns_error_max;
} subsampler_algo_context_t;

/* activity_recognizer_algo_api.h */
/**
 * Activity's types
 * When state change to Awake, means user maybe going to sleep, and wake up until the state change to Idle.
 * When user is asleep, state can only be one of SLEEP_STATE = {Awake, REM, LightSleep, DeepSleep}
 * When user is woke up, state can not be SLEEP_STATE
 */
typedef enum {
    ACTIVITY_TYPE_IDLE          = 0,        /* 静止，空闲 */
    ACTIVITY_TYPE_WALKING       = 1,        /* 行走 */
    ACTIVITY_TYPE_FASTWALKING   = 2,        /* 快速行走 */
    ACTIVITY_TYPE_RUNNING       = 3,        /* 跑步 */
    ACTIVITY_TYPE_INSANE        = 4,        /* 动作剧烈（未使用） */
    ACTIVITY_TYPE_BIKING        = 5,        /* 骑行 */
    ACTIVITY_TYPE_STATIC        = 6,        /* 静止（未使用） */
    ACTIVITY_TYPE_AWAKE         = 7,        /* 睡眠中处于清醒期 */
    ACTIVITY_TYPE_REM           = 8,        /* 睡眠中处于眼动期 */
    ACTIVITY_TYPE_LIGHTSLEEP    = 9,        /* 睡眠中处于浅睡期 */
    ACTIVITY_TYPE_DEEPSLEEP     = 10,       /* 睡眠中处于深睡期 */
    ACTIVITY_TYPE_SWIMMING      = 11,       /* 游泳 */
    ACTIVITY_TYPE_UNDEFINED     = 99        /* 未定义 */
} activity_type_t;

typedef struct {
    uint64_t timestamp;
    activity_type_t type;
} activity_rec_res_t;

/*
 * 睡眠算法选择
 * 0 ：SLEEP_ALGO_TYPE_COUNTER方法
 * COUNTER方法可以在gsensor误差正负80mg下工作，入睡和醒来会晚一些
 *
 * 1:  SLEEP_ALGO_TYPE_ANGLE_Z方法
 * ANGLEZ方法要求gsensor误差在正负20mg以内，否则结果会不准
 *
 * ！！gsensor性能比较差的情况下使用SLEEP_ALGO_TYPE_COUNTER方法.
 */
typedef enum {
    SLEEP_ALGO_TYPE_COUNTER = 0,    /* version2 */
    SLEEP_ALGO_TYPE_V3,             /* version3: ACC+RRI with auto-switching */
} sleep_algo_type_t;

typedef struct {
    algo_context_t *parent;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache;
    void *params;
} cnn_algo_context_t;

typedef struct {
    algo_context_t *parent;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache;
    cnn_algo_context_t cnn_context;
} activity_classifier_algo_context_t;

typedef struct {
    algo_context_t *parent;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache;
    float peak_threshold_min;
    float peak_interval_ms_min;
    float peak_interval_ms_max;
    uint32_t peak_arr_size;
} peak_detector_algo_context_t;

typedef struct {
    algo_context_t *parent;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache;
    activity_classifier_algo_context_t classifier_context;
    subsampler_algo_context_t subsampler_context;
    peak_detector_algo_context_t peak_detector_context;
    float var_threshold_idle;
    float acc_rate_min;
    float max_g_range;
    float gravity_acceleration;
    /*
     * fast_walking_step_freq_min:默认设为1.0f，也就是1*60 = 60 steps/min.
     * 当步频高于fast_walking_step_freq_min时，运动类型为fast walking，否则为walking.
     * 目前自动识别-户外健走要求算法结果为fast walking运动类型，建议该值设置范围为1.0f-2.0f.
     * 如果需要所有走路都能被认为自动识别-户外健走，则应当修改为包含walking和fast walking两种运动类型.
     *
     * running_step_freq_min：默认设为2.67f，也就是2.67*60 = 160 steps/min.
     * 当步频高于running_step_freq_min时，运动类型为running，否则为fast walking.
     * 目前自动识别-户外跑步要求算法结果为running运动类型，建议该值范围为2.4f-3.0f.
     *
     * 两个参数都可以通过修改activity_recognizer_cnn_algo_context_t类型变量的成员进行更新。
     */
    float fast_walking_step_freq_min;
    float running_step_freq_min;
    uint32_t status_window_size;
    uint32_t input_win_size;
    int input_discard_size;
    int step_freq_refresh_cnt_min;
    int state_stable_repeat_times_min;
    int swim_stable_repeat_times;
    int biking_stable_repeat_times;
} activity_recognizer_cnn_algo_context_t;

typedef void (*sleep_analysis_cb)(void *arg, uint64_t timestamp, float score);

typedef void *(*sleep_init_t)(void *activity_context, sleep_analysis_cb update_callback, char *p);
typedef void (*sleep_reset_t)(void *sleep_context);
typedef void (*sleep_process_t)(void *sleep_context, uint64_t timestamp_ns, float x, float y, float z);
typedef void (*sleep_set_default_value_t)(void *sleep_context);
typedef uint32_t (*sleep_get_operation_cache_size_t)(void *sleep_context);

typedef struct {
    sleep_init_t init;
    sleep_reset_t reset;
    sleep_process_t process;
    sleep_set_default_value_t set_default_value;
    sleep_get_operation_cache_size_t get_operation_cache_size;
} sleep_function_t;

typedef struct {
    algo_context_t *parent;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache;
    subsampler_algo_context_t subsampler_context;
    float acc_rate_min;
    /**
     * 设置睡眠峰值检测的阈值
     * 该阈值影响整体活动水平，阈值越大，活动量就会降低，也就越容易进入睡眠，会导致睡眠分数变高。
     *
     * example: peak_detection_threshold (1.07f)
     *
     * 固定阈值算法                  -- 1.07f
     *
     * 变化量算法（新）  DA267 v1r1   -- 0.15f
     *                6100P        -- 0.08f
     */
    float peak_detection_threshold;
    uint32_t peak_array_size;
    uint32_t peak_win_size;
    uint32_t dist_array_size;
    uint32_t in_out_score_count;
    uint32_t sleep_monitor_win_size;   /* 13Hz * 54 */
    int16_t in_sleep_move_count;
    int16_t out_sleep_move_count;
} sleep_analyzer_algo_context_t;


typedef struct AccOnlyModel {
    float mean_angle_z_count;
    float mean_jerk_count;
    float std_angle_z_count;
    float std_jerk_count;
    float weight_angle_z_count;
    float weight_jerk_count;
    float bias;
} AccOnlyModel;

typedef struct AccRriModel {
    float mean_angle_z_count;
    float mean_jerk_count;
    float mean_rri_win_min;
    float std_angle_z_count;
    float std_jerk_count;
    float std_rri_win_min;
    float weight_angle_z_count;
    float weight_jerk_count;
    float weight_rri_win_min;
    float bias;
} AccRriModel;

typedef struct StateMachineConfig {
    float acc_threshold;
    float acc_rri_threshold;
    uint8_t enter_count;
    uint8_t exit_count;
    float rri_min_valid_ratio;
    uint8_t rri_buffer_windows;
    uint8_t stage_confirm_count;
    float stage_deep_activity_max;
    float stage_latency_activity_min;
    float stage_rem_rri_max;
} StateMachineConfig;

typedef struct {
    algo_context_t *parent;
    char           *operation_cache;
    subsampler_algo_context_t subsampler_context;

    /* Model parameters (set_default fills these) */
    AccOnlyModel       acc_model;
    AccRriModel        acc_rri_model;
    StateMachineConfig sm_config;
} sleep_detector_algo_context_t;

typedef struct {
    algo_context_t *parent;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache;

    uint32_t anglez_array_size;
    uint32_t anglez_5s_diff_window_size;
    uint32_t activity_counter_array_window_size;
    float angle_diff_threshold;
    uint32_t sleep_fuzzy_time;
    float sleep_detection_threshold_high;
    float sleep_detection_threshold_low;
    float continuous_sleep_add_normal;
    float continuous_sleep_add_large;
    float continuous_sleep_large_threshold;
    float continuous_sleep_max_length;
    float into_sleep_threshold;
    float out_of_sleep_threshold;
    float out_of_sleep_lecel;

    uint32_t last_t;
    uint32_t last_5sec_t;
    uint32_t last_30sec_t;

    uint32_t time_100ms;
    uint32_t time_5s;
    uint32_t time_30s;
} sleep_analyzer_anglez_algo_context_t;

typedef void (*activity_recognizer_cb)(activity_rec_res_t *algoresult);

typedef struct {
    activity_rec_res_t activityrecres;
    uint64_t timestamp;
    int sleep_cnt;
    int awake_cnt;
    int sleep_trend_cnt;
    activity_type_t last_sleep_trend;
    activity_type_t last_type;
    activity_recognizer_cb update_callback;

    void *sleep_analyzer;
    void *subsampler;
    void *classifier;

    bool is_worn;
    bool is_sleeping;
} ActivityRecognizer;

typedef struct {
    algo_context_t context;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache; /* ActivityRecognizer */
    sleep_function_t sleep_function;
    activity_recognizer_cnn_algo_context_t activity_recognizer_cnn_context;
    subsampler_algo_context_t subsampler_context;
    void *recognize;
    uint64_t acc_sample_interval_err_min;
    uint64_t activity_type_confirm_time;
    float recognizer_expected_acc_rate;
    int count_threshold_wake_up;
    int count_threshold_to_awake;
    int count_threshold_fall_asleep;
    int count_threshold_status_change;

    float score_threshold_awake;
    float score_threshold_rem;
    float score_threshold_light_sleep;
    float score_threshold_deep_sleep;

    sleep_algo_type_t selected_sleep_algo;
    uint32_t selected_sleep_algo_operation_cache_size;
    bool cur_is_worn;
    void *sleep_context;
    uint8_t allow_activity_process;
} activity_recognizer_algo_context_t;

typedef enum {
    FORBIDDEN_ACTIVITY_CNN = 0,
    JUDGE_ACTIVITY_CNN,
    ALLOW_ACTIVITY_CNN
} enable_activity_cnn;

uint32_t libsensoralg_activity_recognizer_get_operation_cache_size(activity_recognizer_algo_context_t *context);
void libsensoralg_activity_recognizer_context_set_default_value(activity_recognizer_algo_context_t *context);
void libsensoralg_activity_recognizer_init(activity_recognizer_algo_context_t *context, activity_recognizer_cb act_rec_cb);
/* process no cb, it is defined in init() */
void libsensoralg_activity_recognizer_process(activity_recognizer_algo_context_t *context, void *data);
void libsensoralg_activity_recognizer_push_rri(activity_recognizer_algo_context_t *context, float data);
void libsensoralg_activity_recognizer_current_status(activity_recognizer_algo_context_t *context);

/* hand_up_algo_api.h */
/* struct low-> high address: double 8, [float, uint32_t, char *] 4, short 2, uint8_t 1 */

typedef enum  {
    HANDUP_RESULT_TYPE_IDLE     = 0,            // 未抬腕或无效抬腕
    HANDUP_RESULT_TYPE_EVERSION = 1,            // 翻腕
    HANDUP_RESULT_TYPE_RAISE    = 2,            // 抬腕
} handup_type_t;

typedef struct {
    algo_context_t context;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache;
    subsampler_algo_context_t subsampler;

    /* 留出来可以再次修改的参数。有些参数会影响到operation_cache的长度 */
    uint32_t acc_rate_min;
    uint32_t average_win_size;
    uint32_t win_size;
    float min_trigger_interval;
    uint32_t search_margin;
    uint32_t status_window_size;
    float alpha;
    float pitch_avg_low;
    float pitch_avg_high;
    float roll_avg_low;
    float roll_avg_high;
    float roll_diff;
    float pitch_diff;
    float roll_avg_stable_threshold;
    uint32_t handup_cool_time;          /* 反复抬手垂下的冷却时间ms。值越大，这个时间段内有反复亮灭事件。都不会马上亮屏 */
    uint32_t motion_acc_threshold;      /* 加速度阈值，不考虑重力加速度的影响，可调节抬腕检测的灵敏度。阈值值越大，抬腕亮屏的动作幅度越要求大: eg:15,     运动中如果这个值改大，抬腕更加不容易触发 */
    uint32_t hand_raise_acc_threshold;  /* 加速度阈值，不考虑重力加速度的影响，用来区分翻腕和抬腕的灵敏度，翻腕的加速度变化通常更小. eg:30 */
    uint64_t last_light_off_timestamp;  /* sensorhub先调用了handle up，再调用lightoff，如果tile判断下来是off，记下last_light_off_timestamp */
} hand_up_algo_context_t;

typedef void (*hand_up_cb)(bool hand_up_flag);

uint32_t libsensoralg_hand_up_get_operation_cache_size(hand_up_algo_context_t *context);
void libsensoralg_hand_up_context_set_default_value(hand_up_algo_context_t *context);
void libsensoralg_hand_up_init(hand_up_algo_context_t *context);
void libsensoralg_hand_up_process(hand_up_algo_context_t *context, void *data, hand_up_cb cb);

/* light_off_algo_api.h  */
typedef struct {
    algo_context_t context;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache;
    float x_hth;
    float y_hth;
    float x_diff_threshold;
    float y_diff_threshold;
    short lightoff_buffer_len;
    short motion_lightoff_buffer_len;
    short delay_len;
    short is_b2c;
} light_off_algo_context_t;

typedef void (*light_off_cb)(bool light_off_flag);

uint32_t libsensoralg_light_off_get_operation_cache_size(light_off_algo_context_t *context);
void libsensoralg_light_off_context_set_default_value(light_off_algo_context_t *context);
void libsensoralg_light_off_init(light_off_algo_context_t *context);
/*
 * data: input x,y,z is m/(s*s)
 */
void libsensoralg_light_off_process(light_off_algo_context_t *context, void *data, light_off_cb cb);

/* fall_detection_algo_api.c */
typedef enum  {
    FALL_RESULT_TYPE_IDLE_FALL              = 0,            //初始状态
    FALL_RESULT_TYPE_SEND_FALL_REMINDER     = 1,            //发出跌倒提醒
    FALL_RESULT_TYPE_CANCEL_FALL_REMINDER   = 2,            //取消跌倒提醒
    FALL_RESULT_TYPE_EMERGENCY_FALL_ALARM   = 3,            //紧急报警
    FALL_RESULT_TYPE_UNDEFINED_FALL                         //未定义
} fall_result_type_t;

typedef struct {
    algo_context_t context;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache;
    subsampler_algo_context_t subsampler;

    /* 留出来可以再次修改的参数。有些参数会影响到operation_cache的长度 */
    float fall_detec_acc_rate;
    float gravity_accelration;
    float weightlessness_acc_min;
    float min_weightlessness_grad;
    float max_weightlessness_grad;
    float max_peak_threshold;
    float max_fake_peak_threshold;
    float peak_grad;
    float std_xyz_threshold;
    float avg_static_threshold;
    float std_static_threshold;
    float max_pitch_static_threshold;
    float std_activity_threshold;
    float avg_x_activity_threshold;
    uint32_t input_judge_win_size;
    uint32_t peak_detect_win_size;
    uint32_t max_fake_peak_num;
    uint32_t first_fall_detec_time;
    uint32_t last_fall_detec_time;
    uint32_t activity_detec_time;
} fall_detection_algo_context_t;

typedef struct {
    algo_context_t context;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache;
    subsampler_algo_context_t subsampler_acc;
    subsampler_algo_context_t subsampler_gyro;

    /* 留出来可以再次修改的参数。有些参数会影响到operation_cache的长度 */
    float fall_detec_acc_rate;
    float fall_detec_gyro_rate;
    float gravity_accelration;
    float weightlessness_acc_min;
    float min_weightlessness_grad;
    float max_weightlessness_grad;
    float max_peak_threshold;
    float max_fake_peak_threshold;
    float peak_grad;
    float avg_static_threshold;
    float std_static_threshold;
    float std_activity_threshold;
    float avg_x_activity_threshold;
    float Kp;
    float Ki;
    float min_peak_point_roll;
    float eliminate_boxing_roll;
    uint32_t input_judge_win_size;
    uint32_t peak_detect_win_size;
    uint32_t max_fake_peak_num;
    uint32_t first_fall_detec_time;
    uint32_t last_fall_detec_time;
    uint32_t activity_detec_time;
} fall_detection_6_axis_algo_context_t;

typedef enum {
    FALL_DETECT_TYPE_3_AXIS = 0,
    FALL_DETECT_TYPE_6_AXIS = 1
} fall_detect_algo_t;

typedef struct {
    void *algo_context;
    fall_detect_algo_t selected_algo;
} fall_detect_context_t;

typedef void (*fall_detection_cb)(fall_result_type_t fall_detect_flag);

uint32_t libsensoralg_fall_detection_get_operation_cache_size(fall_detect_context_t *context);
void libsensoralg_fall_detection_context_set_default_value(fall_detect_context_t *context);
void libsensoralg_fall_detection_init(fall_detect_context_t *context);
void libsensoralg_fall_detection_process(fall_detect_context_t *context, void *data, fall_detection_cb cb);

#if STEP_COUNTER_ALGO_ENABLE
/*  step_counter_algo_api.h */
typedef struct {
    uint32_t step;
    float distance;
} step_counter_res_t;

typedef struct {
    algo_context_t context;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache;
    subsampler_algo_context_t subsampler;
    float algo_expected_acc_rate;
    float peak_threshold_min;
    float peak_interval_threshold_min;
    float gravity_ratio_max;
    float mag_var_static;
    float formula_constant1;
    float formula_constant2;
    float pose_similarity_min;
    float avg_pose_similarity_min;
    uint32_t idle_duration_ms_max;
    uint32_t walking_duration_ms_max;
    uint32_t freq_refresh_step_num;
    uint32_t low_pass_order;
    int step_interval_ms_min;
    int step_interval_ms_max;
    int peak_interval_ms_min;
    int peak_var_window_size;
    int acc_avg_window_size;
    int pose_avg_window_size;
    int pose_similar_cnt_thres;
    int avg_pose_similar_cnt_thres;
    int peak_interval_size;
    int mag_var_window_size;
    int ratio_confidence_max;
    int avg_step_interval_size;
    uint16_t idle_candidate_max;
    uint16_t idle_candidate_min;
    uint16_t detector_candidate_min;
    uint16_t walking_candidate_min;
    uint8_t smooth_window_size;
} step_counter_algo_context_t;

typedef void (*step_counter_cb)(step_counter_res_t *algoresult);

typedef void (*step_detector_cb)(int32_t step_flag);

typedef void (*step_process_result_cb)(bool flag);

uint32_t libsensoralg_step_get_operation_cache_size(step_counter_algo_context_t *context);
void libsensoralg_step_context_set_default_value(step_counter_algo_context_t *context);
void libsensoralg_step_init(step_counter_algo_context_t *context);
void libsensoralg_step_process(step_counter_algo_context_t *context, void *data, step_counter_cb counter_cb, step_detector_cb detector_cb, step_process_result_cb process_result_cb);
#endif /* STEP_COUNTER_ALGO_ENABLE */

typedef struct {
    algo_context_t context;
    char *operation_cache; /* DoubleTap */
    subsampler_algo_context_t subsampler_context;
    /* 留出来可以再次修改的参数。有些参数会影响到operation_cache的长度 */
    float result_threshold;
} twotap_detection_algo_context_t;

typedef void (*twotap_detection_cb)(bool twotap_flag);

uint32_t libsensoralg_twotap_detection_get_operation_cache_size(twotap_detection_algo_context_t *context);
void libsensoralg_twotap_detection_context_set_default_value(twotap_detection_algo_context_t *context);
void libsensoralg_twotap_detection_init(twotap_detection_algo_context_t *context);
void libsensoralg_twotap_detection_process(twotap_detection_algo_context_t *context, void *data, twotap_detection_cb cb);

typedef enum {
    GESTURE_TYPE_OTHER,
    GESTURE_TYPE_TURNING_WRIST,
    GESTURE_TYPE_TURNING_UP,
    GESTURE_TYPE_TURING_DOWN,
    GESTURE_TYPE_LIFT,
    GESTURE_TYPE_PRESS,
    GESTURE_TYPE_NUM
} gesture_type_t;

typedef struct {
    algo_context_t *parent;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache;
    common_algo_context_t dnn_context;
} gesture_classifier_algo_context_t;

typedef struct {
    algo_context_t context;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache; /* GestureRecognizer */
    gesture_classifier_algo_context_t classifier_context;
    subsampler_algo_context_t subsampler_context;
    float smooth_alpha;
    uint32_t classify_step;
    uint32_t min_repeat_times;
    uint8_t smooth_enable;
} gesture_recognizer_algo_context_t;

typedef void (*gesture_recognizer_cb)(gesture_type_t result);

uint32_t libsensoralg_gesture_recognizer_get_operation_cache_size(gesture_recognizer_algo_context_t *context);
void libsensoralg_gesture_recognizer_context_set_default_value(gesture_recognizer_algo_context_t *context);
void libsensoralg_gesture_recognizer_init(gesture_recognizer_algo_context_t *context);
void libsensoralg_gesture_recognizer_process(gesture_recognizer_algo_context_t *context, void *data, gesture_recognizer_cb cb);

/* handwashing_audio_algo_api.h */
typedef enum {
    HANDWASHING_TYPE_FALSE,
    HANDWASHING_TYPE_TRUE,
    HANDWASHING_TYPE_NUM,
    HANDWASHING_TYPE_INVALID,
} handwashing_type_t;

typedef struct {
    algo_context_t *parent;

    char *operation_cache;
    int fft_size;
    float preemph_coef;
    int frame_len;
    int data_sample_rate;

    float energe_threshold;
}handwashing_audio_algo_context_t;

typedef void (*handwashing_audio_cb)(handwashing_type_t handwashing_audio_status);

uint32_t libsensoralg_handwashing_audio_get_operation_cache_size(handwashing_audio_algo_context_t *context);
void libsensoralg_handwashing_audio_set_default_value(handwashing_audio_algo_context_t *context);
void libsensoralg_handwashing_audio_init(handwashing_audio_algo_context_t *context);
void libsensoralg_handwashing_audio_process(handwashing_audio_algo_context_t *context, float *input, int input_len, handwashing_audio_cb cb);

typedef enum {
    HANDWASHING_IMU_TYPE_FALSE,
    HANDWASHING_IMU_TYPE_TRUE,
    HANDWASHING_IMU_TYPE_NUM
} handwashing_imu_type_t;

typedef enum {
    HANDWASHING_IMU_STATUS_END,
    HANDWASHING_IMU_STATUS_PAUSE,
    HANDWASHING_IMU_STATUS_CONTINUE,
    HANDWASHING_IMU_STATUS_START,
    HANDWASHING_IMU_STATUS_NUM
} handwashing_imu_status_t;

typedef struct {
    algo_context_t *parent;
    uint16_t frame_len;
    float min_max_range;
    uint16_t peak_interval;
    uint16_t peak_num_threshold;
} handwashing_classifier_3_axis_algo_context_t;

typedef struct {
    algo_context_t context;
    /*
     * the cache needs to be used during handwashing algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache; /* HandwashingDetection3axis */
    handwashing_classifier_3_axis_algo_context_t classifier_context;
    subsampler_algo_context_t subsampler_context;
    float smooth_alpha;
    uint32_t classify_step;
    uint32_t classify_end_step;
    uint32_t end_repeat_times;
    uint32_t pause_repeat_times;
    uint32_t continue_repeat_times;
    uint32_t start_repeat_times;
    uint8_t smooth_enable;
} handwashing_detection_3_axis_algo_context_t;

typedef enum  {
    HASDWASHING_DETECT_TYPE_3_AXIS = 0,
    HASDWASHING_DETECT_TYPE_6_AXIS = 1
} handwashing_detect_type_t;

typedef struct {
    void *handwashing_context;
    handwashing_detect_type_t selected_algo;
} handwashing_detect_context_t;

typedef void (*handwashing_detection_cb)(handwashing_imu_status_t result);

uint32_t libsensoralg_handwashing_detection_get_operation_cache_size(handwashing_detect_context_t *context);
void libsensoralg_handwashing_detection_context_set_default_value(handwashing_detect_context_t *context);
void libsensoralg_handwashing_detection_init(handwashing_detect_context_t *context);
void libsensoralg_handwashing_detection_process(handwashing_detect_context_t *context, void *data, handwashing_detection_cb cb);

/* snore_audio_algo_api.h */
typedef enum {
    SNORE_TYPE_FALSE,
    SNORE_TYPE_TRUE,
    SNORE_TYPE_UNKNOWN,
} snore_type_t;

typedef struct {
    algo_context_t *parent;
    char *operation_cache;

    uint16_t primary_buffer_size;
    uint16_t secondary_buffer_size;

    uint16_t data_sample_rate;
    uint16_t frame_len;
    uint16_t frame_shift;
    uint16_t frame_num;
    uint16_t fft_size;
    float preemph_coef;

}snore_audio_algo_context_t;

typedef void (*snore_audio_cb)(snore_type_t snore_audio_status);

uint32_t libsensoralg_snore_audio_get_operation_cache_size(snore_audio_algo_context_t *context);
void libsensoralg_snore_audio_context_set_default_value(snore_audio_algo_context_t *context);
void libsensoralg_snore_audio_init(snore_audio_algo_context_t *context);
void libsensoralg_snore_audio_process(snore_audio_algo_context_t *context, float *input, int input_len, snore_audio_cb cb);

/* blood_glucose_algo_api.h */
typedef struct {
    algo_context_t *parent;
    char *operation_cache;

    uint16_t primary_buffer_size;
    uint16_t secondary_buffer_size;

    uint16_t cur_len;
    uint16_t detrend_window;
    uint16_t data_sample_rate;
    uint16_t frame_len;
    uint16_t frame_shift;
    uint16_t frame_num;
    uint16_t fft_size;
    float preemph_coef;
}blood_glucose_algo_context_t;

typedef void (*blood_glucose_cb)(float blood_glucose_status);

uint32_t libsensoralg_blood_glucose_get_operation_cache_size(blood_glucose_algo_context_t *context);
void libsensoralg_blood_glucose_context_set_default_value(blood_glucose_algo_context_t *context);
void libsensoralg_blood_glucose_init(blood_glucose_algo_context_t *context);
void libsensoralg_blood_glucose_process(blood_glucose_algo_context_t *context, float *input, int input_len, blood_glucose_cb cb);

/* swimming_analysis_algo_api.c*/


typedef enum {
    SWIMMING_TYPE_UNDEFINED,
    SWIMMING_TYPE_FREESTYLE,
    SWIMMING_TYPE_BREASTSTROKE,
    SWIMMING_TYPE_BACKSTROKE,
    SWIMMING_TYPE_BUTTERFLY,
    SWIMMING_TYPE_NUM
} swimming_type_t;

typedef struct {
    algo_context_t *parent;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache;
    common_algo_context_t gru_algo_context;
} swimming_classifier_algo_context_t;

typedef struct {
    algo_context_t context;
    /*
     * the cache needs to be used during hand up algorithm operation,
     * needs to be allocated before initialization
     */
    char *operation_cache;
    swimming_classifier_algo_context_t classifier_context;
    subsampler_algo_context_t subsampler_acc;
    subsampler_algo_context_t subsampler_gyro;
    float stroke_threshold_absolute;
    float stroke_offset_upward;
    float stroke_offset_downward;
    float stroke_smooth_factor;
    float stroke_ratio_min;
    float stroke_ratio_max;
    float stable_similarity_th;
    float cos_similarity_th;
    int avg_smooth_window_size_25;
    int avg_smooth_window_size_100;
    int recognition_overlap_size;
    int idle_repeat_thresh;
    int trip_duration_revise;
    int stroke_duration_ms_min;
    int stroke_duration_min;
    int stroke_duration_max;
    int stroke_init_value;
    int stroke_parital_min;
    int yaw_window_size;
    int yaw_discard_size;
} swimming_analysis_algo_context_t;

typedef enum {
    SWIMMING_STATUS_UNDEFINED,
    SWIMMING_STATUS_START,
    SWIMMING_STATUS_TRIP_FINISHED,
    SWIMMING_STATUS_NUM
} swimming_status_t;

typedef struct {
    int status;           //当前状态为游泳开始或者游泳结束
    int trips;            //趟数，1趟或者2趟
    int swimming_type;    //泳姿，包括未定义类型，自由泳，蛙泳，仰泳，蝶泳共5种
    int strokes;          //当前trips的划水数, 注意如果trip为2，这就是2趟的划水数
    int duration_s;       //当前trips的游泳时间, 注意如果trip为2，这就是2趟的游泳时间
} swimming_analysis_res_t;

typedef void (*swimming_analysis_cb)(swimming_analysis_res_t *swimming_analysis_res);

uint32_t libsensoralg_swimming_analysis_get_operation_cache_size(swimming_analysis_algo_context_t *context);
void libsensoralg_swimming_analysis_context_set_default_value(swimming_analysis_algo_context_t *context);
void libsensoralg_swimming_analysis_init(swimming_analysis_algo_context_t *context, swimming_analysis_cb swim_ala_cb);
void libsensoralg_swimming_analysis_process(swimming_analysis_algo_context_t *context, void *data);
void libsensoralg_swimming_analysis_set_poollen(swimming_analysis_algo_context_t *context, int poolLen);
void libsensoralg_swimming_analysis_check_residue(swimming_analysis_algo_context_t *context);

/* blood_pressure_algo_api.h */
typedef struct {
    float sbp;    // 收缩压
    float dbp;    // 舒张压
} blood_pressure_result_t;

typedef struct {
    algo_context_t *parent;
    char *operation_cache;

    uint16_t primary_buffer_size;
    uint16_t secondary_buffer_size;

    uint16_t cur_len;
    uint16_t detrend_window;
    uint16_t data_sample_rate;
    uint16_t frame_len;
    uint16_t frame_shift;
    uint16_t frame_num;
    uint16_t fft_size;
    float preemph_coef;
} blood_pressure_algo_context_t;

typedef void (*blood_pressure_cb)(blood_pressure_result_t blood_pressure_status);

uint32_t libsensoralg_blood_pressure_get_operation_cache_size(blood_pressure_algo_context_t *context);
void libsensoralg_blood_pressure_context_set_default_value(blood_pressure_algo_context_t *context);
void libsensoralg_blood_pressure_init(blood_pressure_algo_context_t *context);
void libsensoralg_blood_pressure_process(blood_pressure_algo_context_t *context, float *input, int input_len, blood_pressure_cb cb);

/* exercise_algo_api.h */
typedef enum {
    EXERCISE_TYPE_UNDEFINED,
    EXERCISE_TYPE_ELLIPTICAL,
    EXERCISE_TYPE_ROWING,
    EXERCISE_TYPE_NUM
} exercise_type_t;

typedef struct {
    exercise_type_t exercise_type;
    int16_t motion_times;
    float rowing_drive_time;
    float rowing_recovery_time;
} exercise_info_t;

typedef struct {
    algo_context_t *parent;

    char *operation_cache;
    subsampler_algo_context_t subsampler;

    int16_t start_repeat_times;
    int16_t end_repeat_times;

    int16_t win_len;
    int16_t win_shift;
    int16_t acc_rate_min;

    int16_t max_lag;
    int16_t smooth_win;

    float corr_threshold1;
    float corr_threshold2;
    float mean_threshold1;
    float mean_threshold2;
    float noise_threshold;
    int16_t min_rise_length;
    float range_threshold;
    int16_t end_with_rising;
    int16_t min_elliptical_times;
    int16_t min_rowing_times;
} exercise_algo_context_t;

typedef void (*exercise_algo_callback)(exercise_info_t *res);

uint32_t libsensoralg_exercise_get_operation_cache_size(exercise_algo_context_t *context);
void libsensoralg_exercise_context_set_default_value(exercise_algo_context_t *context);
void libsensoralg_exercise_init(exercise_algo_context_t *context);
void libsensoralg_exercise_process(exercise_algo_context_t *context, sensor_data_t *input, exercise_algo_callback cb);


#ifdef __cplusplus
}
#endif

#endif /* __LIBSENSORALG_ROM_H__ */
