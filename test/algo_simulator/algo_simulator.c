#if TEST_ALGO_SIMULATOR
#include <math.h>
#include "sensor_board_api.h"
#include "algo_simulator.h"
#include "sensor_tilt_api.h"
#include "sensorhub_private.h"

/**
 * @brief Do not automatically call thread_yield() after creation: the newly
 *        created thread might not run immediately. Purely for optimization.
 *        Any other context switch (i.e. an interrupt) can still start the
 *        thread at any time!
 */
#define THREAD_CREATE_WOUT_YIELD        (4)

/**
 * @brief Write markers into the thread's stack to measure stack usage (for
 *        debugging and profiling purposes)
 */
#define THREAD_CREATE_STACKTEST         (8)

char algo_sim_stack[2048];

#if TEST_GSENSOR_ALGO
char *sensor_raw_data = (char *)0x80046000;
#endif

#define SENSOR_RAW_DATA_SIZE (1024 * 1024)
typedef unsigned int size_t;      /**< Used for sizes of objects */
uint32_t last_time_stamp = 0;

#if (STEP_COUNTER_ALGO_ENABLE && STEP_SIMULATOR_TEST_ENABLE)
static step_counter_algo_context_t step_context;
uint32_t step_once_flag = 0;
typedef void (*step_counter_cb)(step_counter_res_t *algoresult);

typedef void (*step_detector_cb)(int32_t step_flag);

static void step_simulator_detect_out(int32_t step_flag)
{
    (void)step_flag;
}

static void step_simulator_counter_out(step_counter_res_t *algo_data)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%d] this_is_step %d\n ", last_time_stamp, algo_data->step);
}

#endif

#if TILT_SIMULATOR_TEST_ENABLE
static hand_up_algo_context_t hand_up_context;
static light_off_algo_context_t light_off_context;
uint32_t tilt_once_flag = 0;
static void sensor_algo_light_off_callback(bool is_light_off)
{
    int32_t data = is_light_off ? ALGO_EVENT_LIGHT_OFF : 0;

    if (is_light_off != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[%d] light off = %d\n ", last_time_stamp, data);
    }
}

static void sensor_algo_hand_up_callback(bool is_hand_up)
{
    int32_t data = is_hand_up ? ALGO_EVENT_HAND_UP : 0;

    if (is_hand_up != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[%d] hand up = %d\n ", last_time_stamp, data);
    }
}

#endif

#if ACTIVITY_RECOGNIZER_SIMULATOR_TEST_ENABLE
uint32_t activity_recognize_once_flag = 0;
static activity_recognizer_algo_context_t activity_recognizer_context;
static sleep_analyzer_anglez_algo_context_t sleep_analyzer_anglez_algo_context;


static void sensor_algo_activity_recognizer_callback(activity_rec_res_t *algoresult)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[%d] this_is_activity : %d\n ", last_time_stamp, algoresult->type);
}
#endif

#if FALL_DETECTION_SIMULATOR_TEST_ENABLE
uint32_t fall_detection_once_flag = 0;
static fall_detect_context_t fall_detection_context;
static fall_detection_6_axis_algo_context_t fall_detection_6_axis_algo_context;
static fall_detection_algo_context_t fall_detection_algo_context;

static void sensor_algo_fall_detection_callback(fall_result_type_t flag)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[%d] this_is_fall : %d\n ", last_time_stamp, flag);
}
#endif

typedef struct {
    uint32_t time_stamp;
    float x;
    float y;
    float z;
} save_data_t;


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

static void hr_algo_simulator_test(char *data, uint32_t data_count)
{
    static pah_ppg_data_t ppg_data;

    HR_SIMULATOR_DATA_T *hr_raw_data = (HR_SIMULATOR_DATA_T *)data;

    pah8series_ppg_dri_SPO2_init();
    pah8series_ppg_SPO2_start();

    for (int i = 0; i < data_count; i++) {
        //get data.
        pah_get_original_data(&ppg_data, hr_raw_data[i].timestamp, hr_raw_data[i].data, hr_raw_data[i].fifo_data_num_per_ch, hr_raw_data[i].fifo_ch_num, true);
        set_spo2_algo_process();
        //algo process.
        spo2_alg_task(&ppg_data);
        spo2_algorithm_calculate_run();
    }

    pah8series_ppg_SPO2_stop();
    spo2_alg_task(NULL);
}

static void algo_simulator_test(char *data, uint32_t data_num)
{
    save_data_t *p_data = (save_data_t *)data;

#if (STEP_COUNTER_ALGO_ENABLE && STEP_SIMULATOR_TEST_ENABLE)

    if (step_once_flag == 0) {
        libsensoralg_step_context_set_default_value(&step_context);
        printf("step algo malloc size = %x\n", (uint32_t)(libsensoralg_step_get_operation_cache_size(&step_context)));
        step_context.operation_cache = malloc(libsensoralg_step_get_operation_cache_size(&step_context));
        step_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
        step_context.context.log_print = printf;
        if (step_context.operation_cache == NULL) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "step_context.operation_cache malloc failed! size : %d\n ",
                             libsensoralg_step_get_operation_cache_size(&step_context));
            return;
        }
        libsensoralg_step_init(&step_context);
        step_once_flag = 1;
    }
#endif

#if TILT_SIMULATOR_TEST_ENABLE

    if (tilt_once_flag == 0) {
        libsensoralg_hand_up_context_set_default_value(&hand_up_context);
        printf("tilt algo malloc size = %x\n", (uint32_t)(libsensoralg_hand_up_get_operation_cache_size(&hand_up_context)));
        hand_up_context.operation_cache = malloc(libsensoralg_hand_up_get_operation_cache_size(&hand_up_context));
        hand_up_context.context.log_print = printf;
        hand_up_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
        if (hand_up_context.operation_cache == NULL) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "hand_up_context.operation_cache malloc failed! size : %d\n ",
                             libsensoralg_hand_up_get_operation_cache_size(&hand_up_context));
            return;
        }
        libsensoralg_hand_up_init(&hand_up_context);
        libsensoralg_light_off_context_set_default_value(&light_off_context);
        printf("light off algo malloc size = %x\n", (uint32_t)(libsensoralg_light_off_get_operation_cache_size(&light_off_context)));
        light_off_context.operation_cache = malloc(libsensoralg_light_off_get_operation_cache_size(&light_off_context));
        light_off_context.context.log_print = printf;
        light_off_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
        if (light_off_context.operation_cache == NULL) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "light_off_context.operation_cache malloc failed! size : %d\n ",
                             libsensoralg_light_off_get_operation_cache_size(&light_off_context));
            return;
        }
        libsensoralg_light_off_init(&light_off_context);
        tilt_once_flag = 1;
    }
#endif
#if ACTIVITY_RECOGNIZER_SIMULATOR_TEST_ENABLE
    if (activity_recognize_once_flag == 0) {
        activity_recognizer_context.selected_sleep_algo == SLEEP_ALGO_TYPE_ANGLE_Z;
        activity_recognizer_context.sleep_context = &sleep_analyzer_anglez_algo_context;
        libsensoralg_activity_recognizer_context_set_default_value(&activity_recognizer_context);
        printf("activity_recognizer algo malloc size = %x\n", (uint32_t)(libsensoralg_activity_recognizer_get_operation_cache_size(&activity_recognizer_context)));
        activity_recognizer_context.operation_cache = malloc(libsensoralg_activity_recognizer_get_operation_cache_size(&activity_recognizer_context));
        activity_recognizer_context.context.log_print = printf;
        activity_recognizer_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
        activity_recognizer_context.activity_recognizer_cnn_context.state_stable_repeat_times_min = 1;

        if (activity_recognizer_context.operation_cache == NULL) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "activity_recognizer_context.operation_cache malloc failed! size : %d\n ",
                             libsensoralg_activity_recognizer_get_operation_cache_size(&activity_recognizer_context));
            return;
        }

        libsensoralg_activity_recognizer_init(&activity_recognizer_context, sensor_algo_activity_recognizer_callback);
        activity_recognize_once_flag = 1;
    }
#endif

#if FALL_DETECTION_SIMULATOR_TEST_ENABLE
    if (fall_detection_once_flag == 0) {
        sensor_algo_fall_detection_set(&fall_detection_context, FALL_DETECT_TYPE_3_AXIS); //选择三轴跌倒检测算法
        libsensoralg_fall_detection_context_set_default_value(&fall_detection_context);
        if (fall_detection_context.selected_algo == FALL_DETECT_TYPE_3_AXIS) {
            printf("fall detection 3-axis algo malloc size = %x\n", (uint32_t)(libsensoralg_fall_detection_get_operation_cache_size(&fall_detection_context)));
            fall_detection_algo_context.operation_cache = malloc(libsensoralg_fall_detection_get_operation_cache_size(&fall_detection_context));
            fall_detection_algo_context.context.log_print = printf;
            fall_detection_algo_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
        }
        else if (fall_detection_context.selected_algo == FALL_DETECT_TYPE_6_AXIS) {
            printf("fall detection 6-axis algo malloc size = %x\n", (uint32_t)(libsensoralg_fall_detection_get_operation_cache_size(&fall_detection_context)));
            fall_detection_6_axis_algo_context.operation_cache = malloc(libsensoralg_fall_detection_get_operation_cache_size(&fall_detection_context));
            fall_detection_6_axis_algo_context.context.log_print = printf;
            fall_detection_6_axis_algo_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
        }
        libsensoralg_fall_detection_init(&fall_detection_context);
        fall_detection_once_flag = 1;
    }
#endif

    uint32_t real_data_num = data_num / sizeof(save_data_t);

    for (uint32_t i = 0; i < real_data_num; i++) {
        sensor_data_t sensor_data = { 0 };
#if 0 //6axis test
        if (fall_detection_context.selected_algo == FALL_DETECT_TYPE_6_AXIS) {
            sensor_data.timestamp = ((uint64_t)(p_data->time_stamp & 0xffffff)) * 1000000;
            sensor_data.type = p_data->time_stamp >> 24;
            sensor_data.x = p_data->x;
            sensor_data.y = p_data->y;
            sensor_data.z = p_data->z;
        }
#else
        sensor_data.timestamp = ((uint64_t)(p_data->time_stamp)) * 1000000;
        sensor_data.type = 3;
        sensor_data.x = p_data->x;
        sensor_data.y = p_data->y;
        sensor_data.z = p_data->z;
#endif
        if (last_time_stamp / 5000 != (uint32_t)((sensor_data.timestamp) / 5000000000)) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "current_time_stamp = %d\n type = %d\n", last_time_stamp, sensor_data.type);
        }

        last_time_stamp = (uint32_t)((sensor_data.timestamp) / 1000000);
#if (STEP_COUNTER_ALGO_ENABLE && STEP_SIMULATOR_TEST_ENABLE)
        libsensoralg_step_process(&step_context, &sensor_data, step_simulator_counter_out, step_simulator_detect_out, NULL);
#endif

#if TILT_SIMULATOR_TEST_ENABLE
        libsensoralg_hand_up_process(&hand_up_context, &sensor_data, sensor_algo_hand_up_callback);
        libsensoralg_light_off_process(&light_off_context, &sensor_data, sensor_algo_light_off_callback);
#endif
#if ACTIVITY_RECOGNIZER_SIMULATOR_TEST_ENABLE
        activity_recognizer_context.cur_is_worn = true;
        libsensoralg_activity_recognizer_process(&activity_recognizer_context, &sensor_data);
        sleep_analyzer_algo_context_t *inst = (sleep_analyzer_algo_context_t *)activity_recognizer_context.sleep_context;
        inst->peak_detection_threshold = 0.15;
#endif

#if FALL_DETECTION_SIMULATOR_TEST_ENABLE
        libsensoralg_fall_detection_process(&fall_detection_context, &sensor_data, sensor_algo_fall_detection_callback);
#endif

        p_data = p_data + 1;
        if (p_data->time_stamp == 0) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "--file size end %d\n ", (i + 1) * sizeof(save_data_t));
            break;
        }
    }
}

static void algo_simulator_run(void)
{
#if TEST_GSENSOR_ALGO
    algo_simulator_test(sensor_raw_data, SENSOR_RAW_DATA_SIZE);
#endif
#if TEST_HR_SENSOR_ALGO
    hr_algo_simulator_test(hr_sensor_raw_data, sizeof(hr_sensor_raw_data) / sizeof(HR_SIMULATOR_DATA_T));
#endif
}

static void *algo_simulator_thread(void *arg)
{
    (void)arg;
    algo_simulator_run();
    while (1) {
        sasos_thread_sleep();
    }

    return NULL;
}

void create_algo_simulator_thread(void)
{
    printf("create algo_simulator task\n");
    sasos_thread_create(algo_sim_stack, 2048,
                        6,
                        THREAD_CREATE_WOUT_YIELD | THREAD_CREATE_STACKTEST,
                        algo_simulator_thread, NULL, "algo_sim");
}
#endif
