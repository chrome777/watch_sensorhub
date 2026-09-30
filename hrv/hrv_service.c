#include "hrv_service.h"

#if (defined SENSOR_HUB_APP && defined USE_HRV_SERVICE_ALGO)

/*
 * hrv module, memory info:
 * section  size
 * text     10.4k
 * rodata   6.6k
 * bss      4.7k
 */

#include "stress_estimate.h"
#include "sensorhub_interface.h"
#include "sasos/thread_project_config.h"

#define DEBUG 0

static void *req_handle;

static sasos_msg_t hrv_msg[64];
static int16_t hrv_thread_task_id;
static char hrv_thread_task_stack[HRV_TASK_STACK_SIZE];
static sensor_mutex_t hrv_mutex = SENSOR_INVALID_MUTEX_ID;
static uint8_t hrv_mutex_init_flag;

static hrv_callback_t hrv_cb;
static stress_callback_t stress_cb;
static StressAssess hrv_stress_result;

static bool init_flag;

typedef struct {
    int count;
    stress_sensor_data_t data;
} hrv_msg_t;

enum {
    EVNET_UNKNOWN,
    EVENT_SENSOR_DATA_INTO_ALGO,
    EVNET_MAX,
};

static int sensor_callback(void *data, size_t size, void *cookie)
{
    (void)cookie;
    SensorType sensor_type;
    enum sensor_axis_type_t axis_type;
    size_t point_filled = 0;
    sensorhub_msg_t ev = { 0 };
    uint8_t count = get_need_count(data, size);

    struct sensor_dat_point_t *points = NULL;

    points = malloc(sizeof(struct sensor_dat_point_t) * count);
    if (points == NULL) {
        printf("[%s, %d] malloc failed\r\n", __func__, __LINE__);
        return -1;
    }

    if (!_sensor_hal_get_sensor_data(data, size, &sensor_type, &axis_type,
                                     points, count, &point_filled, false)) {

        if (sensor_type == AsrBgPpgRri) {
            hrv_msg_t *msg = malloc(sizeof(hrv_msg_t) * point_filled);
            if (msg == NULL) {
                printf("[%s, %d] malloc failed\r\n", __func__, __LINE__);
                if (points != NULL) {
                    free(points);
                    points = NULL;
                }

                return -1;
            }

            msg->count = point_filled;
            for (size_t i = 0; i < point_filled; i++) {
                msg[i].data.rri = points[i].x;
                msg[i].data.acc = points[i].z;
                msg[i].data.timestamp = points[i].timestamp;
            }

            ev.type = EVENT_SENSOR_DATA_INTO_ALGO;
            ev.content.ptr = msg;

            if (hrv_thread_task_id > 0) {
                sasos_msg_send((sasos_msg_t *)&ev, hrv_thread_task_id);
            }
#if DEBUG
            printf("%s sensor_type:%d point_filled:%d\n", __func__, sensor_type, point_filled);
            svc_print_sensor_data(sensor_type, points, count);
#endif
        }
    }

    free(points);

    return 0;
}

static void *hrv_thread(void *argv)
{
    (void)argv;
    sensorhub_msg_t msg;
    int msg_type;
    sasos_msg_init_queue(hrv_msg, 64);

/*    static int count; */
    printf("%s\n", __func__);
    while (1) {
        if (sasos_msg_receive((sasos_msg_t *)&msg)) {
            msg_type = msg.type;
            switch (msg_type) {
                case EVENT_SENSOR_DATA_INTO_ALGO:
                    hrv_msg_t *hrv_msg = (hrv_msg_t *)(msg.content.ptr);
#if DEBUG
                    printf("%s count: %d\n", __func__, hrv_msg->count);
#endif
                    for (int i = 0; i < hrv_msg->count; i++) {
                        HRV_Data_In(hrv_msg[i].data, &hrv_stress_result);
                    }

                    if (hrv_msg != NULL) {
                        free(hrv_msg);
                        hrv_msg = NULL;
                    }
                    break;
                default:
                    break;
            }
        }
    }

    return NULL;
}

static void hrv_callback(StressAssess hrv)
{
#if DEBUG
    printf("%s ANSBalance:%f\n", __func__, hrv.ANSBalance);
    printf("%s PsyStress:%d\n", __func__, hrv.PsyStress);
    printf("%s PhiStress:%d\n", __func__, hrv.PhiStress);
    printf("%s StressIndex:%d\n", __func__, hrv.StressIndex);
    printf("%s AntiStress:%d\n", __func__, hrv.AntiStress);
    printf("%s HeartFunAge:%d\n", __func__, hrv.HeartFunAge);
    printf("%s ARR:%d\n", __func__, hrv.ARR);
#endif

    if ((hrv.StressIndex == 5 && hrv.AntiStress == 100) || hrv.StressIndex == 0) {
        HRV_Init();
        return;
    }

    if (hrv_cb) {
        hrv_cb(hrv.ARR);
    }
    if (stress_cb) {
        stress_cb(hrv.StressIndex);
    }

    HRV_Init();
}

void hrv_service_init()
{
    if (!hrv_mutex_init_flag) {
        sensor_new_mutex(&hrv_mutex, "hrv_service");
        hrv_mutex_init_flag = 1;
    }
}

static bool open_service(bool open)
{
    bool ret = true;

    hrv_service_init();

    sensor_take_mutex(&hrv_mutex);

    if (open) {
        if (init_flag) {
            ret = false;
            goto OVER;
        }

        if (hrv_thread_task_id <= 0) {
            hrv_thread_task_id = sasos_thread_create(hrv_thread_task_stack, HRV_TASK_STACK_SIZE, HRV_TASK_PRIORITY, THREAD_CREATE_STACKTEST, hrv_thread, NULL, "hrv_init");
            if (hrv_thread_task_id < 0) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "hrv create task failed!");
                ret = false;
                goto OVER;
            }
            else {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "hrv create task success!, pid = %d\n", hrv_thread_task_id);
            }
        }

        if (req_handle == NULL) {
            if (_sensor_hal_sensors_request(&req_handle, AsrBgPpgRri, OnChange, 4000, sensor_callback, NULL, true, 0x001, 0)) {
                ret = false;
                goto OVER;
            }
        }
    }
    else {
        if (hrv_cb != NULL || stress_cb != NULL) {
            printf("%s hrv_cb:%d stress_cb:%d\n", __func__, hrv_cb, stress_cb);
            ret = false;
            goto OVER;
        }

        if (req_handle != NULL) {
            _sensor_hal_sensors_release(req_handle, AsrBgPpgRri);
            req_handle = NULL;
        }

        init_flag = false;
    }

OVER:
    sensor_release_mutex(&hrv_mutex);
    return ret;
}

bool open_hrv_serivce(hrv_callback_t cb, unsigned int gen, unsigned int age_var)
{
    printf("%s\n", __func__);

    if (cb == NULL) {
        return false;
    }

    if (!open_service(true)) {
        return false;
    }

    hrv_cb = cb;
    Global_Init(gen, age_var);
    HRV_Init();
    HRV_Register_Callback(hrv_callback);
    init_flag = true;
    return true;
}

bool stop_hrv_serivce()
{
    printf("%s\n", __func__);
    if (hrv_cb) {
        hrv_cb = NULL;
    }

    if (!open_service(false)) {
        return false;
    }

    init_flag = false;
    return true;
}

bool open_stress_serivce(stress_callback_t cb, unsigned int gen, unsigned int age_var)
{
    printf("%s\n", __func__);
    if (init_flag) {
        return false;
    }

    if (cb == NULL) {
        return false;
    }

    if (!open_service(true)) {
        return false;
    }

    stress_cb = cb;
    Global_Init(gen, age_var);
    HRV_Init();
    HRV_Register_Callback(hrv_callback);
    init_flag = true;
    return true;
}

bool stop_stress_serivce()
{
    printf("%s\n", __func__);
    if (stress_cb) {
        stress_cb = NULL;
    }

    if (!open_service(false)) {
        return false;
    }

    init_flag = false;
    return true;
}

bool hrv_service_is_open(void)
{
    return init_flag;
}

void hrv_stress_init(hrv_callback_t hrv_func_cb, stress_callback_t stress_func_cb, unsigned int gen, unsigned int age_var)
{
    hrv_cb = hrv_func_cb;
    stress_cb = stress_func_cb;
    Global_Init(gen, age_var);
    HRV_Init();
    HRV_Register_Callback(hrv_callback);
}

void hrv_stress_uninit(void)
{
    if (hrv_cb) {
        hrv_cb = NULL;
    }

    if (stress_cb) {
        stress_cb = NULL;
    }
}

#endif
