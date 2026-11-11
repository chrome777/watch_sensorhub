#include "falcon_config.h"
#include "hr_sensor_list.h"
#include "sensorhub_task.h"
#include "sensorhub_24h_task.h"
#include "sensorhub_pressure.h"
#include "oxygen.h"
#if USE_LV_WATCH_BLOOD_PRESSURE
#include "blood_pressure.h"
#endif
#if USE_LV_WATCH_BLOOD_GLUCOSE
#include "blood_glucose.h"
#endif
#if USE_LV_WATCH_RR
#include "rr.h"
#endif
#if USE_LV_WATCH_HRV
#include "hrv_24h.h"
#endif
#include "heart.h"
#include "hrv_service.h"
#include "sasos/thread_project_config.h"

#ifdef USE_CONFIG_24H_MONITOR

#define LASTING_24H_TYPE_MAX_INDEX 8

#if USE_WT_24H_SENSORHUB_TASK != 0

#if FALCON_SAVE_MORE_DAT_ONCE != 0
static falcon_data_point_t s_heart_rate_data_point;
static falcon_data_point_t s_pressure_data_point;
static falcon_data_point_t s_spo2_data_point;
#if USE_LV_WATCH_BLOOD_PRESSURE
static falcon_data_point_t s_blood_pressure_data_point;
#endif
#if USE_LV_WATCH_BLOOD_GLUCOSE
static falcon_data_point_t s_blood_glucose_data_point;
#endif
#endif
static uint32_t heart_rate_24h_period =     10 * 60 * 1000 - 1 * 1000;  //10mins -1s
static uint32_t oxygen_24h_period =         30 * 60 * 1000 - 2 * 1000;  //30mins -2s  5ms = 1 ticks
static uint32_t pressure_24h_period =       20 * 60 * 1000;             //20mins
static uint32_t blood_pressure_24h_period = 30 * 60 * 1000 - 2 * 1000;  //30mins -2s
static uint32_t blood_glucose_24h_period =  30 * 60 * 1000 - 2 * 1000;  //30mins -2s
static uint32_t rr_24h_period =             60 * 60 * 1000 - 3 * 1000;  //60mins -3s
static uint32_t hrv_24h_period =            60 * 60 * 1000 - 4 * 1000;  //60mins -4s

static uint32_t heart_rate_24h_timeout = 40 * 1000;                     //40sec
//pah sensor, spo2 algo output almost 30s-31s, so extend timeout.
static uint32_t oxygen_24h_timeout = 35 * 1000;                         //35sec
static uint32_t pressure_24h_timeout = 2 * 60 * 1000;                   //2mins
static uint32_t blood_pressure_24h_timeout = 30 * 1000;                 //30sec
static uint32_t blood_glucose_24h_timeout = 20 * 1000;                  //20sec
static uint32_t rr_24h_timeout = 30 * 1000;                             //30sec
static uint32_t hrv_24h_timeout = 185 * 1000;                           //180sec, pah8151.

const sensor_24h_t Oxygen_24H_Type = 1;                                 //0000 0001
const sensor_24h_t Heart_Rate_24H_Type = 2;                             //0000 0010
const sensor_24h_t Pressure_24H_Type = 4;                               //0000 0100
#if USE_LV_WATCH_BLOOD_PRESSURE
const sensor_24h_t Blood_Pressure_24H_Type = 8;                         //0000 1000
#endif
#if USE_LV_WATCH_BLOOD_GLUCOSE
const sensor_24h_t Blood_Glucose_24H_Type = 16;                         //0001 0000
#endif

const sensor_24h_t Rr_24H_Type = 64;                                    //0100 0000
const sensor_24h_t Hrv_24H_Type = 128;                                  //1000 0000

static sensor_24h_t Work_Flag_Queue;         /* work flag queue (whitch 24h monitor opened) */
static bool g_pressure_open;
static stress_serivce_info_t g_stress_serivce_info;

static sensor_24h_t Working_24H_Task;        /* working task */

static sample_mode_t g_sample_mode = SAMPLE_DETAIL;

static uint8_t sleep_need_rri;

static uint8_t ppg_measure_highest;

static void set_sleep_need_rri(uint8_t flag)
{
    sleep_need_rri = flag;
}

uint8_t get_sleep_need_rri(void)
{
    return sleep_need_rri;
}

sensor_24h_t get_work_flag_queue(void)
{
    return Work_Flag_Queue;
}

void set_heart_rate_sample_mode(sample_mode_t sample_mode)
{
    g_sample_mode = sample_mode;
}

sample_mode_t get_heart_rate_sample_mode(void)
{
    return g_sample_mode;
}

void set_heart_rate_24h_period(uint32_t period)
{
    heart_rate_24h_period = period;
}

void set_oxygen_24h_period(uint32_t period)
{
    oxygen_24h_period = period;
}

void set_pressure_24h_period(uint32_t period)
{
    pressure_24h_period = period;
}

void set_blood_pressure_24h_period(uint32_t period)
{
    blood_pressure_24h_period = period;
}

void set_blood_glucose_24h_period(uint32_t period)
{
    blood_glucose_24h_period = period;
}

void set_rr_24h_period(uint32_t period)
{
    rr_24h_period = period;
}

void set_hrv_24h_period(uint32_t period)
{
    hrv_24h_period = period;
}

uint32_t get_heart_rate_24h_period(void)
{
    return heart_rate_24h_period;
}

uint32_t get_oxygen_24h_period(void)
{
    return oxygen_24h_period;
}

uint32_t get_pressure_24h_period(void)
{
    return pressure_24h_period;
}

uint32_t get_blood_pressure_24h_period(void)
{
    return blood_pressure_24h_period;
}

uint32_t get_blood_glucose_24h_period(void)
{
    return blood_glucose_24h_period;
}

uint32_t get_rr_24h_period(void)
{
    return rr_24h_period;
}

uint32_t get_hrv_24h_period(void)
{
    return hrv_24h_period;
}

void set_heart_rate_24h_timeout(uint32_t timeout)
{
    heart_rate_24h_timeout = timeout;
}

void set_oxygen_24h_timeout(uint32_t timeout)
{
    oxygen_24h_timeout = timeout;
}

void set_pressure_24h_timeout(uint32_t timeout)
{
    pressure_24h_timeout = timeout;
}

void set_blood_pressure_24h_timeout(uint32_t timeout)
{
    blood_pressure_24h_timeout = timeout;
}

void set_blood_glucose_24h_timeout(uint32_t timeout)
{
    blood_glucose_24h_timeout = timeout;
}

void set_rr_24h_timeout(uint32_t timeout)
{
    rr_24h_timeout = timeout;
}

void set_hrv_24h_timeout(uint32_t timeout)
{
    hrv_24h_timeout = timeout;
}

void set_pressure_open_status(bool status)
{
    g_pressure_open = status;
}

bool get_pressure_open_status(void)
{
    return g_pressure_open;
}

void set_pressure_callback_times(uint8_t times)
{
    g_stress_serivce_info.callback_times = times;
}

void add_pressure_callback_times(uint8_t times)
{
    g_stress_serivce_info.callback_times += times;
    return;
}

uint8_t get_pressure_callback_times(void)
{
    return g_stress_serivce_info.callback_times;
}

void set_pressure_callback_value(uint8_t value)
{
    g_stress_serivce_info.callback_value = value;
}

uint8_t get_pressure_callback_value(void)
{
    return g_stress_serivce_info.callback_value;
}

sensor_24h_t get_working_24h_task(void)
{
    return Working_24H_Task;
}


typedef struct {
    uint8_t is_finish;
    uint8_t cnt;
    struct sensor_dat_point_t point[30];
} sensor_24h_point;

static sensor_24h_point s_oxygen_24_point;
//#if USE_LV_WATCH_BLOOD_PRESSURE
//static sensor_24h_point s_blood_pressure_24_point;
//#endif
//#if USE_LV_WATCH_BLOOD_GLUCOSE
//static sensor_24h_point s_blood_glucose_24_point;
//#endif
//#if USE_LV_WATCH_METABOLIC
//static sensor_24h_point s_metabolic_24_point;
//#endif

static uint8_t Foreground_Working_Cnt[LASTING_24H_TYPE_MAX_INDEX];
static sensor_24h_t Work_Task_Queue;         /* task should worlk in queue */

static void *lasting_24h_timers[LASTING_24H_TYPE_MAX_INDEX];

static void *p_heartrate_sensor_handle;
static void *p_oxygen_sensor_handle;
static void *p_bp_sensor_handle;
static void *p_bg_sensor_handle;
static void *p_pressure_sensor_handle;
static void *p_rr_sensor_handle;
static void *p_hrv_sensor_handle;

static sasos_msg_t lasting_task_msg[64];
static int16_t lasting_task_pid;
static char lasting_task_stack[LASTING_TASK_STACK_SIZE];

static bool g_sensorhub_24h_callback_ing;
static bool g_24h_ever_save_data;

#if FALCON_SENSOR_DATA_SYNC_TO_SERVER != 0
__attribute__ ((unused)) static uint32_t s_24h_sensor_request_timestamps;
#endif

static uint64_t vcare_24h_sensor_request_timestamps;

#define VCARE_HEART_RATE_MIN_OUTPUT_TIMEOUT    (30 * 1000)    //30s
#define VCARE_OXYGEN_MIN_OUTPUT_TIMEOUT        (45 * 1000)    //45s
#define VCARE_OXYGEN_MIN_MEASURE_TIMEOUT       (90 * 1000)    //90s

sensor_24h_t get_work_task_queue(void)
{
    return Work_Task_Queue;
}

bool get_24h_ever_save_data_flag(void)
{
    return g_24h_ever_save_data;
}

void set_24h_ever_save_data_flag(bool flag)
{
    g_24h_ever_save_data = flag;
}

float running_avg_update(uint32_t count, float mean, float new_value)
{
    count++;
    mean += (new_value - mean) / count;
    return mean;
}

uint8_t type_24h_to_index(sensor_24h_t type_24h)
{
    uint8_t index = 0;

    while ((type_24h >>= 1) != 0) {
        index++;
    }
    return index;
}

static sensor_24h_t index_to_type_24h(sensor_24h_t index)
{
    return 1 << index;
}

sensor_24h_t get_foreground_working(void)
{
    for (int i = 0; i < LASTING_24H_TYPE_MAX_INDEX; i++) {
        if (Foreground_Working_Cnt[i] > 0) {
            return index_to_type_24h(i);
        }
    }
    return 0;
}

int set_foreground_working(sensor_24h_t type_24h, bool on)
{
    if (on) {
        Foreground_Working_Cnt[type_24h_to_index(type_24h)]++;
    }
    else {
        if (Foreground_Working_Cnt[type_24h_to_index(type_24h)] == 0) {
            printf("%s, Error, type_24h:%d no foreground working!\n", __func__, type_24h);
            return -1;
        }

        Foreground_Working_Cnt[type_24h_to_index(type_24h)]--;
    }

    return 0;
}

void type_24h_to_sensor(SensorType *pType, sensor_24h_t type_24h)
{
    if (type_24h == Oxygen_24H_Type) {
        *pType = AsrBgPpgSpo2;
    }
    else if (type_24h == Heart_Rate_24H_Type) {
        *pType = AsrBgHR;
    }
    else if (type_24h == Pressure_24H_Type) {
        *pType = AsrBgPpgPressure;
    }
#if USE_LV_WATCH_BLOOD_PRESSURE
    else if (type_24h == Blood_Pressure_24H_Type) {
        *pType = AsrBgPpgBp;
    }
#endif
#if USE_LV_WATCH_BLOOD_GLUCOSE
    else if (type_24h == Blood_Glucose_24H_Type) {
        *pType = AsrBgPpgBg;
    }
#endif
    else if (type_24h == Rr_24H_Type) {
        *pType = AsrBgPpgRr;
    }
    else if (type_24h == Hrv_24H_Type) {
        *pType = AsrBgPpgHrv;
    }
}

static char is_valid_24h_type(sensor_24h_t type_24h)
{
    char ret = 0;

    if (type_24h == Oxygen_24H_Type || type_24h == Heart_Rate_24H_Type || type_24h == Pressure_24H_Type
        || type_24h == Rr_24H_Type  || type_24h == Hrv_24H_Type
#if USE_LV_WATCH_BLOOD_PRESSURE
        || type_24h == Blood_Pressure_24H_Type
#endif
#if USE_LV_WATCH_BLOOD_GLUCOSE
        || type_24h == Blood_Glucose_24H_Type
#endif
        ) {
        ret = 1;
    }

    return ret;
}

void do_next_task_in_queue(void)
{
    sensor_24h_t type_24h = 0;

    if (Work_Task_Queue & Pressure_24H_Type) {
        type_24h = Pressure_24H_Type;
    }
    else if (Work_Task_Queue & Oxygen_24H_Type) {
        type_24h = Oxygen_24H_Type;
    }
    else if (Work_Task_Queue & Heart_Rate_24H_Type) {
        type_24h = Heart_Rate_24H_Type;
    }
#if USE_LV_WATCH_BLOOD_PRESSURE
    else if (Work_Task_Queue & Blood_Pressure_24H_Type) {
        type_24h = Blood_Pressure_24H_Type;
    }
#endif
#if USE_LV_WATCH_BLOOD_GLUCOSE
    else if (Work_Task_Queue & Blood_Glucose_24H_Type) {
        type_24h = Blood_Glucose_24H_Type;
    }
#endif
    else if (Work_Task_Queue & Rr_24H_Type) {
        type_24h = Rr_24H_Type;
    }
    else if (Work_Task_Queue & Hrv_24H_Type) {
        type_24h = Hrv_24H_Type;
    }

    sensorhub_msg_t ev = { 0 };
    int status;

    ev.type = FALCON_SENSORHUB_24H_WORK;
    ev.content.value = (uint32_t)type_24h;

    if (lasting_task_pid > 0) {
        status = sasos_msg_send((sasos_msg_t *)&ev, lasting_task_pid);
        if (status != 1) {
            printf("lasting task send event failed! status = %d, param = %d", status, type_24h);
        }
    }
}

#ifdef USE_RRI_ALGO
static void *p_rri_sensor_handle;

static int falcon_rri_sensorhub_callback(void *data, size_t size, void *cookie)
{
    (void)cookie;
    SensorType sensor_type;
    enum sensor_axis_type_t axis_type;
    struct sensor_dat_point_t *points = NULL;
    size_t point_filled = 0;

    uint8_t count = get_need_count(data, size);/*获取要准备的point count */

    points = malloc(sizeof(struct sensor_dat_point_t) * count);
    if (points == NULL) {
        printf("[%s, %d] malloc failed\r\n", __func__, __LINE__);
        return -1;
    }

    if (!_sensor_hal_get_sensor_data(data, size, &sensor_type, &axis_type, points, count, &point_filled, false)) {
        switch (sensor_type) {
            case AsrBgPpgRri:
                send_event_to_sensorhub(EVENT_SENSORHUB_RRI_INTO_SLEEP_ALGO, (uint32_t)(uintptr_t)points);
                break;
            default:
                break;
        }
    }

    return 0;
}
#endif

static void request_release_sleep_rri_sensor(int on)
{
#ifdef USE_RRI_ALGO
    if (on) {
        if (!get_working_24h_task() && !get_work_task_queue() && !get_foreground_working()) {
            if (!p_rri_sensor_handle) {
                _sensor_hal_sensors_request(&p_rri_sensor_handle, AsrBgPpgRri, OnChange, 0, falcon_rri_sensorhub_callback, NULL, false, 0, 0);
            }
        }
    }
    else {
        if (p_rri_sensor_handle) {
            _sensor_hal_sensors_release(p_rri_sensor_handle, AsrBgPpgRri);
            p_rri_sensor_handle = NULL;
        }
    }
#else
    (void)on;
#endif
}

void real_release_24h_sensor(sensor_24h_t type_24h)
{
    printf("WTWD-->>> %s type_24h=%d Foreground_Working:%d\n", __func__, type_24h, get_foreground_working());
#ifdef USE_SPO2_ALGO
    reset_oxygen_val_callback_times_and_value();
#endif
#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)
    reset_blood_pressure_val_callback_times_and_value();
#endif
#if defined(USE_BG_ALGO) && (USE_LV_WATCH_BLOOD_GLUCOSE)
    reset_blood_glucose_val_callback_times_and_value();
#endif

    if (((type_24h == Oxygen_24H_Type) && p_oxygen_sensor_handle) || ((type_24h == Heart_Rate_24H_Type) && p_heartrate_sensor_handle) ||
        (type_24h == Pressure_24H_Type) || ((type_24h == Blood_Pressure_24H_Type) && p_bp_sensor_handle) ||
        ((type_24h == Blood_Glucose_24H_Type) && p_bg_sensor_handle) ||
        (type_24h == Rr_24H_Type && p_rr_sensor_handle) || (type_24h == Hrv_24H_Type && p_hrv_sensor_handle)) {
        int req_ret = 0;
        SensorType sensor_type;

        type_24h_to_sensor(&sensor_type, type_24h);

        if (type_24h == Oxygen_24H_Type) {
            if (p_oxygen_sensor_handle) {
                req_ret = _sensor_hal_sensors_release(p_oxygen_sensor_handle, AsrBgPpgSpo2);
                if (req_ret) {
                    printf(" %s sensor_hal_sensors_release AsrBgPpgSpo2 failed\n", __func__);
                }
                p_oxygen_sensor_handle = NULL;
            }
        }
        else if (type_24h == Heart_Rate_24H_Type) {
            if (p_heartrate_sensor_handle) {
                req_ret = _sensor_hal_sensors_release(p_heartrate_sensor_handle, AsrBgHR);
                if (req_ret) {
                    printf(" %s sensor_hal_sensors_release AsrBgHR failed\n", __func__);
                }

                if (get_hr_sensor_model(HR_SENSOR_PAH8151HU) || get_hr_sensor_model(HR_SENSOR_PAH8112)) {
                    static uint8_t hr_is_invalid_cnt = 0;
                    if (get_bg_hr_is_valid()) {
                        hr_is_invalid_cnt = 0;
                    }
                    else {
                        hr_is_invalid_cnt++;
                        if (hr_is_invalid_cnt >= 2) {
                            hr_is_invalid_cnt = 0;
                            SensorType type = AsrBgHR;
                            struct sensor_dat_point_t heartrate_result;
                            heartrate_result.timestamp = (uint64_t)pmic_rtc_get_utc_sec();
                            heartrate_result.axis = TripleAxisSensorEvent;
                            heartrate_result.x = (float)get_last_valid_heartrate_result();
                            char buf[sizeof(heartrate_result) + sizeof(type)];
                            memcpy(buf, &type, sizeof(type));
                            memcpy(buf + sizeof(type), &heartrate_result, sizeof(heartrate_result));
                            falcon_heartrate_sensorhub_24h_callback((void *)buf, 1, NULL);
                        }
                    }
                }
                p_heartrate_sensor_handle = NULL;
            }
        }
        else if (type_24h == Pressure_24H_Type) {
            if (g_pressure_open) {
                g_pressure_open = false;

                if (get_sensor_support_mode(TAG_OFFBODY) & HR_SENSOR_SUPPORT_PRESSURE_MEASURE) {
                    req_ret = _sensor_hal_sensors_release(p_pressure_sensor_handle, AsrBgPpgPressure);
                    if (req_ret) {
                        printf(" %s sensor_hal_sensors_release AsrBgPpgPressure failed\n", __func__);
                    }
                    p_pressure_sensor_handle = NULL;
                }
                else {
#if (defined SENSOR_HUB_APP && defined USE_HRV_SERVICE_ALGO)
                    stop_stress_serivce();
#endif
                }
            }
        }
#if USE_LV_WATCH_BLOOD_PRESSURE
        else if (type_24h == Blood_Pressure_24H_Type) {
            if (p_bp_sensor_handle) {
                req_ret = _sensor_hal_sensors_release(p_bp_sensor_handle, AsrBgPpgBp);
                if (req_ret) {
                    printf(" %s sensor_hal_sensors_release AsrBgPpgBp failed\n", __func__);
                }
                p_bp_sensor_handle = NULL;
            }
        }
#endif
#if USE_LV_WATCH_BLOOD_GLUCOSE
        else if (type_24h == Blood_Glucose_24H_Type) {
            if (p_bg_sensor_handle) {
                req_ret = _sensor_hal_sensors_release(p_bg_sensor_handle, AsrBgPpgBg);
                if (req_ret) {
                    printf(" %s sensor_hal_sensors_release AsrBgPpgBg failed\n", __func__);
                }
                p_bg_sensor_handle = NULL;
            }
        }
#endif
        else if (type_24h == Rr_24H_Type) {
            if (p_rr_sensor_handle) {
                req_ret = _sensor_hal_sensors_release(p_rr_sensor_handle, AsrBgPpgRr);
                if (req_ret) {
                    printf(" %s sensor_hal_sensors_release AsrBgPpgRr failed\n", __func__);
                }
                p_rr_sensor_handle = NULL;
            }
        }
        else if (type_24h == Hrv_24H_Type) {
            if (p_hrv_sensor_handle) {
                req_ret = _sensor_hal_sensors_release(p_hrv_sensor_handle, AsrBgPpgHrv);
                if (req_ret) {
                    printf(" %s sensor_hal_sensors_release AsrBgPpgHrv failed\n", __func__);
                }
                p_hrv_sensor_handle = NULL;
            }
        }

        Working_24H_Task = 0;

        if (get_foreground_working() == 0) {
            Work_Task_Queue &= ~type_24h;
            if (Work_Task_Queue) {
                do_next_task_in_queue();
            }
        }

        set_24h_ever_save_data_flag(false);
#if FALCON_SENSOR_DATA_SYNC_TO_SERVER != 0
#if FALCON_SYNC_TO_SERVER_ONLY_1_HOUR == 0
        data_manager_type_t type = DATA_MANAGER_TYPE_MAX;
        uint32_t to_time = pmic_rtc_get_utc_sec();

        switch (sensor_type) {
            case AsrBgPpgSpo2:
                type = DATA_MANAGER_TYPE_SPO2;
                break;
#if USE_LV_WATCH_BLOOD_PRESSURE
            case AsrBgPpgBp:
                type = DATA_MANAGER_TYPE_BP;
                break;
#endif
#if USE_LV_WATCH_BLOOD_GLUCOSE
            case AsrBgPpgBg:
                type = DATA_MANAGER_TYPE_BG;
                break;
#endif
            case AsrBgHR:
                type = DATA_MANAGER_TYPE_HEART_RATE;
                break;
            case AsrBgPpgPressure:
                type = DATA_MANAGER_TYPE_PRESSURE;
                break;

            default:
                break;
        }

        falcon_sync_common_sensor_data_to_server(s_24h_sensor_request_timestamps, to_time, type);

        s_24h_sensor_request_timestamps = 0;
#endif
#endif
    }
}

static void release_sensorhub_24h_cb(void *param)
{
    sensorhub_msg_t ev = { 0 };
    int status;

    ev.type = FALCON_SENSORHUB_24H_RELEASE;
    ev.content.value = (uint32_t)(*(uint8_t *)param);

    if (lasting_task_pid > 0) {
        status = sasos_msg_send((sasos_msg_t *)&ev, lasting_task_pid);
        if (status != 1) {
            printf("lasting task send event failed! status = %d, param = %d", status, *(uint8_t *)param);
        }
    }
}

void set_ppg_measure_highest(uint8_t highest)
{
    ppg_measure_highest = highest;
    if (!highest) {
        return;
    }

    if (get_working_24h_task()) {
        real_release_24h_sensor(get_working_24h_task());
    }

    if (get_sleep_need_rri()) {
        request_release_sleep_rri_sensor(0);
    }
}

static uint8_t get_ppg_measure_highest(void)
{
    return ppg_measure_highest;
}

//////////////////////oxygen 24h start //////////////////////
#ifdef USE_SPO2_ALGO
static uint8_t g_oxygen_sensor_callback_times;
static void *release_oxygen_sensorhub_24h_task_timer;

static uint32_t get_oxygen_24h_timeout(void)
{
    if (get_hr_sensor_model(HR_SENSOR_VC9213)) {
        return oxygen_24h_timeout < VCARE_OXYGEN_MIN_MEASURE_TIMEOUT ? VCARE_OXYGEN_MIN_MEASURE_TIMEOUT : oxygen_24h_timeout;
    }
    return oxygen_24h_timeout;
}

void release_oxygen_sensorhub_24h_cb(void *param)
{
    release_sensorhub_24h_cb(param);
}

int16_t get_oxygen_24h_valid_data(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count)
{
    int16_t spo2 = -1;
    enum sensor_axis_type_t axis_type = SensorAxisInvalid;
    uint8_t cnt, index;
    //int32_t spo2_val, trust_level, over_mems_flag;
    int32_t over_mems_flag;

    if ((PpgSpo2 != sensor_type && AsrBgPpgSpo2 != sensor_type) || s_oxygen_24_point.is_finish || NULL == points) {
        return -1;
    }

    index = 0;
    /*cnt = s_oxygen_24_point.cnt; */
    while (s_oxygen_24_point.cnt < 30 && index < count) {
        axis_type = points[index].axis;

        if (TripleAxisSensorEvent != axis_type) {
            index++;
            continue;
        }

        /* unused */
        //spo2_val = (int32_t)points[index].x;
        //trust_level = (int32_t)points[index].y;
        over_mems_flag = (int32_t)points[index].z;

        if (OXYGEN_OVER_MEMS_FLAG_STILL == over_mems_flag || OXYGEN_OVER_MEMS_FLAG_SLIGHTLY == over_mems_flag || OXYGEN_OVER_MEMS_FLAG_BIG_MOVE == over_mems_flag) {
            cnt = s_oxygen_24_point.cnt;
            s_oxygen_24_point.point[cnt].x = points[index].x;
            s_oxygen_24_point.point[cnt].y = points[index].y;
            s_oxygen_24_point.point[cnt].z = points[index].z;
            s_oxygen_24_point.cnt++;
            index++;
        }
        else {
            index++;
        }
    }

    if (s_oxygen_24_point.cnt != 0) {
        spo2 = s_oxygen_24_point.point[0].x;
        s_oxygen_24_point.is_finish = 1;
#if 0
//filter spo2 data for old sensor.
        if (s_oxygen_24_point.point[0].x >= 95) {
            spo2 = s_oxygen_24_point.point[0].x;
            s_oxygen_24_point.is_finish = 1;
        }
        else if ((94 <= s_oxygen_24_point.point[0].x /* && s_oxygen_24_point.point[0].x <= 95*/) && s_oxygen_24_point.cnt >= 10) {
            spo2 = 0;
            s_oxygen_24_point.is_finish = 1;

            for (index = 0; index < 10; index++) {
                spo2 += s_oxygen_24_point.point[index].x;
            }

            spo2 = spo2 / 10;
        }
        else if (90 < s_oxygen_24_point.point[0].x && s_oxygen_24_point.point[0].x < 94) {
            s_oxygen_24_point.is_finish = 1;
            spo2 = s_oxygen_24_point.point[0].x;
        }
        else if (s_oxygen_24_point.point[0].x <= 90 && s_oxygen_24_point.cnt >= 30) {
            spo2 = 0;
            s_oxygen_24_point.is_finish = 1;

            for (index = 0; index < 30; index++) {
                if (s_oxygen_24_point.point[index].y == 1) {
                    spo2 = (s_oxygen_24_point.point[index].x > spo2) ? s_oxygen_24_point.point[index].x : spo2;
                }
            }
        }
#endif
    }

    return spo2;
}

int falcon_oxygen_sensorhub_24h_callback(void *data, size_t size, void *cookie)
{
    (void)cookie;
    int16_t spo2 = -1;
    SensorType sensor_type;
    enum sensor_axis_type_t axis_type;
    struct sensor_dat_point_t *points = NULL;
    size_t point_filled = 0;

    if (g_sensorhub_24h_callback_ing) {
        printf("FALCON-->>> %s return for g_sensorhub_24h_callback_ing\n", __func__);
        return 0;
    }

    g_sensorhub_24h_callback_ing = true;
#if 0//1/*20220315 zehan.wang add for FAL-682 */
    if (!falcon_data_save_permit()) {
        g_sensorhub_24h_callback_ing = false;
        return 0;
    }
#endif

    if (p_oxygen_sensor_handle == NULL) {
        printf("FALCON-->>> %s return for p_oxygen_sensor_handle null\n", __func__);
        g_sensorhub_24h_callback_ing = false;
        return -1;
    }

    g_oxygen_sensor_callback_times++;
    if (g_oxygen_sensor_callback_times >= get_oxygen_24h_timeout() / 1000) {
        printf("FALCON-->>> %s return for g_oxygen_sensor_callback_times is %d.\n", __func__, g_oxygen_sensor_callback_times);
        release_oxygen_sensorhub_24h_cb((void *)&Oxygen_24H_Type);

        g_oxygen_sensor_callback_times = 0;
        g_sensorhub_24h_callback_ing = false;

        return 0;
    }

    if (get_hr_sensor_model(HR_SENSOR_VC9213)) {
        if (sensor_get_ms() - vcare_24h_sensor_request_timestamps <= VCARE_OXYGEN_MIN_OUTPUT_TIMEOUT) {
            g_sensorhub_24h_callback_ing = false;
            printf("FALCON-->>> %s return for measure time no enough\n", __func__);
            return 0;
        }
    }

    uint8_t count = get_need_count(data, size);/*获取要准备的point count */

    points = malloc(sizeof(struct sensor_dat_point_t) * count);
    if (points == NULL) {
        printf("[%s, %d] malloc failed\r\n", __func__, __LINE__);
        return -1;
    }
    /*printf("%s size:%d count:%d\n", __func__, size, count); */

    if (!_sensor_hal_get_sensor_data(data, size, &sensor_type, &axis_type, points, count, &point_filled, false)) {
        switch (sensor_type) {
#if USE_WT_24H_SENSORHUB_TASK != 0
            case AsrBgPpgSpo2:
                /*svc_print_sensor_data(sensor_type, points, point_filled); */
                spo2 = get_oxygen_24h_valid_data(sensor_type, points, point_filled);
                if (s_oxygen_24_point.is_finish && (-1 != spo2)) {
                    points[0].x = spo2;
                    points[0].y = 1;
                    points[0].z = 0;
                    point_filled = 1;
                    falcon_save_24h_oxygen_data(sensor_type, points, point_filled);
                }

                break;
#endif
            default:
                break;
        }
    }

    free(points);
    g_sensorhub_24h_callback_ing = false;

    return 0;
}

void oxygen_sensorhub_24h_period_request(sensor_24h_t type_24h)
{
    int req_ret = 0;
    sensor_rtc_time c_tm;

    memset(&c_tm, 0x0, sizeof(sensor_rtc_time));
    sensor_get_rtc_time(&c_tm);

    set_24h_ever_save_data_flag(false);
    reset_oxygen_val_callback_times_and_value();

    g_oxygen_sensor_callback_times = 0;
    printf("FALCON-->>> %s , sensor_type=%d, type_24h=%d, %d:%d:%d handle:%p\n", __func__, AsrBgPpgSpo2, type_24h, c_tm.tm_hour, c_tm.tm_min, c_tm.tm_sec, p_oxygen_sensor_handle);

    if (p_oxygen_sensor_handle == NULL) {
        s_oxygen_24_point.cnt = 0;
        s_oxygen_24_point.is_finish = 0;
        req_ret = _sensor_hal_sensors_request(&p_oxygen_sensor_handle, AsrBgPpgSpo2, OnChange, 0, falcon_oxygen_sensorhub_24h_callback, NULL, false, 0x1000 | type_24h, 0);
        if (get_hr_sensor_model(HR_SENSOR_VC9213)) {
            vcare_24h_sensor_request_timestamps = sensor_get_ms();
        }
    }
    else {
        req_ret = _sensor_hal_sensors_release(p_oxygen_sensor_handle, AsrBgPpgSpo2);
        if (req_ret) {
            printf(" %s sensor_hal_sensors_release AsrBgPpgSpo2 failed\n", __func__);
        }
        p_oxygen_sensor_handle = NULL;

        Working_24H_Task = 0;

        if (Work_Task_Queue & type_24h) {
            Work_Task_Queue &= ~type_24h;
        }

        return;
    }
    /*如果请求失败，必须要还原变量，不然Working_24H_Task一直不为0，从而导致不再测试 */
    if (p_oxygen_sensor_handle == NULL) {
        printf("FALCON-->>> %s , sensor_type=%d, type_24h=%d, %d:%d:%d, request fail, ret:%d!\n", __func__, AsrBgPpgSpo2, type_24h, c_tm.tm_hour, c_tm.tm_min, c_tm.tm_sec, req_ret);

        Working_24H_Task = 0;

        if (Work_Task_Queue & type_24h) {
            Work_Task_Queue &= ~type_24h;
        }

        return;
    }

    static sensor_24h_t p_24h_type = 0;

    p_24h_type = type_24h;

    if (release_oxygen_sensorhub_24h_task_timer == NULL) {
        sensor_create_timer(&release_oxygen_sensorhub_24h_task_timer);
    }
    else {
        sensor_stop_timer(release_oxygen_sensorhub_24h_task_timer);
    }

    if (release_oxygen_sensorhub_24h_task_timer != NULL) {
        sensor_start_timer(release_oxygen_sensorhub_24h_task_timer, (void *)release_oxygen_sensorhub_24h_cb, (void *)&p_24h_type, get_oxygen_24h_timeout(), 0);
    }
#if FALCON_SENSOR_DATA_SYNC_TO_SERVER != 0
    s_24h_sensor_request_timestamps = pmic_rtc_get_utc_sec();
#endif
}
#endif
//////////////////////oxygen 24h end //////////////////////

//////////////////////blood pressure 24h start ////////////
#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)
static uint8_t g_bp_sensor_callback_times;
static void *release_blood_pressure_sensorhub_24h_task_timer;

static uint32_t get_blood_pressure_24h_timeout(void)
{
    return blood_pressure_24h_timeout;
}

void release_blood_pressure_sensorhub_24h_cb(void *param)
{
    release_sensorhub_24h_cb(param);
}

int get_blood_pressure_24h_valid_data(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count, uint16_t *sbp, uint16_t *dbp)
{
    //the valid rules for bloodpressure needs to be realize later
    (void)sensor_type;
    (void)count;
    *dbp = points[0].x;
    *sbp = points[0].y;
    return 0;
}

int falcon_blood_pressure_sensorhub_24h_callback(void *data, size_t size, void *cookie)
{
    (void)cookie;
    int16_t ret = -1;
    uint16_t sbp, dbp;
    SensorType sensor_type;
    enum sensor_axis_type_t axis_type;
    struct sensor_dat_point_t *points = NULL;
    size_t point_filled = 0;

    if (g_sensorhub_24h_callback_ing) {
        printf("FALCON-->>> %s return for g_sensorhub_24h_callback_ing\n", __func__);
        return 0;
    }

    g_sensorhub_24h_callback_ing = true;
#if 0/*20220315 zehan.wang add for FAL-682 */
    if (!falcon_data_save_permit()) {
        g_sensorhub_24h_callback_ing = false;
        return 0;
    }
#endif

    if (p_bp_sensor_handle == NULL) {
        printf("FALCON-->>> %s return for p_bp_sensor_handle null\n", __func__);
        g_sensorhub_24h_callback_ing = false;
        return -1;
    }

    g_bp_sensor_callback_times++;
    if (g_bp_sensor_callback_times >= get_blood_pressure_24h_timeout() / 1000) {
        printf("FALCON-->>> %s return for g_bp_sensor_callback_times is %d.\n", __func__, g_bp_sensor_callback_times);
        release_blood_pressure_sensorhub_24h_cb((void *)&Blood_Pressure_24H_Type);

        g_bp_sensor_callback_times = 0;
        g_sensorhub_24h_callback_ing = false;

        return 0;
    }

    uint8_t count = get_need_count(data, size);/*获取要准备的point count */

    points = malloc(sizeof(struct sensor_dat_point_t) * count);
    if (points == NULL) {
        printf("[%s, %d] malloc failed\r\n", __func__, __LINE__);
        return -1;
    }

    /*printf("%s size:%d count:%d\n", __func__, size, count); */

    if (!_sensor_hal_get_sensor_data(data, size, &sensor_type, &axis_type, points, count, &point_filled, false)) {
        /*printf("FALCON-->>> %s sensor_type:%d\n", __func__, sensor_type); */
        /*svc_print_sensor_data(sensor_type, &points, point_filled); */
        switch (sensor_type) {
#if USE_WT_24H_SENSORHUB_TASK != 0
            case AsrBgPpgBp:
                /*svc_print_sensor_data(sensor_type, points, point_filled); */
                ret = get_blood_pressure_24h_valid_data(sensor_type, points, point_filled, &sbp, &dbp);
                if (/*s_blood_pressure_24_point.is_finish &&*/ (-1 != ret)) {
                    points[0].x = dbp;
                    points[0].y = sbp;
                    points[0].z = 0;
                    point_filled = 1;
                    falcon_save_24h_blood_pressure_data(sensor_type, points, point_filled);
                }

                break;
#endif
            default:
                break;
        }
    }

    free(points);
    g_sensorhub_24h_callback_ing = false;

    return 0;
}

void blood_pressure_sensorhub_24h_period_request(sensor_24h_t type_24h)
{
    int req_ret = 0;
    sensor_rtc_time c_tm;

    memset(&c_tm, 0x0, sizeof(sensor_rtc_time));
    sensor_get_rtc_time(&c_tm);

    set_24h_ever_save_data_flag(false);
    reset_blood_pressure_val_callback_times_and_value();

    g_bp_sensor_callback_times = 0;
    printf("FALCON-->>> %s , sensor_type=%d, type_24h=%d, %d:%d:%d handle:%p\n", __func__, AsrBgPpgBp, type_24h, c_tm.tm_hour, c_tm.tm_min, c_tm.tm_sec, p_bp_sensor_handle);

    if (p_bp_sensor_handle == NULL) {
        //s_blood_pressure_24_point.cnt = 0;
        //s_blood_pressure_24_point.is_finish = 0;
        req_ret = _sensor_hal_sensors_request(&p_bp_sensor_handle, AsrBgPpgBp, 200, 0, falcon_blood_pressure_sensorhub_24h_callback, NULL, false, 0x1000 | type_24h, 0);
    }
    else {
        req_ret = _sensor_hal_sensors_release(p_bp_sensor_handle, AsrBgPpgBp);
        if (req_ret) {
            printf(" %s sensor_hal_sensors_release AsrBgPpgBp failed\n", __func__);
        }
        p_bp_sensor_handle = NULL;

        Working_24H_Task = 0;

        if (Work_Task_Queue & type_24h) {
            Work_Task_Queue &= ~type_24h;
        }

        return;
    }
    /*如果请求失败，必须要还原变量，不然Working_24H_Task一直不为0，从而导致不再测试 */
    if (p_bp_sensor_handle == NULL) {
        printf("FALCON-->>> %s , sensor_type=%d, type_24h=%d, %d:%d:%d, request fail, ret:%d!\n", __func__, AsrBgPpgBp, type_24h, c_tm.tm_hour, c_tm.tm_min, c_tm.tm_sec, req_ret);

        Working_24H_Task = 0;

        if (Work_Task_Queue & type_24h) {
            Work_Task_Queue &= ~type_24h;
        }

        return;
    }

    static sensor_24h_t p_24h_type = 0;

    p_24h_type = type_24h;

    if (release_blood_pressure_sensorhub_24h_task_timer == NULL) {
        sensor_create_timer(&release_blood_pressure_sensorhub_24h_task_timer);
    }
    else {
        sensor_stop_timer(release_blood_pressure_sensorhub_24h_task_timer);
    }

    sensor_start_timer(release_blood_pressure_sensorhub_24h_task_timer, (void *)release_blood_pressure_sensorhub_24h_cb, (void *)&p_24h_type, get_blood_pressure_24h_timeout(), 0);
#if FALCON_SENSOR_DATA_SYNC_TO_SERVER != 0
    s_24h_sensor_request_timestamps = pmic_rtc_get_utc_sec();
#endif
}
#endif

#if defined(USE_BG_ALGO) && (USE_LV_WATCH_BLOOD_GLUCOSE)
static uint8_t g_bg_sensor_callback_times;
static void *release_blood_glucose_sensorhub_24h_task_timer;

static uint32_t get_blood_glucose_24h_timeout(void)
{
    return blood_glucose_24h_timeout;
}

void release_blood_glucose_sensorhub_24h_cb(void *param)
{
    release_sensorhub_24h_cb(param);
}

int get_blood_glucose_24h_valid_data(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count, float *bg)
{
    //the valid rules for blood glucose needs to be realize later
    (void)sensor_type;
    (void)count;
    *bg = points[0].x;
    return 0;
}

int falcon_blood_glucose_sensorhub_24h_callback(void *data, size_t size, void *cookie)
{
    (void)cookie;
    int16_t ret = -1;
    float bg;
    SensorType sensor_type;
    enum sensor_axis_type_t axis_type;
    struct sensor_dat_point_t *points = NULL;
    size_t point_filled = 0;

    if (g_sensorhub_24h_callback_ing) {
        printf("FALCON-->>> %s return for g_sensorhub_24h_callback_ing\n", __func__);
        return 0;
    }

    g_sensorhub_24h_callback_ing = true;
#if 0/*20220315 zehan.wang add for FAL-682 */
    if (!falcon_data_save_permit()) {
        g_sensorhub_24h_callback_ing = false;
        return 0;
    }
#endif

    if (p_bg_sensor_handle == NULL) {
        printf("FALCON-->>> %s return for p_bp_sensor_handle null\n", __func__);
        g_sensorhub_24h_callback_ing = false;
        return -1;
    }

    g_bg_sensor_callback_times++;
    if (g_bg_sensor_callback_times >= get_blood_glucose_24h_timeout() / 1000) {
        printf("FALCON-->>> %s return for g_bg_sensor_callback_times is %d.\n", __func__, g_bg_sensor_callback_times);
        release_blood_glucose_sensorhub_24h_cb((void *)&Blood_Glucose_24H_Type);

        g_bg_sensor_callback_times = 0;
        g_sensorhub_24h_callback_ing = false;

        return 0;
    }

    uint8_t count = get_need_count(data, size);/*获取要准备的point count */

    points = malloc(sizeof(struct sensor_dat_point_t) * count);
    if (points == NULL) {
        printf("[%s, %d] malloc failed\r\n", __func__, __LINE__);
        return -1;
    }

    /*printf("%s size:%d count:%d\n", __func__, size, count); */

    if (!_sensor_hal_get_sensor_data(data, size, &sensor_type, &axis_type, points, count, &point_filled, false)) {
        /*printf("FALCON-->>> %s sensor_type:%d\n", __func__, sensor_type); */
        /*svc_print_sensor_data(sensor_type, &points, point_filled); */
        switch (sensor_type) {
#if USE_WT_24H_SENSORHUB_TASK != 0
            case AsrBgPpgBg:
                /*svc_print_sensor_data(sensor_type, points, point_filled); */
                ret = get_blood_glucose_24h_valid_data(sensor_type, points, point_filled, &bg);
                if (/*s_blood_glucose_24_point.is_finish &&*/ (-1 != ret)) {
                    points[0].x = bg;
                    points[0].y = 0;
                    points[0].z = 0;
                    point_filled = 1;
                    falcon_save_24h_blood_glucose_data(sensor_type, points, point_filled);
                }

                break;
#endif
            default:
                break;
        }
    }

    free(points);
    g_sensorhub_24h_callback_ing = false;

    return 0;
}

void blood_glucose_sensorhub_24h_period_request(sensor_24h_t type_24h)
{
    int req_ret = 0;
    sensor_rtc_time c_tm;

    memset(&c_tm, 0x0, sizeof(sensor_rtc_time));
    sensor_get_rtc_time(&c_tm);

    set_24h_ever_save_data_flag(false);
    reset_blood_glucose_val_callback_times_and_value();

    g_bg_sensor_callback_times = 0;
    printf("FALCON-->>> %s , sensor_type=%d, type_24h=%d, %d:%d:%d handle:%p\n", __func__, AsrBgPpgBg, type_24h, c_tm.tm_hour, c_tm.tm_min, c_tm.tm_sec, p_bg_sensor_handle);

    if (p_bg_sensor_handle == NULL) {
        //s_blood_glucose_24_point.cnt = 0;
        //s_blood_glucose_24_point.is_finish = 0;
        req_ret = _sensor_hal_sensors_request(&p_bg_sensor_handle, AsrBgPpgBg, 200, 0, falcon_blood_glucose_sensorhub_24h_callback, NULL, false, 0x10000 | type_24h, 0);
    }
    else {
        req_ret = _sensor_hal_sensors_release(p_bg_sensor_handle, AsrBgPpgBg);
        if (req_ret) {
            printf(" %s sensor_hal_sensors_release AsrBgPpgBg failed\n", __func__);
        }
        p_bg_sensor_handle = NULL;

        Working_24H_Task = 0;

        if (Work_Task_Queue & type_24h) {
            Work_Task_Queue &= ~type_24h;
        }

        return;
    }
    /*如果请求失败，必须要还原变量，不然Working_24H_Task一直不为0，从而导致不再测试 */
    if (p_bg_sensor_handle == NULL) {
        printf("FALCON-->>> %s , sensor_type=%d, type_24h=%d, %d:%d:%d, request fail, ret:%d!\n", __func__, AsrBgPpgBg, type_24h, c_tm.tm_hour, c_tm.tm_min, c_tm.tm_sec, req_ret);

        Working_24H_Task = 0;

        if (Work_Task_Queue & type_24h) {
            Work_Task_Queue &= ~type_24h;
        }

        return;
    }

    static sensor_24h_t p_24h_type = 0;

    p_24h_type = type_24h;

    if (release_blood_glucose_sensorhub_24h_task_timer == NULL) {
        sensor_create_timer(&release_blood_glucose_sensorhub_24h_task_timer);
    }
    else {
        sensor_stop_timer(release_blood_glucose_sensorhub_24h_task_timer);
    }

    sensor_start_timer(release_blood_glucose_sensorhub_24h_task_timer, (void *)release_blood_glucose_sensorhub_24h_cb, (void *)&p_24h_type, get_blood_glucose_24h_timeout(), 0);
#if FALCON_SENSOR_DATA_SYNC_TO_SERVER != 0
    s_24h_sensor_request_timestamps = pmic_rtc_get_utc_sec();
#endif
}
#endif
//////////////////////blood glucose 24h end /////////////

//////////////////////heart 24h start //////////////////
#ifdef USE_HR_ALGO
static void *release_heartrate_sensorhub_24h_task_timer;

static uint32_t get_heart_rate_24h_timeout(void)
{
    return heart_rate_24h_timeout;
}

void release_heartrate_sensorhub_24h_cb(void *param)
{
    release_sensorhub_24h_cb(param);
}

int falcon_heartrate_sensorhub_24h_callback(void *data, size_t size, void *cookie)
{
    (void)cookie;
    SensorType sensor_type;
    enum sensor_axis_type_t axis_type;
    struct sensor_dat_point_t *points = NULL;
    size_t point_filled = 0;

    if (g_sensorhub_24h_callback_ing) {
        printf("FALCON-->>> %s return for g_sensorhub_24h_callback_ing\n", __func__);
        return 0;
    }

    g_sensorhub_24h_callback_ing = true;
#if 0//1/*20220315 zehan.wang add for FAL-682 */
    if (!falcon_data_save_permit()) {
        g_sensorhub_24h_callback_ing = false;
        return 0;
    }
#endif

    if (p_heartrate_sensor_handle == NULL) {
        printf("FALCON-->>> %s return for p_heartrate_sensor_handle null\n", __func__);
        g_sensorhub_24h_callback_ing = false;
        return -1;
    }

    if (get_hr_sensor_model(HR_SENSOR_VC9213)) {
        if (sensor_get_ms() - vcare_24h_sensor_request_timestamps <= VCARE_HEART_RATE_MIN_OUTPUT_TIMEOUT) {
            g_sensorhub_24h_callback_ing = false;
            printf("FALCON-->>> %s return for measure time no enough\n", __func__);
            return 0;
        }
    }

    uint8_t count = get_need_count(data, size);/*获取要准备的point count */

    points = malloc(sizeof(struct sensor_dat_point_t) * count);
    if (points == NULL) {
        printf("[%s, %d] malloc failed\r\n", __func__, __LINE__);
        return -1;
    }

    /*printf("%s size:%d count:%d\n", __func__, size, count); */
    if (!_sensor_hal_get_sensor_data(data, size, &sensor_type, &axis_type, points, count, &point_filled, false)) {
        /*printf("FALCON-->>> %s sensor_type:%d\n", __func__, sensor_type); */
        /*svc_print_sensor_data(sensor_type, &points, point_filled); */
        switch (sensor_type) {
#if USE_WT_24H_SENSORHUB_TASK != 0
            case AsrBgHR:
                falcon_save_24h_heart_rate_data(sensor_type, points, point_filled);
                break;
#endif
            default:
                break;
        }
    }

    free(points);
    g_sensorhub_24h_callback_ing = false;

    return 0;
}

void heartrate_sensorhub_24h_period_request(sensor_24h_t type_24h)
{
    int req_ret = 0;
    sensor_rtc_time c_tm;

    memset(&c_tm, 0x0, sizeof(sensor_rtc_time));
    sensor_get_rtc_time(&c_tm);

    set_24h_ever_save_data_flag(false);
    printf("FALCON-->>> %s , sensor_type=%d, type_24h=%d, %d:%d:%d handle:%p\n", __func__, AsrBgHR, type_24h, c_tm.tm_hour, c_tm.tm_min, c_tm.tm_sec, p_heartrate_sensor_handle);
    if (p_heartrate_sensor_handle == NULL) {
        req_ret = _sensor_hal_sensors_request(&p_heartrate_sensor_handle, AsrBgHR, OnChange, 0, falcon_heartrate_sensorhub_24h_callback, NULL, false, 0x1000 | type_24h, 0);
        if (get_hr_sensor_model(HR_SENSOR_VC9213)) {
            vcare_24h_sensor_request_timestamps = sensor_get_ms();
        }
    }
    else {
        req_ret = _sensor_hal_sensors_release(p_heartrate_sensor_handle, AsrBgHR);
        if (req_ret) {
            printf(" %s sensor_hal_sensors_release AsrBgHR failed\n", __func__);
        }
        p_heartrate_sensor_handle = NULL;

        Working_24H_Task = 0;

        if (Work_Task_Queue & type_24h) {
            Work_Task_Queue &= ~type_24h;
        }

        return;
    }
    /*如果请求失败，必须要还原变量，不然Working_24H_Task一直不为0，从而导致不再测试 */
    if (p_heartrate_sensor_handle == NULL) {
        printf("FALCON-->>> %s , sensor_type=%d, type_24h=%d, %d:%d:%d, request fail, ret:%d!\n", __func__, AsrBgHR, type_24h, c_tm.tm_hour, c_tm.tm_min, c_tm.tm_sec, req_ret);

        Working_24H_Task = 0;
        if (Work_Task_Queue & type_24h) {

            Work_Task_Queue &= ~type_24h;
        }

        return;
    }

    static sensor_24h_t p_24h_type = 0;

    p_24h_type = type_24h;

    if (release_heartrate_sensorhub_24h_task_timer == NULL) {
        sensor_create_timer(&release_heartrate_sensorhub_24h_task_timer);
    }
    else {
        sensor_stop_timer(release_heartrate_sensorhub_24h_task_timer);
    }

    sensor_start_timer(release_heartrate_sensorhub_24h_task_timer, (void *)release_heartrate_sensorhub_24h_cb, (void *)&p_24h_type, get_heart_rate_24h_timeout(), 0);
#if FALCON_SENSOR_DATA_SYNC_TO_SERVER != 0
    s_24h_sensor_request_timestamps = pmic_rtc_get_utc_sec();
#endif
}
#endif
//////////////////////heart 24h start //////////////////

//////////////////////pressure 24h start //////////////
#if defined(USE_SDNN_ALGO) || (defined(USE_HRV_SERVICE_ALGO) && defined(USE_RRI_ALGO))
static void *release_pressure_sensorhub_24h_task_timer;

static uint32_t get_pressure_24h_timeout(void)
{
    return pressure_24h_timeout;
}

void release_pressure_sensorhub_24h_cb(void *param)
{
    release_sensorhub_24h_cb(param);
}

static int falcon_pressure_sensorhub_24h_callback_by_sensor_algo(void *data, size_t size, void *cookie)
{
    (void)cookie;
    SensorType sensor_type;
    enum sensor_axis_type_t axis_type;
    struct sensor_dat_point_t *points = NULL;
    size_t point_filled = 0;

    if (g_sensorhub_24h_callback_ing) {
        printf("FALCON-->>> %s return for g_sensorhub_24h_callback_ing\n", __func__);
        return 0;
    }

    g_sensorhub_24h_callback_ing = true;
#if 0/*20220315 zehan.wang add for FAL-682 */
    if (!falcon_data_save_permit()) {
        g_sensorhub_24h_callback_ing = false;
        return 0;
    }
#endif

    if (p_pressure_sensor_handle == NULL) {
        printf("FALCON-->>> %s return for p_pressure_sensor_handle null\n", __func__);
        g_sensorhub_24h_callback_ing = false;
        return -1;
    }

    uint8_t count = get_need_count(data, size);/*获取要准备的point count */

    points = malloc(sizeof(struct sensor_dat_point_t) * count);
    if (points == NULL) {
        printf("[%s, %d] malloc failed\r\n", __func__, __LINE__);
        return -1;
    }

    /*printf("%s size:%d count:%d\n", __func__, size, count); */

    if (!_sensor_hal_get_sensor_data(data, size, &sensor_type, &axis_type, points, count, &point_filled, false)) {
        /*printf("FALCON-->>> %s sensor_type:%d\n", __func__, sensor_type); */
        /*svc_print_sensor_data(sensor_type, &points, point_filled); */
        switch (sensor_type) {
#if USE_WT_24H_SENSORHUB_TASK != 0
            case AsrBgPpgPressure:
                for (size_t i = 0; i < point_filled; i++) {
                    int axis_type = points[i].axis;
                    if (axis_type == TripleAxisSensorEvent) {
                        falcon_save_pressure_data((uint8_t)(points[i].x), true);
                    }
                }
                break;
#endif
            default:
                break;
        }
    }

    free(points);
    g_sensorhub_24h_callback_ing = false;

    return 0;
}

void falcon_pressure_sensorhub_24h_callback(unsigned stress)
{
    falcon_save_pressure_data(stress, true);
}

void pressure_sensorhub_24h_period_request(sensor_24h_t type_24h)
{
    int req_ret = 0;
    uint8_t hr_sensor_support_pressure_measure = 0;
    sensor_rtc_time c_tm;

    memset(&c_tm, 0x0, sizeof(sensor_rtc_time));
    sensor_get_rtc_time(&c_tm);
    set_24h_ever_save_data_flag(false);

    printf("FALCON-->>> %s , sensor_type=%d, type_24h=%d, %d:%d:%d g_pressure_open:%d\n", __func__, AsrBgPpgPressure, type_24h, c_tm.tm_hour, c_tm.tm_min, c_tm.tm_sec, g_pressure_open);

    if (get_sensor_support_mode(TAG_OFFBODY) & HR_SENSOR_SUPPORT_PRESSURE_MEASURE) {
        hr_sensor_support_pressure_measure = 1;
    }

    if (g_pressure_open == false) {
        set_pressure_callback_times(0);
        set_pressure_callback_value(0);
        body_info_t info;
        sensor_get_body_info(&info);

        if (hr_sensor_support_pressure_measure == 1) {
            req_ret = _sensor_hal_sensors_request(&p_pressure_sensor_handle, AsrBgPpgPressure, OnChange, 0, falcon_pressure_sensorhub_24h_callback_by_sensor_algo, NULL, false, 0x1000 | type_24h, 0);
            if (IOT_ERR_S_SUCCESS == req_ret) {
                g_pressure_open = true;
            }
            else {
                g_pressure_open = false;
            }
        }
        else {
            g_pressure_open = open_stress_serivce(falcon_pressure_sensorhub_24h_callback, info.sex, info.age);
        }
    }
    else {
        if (hr_sensor_support_pressure_measure == 1) {
            req_ret = _sensor_hal_sensors_release(p_pressure_sensor_handle, AsrBgPpgPressure);
            if (req_ret) {
                printf(" %s sensor_hal_sensors_release AsrBgPpgPressure failed\n", __func__);
            }
            p_pressure_sensor_handle = NULL;
        }
        else {
            stop_stress_serivce();
        }

        g_pressure_open = false;
        Working_24H_Task = 0;

        if (Work_Task_Queue & type_24h) {
            Work_Task_Queue &= ~type_24h;
        }

        return;
    }
    /*如果请求失败，必须要还原变量，不然Working_24H_Task一直不为0，从而导致不再测试 */
    if (g_pressure_open == false) {
        printf("FALCON-->>> %s , support_pressure_measure:%d, sensor_type=%d, type_24h=%d, %d:%d:%d, request fail, ret:%d!\n", __func__, hr_sensor_support_pressure_measure, AsrBgPpgPressure, type_24h, c_tm.tm_hour, c_tm.tm_min, c_tm.tm_sec, req_ret);

        Working_24H_Task = 0;

        if (Work_Task_Queue & type_24h) {
            Work_Task_Queue &= ~type_24h;
        }

        return;
    }

    static sensor_24h_t p_24h_type = 0;

    p_24h_type = type_24h;

    if (release_pressure_sensorhub_24h_task_timer == NULL) {
        sensor_create_timer(&release_pressure_sensorhub_24h_task_timer);
    }
    else {
        sensor_stop_timer(release_pressure_sensorhub_24h_task_timer);
    }

    sensor_start_timer(release_pressure_sensorhub_24h_task_timer, (void *)release_pressure_sensorhub_24h_cb, (void *)&p_24h_type, get_pressure_24h_timeout(), 0);
#if FALCON_SENSOR_DATA_SYNC_TO_SERVER != 0
    s_24h_sensor_request_timestamps = pmic_rtc_get_utc_sec();
#endif
}
#endif

//////////////////////pressure 24h end //////////////

#if defined(USE_RR_ALGO)
static uint8_t g_rr_sensor_callback_times;
static void *release_rr_sensorhub_24h_task_timer;

static uint32_t get_rr_24h_timeout(void)
{
    return rr_24h_timeout;
}

void release_rr_sensorhub_24h_cb(void *param)
{
    release_sensorhub_24h_cb(param);
}

int get_rr_24h_valid_data(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count, float *rr)
{
    (void)sensor_type;
    (void)count;
    *rr = points[0].x;
    return 0;
}

int falcon_rr_sensorhub_24h_callback(void *data, size_t size, void *cookie)
{
    (void)cookie;
    int16_t ret = -1;
    float rr;
    SensorType sensor_type;
    enum sensor_axis_type_t axis_type;
    struct sensor_dat_point_t *points = NULL;
    size_t point_filled = 0;

    if (g_sensorhub_24h_callback_ing) {
        printf("FALCON-->>> %s return for g_sensorhub_24h_callback_ing\n", __func__);
        return 0;
    }

    g_sensorhub_24h_callback_ing = true;

    if (p_rr_sensor_handle == NULL) {
        printf("FALCON-->>> %s return for p_rr_sensor_handle null\n", __func__);
        g_sensorhub_24h_callback_ing = false;
        return -1;
    }

    g_rr_sensor_callback_times++;
    if (g_rr_sensor_callback_times >= get_rr_24h_timeout() / 1000) {
        printf("FALCON-->>> %s return for g_rr_sensor_callback_times is %d.\n", __func__, g_rr_sensor_callback_times);
        release_rr_sensorhub_24h_cb((void *)&Rr_24H_Type);

        g_rr_sensor_callback_times = 0;
        g_sensorhub_24h_callback_ing = false;

        return 0;
    }

    uint8_t count = get_need_count(data, size);/*获取要准备的point count */

    points = malloc(sizeof(struct sensor_dat_point_t) * count);
    if (points == NULL) {
        printf("[%s, %d] malloc failed\r\n", __func__, __LINE__);
        return -1;
    }

    /*printf("%s size:%d count:%d\n", __func__, size, count); */

    if (!_sensor_hal_get_sensor_data(data, size, &sensor_type, &axis_type, points, count, &point_filled, false)) {
        /*printf("FALCON-->>> %s sensor_type:%d\n", __func__, sensor_type); */
        /*svc_print_sensor_data(sensor_type, &points, point_filled); */
        switch (sensor_type) {
#if USE_WT_24H_SENSORHUB_TASK != 0
            case AsrBgPpgRr:
                /*svc_print_sensor_data(sensor_type, points, point_filled); */
                ret = get_rr_24h_valid_data(sensor_type, points, point_filled, &rr);
                if (-1 != ret) {
                    points[0].x = rr;
                    points[0].y = 0;
                    points[0].z = 0;
                    point_filled = 1;
                    falcon_save_24h_rr_data(sensor_type, points, point_filled);
                }

                break;
#endif
            default:
                break;
        }
    }

    free(points);
    g_sensorhub_24h_callback_ing = false;

    return 0;
}

void rr_sensorhub_24h_period_request(sensor_24h_t type_24h)
{
    int req_ret = 0;
    sensor_rtc_time c_tm;

    memset(&c_tm, 0x0, sizeof(sensor_rtc_time));
    sensor_get_rtc_time(&c_tm);

    set_24h_ever_save_data_flag(false);
    reset_rr_val_callback_times_and_value();

    g_rr_sensor_callback_times = 0;
    printf("FALCON-->>> %s , sensor_type=%d, type_24h=%d, %d:%d:%d handle:%p\n", __func__, AsrBgPpgRr, type_24h, c_tm.tm_hour, c_tm.tm_min, c_tm.tm_sec, p_rr_sensor_handle);

    if (p_rr_sensor_handle == NULL) {
        req_ret = _sensor_hal_sensors_request(&p_rr_sensor_handle, AsrBgPpgRr, OnChange, 0, falcon_rr_sensorhub_24h_callback, NULL, false, 0x10000 | type_24h, 0);
    }
    else {
        req_ret = _sensor_hal_sensors_release(p_rr_sensor_handle, AsrBgPpgRr);
        if (req_ret) {
            printf(" %s sensor_hal_sensors_release AsrBgPpgRr failed\n", __func__);
        }
        p_rr_sensor_handle = NULL;

        Working_24H_Task = 0;

        if (Work_Task_Queue & type_24h) {
            Work_Task_Queue &= ~type_24h;
        }

        return;
    }
    /*如果请求失败，必须要还原变量，不然Working_24H_Task一直不为0，从而导致不再测试 */
    if (p_rr_sensor_handle == NULL) {
        printf("FALCON-->>> %s , sensor_type=%d, type_24h=%d, %d:%d:%d, request fail, ret:%d!\n", __func__, AsrBgPpgRr, type_24h, c_tm.tm_hour, c_tm.tm_min, c_tm.tm_sec, req_ret);

        Working_24H_Task = 0;

        if (Work_Task_Queue & type_24h) {
            Work_Task_Queue &= ~type_24h;
        }

        return;
    }

    static sensor_24h_t p_24h_type = 0;

    p_24h_type = type_24h;

    if (release_rr_sensorhub_24h_task_timer == NULL) {
        sensor_create_timer(&release_rr_sensorhub_24h_task_timer);
    }
    else {
        sensor_stop_timer(release_rr_sensorhub_24h_task_timer);
    }

    sensor_start_timer(release_rr_sensorhub_24h_task_timer, (void *)release_rr_sensorhub_24h_cb, (void *)&p_24h_type, get_rr_24h_timeout(), 0);
#if FALCON_SENSOR_DATA_SYNC_TO_SERVER != 0
    s_24h_sensor_request_timestamps = pmic_rtc_get_utc_sec();
#endif
}
#endif
//////////////////////Rr 24h end /////////////

#if defined(USE_HRV_ALGO)
static uint8_t g_hrv_sensor_callback_times;
static void *release_hrv_sensorhub_24h_task_timer;

static uint32_t get_hrv_24h_timeout(void)
{
    return hrv_24h_timeout;
}

void release_hrv_sensorhub_24h_cb(void *param)
{
    release_sensorhub_24h_cb(param);
}

int get_hrv_24h_valid_data(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count, float *hrv)
{
    (void)sensor_type;
    (void)count;
    *hrv = points[0].x;
    return 0;
}

int falcon_hrv_sensorhub_24h_callback(void *data, size_t size, void *cookie)
{
    (void)cookie;
    int16_t ret = -1;
    float hrv;
    SensorType sensor_type;
    enum sensor_axis_type_t axis_type;
    struct sensor_dat_point_t *points = NULL;
    size_t point_filled = 0;

    if (g_sensorhub_24h_callback_ing) {
        printf("FALCON-->>> %s return for g_sensorhub_24h_callback_ing\n", __func__);
        return 0;
    }

    g_sensorhub_24h_callback_ing = true;
#if 0/*20220315 zehan.wang add for FAL-682 */
    if (!falcon_data_save_permit()) {
        g_sensorhub_24h_callback_ing = false;
        return 0;
    }
#endif

    if (p_hrv_sensor_handle == NULL) {
        printf("FALCON-->>> %s return for p_hrv_sensor_handle null\n", __func__);
        g_sensorhub_24h_callback_ing = false;
        return -1;
    }

    g_hrv_sensor_callback_times++;
    if (g_hrv_sensor_callback_times >= get_hrv_24h_timeout() / 1000) {
        printf("FALCON-->>> %s return for g_hrv_sensor_callback_times is %d.\n", __func__, g_hrv_sensor_callback_times);
        release_hrv_sensorhub_24h_cb((void *)&Hrv_24H_Type);

        g_hrv_sensor_callback_times = 0;
        g_sensorhub_24h_callback_ing = false;

        return 0;
    }

    uint8_t count = get_need_count(data, size);/*获取要准备的point count */

    points = malloc(sizeof(struct sensor_dat_point_t) * count);
    if (points == NULL) {
        printf("[%s, %d] malloc failed\r\n", __func__, __LINE__);
        return -1;
    }

    /*printf("%s size:%d count:%d\n", __func__, size, count); */

    if (!_sensor_hal_get_sensor_data(data, size, &sensor_type, &axis_type, points, count, &point_filled, false)) {
        /*printf("FALCON-->>> %s sensor_type:%d\n", __func__, sensor_type); */
        /*svc_print_sensor_data(sensor_type, &points, point_filled); */
        switch (sensor_type) {
#if USE_WT_24H_SENSORHUB_TASK != 0
            case AsrBgPpgHrv:
                /*svc_print_sensor_data(sensor_type, points, point_filled); */
                ret = get_hrv_24h_valid_data(sensor_type, points, point_filled, &hrv);
                if (-1 != ret) {
                    points[0].x = hrv;
                    points[0].y = 0;
                    points[0].z = 0;
                    point_filled = 1;
                    falcon_save_24h_hrv_data(sensor_type, points, point_filled);
                }

                break;
#endif
            default:
                break;
        }
    }

    free(points);
    g_sensorhub_24h_callback_ing = false;

    return 0;
}

void hrv_sensorhub_24h_period_request(sensor_24h_t type_24h)
{
    int req_ret = 0;
    sensor_rtc_time c_tm;

    memset(&c_tm, 0x0, sizeof(sensor_rtc_time));
    sensor_get_rtc_time(&c_tm);

    set_24h_ever_save_data_flag(false);
    reset_hrv_val_callback_times_and_value();

    g_hrv_sensor_callback_times = 0;
    printf("FALCON-->>> %s , sensor_type=%d, type_24h=%d, %d:%d:%d handle:%p\n", __func__, AsrBgPpgHrv, type_24h, c_tm.tm_hour, c_tm.tm_min, c_tm.tm_sec, p_hrv_sensor_handle);

    if (p_hrv_sensor_handle == NULL) {
        req_ret = _sensor_hal_sensors_request(&p_hrv_sensor_handle, AsrBgPpgHrv, OnChange, 0, falcon_hrv_sensorhub_24h_callback, NULL, false, 0x10000 | type_24h, 0);
    }
    else {
        req_ret = _sensor_hal_sensors_release(p_hrv_sensor_handle, AsrBgPpgHrv);
        if (req_ret) {
            printf(" %s sensor_hal_sensors_release AsrBgPpgHrv failed\n", __func__);
        }
        p_hrv_sensor_handle = NULL;

        Working_24H_Task = 0;

        if (Work_Task_Queue & type_24h) {
            Work_Task_Queue &= ~type_24h;
        }

        return;
    }
    /*如果请求失败，必须要还原变量，不然Working_24H_Task一直不为0，从而导致不再测试 */
    if (p_hrv_sensor_handle == NULL) {
        printf("FALCON-->>> %s , sensor_type=%d, type_24h=%d, %d:%d:%d, request fail, ret:%d!\n", __func__, AsrBgPpgBg, type_24h, c_tm.tm_hour, c_tm.tm_min, c_tm.tm_sec, req_ret);

        Working_24H_Task = 0;

        if (Work_Task_Queue & type_24h) {
            Work_Task_Queue &= ~type_24h;
        }

        return;
    }

    static sensor_24h_t p_24h_type = 0;

    p_24h_type = type_24h;

    if (release_hrv_sensorhub_24h_task_timer == NULL) {
        sensor_create_timer(&release_hrv_sensorhub_24h_task_timer);
    }
    else {
        sensor_stop_timer(release_hrv_sensorhub_24h_task_timer);
    }

    sensor_start_timer(release_hrv_sensorhub_24h_task_timer, (void *)release_hrv_sensorhub_24h_cb, (void *)&p_24h_type, get_hrv_24h_timeout(), 0);
#if FALCON_SENSOR_DATA_SYNC_TO_SERVER != 0
    s_24h_sensor_request_timestamps = pmic_rtc_get_utc_sec();
#endif
}
#endif
//////////////////////hrv 24h end /////////////

static void release_24h_sensor_timer(sensor_24h_t type_24h)
{
#ifdef USE_SPO2_ALGO
    if (type_24h == Oxygen_24H_Type) {
        if (release_oxygen_sensorhub_24h_task_timer) {
            sensor_stop_timer(release_oxygen_sensorhub_24h_task_timer);
            sensor_delete_timer(release_oxygen_sensorhub_24h_task_timer);
            release_oxygen_sensorhub_24h_task_timer = NULL;
        }
    }
#endif
#ifdef USE_HR_ALGO
    if (type_24h == Heart_Rate_24H_Type) {
        if (release_heartrate_sensorhub_24h_task_timer) {
            sensor_stop_timer(release_heartrate_sensorhub_24h_task_timer);
            sensor_delete_timer(release_heartrate_sensorhub_24h_task_timer);
            release_heartrate_sensorhub_24h_task_timer = NULL;
        }
    }
#endif
#if defined(USE_SDNN_ALGO) || (defined(USE_HRV_SERVICE_ALGO) && defined(USE_RRI_ALGO))
    if (type_24h == Pressure_24H_Type) {
        if (release_pressure_sensorhub_24h_task_timer) {
            sensor_stop_timer(release_pressure_sensorhub_24h_task_timer);
            sensor_delete_timer(release_pressure_sensorhub_24h_task_timer);
            release_pressure_sensorhub_24h_task_timer = NULL;
        }
    }
#endif
#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)
    if (type_24h == Blood_Pressure_24H_Type) {
        if (release_blood_pressure_sensorhub_24h_task_timer) {
            sensor_stop_timer(release_blood_pressure_sensorhub_24h_task_timer);
            sensor_delete_timer(release_blood_pressure_sensorhub_24h_task_timer);
            release_blood_pressure_sensorhub_24h_task_timer = NULL;
        }
    }
#endif
#if defined(USE_BG_ALGO) && (USE_LV_WATCH_BLOOD_GLUCOSE)
    if (type_24h == Blood_Glucose_24H_Type) {
        if (release_blood_glucose_sensorhub_24h_task_timer) {
            sensor_stop_timer(release_blood_glucose_sensorhub_24h_task_timer);
            sensor_delete_timer(release_blood_glucose_sensorhub_24h_task_timer);
            release_blood_glucose_sensorhub_24h_task_timer = NULL;
        }
    }
#endif
#if defined(USE_RR_ALGO)
    if (type_24h == Rr_24H_Type) {
        if (release_rr_sensorhub_24h_task_timer) {
            sensor_stop_timer(release_rr_sensorhub_24h_task_timer);
            sensor_delete_timer(release_rr_sensorhub_24h_task_timer);
            release_rr_sensorhub_24h_task_timer = NULL;
        }
    }
#endif
#if defined(USE_HRV_ALGO)
    if (type_24h == Hrv_24H_Type) {
        if (release_hrv_sensorhub_24h_task_timer) {
            sensor_stop_timer(release_hrv_sensorhub_24h_task_timer);
            sensor_delete_timer(release_hrv_sensorhub_24h_task_timer);
            release_hrv_sensorhub_24h_task_timer = NULL;
        }
    }
#endif
}

static void *lasting_24h_task_handle(void *para)
{
    (void)para;

    sensorhub_msg_t msg;
    FalconSensorhub24TaskCmd cmd;
    sensor_24h_t p_24h;
    uint8_t need_rri;

    sasos_msg_init_queue(lasting_task_msg, 64);

    while (1) {
        if (sasos_msg_receive((sasos_msg_t *)&msg)) {
            cmd = (FalconSensorhub24TaskCmd)(msg.type);

            switch (cmd) {
                case FALCON_SENSORHUB_24H_WORK:
                    p_24h = (sensor_24h_t)(msg.content.value);
                    printf("%s FALCON_SENSORHUB_24H_WORK p_24h:%d Foreground_Working:%d Working_24H_Task:%d\n", __func__, p_24h, get_foreground_working(), Working_24H_Task);

                    if (wear_watch_is_offwrist()) {
                        printf("%s, watch is offwrist!\n", __func__);
                        break;
                    }

                    if (get_ppg_measure_highest()) {
                        printf("%s, p_24h :%d, ppg is measureing!\n", __func__, p_24h);
                        break;
                    }

                    if (get_sleep_need_rri()) {
                        request_release_sleep_rri_sensor(0);
                    }

                    if (is_valid_24h_type(p_24h)) {
                        Work_Task_Queue |= p_24h;
                    }

                    if (Working_24H_Task == 0 && get_foreground_working() == 0) {
                        Working_24H_Task = p_24h;

                        if (Working_24H_Task == Oxygen_24H_Type) {
#ifdef USE_SPO2_ALGO
                            oxygen_sensorhub_24h_period_request(Oxygen_24H_Type);
#endif
                        }
                        else if (Working_24H_Task == Heart_Rate_24H_Type) {
#ifdef USE_HR_ALGO
                            heartrate_sensorhub_24h_period_request(Heart_Rate_24H_Type);
#endif
                        }
                        else if (Working_24H_Task == Pressure_24H_Type) {
#if defined(USE_SDNN_ALGO) || (defined(USE_HRV_SERVICE_ALGO) && defined(USE_RRI_ALGO))
                            pressure_sensorhub_24h_period_request(Pressure_24H_Type);
#endif
                        }
#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)
                        else if (Working_24H_Task == Blood_Pressure_24H_Type) {
                            blood_pressure_sensorhub_24h_period_request(Blood_Pressure_24H_Type);
                        }
#endif
#if defined(USE_BG_ALGO) && (USE_LV_WATCH_BLOOD_GLUCOSE)
                        else if (Working_24H_Task == Blood_Glucose_24H_Type) {
                            blood_glucose_sensorhub_24h_period_request(Blood_Glucose_24H_Type);
                        }
#endif
                        if (Working_24H_Task == Rr_24H_Type) {
#ifdef USE_RR_ALGO
                            rr_sensorhub_24h_period_request(Rr_24H_Type);
#endif
                        }
                        if (Working_24H_Task == Hrv_24H_Type) {
#ifdef USE_HRV_ALGO
                            hrv_sensorhub_24h_period_request(Hrv_24H_Type);
#endif
                        }

                    }
                    break;
                case FALCON_SENSORHUB_24H_RELEASE:
                    p_24h = (sensor_24h_t)(msg.content.value);
                    printf("%s FALCON_SENSORHUB_24H_RELEASE p_24h:%.d\n", __func__, p_24h);
                    release_24h_sensor_timer(p_24h);
                    real_release_24h_sensor(p_24h);
                    if (get_sleep_need_rri()) {
                        request_release_sleep_rri_sensor(1);
                    }
                    break;
                case FALCON_SENSORHUB_SLEEP_RRI:
                    need_rri = (uint8_t)(msg.content.value);
                    printf("%s, need rri is:%d!\n", __func__, need_rri);
                    if (need_rri) {
                        if (get_ppg_measure_highest()) {
                            printf("%s, rri, ppg is measureing!\n", __func__);
                            goto end;
                        }

                        if (HAL_CHG_CONNECTED == sensor_get_charge_status()) {
                            printf("%s, watch is charge!\n", __func__);
                            goto end;
                        }

                        if (wear_watch_is_offwrist()) {
                            printf("%s, watch is offwrist!\n", __func__);
                            goto end;
                        }

                        request_release_sleep_rri_sensor(1);
end:
                        set_sleep_need_rri(1);
                    }
                    else {
                        set_sleep_need_rri(0);
                        request_release_sleep_rri_sensor(0);
                    }
                    break;
                case FALCON_SENSORHUB_SET_24H_PERIOD:
                    p_24h = get_working_24h_task();
                    if (p_24h == 0) {
                        p_24h = get_foreground_working();
                    }
                    printf("%s FALCON_SENSORHUB_24H_SET_PERIOD p_24h:%.d\n", __func__, p_24h);
                    set_24h_monitor_period(p_24h, msg.content.value);
                    break;
                default:
                    break;
            }
        }
    }

    return NULL;
}

void lasting_24h_timer_handle_sleep_rri_event(uint32_t value)
{
    sensorhub_msg_t ev = { 0 };
    int status;

    ev.type = FALCON_SENSORHUB_SLEEP_RRI;
    ev.content.value = value;

    if (lasting_task_pid > 0) {
        status = sasos_msg_send((sasos_msg_t *)&ev, lasting_task_pid);
        if (status != 1) {
            printf("lasting task send event failed!,, status = %ld, param = %d", status, value);
        }
    }
}

static void lasting_24h_timer_handle_event(void *param)
{
    sensorhub_msg_t ev = { 0 };
    int status;

    ev.type = FALCON_SENSORHUB_24H_WORK;
    ev.content.value = (uint32_t)(*(sensor_24h_t *)param);

    if (HAL_CHG_CONNECTED == sensor_get_charge_status()) {
        return;
    }
#if 0
    /*If it is breathing training, return */
    else if (falcon_is_focus_on_breath_training()) {
        return;
    }
#endif
    if (lasting_task_pid > 0) {
        status = sasos_msg_send((sasos_msg_t *)&ev, lasting_task_pid);
        if (status != 1) {
            printf("lasting task send event failed!, status = %d, param = %d.", status, *(uint8_t *)param);
        }
    }
}

void lasting_24h_task_send_event(uint16_t cmd, void *param)
{
    sensorhub_msg_t ev = { 0 };
    int status;

    ev.type = cmd;
    ev.content.value = (uint32_t)(*(sensor_24h_t *)param);

    if (lasting_task_pid > 0) {
        status = sasos_msg_send((sasos_msg_t *)&ev, lasting_task_pid);
        if (status != 1) {
            printf("lasting task send event failed!,status = %d, cmd = %d, param = %d.", status, cmd, *(uint8_t *)param);
        }
    }
}

static void init_24h_monitor_timer_and_Task(void)
{
    if (lasting_task_pid < 1) {
        lasting_task_pid = sasos_thread_create(lasting_task_stack, LASTING_TASK_STACK_SIZE, LASTING_TASK_PRIORITY, THREAD_CREATE_STACKTEST, lasting_24h_task_handle, NULL, "lasting_task");
        if (lasting_task_pid < 0) {
            printf("lasting task task failed!");
            return;
        }
        else {
            printf("lasting task task success!");
        }
    }

    uint8_t index = 0;
#ifdef USE_SPO2_ALGO
    if (Work_Flag_Queue & Oxygen_24H_Type) {
        index = type_24h_to_index(Oxygen_24H_Type);

        if (lasting_24h_timers[index] == NULL) {
            sensor_create_timer(lasting_24h_timers + index);
            if (lasting_24h_timers[index] != NULL) {
                sensor_start_timer(lasting_24h_timers[index], (void *)lasting_24h_timer_handle_event, (void *)&Oxygen_24H_Type, get_oxygen_24h_period(), get_oxygen_24h_period());
            }
        }
    }
#endif
#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)
    if (Work_Flag_Queue & Blood_Pressure_24H_Type) {
        index = type_24h_to_index(Blood_Pressure_24H_Type);

        if (lasting_24h_timers[index] == NULL) {
            sensor_create_timer(lasting_24h_timers + index);
            if (lasting_24h_timers[index] != NULL) {
                sensor_start_timer(lasting_24h_timers[index], (void *)lasting_24h_timer_handle_event, (void *)&Blood_Pressure_24H_Type, get_blood_pressure_24h_period(), get_blood_pressure_24h_period());
            }
        }
    }
#endif

#if defined(USE_BG_ALGO) && (USE_LV_WATCH_BLOOD_GLUCOSE)
    if (Work_Flag_Queue & Blood_Glucose_24H_Type) {
        index = type_24h_to_index(Blood_Glucose_24H_Type);

        if (lasting_24h_timers[index] == NULL) {
            sensor_create_timer(lasting_24h_timers + index);
            if (lasting_24h_timers[index] != NULL) {
                sensor_start_timer(lasting_24h_timers[index], (void *)lasting_24h_timer_handle_event, (void *)&Blood_Glucose_24H_Type, get_blood_glucose_24h_period(), get_blood_glucose_24h_period());
            }
        }
    }
#endif
#ifdef USE_HR_ALGO
    if (Work_Flag_Queue & Heart_Rate_24H_Type) {
        index = type_24h_to_index(Heart_Rate_24H_Type);

        if (lasting_24h_timers[index] == NULL) {
            sensor_create_timer(lasting_24h_timers + index);
            if (lasting_24h_timers[index] != NULL) {
                sensor_start_timer(lasting_24h_timers[index], (void *)lasting_24h_timer_handle_event, (void *)&Heart_Rate_24H_Type, get_heart_rate_24h_period(), get_heart_rate_24h_period());
            }
        }
    }
#endif
#if defined(USE_SDNN_ALGO) || (defined(USE_HRV_SERVICE_ALGO) && defined(USE_RRI_ALGO))
    if (Work_Flag_Queue & Pressure_24H_Type) {
        index = type_24h_to_index(Pressure_24H_Type);

        if (lasting_24h_timers[index] == NULL) {
            sensor_create_timer(lasting_24h_timers + index);
            if (lasting_24h_timers[index] != NULL) {
                sensor_start_timer(lasting_24h_timers[index], (void *)lasting_24h_timer_handle_event, (void *)&Pressure_24H_Type, get_pressure_24h_period(), get_pressure_24h_period());
            }
        }
    }
#endif
#ifdef USE_RR_ALGO
    if (Work_Flag_Queue & Rr_24H_Type) {
        index = type_24h_to_index(Rr_24H_Type);

        if (lasting_24h_timers[index] == NULL) {
            sensor_create_timer(lasting_24h_timers + index);
            if (lasting_24h_timers[index] != NULL) {
                sensor_start_timer(lasting_24h_timers[index], (void *)lasting_24h_timer_handle_event, (void *)&Rr_24H_Type, get_rr_24h_period(), get_rr_24h_period());
            }
        }
    }
#endif
#ifdef USE_HRV_ALGO
    if (Work_Flag_Queue & Hrv_24H_Type) {
        index = type_24h_to_index(Hrv_24H_Type);

        if (lasting_24h_timers[index] == NULL) {
            sensor_create_timer(lasting_24h_timers + index);
            if (lasting_24h_timers[index] != NULL) {
                sensor_start_timer(lasting_24h_timers[index], (void *)lasting_24h_timer_handle_event, (void *)&Hrv_24H_Type, get_hrv_24h_period(), get_hrv_24h_period());
            }
        }
    }
#endif
}

static void del_24h_sensorhub_task(sensor_24h_t type_24h)
{
    uint8_t index = type_24h_to_index(type_24h);

    printf("WTWD %s -> index=%d %p\n", __func__, index, &lasting_24h_timers[index]);

    if (lasting_24h_timers[index]) {
        sensor_stop_timer(lasting_24h_timers[index]);
        sensor_delete_timer(lasting_24h_timers[index]);
        lasting_24h_timers[index] = NULL;
    }
}

void close_24h_monitor(sensor_24h_t type)
{
    if (get_working_24h_task() != 0) {
        real_release_24h_sensor(get_working_24h_task());
    }

    if (type & Oxygen_24H_Type & Work_Flag_Queue) {
        disable_24h_sensorhub_detect(SENSOR_24H_TYPE_OXYGEN);
    }

    if (type & Heart_Rate_24H_Type & Work_Flag_Queue) {
        disable_24h_sensorhub_detect(SENSOR_24H_TYPE_HEART_RATE);
    }

    if (type & Pressure_24H_Type & Work_Flag_Queue) {
        disable_24h_sensorhub_detect(SENSOR_24H_TYPE_PRESSURE);
    }

#if USE_LV_WATCH_BLOOD_PRESSURE
    if (type & Blood_Pressure_24H_Type & Work_Flag_Queue) {
        disable_24h_sensorhub_detect(SENSOR_24H_TYPE_BLOOD_PRESSURE);
    }
#endif

#if USE_LV_WATCH_BLOOD_GLUCOSE
    if (type & Blood_Glucose_24H_Type & Work_Flag_Queue) {
        disable_24h_sensorhub_detect(SENSOR_24H_TYPE_BLOOD_GLUCOSE);
    }
#endif
    if (type & Rr_24H_Type & Work_Flag_Queue) {
        disable_24h_sensorhub_detect(SENSOR_24H_TYPE_RR);
    }
    if (type & Hrv_24H_Type & Work_Flag_Queue) {
        disable_24h_sensorhub_detect(SENSOR_24H_TYPE_HRV);
    }
}

static sensor_24h_t get_24h_sensorhub_type(sensor_24h_type_t type_24h)
{
    sensor_24h_t sensorhub_24h_type = 0;

    switch (type_24h) {
        case SENSOR_24H_TYPE_OXYGEN:
            sensorhub_24h_type = Oxygen_24H_Type;
            break;
        case SENSOR_24H_TYPE_HEART_RATE:
            sensorhub_24h_type = Heart_Rate_24H_Type;
            break;
        case SENSOR_24H_TYPE_PRESSURE:
            sensorhub_24h_type = Pressure_24H_Type;
            break;
        case SENSOR_24H_TYPE_BLOOD_PRESSURE:
            sensorhub_24h_type = Blood_Pressure_24H_Type;
            break;
        case SENSOR_24H_TYPE_BLOOD_GLUCOSE:
            sensorhub_24h_type = Blood_Glucose_24H_Type;
            break;
        case SENSOR_24H_TYPE_RR:
            sensorhub_24h_type = Rr_24H_Type;
            break;
        case SENSOR_24H_TYPE_HRV:
            sensorhub_24h_type = Hrv_24H_Type;
            break;
        default:
            printf("%s: warning, invalid type %d\n", __FUNCTION__, type_24h);
            break;
    }

    return sensorhub_24h_type;
}

void disable_24h_sensorhub_detect(sensor_24h_type_t type_24h)
{
    sensor_24h_t type = get_24h_sensorhub_type(type_24h);

    Work_Flag_Queue &= (~type);
    printf("%s Work_Flag_Queue:%d type_24h:%d\n", __func__, Work_Flag_Queue, type);
    del_24h_sensorhub_task(type);
}

void enable_24h_sensorhub_detect(sensor_24h_type_t type_24h)
{
    sensor_24h_t type = get_24h_sensorhub_type(type_24h);

    Work_Flag_Queue |= type;
    printf("%s Work_Flag_Queue:%d type_24h:%d\n", __func__, Work_Flag_Queue, type);
    init_24h_monitor_timer_and_Task();
}

void set_foreground_sensorhub_release(sensor_24h_t type_24h)
{
    if (!is_valid_24h_type(type_24h)) {
        printf("%s return:%d\n", __func__, type_24h);
        return;
    }
    else if ((1 == sensor_get_sport_status()) &&
             (type_24h == Heart_Rate_24H_Type)) {
        /*如果处在运动中，不释放 */
        set_foreground_working(type_24h, false);
        printf("%s sport ongoing, return:%d\n", __func__, type_24h);
        return;
    }

    if (set_foreground_working(type_24h, false)) {
        return;
    }

    /*如果这个type刚release完，那就不再测试这个type */
    if (Work_Task_Queue & type_24h) {
        Work_Task_Queue &= ~type_24h;
    }
    printf("%s Foreground_Working:%d type_24h:%d Work_Task_Queue:%d\n", __func__, get_foreground_working(), type_24h, Work_Task_Queue);

    if (Work_Task_Queue) {
        do_next_task_in_queue();
    }
    else if (get_sleep_need_rri()) {
        request_release_sleep_rri_sensor(1);
    }
}

void set_foreground_sensorhub_start(sensor_24h_t type_24h)
{
    if (!is_valid_24h_type(type_24h)) {
        printf("%s return:%d\n", __func__, type_24h);
        return;
    }

    set_foreground_working(type_24h, true);
    printf("%s Working_24H_Task:%d type_24h:%d\n", __func__, Working_24H_Task, type_24h);

//有些sensor不支持同时开启两种sensor测量，这时候前台测量启动时，如果有后台测量，需先关闭后台测量。
//    if (get_working_24h_task() == type_24h) {
    if (get_working_24h_task()) {
        real_release_24h_sensor(get_working_24h_task());
    }

    if (get_sleep_need_rri()) {
        request_release_sleep_rri_sensor(0);
    }
}

void start_24h_monitor(sensor_24h_t type)
{
    if (type & Oxygen_24H_Type) {
        Work_Flag_Queue |= Oxygen_24H_Type;
    }

    if (type & Heart_Rate_24H_Type) {
        Work_Flag_Queue |= Heart_Rate_24H_Type;
    }

    if (type & Pressure_24H_Type) {
        Work_Flag_Queue |= Pressure_24H_Type;
    }

#if USE_LV_WATCH_BLOOD_PRESSURE
    if (type & Blood_Pressure_24H_Type) {
        Work_Flag_Queue |= Blood_Pressure_24H_Type;
    }
#endif

#if USE_LV_WATCH_BLOOD_GLUCOSE
    if (type & Blood_Glucose_24H_Type) {
        Work_Flag_Queue |= Blood_Glucose_24H_Type;
    }
#endif

    if (type & Rr_24H_Type) {
        if (get_hr_sensor_model(HR_SENSOR_PAH8151HU)) {
            Work_Flag_Queue |= Rr_24H_Type;
        }
    }

    if (type & Hrv_24H_Type) {
        Work_Flag_Queue |= Hrv_24H_Type;
    }

    printf("%s Work_Flag_Queue:%d, type:%d.\n", __func__, Work_Flag_Queue, type);

    if (Work_Flag_Queue) {
        init_24h_monitor_timer_and_Task();
    }
}

void set_24h_monitor_period(sensor_24h_t type, uint32_t period)
{
    close_24h_monitor(type);

    switch (type) {
        case Oxygen_24H_Type:
            set_oxygen_24h_period(period);
            break;
        case Heart_Rate_24H_Type:
            set_heart_rate_24h_period(period);
            break;
        case Pressure_24H_Type:
            set_pressure_24h_period(period);
            break;
#if USE_LV_WATCH_BLOOD_PRESSURE
        case Blood_Pressure_24H_Type:
            set_blood_pressure_24h_period(period);
            break;
#endif
#if USE_LV_WATCH_BLOOD_GLUCOSE
        case Blood_Glucose_24H_Type:
            set_blood_glucose_24h_period(period);
            break;
#endif
        case Rr_24H_Type:
            set_rr_24h_period(period);
            break;
        case Hrv_24H_Type:
            set_hrv_24h_period(period);
            break;
        default:
            break;
    }

    start_24h_monitor(type);
}

void set_24h_monitor_timeout(sensor_24h_t type, uint32_t timeout)
{
    close_24h_monitor(type);

    switch (type) {
        case Oxygen_24H_Type:
            set_oxygen_24h_timeout(timeout);
            break;
        case Heart_Rate_24H_Type:
            set_heart_rate_24h_timeout(timeout);
            break;
        case Pressure_24H_Type:
            set_pressure_24h_timeout(timeout);
            break;
#if USE_LV_WATCH_BLOOD_PRESSURE
        case Blood_Pressure_24H_Type:
            set_blood_pressure_24h_timeout(timeout);
            break;
#endif
#if USE_LV_WATCH_BLOOD_GLUCOSE
        case Blood_Glucose_24H_Type:
            set_blood_glucose_24h_timeout(timeout);
            break;
#endif
        case Rr_24H_Type:
            set_rr_24h_timeout(timeout);
            break;
        case Hrv_24H_Type:
            set_hrv_24h_timeout(timeout);
            break;
        default:
            break;
    }

    start_24h_monitor(type);
}

sensor_24h_t sensor_type_convert_to_24_type(SensorType sensor_type)
{
    sensor_24h_t type = 0;

    switch (sensor_type) {
        case StaticPPG:
        case HeartRatePPG:
            type = Heart_Rate_24H_Type;
            break;
        case PpgSpo2:
            type = Oxygen_24H_Type;
            break;
        case AsrPpgPressure:
            type = Pressure_24H_Type;
            break;
        case AsrPpgRr:
            type = Rr_24H_Type;
            break;
        case PpgSdnn:
        case AsrPpgHrv:
            type = Hrv_24H_Type;
            break;
#if USE_LV_WATCH_BLOOD_PRESSURE
        case AsrPpgBp:
            type = Blood_Pressure_24H_Type;
            break;
#endif
#if USE_LV_WATCH_BLOOD_GLUCOSE
        case AsrPpgBg:
            type = Blood_Glucose_24H_Type;
            break;
#endif
        default:
            break;
    }

    return type;
}

void set_24h_monitor_attribute(sensor_24h_t type, shub_24h_monitor_attribute_event_t event, uint32_t value)
{
    switch (event) {
        case SET_24H_MONITOR_START_OR_CLOSE:
            if (value) {
                start_24h_monitor(type);
            }
            else {
                close_24h_monitor(type);
            }
            break;
        case SET_24H_MONITOR_PERIOD:
            set_24h_monitor_period(type, value);
            break;
        case SET_24H_MONITOR_TIMEOUT:
            set_24h_monitor_timeout(type, value);
            break;
        default:
            break;
    }
}

int hr_sensor_24h_handle(bool on, SensorType type, int period, rpc_shub_reply_data_t *p, rpc_reply_t *reply)
{
    if (on) {
        if (type == Asr24hMonitor) {
            set_24h_monitor_attribute((uint8_t)period, SET_24H_MONITOR_START_OR_CLOSE, 1);
            p->sensor_info.req_handle = 1;    //fake
            p->sensor_info.count = 0;
            p->sensor_info.func_ret = 0;
            reply->reply_data.size = sizeof(rpc_shub_reply_data_t);
            return 1;
        }
        set_foreground_sensorhub_start(sensor_type_convert_to_24_type(type));
#ifdef USE_SPO2_ALGO
        if (type == PpgSpo2 || type == AsrBgPpgSpo2) {
            reset_oxygen_val_callback_times_and_value();
        }
#endif
#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)
        if (type == AsrPpgBp || type == AsrBgPpgBp) {
            reset_blood_pressure_val_callback_times_and_value();
        }
#endif
#if defined(USE_BG_ALGO) && (USE_LV_WATCH_BLOOD_GLUCOSE)
        if (type == AsrPpgBg || type == AsrBgPpgBg) {
            reset_blood_glucose_val_callback_times_and_value();
        }
#endif
    }
    else {
        if (type == Asr24hMonitor) {
#ifdef USE_CONFIG_24H_MONITOR
            set_24h_monitor_attribute(get_work_flag_queue(), SET_24H_MONITOR_START_OR_CLOSE, 0);
#endif
            p->sensor_info.req_handle = 0;    //fake
            p->sensor_info.count = 0;
            p->sensor_info.func_ret = 0;
            reply->reply_data.size = sizeof(rpc_shub_reply_data_t);
            return 1;
        }

        set_foreground_sensorhub_release(sensor_type_convert_to_24_type(type));
    }

    return 0;
}


#endif
#endif
