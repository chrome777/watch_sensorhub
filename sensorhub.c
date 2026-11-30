#include "sensorhub.h"
#include "sensor_algo_api.h"
#include "hr_sensor_list.h"
#ifdef SENSOR_HUB_APP
#include "include/libsensoralg_rom.h"
#include "sensorhub_rpc_client.h"
#include "shub_rpc_ap.h"
#include "sensor_heartrate_api.h"
#include "common_step_counter_api.h"
#include "sensor_fall_detection_api.h"
#include "sasos/thread_project_config.h"
#include "sleep.h"
#include "sensor_als_api.h"
#include "sensorhub_rpc.h"
#include "sensor_sound_recognition_api.h"
#include "sensor_activity_recognizer_api.h"
#include "sensorhub_24h/sensorhub_24h_task.h"

static sasos_msg_t sensorhub_msg[64];
int16_t sensorhub_task_pid = 0;
char sensorhub_task_stack[SENSORHUB_TASK_STACK_SIZE];
#else
static TASK_HANDLE *sensor_hub_task_handle = NULL;
#define SENSOR_HUB_TASK_MSGQ_SIZE  64
#ifndef USE_CRANEW_SPORT
#define SENSOR_HUB_TASK_PRIORITY   198 //sensorhub task priority must high sensor_run_loop task priority 199
#define SENSOR_HUB_TASK_STACK_SIZE 1024 * 8
#endif
#ifdef USE_CRANEW_SPORT
#include "cmsis_os2.h"
#include "task.h"
#include "los_ll.h"
#include "pmu_drv.h"
#include "los_memory.h"
#include "uos.h"
#include "uos_mutex.h"
#include "uos_message.h"
#include "uos_task.h"
#include "uos_flag.h"
#include "uos_timer.h"
//#include "uos_porting.h"
#include "rtc_if.h"
#include "assert.h"
#include "common_step_counter_api.h"
#include "sensor_algo_data.h"
#include "activity_recognizer_algo_api.h"
#include "sensor_heartrate_api.h"
#include "sensor_blood_glucose_api.h"
#else
#include "libsensoralg/include/sensor_algo_data.h"
#include "libsensoralg/include/activity_recognizer_algo_api.h"
#include "libsensoralg/common_step_counter_api.h"
#include "lv_watch/lv_watch_common.h"
#endif
#endif
#ifdef USE_CONFIG_24H_MONITOR
#include "sensorhub_task.h"
#endif


#define GSENSOR_DEBUG_BY_BLE 0

/* save acc to file for debug */
#define USE_SAVE_ACC_TO_FILE 0
#define SAVE_ACC_BIN_DATA 1

#if USE_SAVE_ACC_TO_FILE
/* ringbuffer size must be power of 2 */
#define ACC_RB_SIZE (32 * 1024)
#define ACC_RB_TRIGGER_POINT (16 * 1024)
#define ACC_MAX_STRING_LENGTH 64
#define ACC_ONE_FILE_MAX_SIZE (2 * 1024 * 1024)
#define ACC_ALL_FILE_MAX_SIZE 100000000

static char *acc_ringbuffer;
static char *acc_get_buf;
static tsrb_t *acc_tsrb;
static TASK_HANDLE *acc_file_task_handle;
static char *acc_filename;
static uint64_t acc_file_storage_usage;

static uint32_t save_acc_to_file_process(sensor_data_t *acc, uint32_t utc_time);
static void save_acc_to_file_init(void);
#endif

#ifdef SAVE_DATASET
static char uuid_str[33];
static uint32_t algo_timestamp;
uint32_t split_index_for_ag;
uint32_t split_index_for_baro;
uint32_t split_times_for_after;
static circular_dataset_t cir_dataset[DATA_MAX];
static uint8_t allow_save_sensortype[MaxSensorType];
static SensorType sensortype_trigger_save;
void start_saving_dataset(uint32_t sensortype, uint32_t stime_before_cb, uint32_t stime_after_cb);
void stop_saving_dataset(uint32_t sensortype);
uint8_t get_sensortype_allow_to_save_or_not(uint32_t sensortype);
void set_sensortype_allow_to_save_or_not(uint32_t sensortype, uint8_t flag);
SensorType get_sensortype_trigger_a_save(void);
void set_sensortype_trigger_a_save(SensorType sensortype);
void save_dataset_buf_and_change_mode(DATA_TYPE dat_type, SensorType sensortype, uint32_t utc_time);
bool judge_save_buf_condition(DATA_TYPE dat_type, cd_operation_mode_t mode);
#endif

#ifdef SENSOR_RAW_DATA_SAVE_ENABLE
typedef struct __attribute__((packed)) {
    uint64_t utc_time;
    uint64_t timestamp;
    uint32_t type;
    float x;
    float y;
    float z;
} sensor_raw_data_t;

#define RAW_DATA_BUF_LEN_FOR_FILE_UPLOAD 20  // watermark 固定为20，所以每来一次中断取一批数据同时上报一次ap

static uint32_t raw_data_index;
static uint32_t raw_data_buf_len;
static sensor_raw_data_t *raw_data_buf = NULL;
static raw_data_setting_t raw_data_setting;
static uint64_t last_accel_timestamp;
static uint64_t last_gyro_timestamp;

void reset_raw_data_buf(void);
void sensor_raw_data_save_buf(uint64_t utc_time, uint64_t timestamp, uint32_t type, float x, float y, float z);
void start_or_end_sensor_raw_data_save(uint32_t enable);
void set_sensorhub_raw_data_setting(raw_data_setting_t *setting);
raw_data_setting_t get_sensorhub_raw_data_setting(void);
#endif

void set_sensorhub_engineering_gyro_setting(uint32_t setting);
uint32_t get_sensorhub_engineering_gyro_setting(void);

static Sensor_Item sensor_item[MaxSensorType];
static uint8_t sensor_type_remap_to_tag[MaxSensorType];
extern sensor_data_t sensordataf;
extern struct sensor_dat_point_t temp_step_data;
extern struct sensor_dat_point_t compass_raw_data;
static uint32_t engineering_gyro_setting;
static char barometric_state;

static int lastBackLightLevel = -1; // 让第一次采集的光感数据进行上报
/* 背光值强制上报时间周期单位ms，主要是考虑在亮度变化的环境下滑动屏幕时，例如由室外走进室内或者由暗室走到光亮的室外。
 * 此时由于一直滑动屏幕光感强度亮度变化被mcu侧丢弃。sensorhub侧已经上报了背光亮度，由于一直处于室内或者室外背光亮度范围值没有发生变化。
 * 就不再上报会造成背光亮度值一直没有变化还保持原来的室外或者室内的亮度值。
 */
#define BACKLIGHT_LEVEL_UPDATE_PERIOD_THRESHOLD  5000
#ifdef ALGO_SUPPORT_ORIENTATION_FUNC
/* 存储gsensor 6d事件触发之后转换的角度值 */
static struct sensor_dat_point_t orientation_data;

/* 提供函数供其他c文件调用获取rotate角度值避免使用extern */
struct sensor_dat_point_t *get_orientation_data(void)
{
    return &orientation_data;
}
#endif
#ifdef ALGO_SUPPORT_WAKEUP_FUNC
/* 存储gsensor wakeup触发之后的事件值 */
static struct sensor_dat_point_t wakeup_event;

/* 提供函数供其他c文件调用获取wakeup事件值避免使用extern */
struct sensor_dat_point_t *get_wakeup_event(void)
{
    return &wakeup_event;
}
#endif

#ifdef USE_SENSOR_DEBUG_RECORD
static uint32_t last_time_sensor_h_task;
uint32_t get_last_time_sensor_h_task(void)
{
    return last_time_sensor_h_task;
}
#endif

#if 0
/* 位对齐的，n必须是2的幂，用于地址对齐，不能用与任意数值对齐 */
#ifndef ROUNDUP
/* ROUNDUP -- round an integer up to a multiple of n                */
#define ROUNDUP(addr, n)   ((addr + n - 1) / n * n)
#endif

#ifndef ROUNDDOWN
/* ROUNDDOWN -- round an integer down to a multiple of n            */
#define ROUNDDOWN(addr, n) ((addr) & ~(n - 1))
#endif

#endif

#ifndef DIV_ROUND_UP
#define DIV_ROUND_UP(x, y) (((x) + (y) - 1) / (y))
#endif

#ifndef ALIGN
#define ALIGN(x, y) ((y) * DIV_ROUND_UP((x), (y)))
#endif

void add_algo_data_to_ring_buf(Sensor_Item *item, char *data, size_t data_len)
{
    uint32_t char_data_len = 0;
    uint32_t write_len = 0;

    if ((!item) || (!item->rb)) {
        SENSOR_ASSERT(0);
    }
    char_data_len = data_len * item->rb_min_size;

    write_len = char_data_len > (item->rb->size - tsrb_avail(item->rb)) ? (item->rb->size - tsrb_avail(item->rb)) : char_data_len;

    if (item->rb->size - tsrb_avail(item->rb) < item->rb_min_size) {
        //SENSOR_ASSERT(0); //debug
        printf("ring buf size not avaliable,type = %d", item->type);
    }

    tsrb_add(item->rb, data, write_len);
}

static uint32_t get_rb_count(Sensor_Item *item)
{
    if ((!item) || (tsrb_empty(item->rb))) {
        return 0;
    }

    return tsrb_avail(item->rb) / item->rb_min_size;
}

uint64_t sensor_item_get_delta_time(uint64_t cur_run_time, uint64_t last_run_time)
{
    if (cur_run_time > last_run_time) {
        return cur_run_time - last_run_time;
    }
    else {
        return UINT64_MAX - last_run_time + cur_run_time;
    }
}

void sensor_item_exec_callback(Sensor_Item *item)
{
    Sensor_Request_Info *node = NULL;
    char *r_buf = NULL;
    uint32_t r_count, data_size, alloc_data_size;

    r_count = get_rb_count(item);
    if (r_count == 0) {
        return;
    }

    sensor_take_mutex(&item->mutex);

    if (sensor_ll_is_empty(&(item->subscribe_cb_list))) {
        sensor_release_mutex(&item->mutex);
        return;
    }

    data_size = r_count * sizeof(struct sensor_dat_point_t) + sizeof(SensorType);
    if (data_size < SHUB_RPC_COPY_MAX_SIZE) {
        alloc_data_size = data_size;
        r_buf = (char *)malloc(alloc_data_size);
    }
    else {
        alloc_data_size = CACHELINE_ALIGN_UP(data_size);
        r_buf = (char *)memalign(CACHELINE_SIZE, alloc_data_size);
    }

    if (!r_buf) {
        sensor_release_mutex(&item->mutex);
        return;
    }
    memcpy(r_buf, &(item->type), sizeof(SensorType));
    tsrb_get(item->rb, r_buf + sizeof(SensorType), r_count * sizeof(struct sensor_dat_point_t));

    SENSOR_LL_READ(item->subscribe_cb_list, node) {
        if (node->callback) {
#ifdef SENSOR_HUB_APP
#ifdef USE_CONFIG_24H_MONITOR
            if (judge_sensor_type_is_24h(node->type)) {

                /*
                 * USE_CONFIG_24H_MONITOR, 是把mcu侧的心率24小时监控的逻辑代码从mcu搬移到sensorhub内
                 * 原来的mcu订阅心率。都是有mcu的callback函数，现在mcu的订阅心率和mcu的心率数据从callback都改成了sensorhub本地实现。所以不需要发rpc给mcu了
                 * 所以这里变成sensorhub，直接调用node->callback(sensorhub的函数)
                 * sensorhub_rpc_send_data
                 */
                node->callback(r_buf, r_count, NULL);
            }
            else
#endif
            {
                /*
                 * sensorhub_rpc_send_data指给mcu订阅sensor的接口使用，因为mcu收到消息以后，mcu要调用自己注册的node->callback函数，这个函数是mcu的函数。
                 * r_buf的内容结构： SensorType(sizeof enum) + (struct sensor_dat_point_t) + (struct sensor_dat_point_t) ....共r_count个数据，
                 * 目前r_buf已经做到cacheline对齐了。但数据的长度是小于512还是大于512不一定。
                 */
                sensorhub_rpc_send_data(item->type, r_count, r_buf, alloc_data_size, (void *)node->callback);
            }
#else
            //3607
            node->callback(r_buf, r_count, NULL);
#endif
        }
    }

    free(r_buf);
    sensor_release_mutex(&item->mutex);
}

Sensor_Item *get_sensor_item(SensorType type)
{
    if ((type == Invalid_) || (type >= MaxSensorType)) {
        return NULL;
    }
    return &(sensor_item[type]);
}

uint8_t get_sensor_item_ref_count(SensorType type)
{
    if ((type == Invalid_) || (type >= MaxSensorType)) {
        return 0;
    }

    return sensor_item[type].ref_count;
}

void sensor_item_ref_count_increase(SensorType type)
{
    if ((type == Invalid_) || (type >= MaxSensorType)) {
        return;
    }

    sensor_item[type].ref_count++;
}

void sensor_item_ref_count_reduce(SensorType type)
{
    if ((type == Invalid_) || (type >= MaxSensorType)) {
        return;
    }

    sensor_item[type].ref_count--;
}

/*
 * sensor_algo_tsrb_init: each SensorType algo use defined ringbuffer. Refer sensor_algo_api.c, ringbuffer array len is different depends on sensor odr
 * eg:
 * case1: if CR5 connect to a mcu(sensorhub):
 *        AsrStepStatistics: sensorhub can output step each 3s when health app, then count step/distance/calorie in health.c and save in cache.
 *                          CR5 is resumed each 3s.
 *        AsrStepCount: ensorhub will not cache steps not more than 1s. CR5 resumed each 1s when sport app.
 *
 *        Refer to health.c wt_update_steps_count -> update_health_today_val
 *        health.c: verify step point[0] whether is valid at first time (start evb).
 *                  verify step point[count-1] whether is valid next time.
 *                  so 3s point[count] for AsrStepStatistics or 1s point[count] for AsrStepCount,
 *                  no need save each step points, only two end points during the interval 3s/1s.
 *                  So step only need 2 points array, and it is not ringbuffer.
 *                  each 3s, one step point to cal distance and calorie, save to cache[50].
 *
 *        health.c: has limit for step/distance/calorie.
 *                  If sport status, step > 4, save dat at once.
 *                  If static status, steps> 48, cache array size > 50 or duration time between two end pointf in cache > 5min,
 *                  write step/distance/calorie from cache to dat file.
 *
 * case2: currently no mcu(sensorhub), If acc sensor supports step count function by itself. cr5 is resumed by step irq,
 *        and record step data to data manager cache at once.
 * case3: if acc sensor not support step count function, cr5 must be resumed for each acc irq, and use acc algo to count step,
 *        then record step data to data manager cache at once.
 *
 * subscribe_cb_list: if multi user thread suscribe same SensorType data, msg send data to each user thread depend on subscribe_cb_list.
 */
static void sensor_register_item(SensorType type)
{
    if ((type == Invalid_) || (type >= MaxSensorType)) {
        return;
    }

    sensor_item[type].type = type;

    sensor_new_mutex(&(sensor_item[type].mutex), "sensor_item");

    sensor_algo_tsrb_init(type, &sensor_item[type]);

    sensor_ll_init(&(sensor_item[type].subscribe_cb_list), sizeof(Sensor_Request_Info));
}

void sensorhub_interface_init(void)
{
    memset(sensor_item, 0x00, sizeof(sensor_item));

    sensor_register_item(Accel);
    sensor_register_item(Light);
    sensor_register_item(Barometric);
    sensor_register_item(BgBarometric);
    sensor_register_item(Ps);
    sensor_register_item(Temperature);
    sensor_register_item(Uv);
    sensor_register_item(Mag);
    sensor_register_item(Gyro);
    sensor_register_item(_3in1);
    sensor_register_item(AsrCompass);
    sensor_register_item(PpgSpo2);
    sensor_register_item(PpgSdnn);
    sensor_register_item(StaticPPG);
    sensor_register_item(HeartRatePPG);
    sensor_register_item(AsrBgPpgRri);
    sensor_register_item(AsrStepStatistics);    /* health count statistic steps, no need feedback very fast, eg: 3s */
    sensor_register_item(AsrStepCount);         /* sport count steps, feedback at once */
    sensor_register_item(AsrBgPpgSpo2);
    sensor_register_item(AsrBgHR);
    sensor_register_item(AsrActiRecog);
    sensor_register_item(AsrTilt);
    sensor_register_item(AsrBgPpgSdnn);
    sensor_register_item(LowLatencyOffBody);
    sensor_register_item(EngineerModePPG);
    sensor_register_item(AsrPpgBp);
    sensor_register_item(AsrBgPpgBp);
    sensor_register_item(AsrStepStatistics_soft);   /* health count statistic steps, no need feedback very fast, eg: 3s */
    sensor_register_item(AsrStepCount_soft);        /* sport count steps, feedback at once */
    sensor_register_item(AsrFallDetect);
    sensor_register_item(AsrBgPpgPressure);
    sensor_register_item(AsrPpgPressure);
    sensor_register_item(AsrBgPpgHrv);
    sensor_register_item(AsrPpgHrv);
    sensor_register_item(AsrBgPpgBg);
    sensor_register_item(AsrPpgBg);
    sensor_register_item(AsrBgPpgMet);
    sensor_register_item(AsrPpgMet);
    sensor_register_item(AsrBgPpgRr);
    sensor_register_item(AsrPpgRr);
    sensor_register_item(AsrHrLeakTest);
    sensor_register_item(AsrHrIrTest);
    sensor_register_item(AsrHrBioTest);
    sensor_register_item(AsrPpgCombine);
    sensor_register_item(AsrDoubleTap);
    sensor_register_item(AsrGesRecog);
    sensor_register_item(AsrSoundRecog);
    sensor_register_item(AsrHandwashing);
    //sensor_register_item(CompressedAccel);
    sensor_register_item(AsrOrientation);
    sensor_register_item(AsrOrientation_Soft);
    sensor_register_item(AsrWakeup);
    sensor_register_item(AsrSwimmingAnalysis);
    sensor_register_item(AsrAccelRawData);
    sensor_register_item(AsrGyroRawData);
    sensor_register_item(AsrEllipRow);
#ifdef USE_VAD_SENSOR
    sensor_register_item(AsrVadRaw);
#endif
}

uint8_t get_need_sensor_tag_count(SensorType type)
{
    uint8_t count = 0;

    switch (type) {
        case Accel:
        case Light:
        case Barometric:
        case BgBarometric:
        case Ps:
        case Temperature:
        case Uv:
        case Mag:
#ifndef A_G_DATA_ALTERNATING_INPUT
        case Gyro:                      /* A_G_DATA_ALTERNATING_INPUT= 0 不是默认的，gyro打开是独立的打开，acc可以不打开，count=1 */
        case AsrGyroRawData:
#endif
        case _3in1:
        case AsrStepStatistics:
        case AsrStepCount:
        case AsrStepStatistics_soft:    //软件计步,健康模式写文件不频繁
        case AsrStepCount_soft:         //软件计步,运动模式写文件频繁
        case AsrActiRecog:
        case AsrTilt:
        case AsrDoubleTap:
        case AsrGesRecog:
        //case CompressedAccel:
        case LowLatencyOffBody:
        case EngineerModePPG:
        case AsrHrCalibrate:
        case AsrHrLeakTest:
        case AsrHrIrTest:
        case AsrHrBioTest:
        case StaticPPG:
        case AsrBgPpgRri:
        case AsrPpgRri:
        case AsrBgPpgBg:
        case AsrPpgBg:
        case AsrBgPpgMet:
        case AsrPpgMet:
        case AsrBgPpgRr:
        case AsrPpgRr:
        case AsrWakeup:
        case AsrHandwashing:
#ifndef SENSOR_HUB_APP
        case AsrFallDetect:
#endif
        case AsrOrientation:
        case AsrOrientation_Soft:
        case AsrAccelRawData:
        case AsrEllipRow:
#ifdef USE_VAD_SENSOR
        case AsrVadRaw:
#endif
            count = 1;

            break;


        case HeartRatePPG:
        case PpgSpo2:
        case AsrBgPpgSpo2:
        case AsrBgHR:
        case PpgSdnn:
        case AsrBgPpgSdnn:
        case AsrPpgBp:
        case AsrBgPpgBp:
        case AsrCompass:
        case AsrPpgPressure:
        case AsrBgPpgPressure:
        case AsrPpgHrv:
        case AsrBgPpgHrv:
        case AsrPpgCombine:
        case AsrSwimmingAnalysis:
#ifdef SENSOR_HUB_APP
        case AsrFallDetect:            /* 跌倒检测gcc和gyro都要开 */
#endif
#ifdef A_G_DATA_ALTERNATING_INPUT
        case Gyro:                     /* 我们默认要A_G_DATA_ALTERNATING_INPUT= 1，如果要gyro打开，gcc也一定得打开， 输出buf，存放是一个acc_xyz后面跟一个gyro                      _xyz， count=2 */
        case AsrGyroRawData:
#endif
            count = 2;
            break;


        case Invalid_:
        case Asr24hMonitor:
            count = 0;
            break;


        default:
            count = 0;
            break;
    }

    return count;
}

//expand multiple tags to do ...
void sensor_type_remap_to_sensor_tag(SensorType type, SensorTag tag)
{
    sensor_type_remap_to_tag[type] = tag;
}

void sensor_type_unremap(SensorType type)
{
    sensor_type_remap_to_tag[type] = 0;
}

void sensor_type_convert_to_remap_tag(SensorType type, SensorTag *tag)
{
    *tag = (SensorTag)(sensor_type_remap_to_tag[type]);
}

int sensor_type_is_remap(SensorType type)
{
    return sensor_type_remap_to_tag[type];
}

/*
 * PPG加速度传感器Tag选择：
 * 当使能USE_PPG_ACCEL时，PPG相关算法使用独立的TAG_PPG_ACCEL；
 * 否则继续使用原有的TAG_ACCEL，保持兼容。
 */
#ifdef USE_PPG_ACCEL
#define TAG_PPG_ACCEL_SELECT TAG_PPG_ACCEL
#else
#define TAG_PPG_ACCEL_SELECT TAG_ACCEL
#endif

void sensor_type_convert_to_sensor_tag(SensorType type, SensorTag *tag)
{
    switch (type) {
        case Accel:
        case AsrActiRecog:
        case AsrTilt:
        case AsrDoubleTap:
        case AsrGesRecog:
        case AsrStepStatistics_soft:    //软件计步,健康模式写文件不频繁
        case AsrStepCount_soft:         //软件计步,运动模式写文件频繁
        case AsrOrientation_Soft:
        case AsrHandwashing:
        case AsrAccelRawData:
        case AsrEllipRow:
            //case CompressedAccel:
            *tag = TAG_ACCEL;           /* count = 1 */
            break;

#ifndef A_G_DATA_ALTERNATING_INPUT
        case Gyro:                      /* A_G_DATA_ALTERNATING_INPUT= 0 不是默认的，gyro打开是独立的打开，acc可以不打开，count=1 */
        case AsrGyroRawData:
            *tag = TAG_GYRO;
            break;
#endif



        case AsrFallDetect:
        case AsrSwimmingAnalysis:
#ifdef A_G_DATA_ALTERNATING_INPUT
        case Gyro:                      /* 我们默认要A_G_DATA_ALTERNATING_INPUT= 1，如果要gyro打开，gcc也一定得打开， 输出buf，存放是一个acc_xyz后面跟一个gyro                      _xyz， count=2 */
        case AsrGyroRawData:
#endif
            *tag = TAG_ACCEL;
#ifdef SENSOR_HUB_APP
            *(tag + 1) = TAG_GYRO;
#endif
            break;




        case Light:
            *tag = TAG_ALS;
            break;
        case Barometric:
        case BgBarometric:
            *tag = TAG_BAROMETER;
            break;
        case Ps:
            *tag = TAG_PS;
            break;
        case Temperature:
            *tag = TAG_TEMPERATURE;
            break;
        case Uv:
            *tag = TAG_UV;
            break;
        case Mag:
            *tag = TAG_MAG;
            break;
        case _3in1:
            *tag = TAG_3IN1;
            break;



        case AsrStepStatistics: //软件计步和硬件计步根据device info的信息进行判断,健康模式写文件不频繁
        case AsrStepCount:      //软件计步和硬件计步根据device info的信息进行判断,运动模式写文件频繁
            *tag = TAG_STEP;
            break;

        case AsrWakeup:
            *tag = TAG_WAKEUP;
            break;
#ifdef CONFIG_HR
        case LowLatencyOffBody:
            *tag = TAG_OFFBODY;
            break;

        case StaticPPG:
            *tag = TAG_HEART;
            break;


        case PpgSdnn:
        case AsrBgPpgSdnn:
        case HeartRatePPG:
        case AsrBgHR:
            *tag = TAG_HEART;
            *(tag + 1) = TAG_PPG_ACCEL_SELECT;
            break;

        case AsrBgPpgRri:
        case AsrPpgRri:
            *tag = TAG_RRI;
            break;

        case AsrPpgBp:
        case AsrBgPpgBp:
#ifdef USE_HR_SENSOR_BD1688
            *tag = TAG_HEART;
#else
            *tag = TAG_BP;
#endif
            *(tag + 1) = TAG_PPG_ACCEL_SELECT;
            break;

        case AsrPpgPressure:
        case AsrBgPpgPressure:
            *tag = TAG_PRESSURE;
            *(tag + 1) = TAG_PPG_ACCEL_SELECT;
            break;

        case AsrPpgHrv:
        case AsrBgPpgHrv:
            *tag = TAG_HRV;
            *(tag + 1) = TAG_PPG_ACCEL_SELECT;
            break;

        case PpgSpo2:
        case AsrBgPpgSpo2:
#ifdef USE_HR_SENSOR_BD1688
            *tag = TAG_HEART;
#else
            *tag = TAG_SPO2;
#endif
            *(tag + 1) = TAG_PPG_ACCEL_SELECT;
            break;
        case EngineerModePPG:
            if (get_hr_sensor_model(HR_SENSOR_PAH8151HU) || get_hr_sensor_model(HR_SENSOR_PAH8112)) {
                *tag = TAG_SPO2;
            }
            else {
                *tag = TAG_HEART;
            }
            break;
        case AsrHrCalibrate:
            *tag = TAG_HR_CALIBRATE;
            break;
        case AsrHrLeakTest:
            *tag = TAG_HR_LEAK;
            break;
        case AsrHrIrTest:
            *tag = TAG_HR_IR;
            break;
        case AsrHrBioTest:
            *tag = TAG_HR_BIO;
            break;
        case AsrBgPpgBg:
        case AsrPpgBg:
            *tag = TAG_GLU;
            break;
        case AsrBgPpgMet:
        case AsrPpgMet:
            *tag = TAG_ME;
            break;
        case AsrBgPpgRr:
        case AsrPpgRr:
            if (get_hr_sensor_model(HR_SENSOR_PAH8151HU)) {
                *tag = TAG_RR;
            }
            break;
        case AsrPpgCombine:
            *tag = TAG_COMBINE;
            *(tag + 1) = TAG_PPG_ACCEL_SELECT;
            break;
#endif
        case AsrCompass:
            *tag = TAG_MAG;
            *(tag + 1) = TAG_ACCEL;
            break;

        case AsrOrientation:
            *tag = TAG_ORIENTATION;
            break;
#ifdef USE_VAD_SENSOR
        case AsrVadRaw:
            *tag = TAG_VAD;
            break;
#endif
        case Invalid_:
        case Asr24hMonitor:
            break;
        default:
            break;
    }
}

SensorTag get_sensor_tag_by_sensor_type(SensorType type)
{
    SensorTag tag[MAX_SENSOR_TAG_CNT] = { 0 };

    sensor_type_convert_to_sensor_tag(type, tag);

    return tag[0];
}

int sensorhub_interface_open_sensor(SensorItemInfo item_info)
{
    int ret = 0;
    SensorTag *tag = NULL;
    uint8_t count = 0;
    uint8_t i = 0;
    uint8_t j = 0;

#ifdef ALGO_SUPPORT_SOUND_RECOGNITION_FUNC
    if(item_info.type == AsrSoundRecog) {
        /* 避免malloc(0)的情况 */
        goto success;
    }
#endif

    count = get_need_sensor_tag_count(item_info.type);
    if (count == 0) {
        goto error;
    }

    tag = malloc(count * sizeof(SensorTag));
    if (!tag) {
        SENSOR_ASSERT(0);
    }

    sensor_type_convert_to_sensor_tag(item_info.type, tag);

    for (i = 0; i < count; i++) {
        ret = sensor_open(*(tag + i), item_info, i);
        if (ret == IOT_ERR_S_FAILURE) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s sensor open tag = %d failed", __func__, *(tag + i));
            goto error;
        }
    }

    /* 不同gsensor，算法的参数如果不适合用默认参数，支持多func调用改变参数 */
    if (*tag == TAG_ACCEL) {
        SensorDevice *dev = get_sensor_device(TAG_ACCEL);
        if (dev) {
            sensor_algo_init_param_t *algo_init_param = dev->info->algo_init_param;
            while (algo_init_param && algo_init_param->func && algo_init_param->param) {
                if (algo_init_param->type == item_info.type) {
                    algo_init_param->func(algo_init_param->type, algo_init_param->param, algo_init_param->param_num);
                }
                algo_init_param++;
            }
        }
    }
    else if (*tag == TAG_BAROMETER) {
        barometric_state = 1;
    }

    if (item_info.save_raw_data) {
        SensorDevice *sensor = get_sensor_device(tag[0]);
        sensor->save_raw_data = item_info.save_raw_data;
    }

    free(tag);

success:
    send_event_to_sensorhub(EVENT_SENSORHUB_INIT_ALGO, item_info.type);

    return ret;

error:
    /*close all sensor when error*/
    for (j = 0; j < i; j++) {
        sensor_close(*(tag + j), item_info);
    }

    if (tag != NULL) {
        free(tag);
    }

    return IOT_ERR_S_FAILURE;
}

int sensorhub_interface_close_sensor(SensorItemInfo item_info)
{
    int ret = 0;
    SensorTag *tag = NULL;
    uint8_t count = 0;
    uint8_t i = 0;

#ifdef ALGO_SUPPORT_SOUND_RECOGNITION_FUNC
    if(item_info.type == AsrSoundRecog) {
        /* 避免malloc(0)的情况 */
        goto success;
    }
#endif

    count = get_need_sensor_tag_count(item_info.type);
    if (count == 0) {
        return IOT_ERR_S_FAILURE;
    }

    tag = malloc(count * sizeof(SensorTag));
    if (!tag) {
        SENSOR_ASSERT(0);
    }
    if (sensor_type_is_remap(item_info.type)) {
        sensor_type_convert_to_remap_tag(item_info.type, tag);
        sensor_type_unremap(item_info.type);
    }
    else {
        sensor_type_convert_to_sensor_tag(item_info.type, tag);
    }

    for (i = 0; i < count; i++) {
        ret |= sensor_close(*(tag + i), item_info);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s sensor close tag = %d failed", __func__, *(tag + i));
        }
    }

    if (*tag == TAG_BAROMETER) {
        barometric_state = 0;
    }

    SensorDevice *sensor = get_sensor_device(tag[0]);
    sensor->save_raw_data = 0;

    free(tag);

success:
    send_event_to_sensorhub(EVENT_SENSORHUB_DEINIT_ALGO, item_info.type);

    return IOT_ERR_SUCCESS;

}

#ifdef SENSOR_HUB_APP
bool sensor_send_event_to_sensorhub(SensorDevice *dev)
{
    sensorhub_msg_t ev = { 0 };
    bool ret = false;
    int status;

    ev.type = dev->tag;
    ev.content.ptr = (void *)dev;

    if (sensorhub_task_pid > 0) {
        status = sasos_msg_send((sasos_msg_t *)&ev, sensorhub_task_pid);
        if (status < 1) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor hub on task send event failed!,status = %d", status);
        }
        else {
            ret = true;
        }
    }

    return ret;
}

/* diff with sensor_send_event_to_sensorhub, event_type is defined by user */
bool send_event_to_sensorhub(uint8_t event_type, uint32_t para1)
{
    sensorhub_msg_t ev = { 0 };
    bool ret = false;
    int status;

    ev.type = (uint32_t)event_type;
    ev.content.value = para1;

    if (sensorhub_task_pid > 0) {
        status = sasos_msg_send((sasos_msg_t *)&ev, sensorhub_task_pid);
        if (status < 1) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "other task send event to sensorhub failed!,status = %d", status);
        }
        else {
            ret = true;
        }
    }

    return ret;
}
#else
bool sensor_send_event_to_sensorhub(SensorDevice *dev)
{
    UI_EVENT ev = { 0 };
    bool status = false;

    ev.nEventId = dev->tag;
    ev.nParam1 = (uint32_t)dev;

    if (sensor_hub_task_handle) {
        status = uos_send_event(sensor_hub_task_handle, &ev, UOS_WAIT_FOREVER, UOS_EVENT_PRI_NORMAL);
        if (!status) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor hub on task send event failed!,status = %d", status);
        }
    }

    return status;
}

/* diff with sensor_send_event_to_sensorhub, event_type is defined by user */
bool send_event_to_sensorhub(uint8_t event_type, uint32_t para1)
{
    UI_EVENT ev = { 0 };
    bool status = false;

    ev.nEventId = (uint32_t)event_type;
    ev.nParam1 = para1;

    if (sensor_hub_task_handle) {
        status = uos_send_event(sensor_hub_task_handle, &ev, UOS_WAIT_FOREVER, UOS_EVENT_PRI_NORMAL);
        if (!status) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "other task send event to sensorhub failed!,status = %d", status);
        }
    }

    return status;
}
#endif

#define DATA_REPORT_THRESHOLD_MS    (1000 * 30)    //30s

static int calc_downsample(SensorDevice *dev, Sensor_Item *item)
{
    int count = 0;
    int period;

    /*
     * Sensor_Item的period和SensorItemInfo的period不一定相等.
     * baro的这两个period是相等的，不会有不同的user设置多个period.
     */
    if (dev->tag == TAG_BAROMETER) {
        if (dev->info->work_mode == SENSOR_FIFO_MODE) {    //irq mode.
            period = (dev->info->fifo_wm * 1000) / dev->info->odr;
        }
        else {
            period = calc_polling_time(dev, dev->info->odr, item->period);
        }
        count = DATA_REPORT_THRESHOLD_MS / period;
    }

    return count;
}

static void sensorhub_exec_callback_to_app(Sensor_Item *item, struct sensor_dat_point_t *points, int count)
{
    uint32_t num = 1;

    if ((item == NULL) || (points == NULL)) {
        return;
    }

    add_algo_data_to_ring_buf(item, (char *)points, count);

    if (item->type == Accel) {
        /* when ring buf avaliable data get count report to multi sport service
           multi sport receive max data num is 30, min num is 15
         */
        num = GSENSOR_FIFO_WATER_MARK_LEVEL_ACCEL;
    }

    if (tsrb_avail(item->rb) >= num * item->rb_min_size) {
        sensor_item_exec_callback(item);
    }
}

static int sensor_data_input_algo_interface(SensorDevice *dev)
{
    uint32_t i = 0;
    struct sensor_dat_point_t *points = NULL;

    SensorItemInfo *node = NULL;
    uint32_t count = 0;
    Sensor_Item *item = NULL;
    SensorType cur_type_arr[MaxSensorType];
    uint8_t j = 0;
    uint8_t k = 0;

    memset(cur_type_arr, 0x00, sizeof(cur_type_arr));

    sensor_take_mutex(&dev->mutex);

    if (sensor_ll_is_empty(&(dev->algo_list))) {
        sensor_release_mutex(&dev->mutex);

        return IOT_ERR_S_FAILURE;
    }

    SENSOR_LL_READ(dev->algo_list, node) {
        cur_type_arr[j] = node->type;
        j++;
    }

    count = dev->data_len;
    if (count >= dev->info->hardware_info->fifo_max) {
        count = dev->info->hardware_info->fifo_max;
    }

    //memcpy((void *)data_buf, dev->data_buf, sizeof(struct sensor_dat_point_t) * count);
    /* GSENSOR处理周期固定，场景大于一次处理所需要的时间，暂时不考虑sensor_run_loop task与sensorhub task同时操作dev->data_buf的问题。
     * 若有需要使用两个buf来回切换的方式。
     */
    points = dev->data_buf;

    sensor_release_mutex(&dev->mutex);
#if USE_SAVE_ACC_TO_FILE
    uint32_t utc_time = pmic_rtc_get_utc_sec();
#endif
    for (i = 0; i < count; i++) {

        if (dev->tag == TAG_ACCEL) {
            sensordataf.type = (sensor_type_t)(points->axis);
            sensordataf.timestamp = points->timestamp;

            if (points->axis == TripleAxisSensorEvent) {
                sensordataf.x = points->x * GRAVITY / dev->info->senstive;//raw data covert to ms2
                sensordataf.y = points->y * GRAVITY / dev->info->senstive;
                sensordataf.z = points->z * GRAVITY / dev->info->senstive;
            }

            if (points->axis == TripleAxisGyroscope) {
                sensordataf.x = points->x;
                sensordataf.y = points->y;
                sensordataf.z = points->z;
            }
#ifdef ALGO_SUPPORT_STEP_FUNC
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s %llu, %d,%f, %f, %f", __func__, sensordataf.timestamp, sensordataf.type, sensordataf.x, sensordataf.y, sensordataf.z);
#if GSENSOR_DEBUG_BY_BLE
            printf("> %lu %f %f %f %lu\n", (uint32_t)(sensordataf.timestamp / 1e6), sensordataf.x, sensordataf.y, sensordataf.z, utc_time);
#endif
#ifdef SAVE_DATASET
            //由于accel这个sensor tag是常开的，因此可以用来stop命令的具体执行
            if (get_sensortype_allow_to_save_or_not((uint32_t)AsrFallDetect)) {
                circular_dataset_add(&cir_dataset[FALL_AG_DATA], &sensordataf, 1);
                if (judge_save_buf_condition(FALL_AG_DATA, CIRCULAR_DATASET_OPMODE_FULL_DISCARD)) {
                    save_dataset_buf_and_change_mode(FALL_AG_DATA, AsrFallDetect, pmic_rtc_get_utc_sec());
                }
            }
            else {
                stop_saving_dataset((uint32_t)AsrFallDetect);
            }

            if (get_sensortype_allow_to_save_or_not((uint32_t)AsrDoubleTap)) {
                if (sensordataf.type == SENSOR_TYPE_ACCELEROMETER) {
                    circular_dataset_add(&cir_dataset[DOUBLETAP_AG_DATA], &sensordataf, 1);
                    if (judge_save_buf_condition(DOUBLETAP_AG_DATA, CIRCULAR_DATASET_OPMODE_FULL_DISCARD)) {
                        save_dataset_buf_and_change_mode(DOUBLETAP_AG_DATA, get_sensortype_trigger_a_save(), pmic_rtc_get_utc_sec());
                    }
                }
            }
            else {
                stop_saving_dataset((uint32_t)AsrDoubleTap);
            }
#endif

#if USE_SAVE_ACC_TO_FILE
            save_acc_to_file_process(&sensordataf, utc_time);
#endif

#ifdef SENSOR_RAW_DATA_SAVE_ENABLE
            raw_data_setting_t setting = get_sensorhub_raw_data_setting();
            /* 25/50/100hz对应的时间隔为33/13/3ms */
            uint64_t raw_data_interval_ns = (1000 / setting.raw_data_rate - 7) * 1000000;

            if (setting.enable) {
                if (setting.raw_data_type == RAW_DATA_TYPE_ACCEL) {
                    if (sensordataf.type == SENSOR_TYPE_ACCELEROMETER && sensordataf.timestamp - last_accel_timestamp > raw_data_interval_ns) {
                       sensor_raw_data_save_buf((uint64_t)pmic_rtc_get_utc_sec(), sensordataf.timestamp, sensordataf.type, sensordataf.x, sensordataf.y, sensordataf.z);
                       last_accel_timestamp = sensordataf.timestamp;
                    }
                } else if (setting.raw_data_type == RAW_DATA_TYPE_ACCEL_GYRO) {
                    if ((sensordataf.type == SENSOR_TYPE_GYROSCOPE && sensordataf.timestamp - last_gyro_timestamp > raw_data_interval_ns)
                     || (sensordataf.type == SENSOR_TYPE_ACCELEROMETER && sensordataf.timestamp == last_gyro_timestamp)) {
                        sensor_raw_data_save_buf((uint64_t)pmic_rtc_get_utc_sec(), sensordataf.timestamp, sensordataf.type, sensordataf.x, sensordataf.y, sensordataf.z);
                        if (sensordataf.type == SENSOR_TYPE_GYROSCOPE) {
                           last_gyro_timestamp = sensordataf.timestamp;
                        }
                    }
                }
            }
#endif

#endif
        }
#ifdef ALGO_SUPPORT_STEP_FUNC
        else if (dev->tag == TAG_GYRO) {
            sensordataf.type = (sensor_type_t)(points->axis);
            sensordataf.timestamp = points->timestamp;
            sensordataf.x = points->x;
            sensordataf.y = points->y;
            sensordataf.z = points->z;
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s gyro timestamp = %lld, x = %f, y = %f, z = %f", __func__, sensordataf.timestamp, sensordataf.x, sensordataf.y, sensordataf.z);
        }
        else if (dev->tag == TAG_STEP) {
            temp_step_data.axis = points->axis;
            temp_step_data.timestamp = points->timestamp;
            temp_step_data.idata = points->idata;
        }
#endif
#ifdef ALGO_SUPPORT_COMPASS_FUNC
        else if (dev->tag == TAG_MAG) {
            compass_raw_data.axis = points->axis;
            compass_raw_data.timestamp = points->timestamp;
            compass_raw_data.x = points->x;
            compass_raw_data.y = points->y;
            compass_raw_data.z = points->z;
        }
#endif
        /* 由于在for循环下执行points每次只能获取一组数据，无论sensor选择fifo模式或者polling模式，sensorhub_exec_callback_to_app函数的param3的值都默认传1 */
        else if (dev->tag == TAG_ALS) {
            item = get_sensor_item(Light);
            float fval; /* 后续输出debug */
            int newBackLightLevel = LightFilter_Update(points->ix, &fval);
            uint32_t backlight_updtae_delta_time = sensor_get_ms() - item->last_run;

            /* 当亮度等级发生改变时发送数据给mcu,ix为光感原始值，iy为转换的亮度等级mcu不需要再根据光感原始值判断亮度等级 */
            if ((newBackLightLevel != lastBackLightLevel) || (backlight_updtae_delta_time >= BACKLIGHT_LEVEL_UPDATE_PERIOD_THRESHOLD)) {
                lastBackLightLevel = newBackLightLevel;
                points->iy = newBackLightLevel;
                sensorhub_exec_callback_to_app(item, points, 1);
                item->last_run = sensor_get_ms();
            }
        }
        else if (dev->tag == TAG_BAROMETER) {
            memcpy(&sensordataf, points, sizeof(struct sensor_dat_point_t));
#ifdef SAVE_DATASET
            if (sensor_algo_fall_detection_need_barometer() == 1) {
                if (get_sensortype_allow_to_save_or_not((uint32_t)AsrFallDetect)) {
                    circular_dataset_add(&cir_dataset[FALL_BARO_DATA], &sensordataf, 1);
                    if (judge_save_buf_condition(FALL_BARO_DATA, CIRCULAR_DATASET_OPMODE_FULL_DISCARD)) {
                        save_dataset_buf_and_change_mode(FALL_BARO_DATA, AsrFallDetect, pmic_rtc_get_utc_sec());
                    }
                }
                else {
                    stop_saving_dataset((uint32_t)AsrFallDetect);
                }
            }
#endif
            item = get_sensor_item(cur_type_arr[0]);
            if (barometric_state && i == count - 1) {    //report last data.
                if (barometric_state == 1) {    //first cb.
                    sensorhub_exec_callback_to_app(item, points, 1);
                }
                else if ((barometric_state - 1) >= calc_downsample(dev, item)) {
                    sensorhub_exec_callback_to_app(item, points, 1);
                    barometric_state = 1;
                }
                barometric_state++;
            }
        }
        else if (dev->tag == TAG_PS) {
            item = get_sensor_item(Ps);
            sensorhub_exec_callback_to_app(item, points, 1);
        }
        else if (dev->tag == TAG_TEMPERATURE) {
            item = get_sensor_item(Temperature);
            sensorhub_exec_callback_to_app(item, points, 1);
        }
        else if (dev->tag == TAG_UV) {
            item = get_sensor_item(Uv);
            sensorhub_exec_callback_to_app(item, points, 1);
        }
        else if (dev->tag == TAG_3IN1) {
            item = get_sensor_item(_3in1);
            sensorhub_exec_callback_to_app(item, points, 1);
        }

        else if (dev->tag == TAG_ORIENTATION) {
            /* 获取硬件orientation的事件值赋值给变量,算法的api process获取到这个变量 */
#ifdef ALGO_SUPPORT_ORIENTATION_FUNC
            orientation_data.idata = points->idata;
#endif
        }
        else if (dev->tag == TAG_WAKEUP) {
#ifdef ALGO_SUPPORT_WAKEUP_FUNC
            wakeup_event.idata = points->idata;
            points->idata = 0; /* 由于wakeup是单次触发事件不会自动清零，这里要将dev->buf 中存放的数据清零 */
#endif
        }
#ifdef USE_VAD_SENSOR
        else if (dev->tag == TAG_VAD) {
            item = get_sensor_item(AsrVadRaw);
            sensorhub_exec_callback_to_app(item, points, 1);
        }
#endif
        for (k = 0; k < j; k++) {
            if (Accel == cur_type_arr[k]) {
                item = get_sensor_item(Accel);
                sensorhub_exec_callback_to_app(item, (struct sensor_dat_point_t *)(&sensordataf), 1);
            }
            else if (Gyro == cur_type_arr[k] && get_sensorhub_engineering_gyro_setting()) {
                item = get_sensor_item(Gyro);
                if (points->axis == TripleAxisGyroscope) {
                    sensorhub_exec_callback_to_app(item, points, 1);
                }
            }
            else if (Mag == cur_type_arr[k]) {
                item = get_sensor_item(Mag);
                sensorhub_exec_callback_to_app(item, points, 1);
            }
            else {}
            sensor_algo_process_func(cur_type_arr[k], &sensordataf, sizeof(struct sensor_dat_point_t));
        }
        points++;
    }

    return IOT_ERR_SUCCESS;
}

static int sensor_heartrate_data_input_algo_interface(SensorDevice *dev)
{
    SensorItemInfo *node;
    SensorType cur_type_arr = Invalid_;

    sensor_take_mutex(&dev->mutex);

    node = (SensorItemInfo *)sensor_ll_get_head(&(dev->algo_list));
    if (node) {
        cur_type_arr = node->type;
    }

    sensor_release_mutex(&dev->mutex);

    if (cur_type_arr == Invalid_) {
        return IOT_ERR_S_FAILURE;
    }

    sensor_algo_process_func(cur_type_arr, NULL, 0);

    return IOT_ERR_SUCCESS;
}

#ifdef ALGO_SUPPORT_STEP_FUNC
static void *common_step_sync_timer = NULL;/*Used to monitor whether the gsensor interrupt arrives normally */

/* 关闭common step sync定时器 */
static void common_step_sync_timer_stop(void)
{
    if (common_step_sync_timer) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "stop timer\n");
        sensor_stop_timer(common_step_sync_timer);
        sensor_delete_timer(common_step_sync_timer);
        common_step_sync_timer = NULL;
    }
}

/* timer定时器回调 */
static void common_step_sync_timer_callback(uint32_t param)
{
    (void)param;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "timer callback\n");

    /* 发消息通知sensorhub task立即取底层的计步上报
     * 会上报记录at once，并且会调用common_step_sync_timer_stop，删除到了期的timer。
     */
    send_event_to_sensorhub(EVENT_SENSORHUB_STEP_UPDATE, 0);
}

/* 定时任务周期对齐（time alignment）, 目前按ui订阅给的period=5ms，也就是运动时候，按5ms上报计算步频和健康灭屏10min上报记录dat文件两种动态切换 */
uint32_t align_to_period(uint32_t current_time, uint32_t period)
{
    if (period == 0) {
        // 订阅者设定步数的上报周期为0, 有计步就上报。为了节省功耗，订阅计步应该应该配置5000ms，3000ms等值。
        return 0;
    }

    uint32_t rem = current_time % period; //使用取余运算效率更高
    if (rem == 0) {
        return rem;
    }

    return period - rem; //严格对齐（推荐）希望任务在下一个周期边界触发。
}

uint32_t rtc_align_to_period(sensor_rtc_time cur_time, uint32_t period)
{
    uint32_t time = 0;

    if (period < 60 * 1000) {/*3*1000ms */
        time = cur_time.tm_sec * 1000;
    } else {  /*10*3600*1000ms */
        time = (cur_time.tm_min * 60 + cur_time.tm_sec) * 1000;
    }

    return align_to_period(time, period); //ms
}

static void common_step_sync_timer_create(uint32_t aligned_time)
{
    /* 上层如果period周期变了，强制会先删除timer在发起create timer，如果period没有变。上层发请求。timer的目标时间都是一样的。这里就不用重复建立timer */
    if (common_step_sync_timer == NULL) {
        sensor_create_timer(&common_step_sync_timer);
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "create and start timer aligned_time=%d\n", (int)aligned_time);
        sensor_start_timer(common_step_sync_timer, (void *)common_step_sync_timer_callback, NULL, aligned_time, 0);
    }
}
#endif

static void shub_exec_sound_recognition(rpc_shub_audio_info_t *info)
{
    if (!info) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s info is null",__func__);
        return;
    }

    if (!info->data) {
        free(info);
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s info->data is null",__func__);
        return;
    }
#ifdef ALGO_SUPPORT_SOUND_RECOGNITION_FUNC
    sensor_algo_process_func(AsrSoundRecog, (void *)info, info->data_size);
#endif
    free(info->data);
    free(info);
}

/*
 * case A: sensor request的订阅algo
 *         有sensortype，sensortag的格式的接口，request的订阅, 触发algo功能使能，
 *         sensor收到sensor数据，就algo计算algo有callback，实现异步shub 回调通知AP
 *         比如跌倒检测type=AsrFallDetect， 其对应的tag是TAG_ACCEL + TAG_GYRO， shub发现跌倒了以后。从这里异步上报给AP
 *         比如洗手检测gcc，如果TAG_ACCEL确认有洗手事件发生，从这里异步上报给AP
 */
void sensorhub_handle_sensordevice_data(SensorTag tag, SensorDevice *dev)
{
    int ret = 0;

    switch (tag) {
        case TAG_ACCEL:
        case TAG_STEP:
        case TAG_MAG:
        case TAG_GYRO:
        case TAG_ALS:
        case TAG_BAROMETER:
        case TAG_PS:
        case TAG_TEMPERATURE:
        case TAG_UV:
        case TAG_3IN1:
        case TAG_ORIENTATION:
        case TAG_WAKEUP:
        case TAG_VAD:
            ret = sensor_data_input_algo_interface(dev);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor data [%d] input step algo interface failed", tag);
            }
            break;
        case TAG_HEART:
        case TAG_SPO2:
        case TAG_RRI:
        case TAG_OFFBODY:
        case TAG_PRESSURE:
        case TAG_HRV:
        case TAG_GLU:
        case TAG_ME:
        case TAG_BP:
        case TAG_RR:
        case TAG_HR_LEAK:
        case TAG_HR_IR:
        case TAG_HR_BIO:
        case TAG_COMBINE:
            ret = sensor_heartrate_data_input_algo_interface(dev);
            if (ret) {
                sensor_control(dev, SENSOR_CTRL_FINISH_SYNC, NULL);
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor data [%d] input heart algo interface failed", tag);
            }
            break;
        default:
            break;
    }
}

/*
 * case B: 非sensor request的订阅的类型
 *         与algo无关，属于运行shub app内部的逻辑。不会调用算法数组上管理的哪些算法。不需要malloc，free 算法的接口。
 *         AP的rpc call我们额外封装的那些函数。
 *         AP rpc call shub运行一段逻辑后。shub通过这个task，发起rpc call 回复AP。
 *         比如AP亮屏rpc通知shub，shub立即把计步上报给AP
 */
void sensorhub_handle_event_type(uint32_t local_event, uint32_t value)
{
    switch (local_event) {
#ifdef ALGO_SUPPORT_STEP_FUNC
        case EVENT_SENSORHUB_STEP_UPDATE:
            /* 抬腕亮屏立马更新计步到上次，用异步消息机制解决多线程访问sensorhub task专有的资源，没有竞争，都sensorhub来处理 */
            common_algo_step_send_to_app_at_once();
            break;
        case EVENT_SENSORHUB_SYNC_TIMER_CREATE:
            common_step_sync_timer_create(value);
            break;
        case EVENT_SENSORHUB_SYNC_TIMER_STOP:
            common_step_sync_timer_stop();
            break;
        case EVENT_SENSORHUB_SYNC_STEP:
            common_sync_step_to_algo(value);
            break;
#endif
#ifdef SENSOR_HUB_APP
        case EVENT_SENSORHUB_TIMER_AWAKE_AP:
            shub_awake_ap();
            break;
#endif
#ifdef USE_CONFIG_24H_MONITOR
        case EVENT_SENSORHUB_SYNC_ONEDAY_SENSOR_DATA_TO_AP:
            wt_send_all_oneday_sensor_data();
            break;
        case EVENT_SENSORHUB_SYNC_ALL_DATA_TO_AP:
            wt_send_all_oneday_sensor_data();
            wt_report_buffer_data();
            break;
#endif
#ifdef CONFIG_ALG_SLEEP_INTEGRATION
        case EVENT_SENSORHUB_SYNC_SLEEP_DISPLAY_PAGE_TO_AP:
            flush_unsynced_sleep_data();
            break;
        case EVENT_SENSORHUB_SLEEP_SET_SYNCTIME:
            sensorhub_set_sleep_synctime(value);
            break;
        case EVENT_SENSORHUB_SLEEP_SHELL_CMD:
            sleep_execute_shell_cmd((sleep_cmd_type_t)value);
            break;
        case EVENT_SENSORHUB_SLEEP_UI_END:
            ui_out_of_sleep_event();
            break;
#endif
        case EVENT_SENSORHUB_RECEIVE_SOUND_DATA:
            rpc_shub_audio_info_t *audio_info = (rpc_shub_audio_info_t *)value;
            shub_exec_sound_recognition(audio_info);
            break;
        case EVENT_SENSORHUB_RRI_INTO_SLEEP_ALGO:
            sensor_algo_activity_recognizer_process_api(AsrActiRecog, (void *)(uintptr_t)value, 1);
            free((void *)(uintptr_t)value);
            break;
        case EVENT_SENSORHUB_SET_DIRECTION:
            /* reset AsrTilt、AsrDoubleTap、AsrGesreg算法避免调整gsensor轴向影响这些算法输出 */
            sensor_algo_reset_module_by_adjusts_gsensor_axis_direction();
            sensor_set_ui_rotate_degree_value(value);
            break;
        case EVENT_SENSORHUB_INIT_ALGO:
            sensor_algo_init_func(value);
            break;
        case EVENT_SENSORHUB_DEINIT_ALGO:
            sensor_algo_clean_up_func(value);
            break;
#ifdef CONFIG_HR
        case EVENT_SENSORHUB_EXECUTE_FACTORY_TEST:
            execute_sensor_factory_test(value);
            break;
#endif
#ifdef SENSOR_RAW_DATA_SAVE_ENABLE
        case EVENT_SENSORHUB_AG_RAW_DATA_OP:
            start_or_end_sensor_raw_data_save(value);
            break;
#endif
        default:
            break;
    }
}

#ifdef SENSOR_HUB_APP
int send_msg_to_sensorhub_task(sasos_msg_t *msg)
{
    return sasos_msg_send(msg, sensorhub_task_pid);
}

/* 算法的线程。如果shub需要callback AP，也只应该从这个task发起rpc call通知AP，比如洗手检测到了 */
void *sensorhub_task_function(void *arg)
{
    sensorhub_msg_t msg;
    SensorTag tag;
    SensorDevice *dev = NULL;
    uint32_t local_event = 0;
    uint32_t value = 0;

    (void)arg;
    sasos_msg_init_queue(sensorhub_msg, 64);

    while (1) {
        if (sasos_msg_receive((sasos_msg_t *)&msg)) {
            tag = (SensorTag)(msg.type);
            dev = (SensorDevice *)(msg.content.ptr);
            if (tag <= SENSOR_TAG_MAX) { /* 处理sensordevice发来的数据 */
                if (dev == NULL) {
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "rx sensor service task event NULL!");
                    continue;
                }

                if (get_shuting_down_flag()) {
                    break;
                }
                /* 通过request sensortype订阅的算法，回调走这里统一接口*/
                sensorhub_handle_sensordevice_data(tag, dev);
            }
            else { /* 处理event事件 SensorHub_Event_Tag */
                local_event = msg.type;
                value = msg.content.value;
                sensorhub_handle_event_type(local_event, value);
            }
        }
    }

    return NULL;
}

#else

static void sensor_hub_task(void *param)
{
    UI_EVENT ev;

    (void)param;
    SensorTag tag;
    SensorDevice *dev = NULL;
    uint32_t local_event = 0;
    uint32_t value = 0;
    TASK_HANDLE *current_task_handle = uos_get_current_task_handle();

    SENSOR_ASSERT(current_task_handle != NULL);

    while (1) {
        uos_wait_event(current_task_handle, &ev, UOS_WAIT_FOREVER);
#ifdef USE_SENSOR_DEBUG_RECORD
        last_time_sensor_h_task = get_today_current_sec_timestamps();
#endif
        if (ev.nEventId <= SENSOR_TAG_MAX) { /* 处理sensordevice发来的数据 */
            tag = (SensorTag)(ev.nEventId);
            dev = (SensorDevice *)ev.nParam1;
            if (dev == NULL) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "rx sensor service task event NULL!");
                continue;
            }

            if (get_shuting_down_flag()) {
                break;
            }
            sensorhub_handle_sensordevice_data(tag, dev);
        }
        else { /* 处理event事件 SensorHub_Event_Tag */
            local_event = ev.nEventId;
            value = ev.nParam1;
            sensorhub_handle_event_type(local_event, value);
        }
    }
}

#endif
/*
 * lv_gui_main.c invoke sensorhal_init_task to init sensor_item for each SensorType,
 * must before each uos which may subscribe request sensorType.
 * and create sensor_hub thread, 198 higher than gui_main.
 */
static void sensor_hub_init(void)
{
#ifdef SENSOR_HUB_APP
    sensorhub_task_pid = sasos_thread_create(sensorhub_task_stack, SENSORHUB_TASK_STACK_SIZE, SENSORHUB_TASK_PRIORITY, THREAD_CREATE_STACKTEST, sensorhub_task_function, NULL, "sensorhub");
    if (sensorhub_task_pid < 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensorhub create task failed!");
    }
    else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensorhub create task success!, pid = %d\n", sensorhub_task_pid);
    }
#else
    sensor_hub_task_handle = uos_create_task(sensor_hub_task,
                                             0,
                                             SENSOR_HUB_TASK_MSGQ_SIZE,
                                             SENSOR_HUB_TASK_STACK_SIZE,
                                             SENSOR_HUB_TASK_PRIORITY,
                                             "sensor_hub");
    if (sensor_hub_task_handle == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s task create failed!", __func__);
    }
#endif
}

#ifdef SENSOR_HUB_APP
static void sensorhub_register_activity_recognizer_external_ops(void)
{
#if defined(CONFIG_ALG_ACTIVITY_RECOGNIZER) || defined(CONFIG_ALG_ACTIVITY_RECOGNIZER_EPICAIGO)
    sensor_algo_activity_recognizer_external_ops_t ops = { 0 };

#ifdef USE_CONFIG_24H_MONITOR
    ops.handle_sleep_rri_event = lasting_24h_timer_handle_sleep_rri_event;
#endif
#ifdef SLEEP_INPUT_DATA_SAVE_ENABLE
    ops.get_sleep_input_data_flag = get_sensorhub_sleep_input_data_flag;
    ops.send_sleep_input_data = sensorhub_rpc_send_sleep_input_data;
#endif
    sensor_algo_activity_recognizer_register_external_ops(&ops);
#endif
}
#endif

void sensorhal_init_task(void)
{
#ifdef SENSOR_HUB_APP
    sensorhub_register_activity_recognizer_external_ops();
#endif
    sensorhub_interface_init();
#ifdef CONFIG_ALG_SLEEP_INTEGRATION
    sleep_init();
#endif
    sensor_hub_init();
#ifdef SAVE_DATASET
    //默认允许保存fall detection算法触发前后的sensor数据，采样时间为6s+30s
    start_saving_dataset(AsrFallDetect, 6, 30);
    //默认不保存double tap算法触发前后的sensor原始数据，可以使用shell cmd savedataset允许保存
    //start_saving_dataset(AsrDoubleTap, 2, 2);
#endif
#if USE_SAVE_ACC_TO_FILE
    save_acc_to_file_init();
#endif
#ifdef USE_CONFIG_24H_MONITOR
    init_hr_sensor_rb();
#endif
}

#ifdef SENSOR_HUB_APP
static void *sensorhub_monitor_timer;

#define SENSORHUB_MONITOR_PERIOD    (1000 * 60)    //1min

static void sensorhub_monitor_timer_callback(void *argv)
{
    (void)argv;
    send_event_to_sensorhub(EVENT_SENSORHUB_TIMER_AWAKE_AP, 0);
}

void sensorhub_start_monitor_timer(void)
{
    if (sensorhub_monitor_timer == NULL) {
        sensor_create_timer(&sensorhub_monitor_timer);
    }

    sensor_start_timer(sensorhub_monitor_timer, (void *)sensorhub_monitor_timer_callback, NULL, SENSORHUB_MONITOR_PERIOD, SENSORHUB_MONITOR_PERIOD);

}
#endif

static bool sensorhub_lcd_status = true;  // true means wakeup, false means sleep

void sensorhub_set_lcd_status(bool lcd_status)
{
    sensorhub_lcd_status = lcd_status;
}

bool sensorhub_get_lcd_status(void)
{
    return sensorhub_lcd_status;
}

static bool sensorhub_ambient_flag = false;  // true means ambient on, false means ambient off

void sensorhub_set_ambient_flag(bool flag)
{
    if (sensorhub_ambient_flag != flag) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s[%d] [%d -> %d]", __func__, __LINE__, sensorhub_ambient_flag, flag);
    }
    sensorhub_ambient_flag = flag;
}

bool sensorhub_get_ambient_flag(void)
{
    return sensorhub_ambient_flag;
}

static bool sensorhub_ambient_mode_enable = false;  // true means ambient on, false means ambient off

void sensorhub_set_ambient_mode_enable(bool enable)
{
    if (sensorhub_ambient_mode_enable != enable) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s[%d] [%d -> %d]", __func__, __LINE__, sensorhub_ambient_mode_enable, enable);
    }
    sensorhub_ambient_mode_enable = enable;
}

bool sensorhub_get_ambient_mode_enable(void)
{
    return sensorhub_ambient_mode_enable;
}

static bool health_steps_show_status = false;
bool sensorhub_set_health_steps_show_status(bool status)
{
    health_steps_show_status = status;

    return false;
}

bool sensorhub_get_health_steps_show_status(void)
{
    return health_steps_show_status;
}

static uint8_t current_sport_status;    //1:spporting, 0:no sport.

void sensor_update_sport_status_to_sensorhub(uint8_t status)
{
    current_sport_status = status;
}

uint8_t sensor_get_sport_status(void)
{
    return current_sport_status;
}

/* step detector算法是在step counter算法上增加的用于判断用户是否处于走路跑步的状态
 * 使能step detector算法上报更新walk status，可用于减少根据gps定位计算距离时产生的静止状态漂移
 * 1：使能step detector，0：不使能step detector
 */
static uint8_t step_detector_enable;
void sensor_set_step_detector_enable(uint8_t enable)
{
    step_detector_enable = enable;
}

uint8_t sensor_get_step_detector_enable(void)
{
    return step_detector_enable;
}

/* auto detect是ticmotion自动运动识别开关
 * 由于亮屏状态下点击开关auto detect必然打断睡眠，因此开关状态改变时可以重新初始化AsrActiRecog
 * 0：禁止运行activity recognizer cnn process，节省计算量
 * 1：根据is_sleeping状态判断是否运行activity recognizer cnn process
 */
static uint8_t auto_detect_enable;
void sensor_set_auto_detect_enable(uint8_t enable)
{
    auto_detect_enable = enable;
}

uint8_t sensor_get_auto_detect_enable(void)
{
    return auto_detect_enable ? JUDGE_ACTIVITY_CNN : FORBIDDEN_ACTIVITY_CNN;
}

/**
 * auto detect是ticmotion自动运动识别开关
 * 由于亮屏状态下点击开关acitivity recognizer enable必然打断睡眠，因此开关状态改变时可以重新初始化AsrActiRecog
 * 0：禁止运行activity recognizer cnn process，节省计算量
 * 1：根据is_sleeping状态判断是否运行activity recognizer cnn process
 */
static uint8_t activity_recognizer_enable;
void sensor_set_activity_recognizer_enable(uint8_t enable)
{
    activity_recognizer_enable = enable;
}

uint8_t sensor_get_activity_recognizer_enable(void)
{
    return activity_recognizer_enable ? JUDGE_ACTIVITY_CNN : FORBIDDEN_ACTIVITY_CNN;
}

/**
 * auto_pause_enable_for_bike是省电模式下（灭屏时batch设置为最大值30s）骑行运动需要提前唤醒mcu获取gnss数据进而实现自动暂停恢复的功能
 * enable 0：默认情况request ActiRecog，如ticmotion开关开启
 * enable 1：骑行运动并且需要在省电模式下自动暂停恢复，则在运动开始的时候重新request ActiRecog
 */
static uint8_t auto_pause_enable_for_bike;
void sensor_set_auto_pause_enable_for_bike(uint8_t enable)
{
    auto_pause_enable_for_bike = enable;
}

uint8_t sensor_get_auto_pause_enable_for_bike(void)
{
    return auto_pause_enable_for_bike;
}

static uint32_t swimming_poolLen_meter = 25; //unit: meter
void sensor_set_swimming_poolLen(uint32_t poolLen)
{
    swimming_poolLen_meter = poolLen;
}

uint32_t sensor_get_swimming_poolLen(void)
{
    return swimming_poolLen_meter;
}

#ifdef SAVE_DATASET
//生成随机数序列
uint32_t rand_xorshift32(uint32_t *state)
{
    uint32_t x = *state;

    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

//将随机数组成32位uuid，无连接符
void set_uuid_str(uint32_t utc_time)
{
    algo_timestamp = utc_time;

    uint8_t byte = 0;
    int i = 0;

    while (i < 16) {
        byte = rand_xorshift32(&utc_time) & 0xFF;
        sprintf(uuid_str + 2 * i, "%02x", byte);
        i++;
    }
    uuid_str[32] = '\0';
}

uint8_t get_sensortype_allow_to_save_or_not(uint32_t sensortype)
{
    return allow_save_sensortype[sensortype];
}

void set_sensortype_allow_to_save_or_not(uint32_t sensortype, uint8_t flag)
{
    allow_save_sensortype[sensortype] = flag;
}

SensorType get_sensortype_trigger_a_save(void)
{
    return sensortype_trigger_save;
}

void set_sensortype_trigger_a_save(SensorType sensortype)
{
    sensortype_trigger_save = sensortype;
}

void start_saving_dataset(uint32_t sensortype, uint32_t stime_before_cb, uint32_t stime_after_cb)
{
    if (sensortype == AsrFallDetect && cir_dataset[FALL_AG_DATA].buf == NULL && cir_dataset[FALL_BARO_DATA].buf == NULL) {
        split_index_for_ag = 0;
        split_index_for_baro = 0;
        split_times_for_after = stime_after_cb / stime_before_cb;
        if (stime_after_cb % stime_before_cb != 0) {
            split_times_for_after++;
        }
        uint32_t fall_ag_sampling_size = 50 * 2 * stime_before_cb * sizeof(sensor_data_t);      // 举例：stime_before_cb = 6, stime_after_cb = 30, 则数据量为50hz采样6s的gsensor+gyro数据, 50 * 6 * 2
        char *sensor_fall_ag_buf = (char *)malloc(fall_ag_sampling_size);
        circular_dataset_init(&cir_dataset[FALL_AG_DATA], CIRCULAR_DATASET_OPMODE_FULL_COVER, sensor_fall_ag_buf, fall_ag_sampling_size, sizeof(sensor_data_t));
        if (sensor_algo_fall_detection_need_barometer() == 1) {
            uint32_t fall_baro_sampling_size = 25 * 1 * stime_before_cb * sizeof(sensor_data_t);    // 举例：stime_before_cb = 6,则数据量为25hz采样6s的barometer数据，25 * 6
            char *sensor_fall_baro_buf = (char *)malloc(fall_baro_sampling_size);
            circular_dataset_init(&cir_dataset[FALL_BARO_DATA], CIRCULAR_DATASET_OPMODE_FULL_COVER, sensor_fall_baro_buf, fall_baro_sampling_size, sizeof(sensor_data_t));
        }
    }
    else if (sensortype == AsrDoubleTap && cir_dataset[DOUBLETAP_AG_DATA].buf == NULL) {
        uint32_t doubletap_ag_sampling_size = 50 * stime_before_cb * sizeof(sensor_data_t);  // 举例：sampling_time = 2,则数据量为50hz采样6s的gsensor, 50 * 2
        char *sensor_doubletap_ag_buf = (char *)malloc(doubletap_ag_sampling_size * sizeof(sensor_data_t));
        circular_dataset_init(&cir_dataset[DOUBLETAP_AG_DATA], CIRCULAR_DATASET_OPMODE_FULL_COVER, sensor_doubletap_ag_buf, doubletap_ag_sampling_size, sizeof(sensor_data_t));
    }

    set_sensortype_allow_to_save_or_not(sensortype, OPEN_TYPE);
}

void stop_saving_dataset(     uint32_t sensortype)
{
    if (sensortype == AsrFallDetect) {
        if (cir_dataset[FALL_AG_DATA].buf) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s() free FALL_AG_DATA buf %p", __func__, cir_dataset[FALL_AG_DATA].buf);
            free(cir_dataset[FALL_AG_DATA].buf);
            memset(&cir_dataset[FALL_AG_DATA], 0, sizeof(circular_dataset_t));
        }
        split_index_for_ag = 0;

        if (sensor_algo_fall_detection_need_barometer() == 1) {
            if (cir_dataset[FALL_BARO_DATA].buf) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s() free FALL_BARO_DATA buf %p", __func__, cir_dataset[FALL_BARO_DATA].buf);
                free(cir_dataset[FALL_BARO_DATA].buf);
                memset(&cir_dataset[FALL_BARO_DATA], 0, sizeof(circular_dataset_t));
            }
            split_index_for_baro = 0;
        }
    }
    else if (sensortype == AsrDoubleTap) {
        if (cir_dataset[DOUBLETAP_AG_DATA].buf) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s() free DOUBLETAP_AG_DATA buf %p", __func__, cir_dataset[DOUBLETAP_AG_DATA].buf);
            free(cir_dataset[DOUBLETAP_AG_DATA].buf);
            memset(&cir_dataset[DOUBLETAP_AG_DATA], 0, sizeof(circular_dataset_t));
        }
    }
}


bool judge_save_buf_condition(DATA_TYPE dat_type, cd_operation_mode_t mode)
{
    return cir_dataset[dat_type].opreation_mode == mode && circular_dataset_full(&cir_dataset[dat_type]);
}

void save_dataset_buf_and_change_mode(DATA_TYPE dat_type, SensorType sensortype, uint32_t utc_time)
{
    //shub的utc可能会比mcu侧utc要快1-2s，导致mcu侧保存data文件校验时间戳出错，所以这里暂时手动给shub的utc减慢3s
    uint32_t from_time = utc_time;
    uint32_t to_time = from_time;
    uint32_t mode = (uint32_t)cir_dataset[dat_type].opreation_mode;
    STATE_TYPE state = STATE_START;
    uint32_t read_size = circular_dataset_avail(&cir_dataset[dat_type]);
    uint32_t data_size = cir_dataset[dat_type].data_size * read_size;

    char *dummy_buf = (char *)memalign(CACHELINE_SIZE, CACHELINE_ALIGN_UP(data_size));

    if (!dummy_buf) {
        return;
    }
    memset(dummy_buf, 0, data_size);

    circular_dataset_get(&cir_dataset[dat_type], (void *)dummy_buf, read_size);

    if (dat_type == FALL_AG_DATA && mode == CIRCULAR_DATASET_OPMODE_FULL_DISCARD) {
        split_index_for_ag++;
    }
    if (dat_type == FALL_BARO_DATA && mode == CIRCULAR_DATASET_OPMODE_FULL_DISCARD) {
        split_index_for_baro++;
    }

    if (dat_type == FALL_AG_DATA) {
        if (mode == CIRCULAR_DATASET_OPMODE_FULL_COVER) {
            state = STATE_START;
        }
        else if (split_index_for_ag == split_times_for_after && mode == CIRCULAR_DATASET_OPMODE_FULL_DISCARD) {
            state = STATE_END;
        }
        else {
            state = STATE_MIDDLE;
        }
    }

    if (dat_type == FALL_BARO_DATA) {
        if (mode == CIRCULAR_DATASET_OPMODE_FULL_COVER) {
            state = STATE_START;
        }
        else if (split_index_for_baro == split_times_for_after && mode == CIRCULAR_DATASET_OPMODE_FULL_DISCARD) {
            state = STATE_END;
        }
        else {
            state = STATE_MIDDLE;
        }
    }

    if (dat_type == DOUBLETAP_AG_DATA) {
        if (mode == CIRCULAR_DATASET_OPMODE_FULL_COVER) {
            state = STATE_START;
        }
        else if (mode == CIRCULAR_DATASET_OPMODE_FULL_DISCARD) {
            state = STATE_END;
        }
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "from %u to %u %u %u %u %u %u %u %u %u %u", from_time, to_time, (uint32_t)dat_type, (uint32_t)sensortype, mode, (uint32_t)state, read_size, data_size, split_index_for_ag, split_index_for_baro, split_times_for_after);

    sensorhub_rpc_send_dataset((uint32_t)dat_type, (uint32_t)sensortype, uuid_str, from_time, to_time, algo_timestamp, mode, (uint32_t)state, read_size, data_size, dummy_buf);

    memset((void *)(cir_dataset[dat_type].buf), 0, cir_dataset[dat_type].data_size * cir_dataset[dat_type].data_number);

    if (mode == CIRCULAR_DATASET_OPMODE_FULL_DISCARD) {
        if (dat_type == FALL_AG_DATA && split_index_for_ag == split_times_for_after) {
            split_index_for_ag = 0;
            cir_dataset[dat_type].opreation_mode = CIRCULAR_DATASET_OPMODE_FULL_COVER;
        }
        else if (dat_type == FALL_BARO_DATA && split_index_for_baro == split_times_for_after) {
            split_index_for_baro = 0;
            cir_dataset[dat_type].opreation_mode = CIRCULAR_DATASET_OPMODE_FULL_COVER;
        }
    }
    else if (cir_dataset[dat_type].opreation_mode == CIRCULAR_DATASET_OPMODE_FULL_COVER) {
        cir_dataset[dat_type].opreation_mode = CIRCULAR_DATASET_OPMODE_FULL_DISCARD;
    }

    free(dummy_buf);
    dummy_buf = NULL;
}

void trigger_save_fall_detection_sensor_data(uint32_t utc_time)
{
    if (judge_save_buf_condition(FALL_AG_DATA, CIRCULAR_DATASET_OPMODE_FULL_COVER)) {
        if ((sensor_algo_fall_detection_need_barometer() == 1 && judge_save_buf_condition(FALL_BARO_DATA, CIRCULAR_DATASET_OPMODE_FULL_COVER))
            || sensor_algo_fall_detection_need_barometer() == 0) {
            set_uuid_str(utc_time);
            save_dataset_buf_and_change_mode(FALL_AG_DATA, AsrFallDetect, utc_time);
            if (sensor_algo_fall_detection_need_barometer() == 1) {
                save_dataset_buf_and_change_mode(FALL_BARO_DATA, AsrFallDetect, utc_time);
            }
        }
    }
}
#endif

void sensorhub_execute_shell_cmd(uint8_t cmd)
{
    send_event_to_sensorhub(EVENT_SENSORHUB_SLEEP_SHELL_CMD, cmd);
}

void set_sensorhub_engineering_gyro_setting(uint32_t setting)
{
    engineering_gyro_setting = setting;
}

uint32_t get_sensorhub_engineering_gyro_setting(void)
{
    return engineering_gyro_setting;
}

#ifdef SLEEP_INPUT_DATA_SAVE_ENABLE
static uint32_t sleep_input_data_flag;

void set_sensorhub_sleep_input_data_flag(uint32_t flag)
{
    sleep_input_data_flag = flag;
#ifdef USE_CONFIG_24H_MONITOR
    if (flag) {
        lasting_24h_timer_handle_sleep_rri_event(1);
    }
    else {
        lasting_24h_timer_handle_sleep_rri_event(0);
    }
#endif
}

uint32_t get_sensorhub_sleep_input_data_flag(void)
{
    return sleep_input_data_flag;
}
#endif

#ifdef SENSOR_RAW_DATA_SAVE_ENABLE
void reset_raw_data_buf(void)
{
    if (raw_data_buf) {
        memset(raw_data_buf, 0, raw_data_buf_len * sizeof(sensor_raw_data_t));
        raw_data_index = 0;
    } else {
        //printf("%s[%d] raw_data_buf is NULL!", __func__, __LINE__);
    }
}

void sensor_raw_data_save_buf(uint64_t utc_time, uint64_t timestamp, uint32_t type, float x, float y, float z)
{
    if (raw_data_buf == NULL)
        return;

    if (raw_data_index < raw_data_buf_len) {
        // 传感器类型需要对应安卓标准协议规定的类型
        if (type == SENSOR_TYPE_ACCELEROMETER) {
            type = 1;
        }
        else if (type == SENSOR_TYPE_GYROSCOPE) {
            type = 4;
        }
        else {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%llu %llu %lu %f %f %f data type error!\n", utc_time, timestamp, type, x, y, z);
            return;
        }
        sensor_raw_data_t sensor_raw_data = {utc_time, timestamp, type, x, y, z};
        raw_data_buf[raw_data_index] = sensor_raw_data;
        raw_data_index++;
        // 如果buffer填满就直接rpc发出去
        if (raw_data_index == raw_data_buf_len) {
            sensorhub_rpc_send_ag_raw_data(raw_data_buf_len * sizeof(sensor_raw_data_t), (char *)raw_data_buf);
            reset_raw_data_buf();
        }
    }
}

void start_or_end_sensor_raw_data_save(uint32_t dummy_setting)
{
    raw_data_setting_t *setting = (raw_data_setting_t *)(uintptr_t)dummy_setting;
    if (setting == NULL)
        return;

    printf("%s[%d] [%lu %u %u %u %u] -> [%lu %u %u %u %u]\n", __func__, __LINE__,
                                               raw_data_setting.enable,
                                               raw_data_setting.raw_data_type,
                                               raw_data_setting.raw_data_rate,
                                               raw_data_setting.raw_data_len,
                                               raw_data_setting.data_path,
                                               setting->enable,
                                               setting->raw_data_type,
                                               setting->raw_data_rate,
                                               setting->raw_data_len,
                                               setting->data_path);

    if (setting->enable) {
        if (!raw_data_buf) {
            /**
             * 如果当前buf为NULL，并且enable为1，说明此时处于未分配内存的状态
             * 需要根据最新设置决策出buf len并malloc空间用于后续暂存数据
             * example:
             * setting->raw_data_len设置为1, 3axis数据每次中断来1组数据就上报ap, 6axis数据每次中断来2组数据就上报ap
             */
            if (setting->data_path == DATA_PATH_BLE_DIRECT) {
                if (setting->raw_data_type) {
                    raw_data_buf_len = 2 * setting->raw_data_len;
                } else {
                    raw_data_buf_len = setting->raw_data_len;
                }
            } else {
                if (setting->raw_data_type) {
                    raw_data_buf_len = 2 * RAW_DATA_BUF_LEN;
                } else {
                    raw_data_buf_len = RAW_DATA_BUF_LEN;
                }
            }
            printf("%s[%d] raw_data_buf_len %u \n", __func__, __LINE__, raw_data_buf_len);
            raw_data_buf = (sensor_raw_data_t *)memalign(CACHELINE_SIZE, CACHELINE_ALIGN_UP(raw_data_buf_len * sizeof(sensor_raw_data_t)));
            reset_raw_data_buf();
        }
        memcpy(&raw_data_setting, setting, sizeof(raw_data_setting_t));
    }
    else {
        if (raw_data_buf) {
            /* 如果当前buf不为NULL，需要释放buf空间，结束ag raw采集 */
            reset_raw_data_buf();
            free(raw_data_buf);
            raw_data_buf = NULL;
            raw_data_index = 0;
        }
        raw_data_setting.enable = setting->enable;
    }

    free(setting);
    setting = NULL;
}

void set_sensorhub_raw_data_setting(raw_data_setting_t *setting)
{
    if (setting->enable == raw_data_setting.enable)
        return;

    raw_data_setting_t *dummy_setting = (raw_data_setting_t *)malloc(sizeof(raw_data_setting_t));
    memcpy(dummy_setting, setting, sizeof(raw_data_setting_t));
    /* malloc/free/save都发消息让sensorhub task去做 */
    send_event_to_sensorhub(EVENT_SENSORHUB_AG_RAW_DATA_OP, (uint32_t)(uintptr_t)dummy_setting);
}

raw_data_setting_t get_sensorhub_raw_data_setting(void)
{
    return raw_data_setting;
}
#endif

#if USE_SAVE_ACC_TO_FILE

static void generate_filename(const char *prefix, int index, const char *extension, const char *mnt)
{
    if (index > 9999) {
        acc_filename = "NA.txt";
        return;
    }
    int length = strlen(mnt) + strlen(prefix) + strlen(extension) + 6;

    if (acc_filename == NULL) {
        acc_filename = (char *)malloc(sizeof(char) * length);
    }
    snprintf(acc_filename, length, "%s%s_%04d%s", mnt, prefix, index, extension);
}

/* one_file_max_size = 0 只保存一个文件*/
static void acc_write_buffer_to_multi_file(char *buffer, size_t length, const char *filename, uint64_t one_file_max_size)
{
    static int acc_index = 0;
    static uint64_t acc_onefile_length = 0;
    FILE_ID acc_fp;

    if ((acc_onefile_length >= one_file_max_size && one_file_max_size != 0) || acc_index == 0) {
        acc_onefile_length = 0;
        acc_index++;
        generate_filename(filename, acc_index, ".txt", "C:/");
    }

    acc_fp = FDI_fopen(acc_filename, "ab");
    if (acc_fp) {
        if (acc_file_storage_usage > ACC_ALL_FILE_MAX_SIZE) {
            printf("file size: %llu > MAX_SIZE, stop save\n", acc_file_storage_usage);
            FDI_fclose(acc_fp);
            return;
        }
    }
    else {
        printf("can not open file:%s\n", filename);
        return;
    }

    FDI_fwrite(buffer, length, 1, acc_fp);
    acc_onefile_length += length;
    acc_file_storage_usage += length;

    FDI_fclose(acc_fp);
}

static uint32_t save_acc_get_ringbuffer_data_size(const tsrb_t *rb)
{
    if (!rb) {
        return 0;
    }

    return tsrb_avail(rb);
}

#if SAVE_ACC_BIN_DATA
typedef struct {
    uint64_t timestamp;
    float x, y, z;
    uint32_t utc_time;
} save_acc_data_t;

static uint32_t save_acc_add_ringbuffer_data(tsrb_t *rb, sensor_data_t *acc, uint32_t utc_time)
{
    save_acc_data_t temp_acc_buffer;

    temp_acc_buffer.timestamp = acc->timestamp;
    temp_acc_buffer.x = acc->x;
    temp_acc_buffer.y = acc->y;
    temp_acc_buffer.z = acc->z;
    temp_acc_buffer.utc_time = utc_time;

    int ret = 0;

    if (!rb) {
        return ret;
    }

    if (tsrb_full(rb)) {
        // missing_log_cnt++;
        return ret;
    }

    ret = tsrb_add(rb, (const char *)(&temp_acc_buffer), sizeof(save_acc_data_t));

    return ret;
}
#else
static uint32_t save_acc_add_ringbuffer_data(tsrb_t *rb, sensor_data_t *acc, uint32_t utc_time)
{
    uint8_t len = 0;
    char temp_acc_buffer[ACC_MAX_STRING_LENGTH];

    len = snprintf(temp_acc_buffer, ACC_MAX_STRING_LENGTH, "> %lld %f %f %f %u\n", (uint64_t)(acc->timestamp / 1e6), acc->x, acc->y, acc->z, utc_time);

    int ret = 0;

    if (!rb) {
        return ret;
    }

    if (tsrb_full(rb)) {
        // missing_log_cnt++;
        return ret;
    }

    ret = tsrb_add(rb, (const char *)temp_acc_buffer, len);

    return ret;
}
#endif

static uint32_t save_acc_get_ringbuffer_data(tsrb_t *rb, char *data, uint32_t len)
{
    if (!rb) {
        return 0;
    }

    return tsrb_get(rb, (char *)data, len);
}

static int save_acc_get_data_direct(uint32_t len)
{
    uint32_t get_len = save_acc_get_ringbuffer_data(acc_tsrb, acc_get_buf, len);

    acc_write_buffer_to_multi_file(acc_get_buf, get_len, "acc", ACC_ONE_FILE_MAX_SIZE);

    return 0;
}

static void save_acc_to_file_send_event(void)
{
    if (acc_file_task_handle) {
        uint32_t *event = (uint32_t *)lv_mem_alloc(sizeof(uint32_t));
        Hal_Send_Message((TASK_ID)acc_file_task_handle, (void *)event);
    }
}

static void save_acc_to_file_task(void *para)
{
    uint32_t *event;
    TASK_ID current_task_handle = (TASK_ID)uos_get_current_task_handle();

    if (current_task_handle == NULL) {
        return;
    }

    while (1) {
        event = (uint32_t *)Hal_Receive_Message((TASK_ID)current_task_handle, TRUE);

        uint32_t len = save_acc_get_ringbuffer_data_size(acc_tsrb);

        if (len >= ACC_RB_TRIGGER_POINT) {
            int ret = save_acc_get_data_direct(len);
        }

        Hal_Mem_Free(event);
    }
}

static uint32_t save_acc_to_file_process(sensor_data_t *acc, uint32_t utc_time)
{
    if (acc->timestamp > 60000000000) { // 开机等一分钟再打印
        save_acc_add_ringbuffer_data(acc_tsrb, acc, utc_time);
        save_acc_to_file_send_event();
        return 0;
    }

    return 1;
}

static void save_acc_to_file_init(void)
{
    acc_file_task_handle = uos_create_task(save_acc_to_file_task,
                                           0,
                                           SENSOR_HUB_TASK_MSGQ_SIZE,
                                           SENSOR_HUB_TASK_STACK_SIZE,
                                           SENSOR_HUB_TASK_PRIORITY - 1,
                                           "save_acc_to_file");
    if (acc_file_task_handle == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s acc_file_task_handle create failed!", __func__);
    }

    if (acc_tsrb == NULL) {
        acc_tsrb = lv_mem_alloc(sizeof(tsrb_t));
        memset(acc_tsrb, 0, sizeof(acc_tsrb));
    }

    if (acc_ringbuffer == NULL) {
        acc_ringbuffer = lv_mem_alloc(ACC_RB_SIZE);
        memset(acc_ringbuffer, 0, sizeof(acc_ringbuffer));
        tsrb_init(acc_tsrb, (char *)acc_ringbuffer, ACC_RB_SIZE);
    }

    if (acc_get_buf == NULL) {
        acc_get_buf = lv_mem_alloc(ACC_RB_TRIGGER_POINT);
    }
    else {
        sensor_ll_mem_free(acc_get_buf);
        acc_get_buf = lv_mem_alloc(ACC_RB_TRIGGER_POINT);
    }
}

#if 0
static void save_acc_to_file_clean_up(void)
{
    if (acc_tsrb != NULL) {
        sensor_ll_mem_free(acc_tsrb);
        acc_tsrb = NULL;
    }

    if (acc_ringbuffer) {
        sensor_ll_mem_free(acc_ringbuffer);
        acc_ringbuffer = NULL;
    }

    if (acc_get_buf) {
        sensor_ll_mem_free(acc_get_buf);
        acc_get_buf = NULL;
    }
}
#endif
#endif
