#ifndef __SENSORHUB_INIT_H__
#define __SENSORHUB_INIT_H__

#include "sensor.h"
#include "component/include/circular_dataset.h"

#ifdef __cplusplus
extern "C" {
#endif

//typedef void (*Sensor_Response_Callback)(void);
/* 目前gsensor与gyro设定的fifo water level值最大是30组数据，若gsensor与gyro的数据同时打开则一次产生60组数据
   设定GSENSOR_FIFO_MAX为128正常情况下不会造成buf溢出。
 */
//#define GSENSOR_FIFO_MAX    128//256
#define ALS_SENSOR_FIFO_MAX 32

#define MAX_SENSOR_TAG_CNT    3

typedef struct {
    sensor_ll_t subscribe_cb_list; /* a SensorType_Mini can be subscribed by multiple ui apps */
    tsrb_t  *rb;
    size_t rb_min_size;
    uint32_t period;
    uint64_t last_run; /*sensor_get_ms() , u64 */
    sensor_mutex_t mutex;
    uint16_t type;
    uint8_t ref_count;
} Sensor_Item;

typedef struct {
    Sensor_Callback callback;
    uint32_t request_item; /* other param for drv, currently not used */
    /* info, subscriber can has different info */
    uint32_t odr;
    size_t fifo_max;
    uint32_t always_on_flag;
    uint16_t type;
} Sensor_Request_Info;

#if 0
typedef struct {
    lv_ll_t sensor_list;
    SensorType type;
    uint8_t mutex;
    uint8_t ref_count;
} Sensor_Item;
#endif

#if 0
typedef struct {
    void *algo_;
    SensorType type;
    uint8_t mutex;
    uint8_t ref_count;
} AlgoInfo;
#endif

#ifdef SAVE_DATASET
enum {
    CLOSE_TYPE = 0,
    OPEN_TYPE,
    MANUAL_TRIGGER_TYPE,
};
typedef uint8_t SAVE_CMD_FLAG_TYPE;

typedef enum {
    FALL_AG_DATA,
    FALL_BARO_DATA,
    DOUBLETAP_AG_DATA,
    DATA_MAX
} DATA_TYPE;

typedef enum {
    STATE_START = 0,    // 起始数据状态
    STATE_MIDDLE,       // 中间数据状态
    STATE_END           // 结束数据状态
} STATE_TYPE;

#endif

/* 定义给sensorhub task处理的event */
typedef enum {
    EVENT_SENSORHUB_UNDEFINED = SENSOR_TAG_MAX,
    EVENT_SENSORHUB_STEP_UPDATE,/* 为了更新计步，不是作为sensordevice的tag使用*/
    EVENT_SENSORHUB_SYNC_TIMER_CREATE,
    EVENT_SENSORHUB_SYNC_TIMER_STOP,
    EVENT_SENSORHUB_SYNC_STEP,
#ifdef SENSOR_HUB_APP
    EVENT_SENSORHUB_TIMER_AWAKE_AP,
#endif
    EVENT_SENSORHUB_SYNC_ONEDAY_SENSOR_DATA_TO_AP,
    EVENT_SENSORHUB_SYNC_ALL_DATA_TO_AP,
    EVENT_SENSORHUB_SYNC_SLEEP_DISPLAY_PAGE_TO_AP,
    EVENT_SENSORHUB_SLEEP_SET_SYNCTIME,
    EVENT_SENSORHUB_SLEEP_SHELL_CMD,
    EVENT_SENSORHUB_SLEEP_UI_END,
    EVENT_SENSORHUB_RECEIVE_SOUND_DATA,
    EVENT_SENSORHUB_RRI_INTO_SLEEP_ALGO,
    EVENT_SENSORHUB_SET_DIRECTION,
    EVENT_SENSORHUB_INIT_ALGO,
    EVENT_SENSORHUB_DEINIT_ALGO,
    EVENT_SENSORHUB_AG_RAW_DATA_OP,
    EVENT_SENSORHUB_EXECUTE_FACTORY_TEST,
} SensorHub_Event_Tag;

void sensor_type_remap_to_sensor_tag(SensorType type, SensorTag tag);
void sensor_type_unremap(SensorType type);
void sensor_type_convert_to_remap_tag(SensorType type, SensorTag *tag);
int sensor_type_is_remap(SensorType type);
uint8_t get_need_sensor_tag_count(SensorType type);
void sensor_type_convert_to_sensor_tag(SensorType type, SensorTag *tag);
SensorTag get_sensor_tag_by_sensor_type(SensorType type);
Sensor_Item *get_sensor_item(SensorType type);
uint8_t get_sensor_item_ref_count(SensorType type);
void sensor_item_ref_count_increase(SensorType type);
void sensor_item_ref_count_reduce(SensorType type);
void sensor_item_exec_callback(Sensor_Item *item);
uint64_t sensor_item_get_delta_time(uint64_t cur_run_time, uint64_t last_run_time);
void add_algo_data_to_ring_buf(Sensor_Item *item, char *data, size_t data_len);

#ifdef SAVE_DATASET
void start_saving_dataset(uint32_t sensortype, uint32_t stime_before_cb, uint32_t stime_after_cb);
void stop_saving_dataset(   uint32_t sensortype);
void set_uuid_str(uint32_t utc_time);
uint8_t get_sensortype_allow_to_save_or_not(uint32_t sensortype);
void set_sensortype_allow_to_save_or_not(uint32_t sensortype, uint8_t flag);
SensorType get_sensortype_trigger_a_save(void);
void set_sensortype_trigger_a_save(SensorType sensortype);
bool judge_save_buf_condition(DATA_TYPE dat_type, cd_operation_mode_t mode);
void save_dataset_buf_and_change_mode(DATA_TYPE dat_type, SensorType sensortype, uint32_t utc_time);
void trigger_save_fall_detection_sensor_data(uint32_t utc_time);
#endif

#ifdef SLEEP_INPUT_DATA_SAVE_ENABLE
void set_sensorhub_sleep_input_data_flag(uint32_t flag);
uint32_t get_sensorhub_sleep_input_data_flag(void);
#endif

#ifdef SENSOR_RAW_DATA_SAVE_ENABLE
typedef enum {
    RAW_DATA_TYPE_ACCEL = 0,
    RAW_DATA_TYPE_ACCEL_GYRO,
    RAW_DATA_TYPE_MAX
} RAW_DATA_TYPE;

/* raw data path */
#define DATA_PATH_FILE_UPLOAD  (0) // 写入文件并后台上传
#define DATA_PATH_BLE_DIRECT   (1) // 直接通过蓝牙发送
#define RAW_DATA_BUF_LEN 200

typedef struct __attribute__((packed)) {
    uint32_t enable;
    uint16_t raw_data_type;
    uint16_t raw_data_rate;
    uint16_t raw_data_len;
    uint16_t data_path;
} raw_data_setting_t;

void reset_raw_data_buf(void);
void sensor_raw_data_save_buf(uint64_t utc_time, uint64_t timestamp, uint32_t type, float x, float y, float z);
void start_sensor_raw_data_save(void);
void end_sensor_raw_data_save(void);
void set_sensorhub_raw_data_setting(raw_data_setting_t *setting);
raw_data_setting_t get_sensorhub_raw_data_setting(void);
#endif

void set_sensorhub_engineering_gyro_setting(uint32_t setting);
uint32_t get_sensorhub_engineering_gyro_setting(void);

bool sensor_send_event_to_sensorhub(SensorDevice *dev);
bool send_event_to_sensorhub(uint8_t event_type, uint32_t para1);

#ifdef USE_SENSOR_DEBUG_RECORD
uint32_t get_last_time_sensor_h_task(void);
#endif

void sensor_update_sport_status_to_sensorhub(uint8_t status);
uint8_t sensor_get_sport_status(void);

void sensor_set_step_detector_enable(uint8_t status);
uint8_t sensor_get_step_detector_enable(void);

void sensor_set_auto_detect_enable(uint8_t enable);
uint8_t sensor_get_auto_detect_enable(void);

void sensor_set_activity_recognizer_enable(uint8_t enable);
uint8_t sensor_get_activity_recognizer_enable(void);

void sensor_set_auto_pause_enable_for_bike(uint8_t enable);
uint8_t sensor_get_auto_pause_enable_for_bike(void);

void sensor_set_swimming_poolLen(uint32_t poolLen);
uint32_t sensor_get_swimming_poolLen(void);

void sensorhub_execute_shell_cmd(uint8_t cmd);

int sensorhub_interface_open_sensor(SensorItemInfo item_info);
int sensorhub_interface_close_sensor(SensorItemInfo item_info);
void sensorhub_interface_init(void);
void sensorhal_init_task(void);
#ifdef SENSOR_HUB_APP
void sensorhub_start_monitor_timer(void);
#endif

#ifdef ALGO_SUPPORT_ORIENTATION_FUNC
/* 提供函数供其他c文件调用获取rotate角度值避免使用extern */
struct sensor_dat_point_t *get_orientation_data(void);
#endif

#ifdef ALGO_SUPPORT_WAKEUP_FUNC
struct sensor_dat_point_t *get_wakeup_event(void);
#endif

/* 根据光感sensor不同设置不同的阈值范围 */
void set_light_thresholds(int *level, int len);

/* 根据sensor不同设置不同的迟滞宽度 */
void set_backlight_level_hys(int hys);

uint32_t align_to_period(uint32_t current_time, uint32_t period);
uint32_t rtc_align_to_period(sensor_rtc_time cur_time, uint32_t period);

#ifdef __cplusplus
}
#endif

#endif
