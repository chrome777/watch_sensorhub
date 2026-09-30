#ifdef CONFIG_ALG_SLEEP_INTEGRATION
#ifndef SLEEP_H
#define SLEEP_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "sensor.h"
#include "sleep_manager.h"
#include "sensorhub_private.h"

/**********************
*  STATIC PROTOTYPES
**********************/

/*********************
*      INCLUDES
*********************/

/*********************
*      DEFINES
*********************/

#define SLEEP_MAX_PERIODS 21                    // 一天睡眠最多不会超过21段
#define SLEEP_AWAKE_DEEPSLEEP_MAX_TIME  5400    //1.5hour, if awake or deepsleep keep more than 1.5h,it is invalid
#define SEC_IN_ONE_DAY                  (86400)
#define SLEEP_UPDATE_1_MIN              (60)    //3 MIN
#define SLEEP_MAX_CNT    100
#define MAX_SLEEP_SEGMENTS 5                    // 一天最多支持5段睡眠（可调整）

#define TIMESTAMP_2_DATETIME(second, date)      seconds_to_time(second, date)
#ifndef CB_FUNC
typedef void (*CB_FUNC)(void *para);
#endif

/**********************
*      TYPEDEFS
**********************/
typedef struct {
    uint32_t timestamp; // 状态发生时间，单位为秒（Unix 时间戳）
    uint32_t state;     // 当前时间点的睡眠状态
} sleep_state_point_t;

typedef enum {
    SLEEP_STATUS_NONE = 0,
    SLEEP_STATUS_SLEEPING,
    SLEEP_STATUS_COMPLETE,
    SLEEP_STATUS_INVALID,   //sleep time less than 1 hour
} SLEEP_STATUS_T;

typedef enum {
    UN_FINISHED_SLEEP       = 0,
    FINISHED_SLEEP          = 1,
    INVALID_FINISHED_SLEEP  = 2 //case: 深睡超过1.5小时结束睡眠。且这段睡眠无效
} SLEEP_FINISH_TYPE_T;

typedef enum {
    NONE_SLEEP_TIME     = 0,
    NAP_SLEEP_TIME      = 1,
    NIGHT_SLEEP_TIME    = 2
} SLEEP_TIME_TYPE_T;

typedef struct {
    uint8_t monitor_on_off;
    uint8_t sleep_target;
    uint8_t ideal_time_en;
    uint8_t start_hour;
    uint8_t start_min;
    uint8_t end_hour;
    uint8_t end_min;
} __packed sleep_setting_info_t;

/**********************
* GLOBAL PROTOTYPES
**********************/

/* nvm 判断配置是不是开了睡眠检测 */
bool monitor_is_on(void);

/* 判读睡眠是不是结束的时间 */
uint32_t get_sleep_awake_as_sleep_time(uint32_t illegal_sleep_state_timestamp);


void sleep_array_buffer_init(void);
void add_data_timestamp_to_sleep_array(uint32_t type, uint64_t timestamp);

uint32_t get_awake_duration(void);
uint32_t get_rem_duration(void);
uint32_t get_light_sleep_duration(void);
uint32_t get_deep_sleep_duration(void);
uint32_t get_t_sleep_start_time(void);
uint32_t get_t_sleep_end_time(void);
// sleep_cycle_t *get_sleep_real_cycle(void);
sleep_setting_info_t *get_sleep_set_info(void);

void reset_last_time_postureval(void);
bool wt_update_motion_state(struct sensor_dat_point_t *points);
void save_sleep_summary_record(uint32_t data, uint32_t timestamp);
void save_active_posture_data_task(uint32_t data, uint32_t timestamp);
bool sleep_start_permit_get(void);
void sleep_start_permit(bool status);


/* cmd */
typedef enum {
    SLEEP_CMD_INIT = 0,         // 初始化算法
    SLEEP_CMD_START,            // 开始算法运算
    SLEEP_CMD_STOP,             // 停止算法运算
    SLEEP_CMD_RESET,            // 重置算法状态
    SLEEP_CMD_SET_PARAM,        // 设置参数
    SLEEP_CMD_GET_STATUS,       // 获取当前结果
    SLEEP_CMD_FEED_DATA,        // 输入数据（如心率/加速度）
    SLEEP_CMD_FAKE_DATA,
    SLEEP_CMD_GET_DATA,
    SLEEP_CMD_SHOW_DATA,
    SLEEP_CMD_SHOW_SHUB_DATA,
} sleep_cmd_type_t;

bool falcon_sensorhub_sensor_data_test_flag_get(void);
void sleep_execute_shell_cmd(sleep_cmd_type_t cmd);
uint32_t align_to_minute(uint32_t utc_seconds);
sleep_error_t get_sleep_data_ptr(rpc_shub_sleep_data_t *sleep_data);
void send_sleep_data_to_ap(void);
int sensorhub_sync_sleep_data_during_setup(rpc_shub_sleep_data_t *sleep_data);
void terminate_sleep_on_low_battery_or_shutdown(void);
void set_sleep_set_info(sleep_setting_info_t *info);
void set_sleep_set_monitor_on_off(uint32_t on_or_off);
void ui_out_of_sleep_event(void);
void check_sleep_data_update(void);
bool is_sleep(void);
void sensorhub_sync_sleep_param(sleep_param_t *sleep_param);

#ifdef __cplusplus
} /* extern "C" */
#endif
#endif
#endif
