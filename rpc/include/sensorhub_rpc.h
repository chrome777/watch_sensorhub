#ifndef __SENSORHUB_RPC_H__
#define __SENSORHUB_RPC_H__

#include "sasos.h"
#include "sensor_types.h"
#include "sensor_service.h"
#include "sensorhub_common_interface.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 参考 sasos的rpc_call-> sas_mux_send_frame() 对每个字符的转义的要求。会动态增加更多字符给ipc发出去，所以下面按最差的情况估算rpc call能发出去的数据量最大limit
 *
 * 传给rpc_call的数据长度data_len。
 * 1. rpc call 级别的栈：  size_t req_sz = sizeof(rpc_request_t) + in_bytes < SAS_MUX_MEMB_SIZE;
 * 2. sas_mux_send_frame级别的栈： char memb[SAS_MUX_MEMB_SIZE = 1024];
 *
 *    memb转义后生出来的len不可以超过1024+4， 所以能支持的有效数据len <= (sizeof(memb) - overhead) / 2
 *    frame_type == 0:   (1024+4 - 2) / 2 = 513
 *    frame_type != 0:   (1024+4 - 4) / 2 = 512
 * 所以req_sz < 512
 *     in_bytes < SHUB_RPC_COPY_MAX_SIZE = 512 - sizeof(rpc_request_t)
 *
 * RPC COPY模式最大业务数据长度 rpc.h
 * #define SHUB_RPC_COPY_MAX_SIZE      (SAS_MUX_MEMB_SIZE - sizeof(rpc_request_t)) //发rpc call，用这个宏比较。
 * #define SHUB_RPC_REPLY_MAX_SIZE     (SAS_MUX_MEMB_SIZE - sizeof(rpc_reply_t))   //reply 需要按这个宏比较。
 *
 * data 在 rpc_reply_t 中的偏移之后，还剩多少字节可用
 * #define SHUB_RPC_REPLY_DATA_MAX_LEN      (SHUB_RPC_REPLY_MAX_SIZE - offsetof(rpc_reply_t, reply_data.data))
 */

#define RPC_SEND_STRUCT_DATA(rpc, func, pReq, type, data, len, mode, pFunc_ret) \
    rpc_send_struct_with_data(                    \
        rpc, func,                                 \
        pReq,                                    \
        offsetof(type, in_data),                   \
        offsetof(type, data),                      \
        data, len, mode,                           \
        pFunc_ret, sizeof(*(pFunc_ret)))


/*
 * 通用RPC数据接收宏，兼容不同结构体布局。
 * 有in_data成员时，使用offsetof(type, in_data)作为固定头长度；
 * 无in_data成员时，使用sizeof(type)作为固定头长度。
 * 数据指针和长度成员通过ptr、len指定。
 */
#define RPC_RECV_STRUCT_DATA(req, type, header, ptr, len, result) \
    rpc_recv_struct_with_data(                                   \
        (req)->func_id,                                          \
        (req)->in_data,                                          \
        (req)->in_bytes,                                         \
        (header),                                                \
        offsetof(type, ptr),                                     \
        offsetof(type, len),                                     \
        (result))

typedef struct {
    void *data;
    uint32_t data_size;
    int is_inline;
} rpc_recv_data_t;

typedef enum {
    /* RPC server */
    SENSORHUB_RPC_GET_SENSOR_SUPPORTS = SENSORHUB_RPC_START,
    SENSORHUB_RPC_REQUSET_SENSOR_TYPE,              /* 1 */
    SENSORHUB_RPC_RELEASE_SENSOR_TYPE,              /* 2 */
    SENSORHUB_RPC_EXEC_SENSOR_CALIBRATION,          /* 3 */
    SENSORHUB_RPC_SEND_CALIBRATION_DATA,            /* 4 */
    SENSORHUB_RPC_SEND_LOW_POWER_TEST_INFO,         /* 5 */
    SENSORHUB_RPC_REQUEST_WEAR_STATUS,              /* 6 */
    SENSORHUB_RPC_GET_WEAR_CHECK_ENABLE,            /* 7 */
    SENSORHUB_RPC_HR_SENSOR_FACTORY_TEST,           /* 8 */

    SENSORHUB_RPC_SYNC_LCD_STATUS,                  /* 9 */
    SENSORHUB_RPC_SYNC_SPORT_STATUS,                /* 10 */
    SENSORHUB_RPC_SYNC_STEP_SHOW_STATUS,            /* 11 */
    SENSORHUB_RPC_SYNC_WORK_MODE,                   /* 12 */
    SENSORHUB_RPC_SYNC_BODY_INFO,                   /* 13 */
    SENSORHUB_RPC_SYNC_STEP_DETECTOR_ENABLE,        /* 14 */
    SENSORHUB_RPC_SYNC_USB_STATE,                   /* 15 */
    SENSORHUB_RPC_EXEC_SHUTDOWN,                    /* 16 */    /* 关机： normal或者省电模式watch_lite, AP 发rpc_call_1，shut嵌套发rpc_call_2先同步计步数到AP，再reply1，AP才退出rpc_call_1 */
    SENSORHUB_RPC_REQUEST_SUPPORT_MODE,             /* 17 */
    SENSORHUB_RPC_SYNC_UI_DISPLAY_DIRECTION,        /* 18 */
    SENSORHUB_RPC_SYNC_SAVE_CMD,                    /* 19 */
    SENSORHUB_RPC_SET_24H_ATTRIBUTE,                /* 20 */
    SENSORHUB_RPC_REPORT_ONEDAY_SENSOR_DATA,        /* 21 */
    SENSORHUB_RPC_RESET_ONEDAY_SENSOR_DATA,         /* 22 */
    SENSORHUB_RPC_REQUEST_ALL_SENSOR_DATA,          /* 23 */
    SENSORHUB_RPC_REQUEST_ALL_SENSOR_ONEDAY_DATA,   /* 24 */
    SENSORHUB_RPC_REQUEST_ALL_SENSOR_RESULT_DATA,   /* 25 */
    SENSORHUB_RPC_CONVEY_SHELL_CMD,                 /* 26 */
    SENSORHUB_RPC_SLEEP_UI_END_EVENT,               /* 27 */
    SENSORHUB_RPC_SYNC_SLEEP_SETTING,               /* 28 */
    SENSORHUB_RPC_GET_SLEEP_DISPLAY_PAGE,           /* 29 */
    SENSORHUB_RPC_SYNC_SLEEP_FRAME_DURING_STARTUP,  /* 30 */
    SENSORHUB_RPC_SYNC_STEPS,                       /* 31 */
    SENSORHUB_RPC_SYNC_AUTO_DETECT_ENABLE,          /* 32 */
    SENSORHUB_RPC_NEED_BAROMETER,                   /* 33 */
    SENSORHUB_RPC_SYNC_AUTO_PAUSE_ENABLE,           /* 34 */
    SENSORHUB_RPC_SEND_SOUND_DATA,                  /* 35 */
    SENSORHUB_RPC_SEND_STANDARD_AIR_PRESSURE,       /* 36 */
    SENSORHUB_RPC_SLEEP_INPUT_DATA_SETTING,         /* 37 */
    SENSORHUB_RPC_SYNC_RAW_DATA_SETTING,            /* 38 */
    SENSORHUB_RPC_ENGINEERING_GYRO_SETTING,         /* 39 */
    SENSORHUB_RPC_SYNC_SLEEP_PARAM_DURING_STARTUP,  /* 40 */
    SENSORHUB_RPC_SET_PRESSURE_THRESHOLD,           /* 41 */
    SENSORHUB_RPC_BLOOD_GLUCOSE_MODELING,           /* 42 */
    SENSORHUB_RPC_SYNC_SWIMMING_POOL_LENGTH,        /* 43 */
    SENSORHUB_RPC_EXEC_SENSOR_SELFTEST,             /* 44 */
    SENSORHUB_RPC_SET_PPG_MEASURE_HIGHEST,          /* 45 */
    SENSORHUB_RPC_SET_WEAR_CHECK_ENABLE,            /* 46 */
    SENSORHUB_RPC_SYNC_ACTIVITY_RECOGNIZER_ENABLE,  /* 47 */
    SENSORHUB_RPC_SYNC_AMBIENT_MODE_ENABLE,         /* 48 */
    SENSORHUB_RPC_SET_HEART_ABNORMAL_PARAM,         /* 49 */
    SENSORHUB_RPC_SEND_SLEEP_SYNC_TIME,             /* 50 */
    SENSORHUB_RPC_SYNC_SLEEP_END_DURING_STARTUP,    /* 51 */

    /* RPC client */
    SENSORHUB_RPC_MIDDLE        = 128,
    SENSORHUB_RPC_SEND_DATA_TYPE= SENSORHUB_RPC_MIDDLE,
    SENSORHUB_RPC_SAVE_COMPASS_CALIBRATION_DATA,    /* 129 */
    SENSORHUB_RPC_AWAKE_AP,                         /* 130 */
    SENSORHUB_RPC_NEED_SENSOR_POWER,                /* 131 */
    SENSORHUB_RPC_SEND_DEBUG_SENSOR_DATA,           /* 132 */
    SENSORHUB_RPC_SEND_DATASET_TYPE,                /* 133 */
    SENSORHUB_RPC_SEND_ONEDAY_SENSOR_DATA,          /* 134 */
    SENSORHUB_RPC_SEND_BUFFER_DATA,                 /* 135 */
    SENSORHUB_RPC_SLEEP_ENTER_CB,                   /* 136 */
    SENSORHUB_RPC_SLEEP_END_CB,                     /* 137 */
    SENSORHUB_RPC_SYNC_SLEEP_FRAME,                 /* 138 */
    SENSORHUB_RPC_SEND_INPUT_DATA_TYPE,             /* 139 */
    SENSORHUB_RPC_SEND_AG_RAW_DATA_TYPE,            /* 140 */
    SENSORHUB_RPC_SEND_HEART_ABNORMAL_DATA,         /* 141 */
	SENSORHUB_RPC_SYNC_SLEEP_END,                   /* 142 */
    /* Add new function id here */
    //SENSORHUB_RPC_MAX
} rpc_shub_function_id_t;

typedef enum {
    RPC_DATA_MODE_INLINE,     /* 数据放在结构体后面 */
    RPC_DATA_MODE_POINTER,    /* 数据通过外部指针传递 */
} rpc_data_mode_t;

typedef enum {
    SET_24H_MONITOR_START_OR_CLOSE,
    SET_24H_MONITOR_PERIOD,
    SET_24H_MONITOR_TIMEOUT,
} shub_24h_monitor_attribute_event_t;

#define ONE_TYPE_NEED_DEVICE_NUM_MAX  3

typedef struct {
    int func_ret;
    uint8_t enable[MaxSensorType];
} rpc_shub_sensor_supports_t;

typedef struct {
    int odr;
    int period;
    uint32_t ap_callback_func_address;
    int sensor_request_item;
    uint16_t type;
    uint8_t always_on_flag;
    void *user_data;
    uint32_t save_raw_data;
} rpc_shub_request_info_t;

typedef struct {
    uint32_t req_handle_address;
    SensorType type;
} rpc_shub_release_info_t;

typedef struct {
    int func_ret;
    uint32_t req_handle;
    uint32_t count;
    SensorStatusInfo status_info[ONE_TYPE_NEED_DEVICE_NUM_MAX];
} rpc_shub_sensor_info_t;

typedef struct {
    SensorTag tag;
    union {
        /* set sensor status info */
        struct {
            uint32_t status_count;
            SensorStatusInfo *status_info;
        };

        /* exec sensor calibration */
        struct {
            uint32_t calibration_mode;
            uint32_t calibration_size;
        };

        /* set sensor calibration */
        struct {
            char *calibration_data;
            uint32_t data_size;
        };

        /* set common data */
        struct {
            char *data;
            uint32_t size;
        };

        /* factory test */
        struct {
            void *tc_mode;
        };

        /* power set*/
        struct {
            uint32_t on;
        };

        /* heart abnormal data */
        struct {
            uint32_t timestamp;
            uint32_t abnormal_data;
        };
    };
} rpc_shub_ctrl_info_t;

typedef struct {
    int func_ret;
    SensorTag tag;
    /* keep bottom */
    union {
        void *cdata;
        Sensor_Calibration_Data data;
        Hr_Sensor_Calibration_Data hr_data;
    };
} rpc_shub_calibration_info_t;

typedef struct {
    int func_ret; /* used for reply */
    uint16_t tag;
    union {
        /* common status */
        struct {
            uint32_t status;
        };

        uint32_t steps;

        uint32_t ui_display_direction;

        uint32_t chip_id; /* 获取sensor的chip id */
    };
} rpc_shub_common_info_t;

typedef struct {
    sensor_24h_t type;
    uint8_t attribute;
    uint32_t value;
} rpc_shub_24h_info_t;

typedef struct {
    uint8_t flags;
    uint32_t data_size;
    void *data;
} rpc_shub_audio_info_t;

typedef struct {
    uint32_t type;
    uint32_t count; //data的内容结构： SensorType(sizeof enum) + (struct sensor_dat_point_t) + (struct sensor_dat_point_t) ....共count个数据，所以count需要传给mcu。
    void *callback_func_address; //sensor存了mcu的一个函数指针。sensorhub不会用他，sensor把订阅的数据发给mcu的时候。通知mcu用mcu自己的函数执行解析这段数据。
    void *data;  /* data = null: rpc call 不包含内存指针，数据在in_data[]数组中，数组的长度是data_size, data_size定为小于512的极限值。
                  * data != null:rpc all 包含内存指针，data的start和data_size必须要cacheline对齐, 代码要先检查 IS_CACHELINE_ALIGNED()
                  */
    uint32_t data_size;
    uint8_t in_data[0]; //必须放在结构体的最后。长度是data_size
} rpc_shub_sensor_data_t;

typedef struct {
    void *data;
    uint32_t data_size;
} rpc_shub_debug_sensor_data_t;

typedef struct {
    body_info_t body_info;
} rpc_shub_body_info_t;

typedef struct {
    char uuid_str[33];
    uint32_t dat_type;
    uint32_t sensortype;
    uint32_t from_time;
    uint32_t to_time;
    uint32_t algo_timestamp;
    uint32_t mode;
    uint32_t state;
    uint32_t read_size;
    uint32_t data_size;
    void *data;
} rpc_shub_dataset_t;

typedef struct {
    uint32_t sensortype;
    uint32_t stime_before_cb;
    uint32_t stime_after_cb;
    uint8_t save_cmd_flag;
} rpc_shub_save_dataset_info_t;

typedef struct {
    uint32_t available;
    uint32_t last_record_time;
} rpc_shub_sleep_send_t;

typedef struct {
    bool lcd_status;
    uint8_t sleep_start_permit;
    uint8_t ambient_flag;
} rpc_shub_screen_on_off_info_t;

typedef struct {
    union {
        int func_ret; /* used for only reply result */
        rpc_shub_sensor_supports_t sensor_supports;
        rpc_shub_sensor_info_t sensor_info;
        rpc_shub_calibration_info_t calibration_info;
        rpc_shub_common_info_t common_info;
        rpc_shub_screen_on_off_info_t screen_on_off_info;
    };
} rpc_shub_reply_data_t;
_Static_assert(sizeof(rpc_shub_reply_data_t) < SHUB_RPC_REPLY_DATA_MAX_LEN,
                "rpc_shub_reply_data_t: union size must be < SHUB_RPC_REPLY_DATA_MAX_LEN bytes");


typedef struct {
    air_pressure_info_t info;
} rpc_shub_air_pressure_data_t;


#ifdef __cplusplus
}
#endif
#endif
