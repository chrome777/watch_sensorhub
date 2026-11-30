#ifndef SLEEP_MANAGER_H
#define SLEEP_MANAGER_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "chained_chunk_buffer.h"

/* 睡眠状态枚举 */
typedef enum {
    DATA_MANAGER_ACTIVITY_TYPE_UNKNOWN = -1,                        /* 未知 */
    DATA_MANAGER_ACTIVITY_TYPE_STATIC,                              /* 静止 */
    DATA_MANAGER_ACTIVITY_TYPE_WALK,                                /* 步行 */
    DATA_MANAGER_ACTIVITY_TYPE_FASTWALK,                            /* 快走 */
    DATA_MANAGER_ACTIVITY_TYPE_RUN,                                 /* 跑步 */
    DATA_MANAGER_ACTIVITY_TYPE_FASTRUN,                             /* 快跑 */
    DATA_MANAGER_ACTIVITY_TYPE_BIKE,                                /* 骑行 */
    DATA_MANAGER_ACTIVITY_TYPE_OFFWRIST,                            /* 离腕 */
    DATA_MANAGER_ACTIVITY_TYPE_AWAKE,                               /* 清醒 */
    DATA_MANAGER_ACTIVITY_TYPE_REM,                                 /* 快速眼动睡眠 */
    DATA_MANAGER_ACTIVITY_TYPE_LIGHTSLEEP,                          /* 浅睡 */
    DATA_MANAGER_ACTIVITY_TYPE_DEEPSLEEP,                           /* 深睡 */
    DATA_MANAGER_ACTIVITY_TYPE_TRANSITION,                          /* 睡眠阶段间隔 */
    DATA_MANAGER_ACTIVITY_TYPE_SWIMMING,                            /* 游泳 */
    DATA_MANAGER_ACTIVITY_TYPE_STEP_COUNTER_SLEEP_END       = 96,   /* 计步算法上报重启睡眠算法 */
    DATA_MANAGER_ACTIVITY_TYPE_PERSISTENT_MODE_SLEEP_END    = 97,   /* 进入持久模式关闭睡眠 */
    DATA_MANAGER_ACTIVITY_TYPE_UI_SLEEP_END                 = 98,   /* UI唤醒睡眠结束 */
    DATA_MANAGER_ACTIVITY_TYPE_UNDEFINED                    = 99,   /* 未定义 */
} sleep_state_t;

typedef struct {
    uint32_t state;
    uint32_t time;
} sleep_state_record_t;

typedef enum {
    NONE_SLEEP_TYPE,
    NAP_SLEEP,
    NIGHT_SLEEP,
} sleep_type_t;

typedef struct {
    uint32_t start_time;
    uint32_t end_time;
    uint32_t current_state;
    uint8_t is_completed;
    uint8_t is_valid;
    uint8_t can_merge;
    uint8_t sleep_type;
} sleep_segment_t;

/* 错误码定义 */
typedef enum {
    SLEEP_ERROR_OK = 0,                 /* 成功 */
    SLEEP_ERROR_INVALID_PARAM,          /* 无效参数 */
    SLEEP_ERROR_MEMORY_ALLOC,           /* 内存分配失败 */
    SLEEP_ERROR_INVALID_STATE,          /* 无效状态 */
    SLEEP_ERROR_INVALID_TIME,           /* 无效时间 */
    SLEEP_ERROR_SEGMENT_TOO_SHORT,      /* 睡眠段太短 */
    SLEEP_ERROR_SEGMENT_TOO_LONG,       /* 睡眠段太长 */
    SLEEP_ERROR_DEEP_SLEEP_TOO_LONG,    /* 深睡太长 */
    SLEEP_ERROR_FILE_OPEN,              /* 文件打开失败 */
    SLEEP_ERROR_FILE_READ,              /* 文件读取失败 */
    SLEEP_ERROR_FILE_WRITE,             /* 文件写入失败 */
    SLEEP_ERROR_FILE_FORMAT,            /* 文件格式错误 */
    SLEEP_ERROR_FILE_CORRUPTED          /* 文件损坏 */
} sleep_error_t;

/* 睡眠段合并状态枚举 */
typedef enum {
    MERGE_STATUS_CAN_MERGE = 0,             /* 可以合并 */
    MERGE_STATUS_NO_PREVIOUS_SEGMENT,       /* 前面没有睡眠段 */
    MERGE_STATUS_CURRENTLY_RECORDING,       /* 当前正在记录睡眠 */
    MERGE_STATUS_SEGMENT_NOT_MERGEABLE,     /* 前面的睡眠段不可合并（强制终止） */
    MERGE_STATUS_SEGMENT_INVALID,           /* 前面的睡眠段无效 */
    MERGE_STATUS_TIME_GAP_TOO_LARGE,        /* 时间间隔过大 */
    MERGE_STATUS_SEGMENT_NOT_COMPLETED      /* 前面的睡眠段未完成 */
} sleep_merge_status_t;

/* UI简洁数据结构 */
typedef struct {
    int32_t total_segments; /* 总睡眠段数 */

    /* 当前进行中的睡眠段 */
    bool has_current_segment;       /* 是否有正在进行的睡眠段 */
    int32_t current_segment_id;     /* 当前睡眠段ID */
    uint32_t current_start_time;    /* 当前睡眠段开始时间 */
    sleep_state_t current_state;    /* 当前状态 */
} sleep_ui_data_t;

typedef struct {
    chained_chunk_buffer_t segments;
    chained_chunk_buffer_t records;

    /* 当前活跃睡眠段索引，-1表示无活跃段 */
    int32_t current_segment_index;
    sleep_state_record_t last_input; /* 上一次输入的数据 */

    bool is_initialized;                    /* 初始化状态 */
} sleep_manager_t;

typedef struct {
    uint32_t sleep_min_duration_s;
    uint32_t sleep_max_duration_s;
    uint32_t sleep_max_deep_durations_s;
    uint32_t sleep_day_merge_threshold_s;
    uint32_t sleep_night_merge_threshold_s;
} sleep_param_t;

/* 初始化和销毁函数 */
sleep_error_t sleep_manager_init(sleep_manager_t *manager);
sleep_error_t sleep_manager_destroy(sleep_manager_t *manager);

/* 核心处理函数 */
sleep_error_t sleep_manager_process_input(sleep_manager_t *manager,
                                          const sleep_state_record_t *input);

/* 数据获取函数 */
sleep_error_t sleep_manager_get_ui_data(sleep_manager_t *manager,
                                        sleep_ui_data_t *ui_data);
/* 开机恢复结束：活链已由 sleep_receive_frame 写入，这里校验、标记已同步、重算活跃段索引；校验失败清空两条链并返回错误。调用方须持有睡眠锁。 */
sleep_error_t sleep_manager_finish_restore(sleep_manager_t *manager);

/* 状态查询函数 */
bool is_sleep_recording(const sleep_manager_t *manager);
int32_t sleep_manager_get_current_segment_id(sleep_manager_t *manager);

/* 实用函数 */
bool is_sleep_status(sleep_state_t state);
bool sleep_is_mergeable_state(sleep_state_t state);

/* 合并判断函数 */
sleep_merge_status_t sleep_check_merge_status(sleep_manager_t *manager,
                                              uint32_t input_time);
const char *sleep_merge_status_to_string(sleep_merge_status_t status);

/* 内部辅助函数 */
sleep_error_t sleep_segment_init(sleep_segment_t *segment, const sleep_state_record_t *input);
sleep_error_t
sleep_segment_add_state_record(sleep_segment_t *segment,
                               const sleep_state_record_t *record);
uint32_t sleep_segment_get_duration(const sleep_segment_t *segment);

/* 状态工具函数 */
const char *sleep_state_to_string(sleep_state_t state);
const char *sleep_type_to_string(sleep_type_t sleep_type);
const char *sleep_error_to_string(sleep_error_t error);

/* UI函数声明 */
void sleep_print_segment(const sleep_segment_t *segment);

void sleep_ui_print_all_segments(const sleep_manager_t *manager);

/* 调试和状态打印函数 */
void format_duration_readable(uint32_t duration_s, char *buffer,
                              size_t buffer_size);
void format_timestamp_readable(uint32_t timestamp, char *buffer,
                               size_t buffer_size);
void sleep_manager_print_full_status(const sleep_manager_t *manager,
                                     const char *title);

/* 已同步且已结束的睡眠段保留 24 小时；records 按首个保留段的起点清理；超过 7 天不看同步状态，未结束段保留。 */
/* 删除连续的过期前缀，缓冲区自动回收空间；不主动触发同步。返回是否删除过。 */
bool sleep_manager_remove_expired_data(sleep_manager_t *manager, uint32_t now, uint32_t synctime);

typedef struct {
    void (*sleep_enter)(uint32_t state);                                   /* 新建睡眠段 */
    void (*sleep_end)(uint32_t state);                                     /* 睡眠段结束，在 sync 之后调用 */
    int (*sync)(void);                                                     /* 睡眠段结束或关机低电：立即同步给 MCU */
    bool (*is_today)(uint32_t utc);                                        /* 时间点是否在本地今天 */
    bool (*in_ideal_time)(uint32_t utc);                                   /* 时间点是否在理想睡眠时间段内 */
    bool (*overlaps_ideal_time)(uint32_t start_utc, uint32_t end_utc);     /* 睡眠段是否与理想睡眠时间段重叠 */
} sleep_manager_ops_t;
void sleep_manager_register_ops(const sleep_manager_ops_t *ops);
bool sleep_manager_has_new_data(sleep_manager_t *manager);
void sleep_manager_update_sleep_type(sleep_manager_t *manager);
void sleep_param_set(sleep_param_t *sleep_param);
sleep_param_t *get_sleep_param();

#endif /* SLEEP_MANAGER_H */
