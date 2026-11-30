#ifndef SLEEP_UTILS_H
#define SLEEP_UTILS_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* 时间单位。 */
#define SEC_IN_ONE_HOUR (60 * 60)
#define SEC_IN_ONE_DAY  (86400)

/* 默认夜间范围：23:00 到次日 07:00。 */
#define SLEEP_NIGHT_START_HOUR 23
#define SLEEP_NIGHT_END_HOUR   7

/* 状态持续时间上限及更新间隔。 */
#define SLEEP_AWAKE_DEEPSLEEP_MAX_TIME 5400
#define SLEEP_UPDATE_1_MIN            (60)

/* 已同步且已结束的段保留 24 小时；7 天兜底不区分同步与结束状态。 */
#define SLEEP_SYNCED_SEGMENT_KEEP_S SEC_IN_ONE_DAY
#define SLEEP_UNSYNCED_KEEP_S       (7u * SEC_IN_ONE_DAY)

#ifdef __cplusplus
extern "C" {
#endif

/* 时间工具函数 */

/**
 * @brief 判断指定时间是否为夜间时间
 * @param utc_time UTC时间戳（秒）
 * @return true表示夜间时间（23:00-07:00），false表示白天时间
 */
bool sleep_is_night_time(uint32_t utc_time);

/**
 * @brief 判断指定时间是否为理想睡眠时间
 * @param utc_time UTC时间戳（秒）
 * @return true表示理想时间
 */
bool is_sleep_ideal_time(uint32_t utc_time);

/**
 * @brief 判断segment是否与理想睡眠范围有重叠
 * @param start_time, end_time UTC时间戳（秒），开始时间和结束时间
 * @return true表示有重叠
 */
bool segment_overlaps_sleep_ideal_time(uint32_t start_time, uint32_t end_time);


/**
 * @brief 计算两个时间戳的绝对差值
 * @param time1 时间戳1
 * @param time2 时间戳2
 * @return 时间差的绝对值（秒）
 */
uint32_t sleep_time_diff_s(uint32_t time1, uint32_t time2);

/**
 * @brief 计算有符号时间差（time2 - time1）
 * @param time1 时间戳1
 * @param time2 时间戳2
 * @return 有符号时间差（秒）
 */
int64_t sleep_time_gap_s(uint32_t time1, uint32_t time2);

/**
 * @brief 检查时间间隔是否超过阈值
 * @param start_time 开始时间
 * @param end_time 结束时间
 * @param threshold_s 阈值（秒）
 * @return true表示超过阈值，false表示未超过
 */
bool is_time_gap_over_threshold(uint32_t start_time, uint32_t end_time, int32_t threshold_s);

/* 日期工具函数 */

/**
 * @brief 获取今天零点的UTC时间戳
 * @return 今天零点的UTC时间戳（秒）
 */
uint32_t get_today_midnight_utc(void);

/**
 * @brief 获取明天零点的UTC时间戳
 * @return 明天零点的UTC时间戳（秒）
 */
uint32_t get_tomorrow_midnight_utc(void);

/**
 * @brief 检查时间戳是否在指定日期范围内
 * @param timestamp 要检查的时间戳
 * @param start_time 范围开始时间
 * @param end_time 范围结束时间
 * @return true表示在范围内，false表示不在范围内
 */
bool is_timestamp_in_range(uint32_t timestamp, uint32_t start_time, uint32_t end_time);

/**
 * @brief 检查时间戳是否为今天
 * @param timestamp 要检查的时间戳
 * @return true表示是今天，false表示不是今天
 */
bool is_timestamp_today(uint32_t timestamp);

/* 格式化工具函数 */

/**
 * @brief 格式化时长为可读字符串
 * @param duration_s 时长（秒）
 * @param buffer 输出缓冲区
 * @param buffer_size 缓冲区大小
 */
void format_duration_readable(uint32_t duration_s, char *buffer, size_t buffer_size);

/**
 * @brief 格式化时间戳为可读字符串
 * @param timestamp UTC时间戳（秒）
 * @param buffer 输出缓冲区
 * @param buffer_size 缓冲区大小
 */
void format_timestamp_readable(uint32_t timestamp, char *buffer, size_t buffer_size);


/**
 * @brief 判断UTC时间是否在今天六点前
 * @param utc_time UTC时间戳（秒）
 * @return true表示在今天六点前（包括昨天22点后），false表示在今天六点后
 */
bool sleep_is_utc_before_six_am(uint32_t utc_time);

#ifdef __cplusplus
}
#endif

#endif /* SLEEP_UTILS_H */
