#include "sleep_utils.h"
#include "sensor.h"
#include "sensorhub_private.h"
#include "../../component/include/lv_ll.h"
#include "sleep.h"
#include "sleep_manager.h"
#include <inttypes.h>

static sensor_rtc_time utc_to_rtc(uint32_t timestamps)
{
    uint32_t clock_ = convert_utc_to_local_sec_timestamps(timestamps);
    sensor_rtc_time clk = { 0 };

    seconds_to_time(clock_, &clk);
    return clk;
}

/* 时间工具函数 */
bool sleep_is_night_time(uint32_t utc_time)
{
    sensor_rtc_time rtc_time = utc_to_rtc(utc_time);
    int hour = rtc_time.tm_hour;

    /* 晚上11点到早上7点算作夜间(默认值) */
    return (hour >= SLEEP_NIGHT_START_HOUR || hour < SLEEP_NIGHT_END_HOUR);
}

static void get_sleep_ideal_range_mins(int *start_mins, int *end_mins)
{
    sleep_setting_info_t *sleep_setting_info = get_sleep_set_info();

    *start_mins = SLEEP_NIGHT_START_HOUR * 60;
    *end_mins = SLEEP_NIGHT_END_HOUR * 60;

    if (sleep_setting_info->ideal_time_en) {
        *start_mins = (int)sleep_setting_info->start_min +
                      (int)sleep_setting_info->start_hour * 60;
        *end_mins = (int)sleep_setting_info->end_min +
                    (int)sleep_setting_info->end_hour * 60;
    }
}

static bool get_current_ideal_sleep_window_utc(uint32_t *start_utc,
                                               uint32_t *end_utc)
{
    uint32_t now_utc = pmic_rtc_get_utc_sec();
    uint32_t today_utc_zero = get_today_utc_zero_sec_timestamps();
    int start_mins = 0;
    int end_mins = 0;
    int cur_mins = 0;

    if (!start_utc || !end_utc) {
        return false;
    }

    get_sleep_ideal_range_mins(&start_mins, &end_mins);
    cur_mins = (int)((now_utc - today_utc_zero) / 60U);

    if (start_mins <= end_mins) {
        *start_utc = today_utc_zero + (uint32_t)start_mins * 60U;
        *end_utc = today_utc_zero + (uint32_t)end_mins * 60U;
    }
    else if (cur_mins >= start_mins) {
        *start_utc = today_utc_zero + (uint32_t)start_mins * 60U;
        *end_utc = today_utc_zero + SEC_IN_ONE_DAY + (uint32_t)end_mins * 60U;
    }
    else {
        *start_utc = today_utc_zero - SEC_IN_ONE_DAY + (uint32_t)start_mins * 60U;
        *end_utc = today_utc_zero + (uint32_t)end_mins * 60U;
    }

    return true;
}

bool is_sleep_ideal_time(uint32_t utc_time)
{
    uint32_t start_utc = 0;
    uint32_t end_utc = 0;

    if (!get_current_ideal_sleep_window_utc(&start_utc, &end_utc)) {
        return false;
    }

    return utc_time >= start_utc && utc_time <= end_utc;
}

bool segment_overlaps_sleep_ideal_time(uint32_t start_time, uint32_t end_time)
{
    int ideal_start_mins = SLEEP_NIGHT_START_HOUR * 60;
    int ideal_end_mins = SLEEP_NIGHT_END_HOUR * 60;

    sleep_setting_info_t *sleep_setting_info = get_sleep_set_info();
    if (sleep_setting_info->ideal_time_en) {
        ideal_start_mins = (int)sleep_setting_info->start_min + (int)sleep_setting_info->start_hour * 60;
        ideal_end_mins = (int)sleep_setting_info->end_min + (int)sleep_setting_info->end_hour * 60;
    }

    sensor_rtc_time rtc_start_time = utc_to_rtc(start_time);
    sensor_rtc_time rtc_end_time = utc_to_rtc(end_time);
    int start_mins = rtc_start_time.tm_min + rtc_start_time.tm_hour * 60;
    int end_mins = rtc_end_time.tm_min + rtc_end_time.tm_hour * 60;

    // 标记是否跨午夜
    bool range1_cross = (ideal_start_mins > ideal_end_mins);  // 区间1跨午夜
    bool range2_cross = (start_mins > end_mins);  // 区间2跨午夜

    // 情况1：两个都跨午夜 → 必然重叠（题目限定时间范围≤24小时）
    if (range1_cross && range2_cross) {
        return true;
    }
    // 情况2：只有区间1跨午夜
    else if (range1_cross) {
        return (start_mins < ideal_end_mins) || (end_mins > ideal_start_mins);
    }
    // 情况3：只有区间2跨午夜
    else if (range2_cross) {
        return (ideal_start_mins < end_mins) || (ideal_end_mins > start_mins);
    }
    // 情况4：都不跨午夜
    return !((end_mins <= ideal_start_mins) || (ideal_end_mins <= start_mins));
}

/* 通用：获取指定偏移天数零点的UTC时间戳 */
static uint32_t get_midnight_utc_with_offset(int days_offset)
{
    uint32_t midnight_utc = get_today_utc_zero_sec_timestamps();

    return midnight_utc + 24 * 60 * 60 * days_offset;
}

/* utc时间是否在今天六点前 */
bool sleep_is_utc_before_six_am(uint32_t utc_time)
{
    uint32_t today_midnight = get_today_utc_zero_sec_timestamps();

    /* 获取今天6点的时间戳 */
    uint32_t today_six_am = today_midnight + 6 * SEC_IN_ONE_HOUR;

    return utc_time < today_six_am;
}

/* 格式化时间戳为可读字符串 */
void format_timestamp_readable(uint32_t timestamp, char *buffer,
                               size_t buffer_size)
{
    if (!buffer || buffer_size == 0) {
        return;
    }
    sensor_rtc_time tm_info = utc_to_rtc(timestamp);

    snprintf(buffer, buffer_size, "%04d-%02d-%02d %02d:%02d:%02d",
             tm_info.tm_year, tm_info.tm_mon, tm_info.tm_mday,
             tm_info.tm_hour, tm_info.tm_min, tm_info.tm_sec);
}

/* 优化：时间差计算函数合并 */
uint32_t sleep_time_diff_s(uint32_t time1, uint32_t time2)
{
    return time1 > time2 ? time1 - time2 : time2 - time1;
}

/* 获取有符号时间差（time2 - time1）*/
int64_t sleep_time_gap_s(uint32_t time1, uint32_t time2)
{
    return (int64_t)(time2 - time1);
}

/* 检查时间间隔是否超过阈值 */
bool is_time_gap_over_threshold(uint32_t start_time, uint32_t end_time,
                                int32_t threshold_s)
{
    return sleep_time_gap_s(start_time, end_time) > threshold_s;
}

/* 日期工具函数 */


/* 获取今天零点的UTC时间戳 */
uint32_t get_today_midnight_utc(void)
{
    return get_midnight_utc_with_offset(0);
}

/* 获取明天零点的UTC时间戳 */
uint32_t get_tomorrow_midnight_utc(void)
{
    return get_midnight_utc_with_offset(1);
}

/* 检查时间戳是否在指定日期范围内 */
bool is_timestamp_in_range(uint32_t timestamp, uint32_t start_time,
                           uint32_t end_time)
{
    return (timestamp >= start_time && timestamp < end_time);
}

/* 检查时间戳是否为今天 */
bool is_timestamp_today(uint32_t timestamp)
{
    uint32_t today_start = get_today_midnight_utc();
    uint32_t tomorrow_start = get_tomorrow_midnight_utc();

    if (today_start == 0 || tomorrow_start == 0) {
        return false; // 错误情况，默认不是今天
    }

    return is_timestamp_in_range(timestamp, today_start, tomorrow_start);
}

/* 格式化工具函数 */

/* 格式化时长为可读字符串 */
void format_duration_readable(uint32_t duration_s, char *buffer,
                              size_t buffer_size)
{
    if (!buffer || buffer_size == 0) {
        return;
    }

    if (duration_s < 60) {
        snprintf(buffer, buffer_size, "%" PRId32 "s", duration_s);
    }
    else if (duration_s < 3600) {
        int minutes = duration_s / 60;
        int seconds = duration_s % 60;
        snprintf(buffer, buffer_size, "%dmin%dsec", minutes, seconds);
    }
    else {
        int hours = duration_s / 3600;
        int minutes = (duration_s % 3600) / 60;
        snprintf(buffer, buffer_size, "%dhour%dmin", hours, minutes);
    }
}
