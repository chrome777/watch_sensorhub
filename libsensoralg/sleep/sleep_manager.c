/*
    1.增加用户设置理想睡眠周期，体现作息规律，可以用作默认睡眠提醒
        默认值入睡23:00，起床7:00，8hrs
        设置的入睡和起床时间的限制？e.g.起床时间需比入睡时间晚3小时
        用户设置后，跟着账号走，每次app登录从后端读出，并传给手表
        传输时机：配对完毕，更新完毕
        后端接口已具备，需要蓝牙协议（入睡，起床，时区），传输给手表，
    2.只要落入理想睡眠周期的睡眠都做合并展示
       ·e.g.19:00-23:00的睡眠属于落入理想睡眠周期的睡眠
        7:00-7:30属于落入理想睡眠周期的睡眠
        如果理想睡眠周期的睡眠分段，合并展示，两个分段中间的时长用暗一点的色号（单号67751）占据（seebelow），不计
        入睡眠统计时长，也不属于任何分阶统计
    3. 清醒不计入睡眠时间，但计入就寝时间
    4. 有睡眠就显示睡眠时间段，无睡眠，就显示理想睡眠时间段
    5. 理想睡眠时间段必须大于3小时，小于12小时
    6. 只有理想睡眠时间内的睡眠记录才在主图阶段显示。不然其他时间段产生的睡眠记录都当成小睡。
    7. 用算法的0判断睡眠结束。不要ui滑动判断睡眠结束。不然起夜是矩形很多且有的短有的长。间隔不是ui滑动的时间。还是算法下一个状态出现的时间。会导致清醒太多。

    8. 手表是有小睡就上发服务器。如果睡眠合并了。手表也把合并后的大段又发给服务器。
       服务器自己去判断起始时间如果覆盖了以前的小睡。删除以前的小睡。留着合并后的结果
       现在合并的中间写成11，不是清醒
       服务器协议不用改。只是内容从8改成了transtion=11
    9. 30mins以上才计入睡眠， <30mins 不计入睡眠
       理想睡眠周期以外都是小睡
       其它计入主睡眠

     67382， 67386， 67387
    理想睡眠时间内全部合并，
    添加合并状态， 之前将合并状态改为清醒， 现在改成transtion（11， 起夜断开矩形）
    小睡需要超过半小时

    67720
    去掉98 ui终止睡眠的信号，可以减少清醒的时间段。

    2026_2_26：
    67518, 67827单子
    3607的时候是取最长的睡眠时间段放在主图阶段显示，
    epi改成：只有理想睡眠时间内的睡眠记录才在主图阶段显示。不然其他时间段产生的睡眠记录都当成小睡。
    eg:
    如果我把理想时间设定为中午其他时间。然后夜晚8个小时虽然睡了但不是理想睡眠时间的范围。
    产生的睡眠主阶段图应该为空，
    附图，小睡阶段图就是8小时的那个夜晚睡眠。
*/
#include "sleep_manager.h"
#include "sleep_utils.h"
#include <stdint.h>
#include <stdio.h>
#include "sleep.h"
#include "sensorhub_rpc_client.h"

static sleep_param_t shub_sleep_param;

bool record_list_add(record_list_t *list, const sleep_state_record_t *record)
{
    if (!list || !record) {
        return false;
    }
    if (list->count >= RECORD_LIST_CAPACITY) {
        return false;
    }

    if (record->time == 0) {
        return false;
    }

    list->records[list->count] = *record;
    list->count++;
    return true;
}

bool record_list_get_by_index(const record_list_t *list, uint32_t index, sleep_state_record_t *record)
{
    if (!list || !record) {
        return false;
    }
    if (index >= list->count) {
        return false;
    }

    *record = list->records[index];
    return true;
}

bool segment_list_add(segment_list_t *list, const sleep_segment_t *segment)
{
    if (!list || !segment) {
        return false;
    }
    if (list->count >= SEGMENT_LIST_CAPACITY) {
        return false;
    }

    list->data[list->count] = *segment;
    list->count++;
    return true;
}

sleep_segment_t *segment_list_get_by_index(segment_list_t *list, uint32_t index)
{
    if (!list || index >= list->count) {
        return NULL;
    }
    return &list->data[index];
}

bool is_sleep_recording(const sleep_manager_t *manager)
{
    return manager && manager->current_segment_index >= 0;
}

sleep_segment_t *get_current_segment(sleep_manager_t *manager)
{
    if (!is_sleep_recording(manager)) {
        return NULL;
    }
    return segment_list_get_by_index(&manager->segments, manager->current_segment_index);
}

static sleep_segment_t *get_last_segment(sleep_manager_t *manager)
{
    if (!manager || manager->segments.count == 0) {
        return NULL;
    }
    return segment_list_get_by_index(&manager->segments, manager->segments.count - 1);
}

sleep_state_record_t *get_last_record(sleep_manager_t *manager)
{
    if (!manager || manager->state_records.count == 0) {
        return NULL;
    }

    uint32_t last_index = manager->state_records.count - 1;
    return &manager->state_records.records[last_index];
}

bool is_sleep_status(sleep_state_t state)
{
    return (state >= DATA_MANAGER_ACTIVITY_TYPE_AWAKE && state <= DATA_MANAGER_ACTIVITY_TYPE_DEEPSLEEP);
}

/* 判断是否为可以进入睡眠的状态（只有深睡和浅睡可以开始新的睡眠段） */
bool can_start_sleep_segment(sleep_state_t state)
{
    return (state == DATA_MANAGER_ACTIVITY_TYPE_LIGHTSLEEP || state == DATA_MANAGER_ACTIVITY_TYPE_DEEPSLEEP);
}

bool sleep_is_force_end_state(sleep_state_t state)
{
    return (state == DATA_MANAGER_ACTIVITY_TYPE_PERSISTENT_MODE_SLEEP_END);
}

/* 实时检查进行中的睡眠段有效性 - 根据当前时间检查 */
bool sleep_segment_check_realtime_validity(sleep_segment_t *segment,
                                           uint32_t current_time)
{
    if (!segment || segment->is_completed) {
        return segment ? segment->is_valid : false;
    }

    /* 计算当前睡眠时长 */
    int32_t current_duration = (int32_t)(current_time - segment->start_time);

    /* 如果当前时长超过SLEEP_MIN_DURATION_S分钟且睡眠当前无效，则标记为有效 */
    if (!segment->is_valid && current_duration >= (int32_t)shub_sleep_param.sleep_min_duration_s) {
        segment->is_valid = true;
        return true;
    }

    /* 如果当前时长超过24小时，标记为无效 */
    if (segment->is_valid && current_duration > (int32_t)shub_sleep_param.sleep_max_duration_s) {
        segment->is_valid = false;
        return false;
    }

    return segment->is_valid;
}

/* 验证睡眠段有效性 - 根据规则4、5 */
sleep_error_t sleep_segment_validate(sleep_segment_t *segment)
{
    if (!segment) {
        return SLEEP_ERROR_INVALID_PARAM;
    }

    /* 规则4: 睡眠最短不能低于SLEEP_MIN_DURATION_S分钟，低于SLEEP_MIN_DURATION_S分钟的睡眠视为无效睡眠，不参与统计 */
    int32_t duration = (int32_t)(segment->end_time - segment->start_time);
    if (duration < (int32_t)shub_sleep_param.sleep_min_duration_s) {
        segment->is_valid = false;
        return SLEEP_ERROR_SEGMENT_TOO_SHORT;
    }

    /* 规则5: 睡眠最长不能超过24小时，超过24小时的睡眠视为无效睡眠，不参与统计 */
    if (duration > (int32_t)shub_sleep_param.sleep_max_duration_s) {
        segment->is_valid = false;
        return SLEEP_ERROR_SEGMENT_TOO_LONG;
    }
    segment->is_valid = true;

    return SLEEP_ERROR_OK;
}

sleep_error_t sleep_manager_init(sleep_manager_t *manager)
{
    if (!manager) {
        return SLEEP_ERROR_INVALID_PARAM;
    }
    memset(manager, 0, sizeof(sleep_manager_t));

    manager->current_segment_index = -1;
    manager->last_input.time = 0;
    manager->last_input.state = DATA_MANAGER_ACTIVITY_TYPE_UNKNOWN;

    manager->window_start_time = 0;
    manager->window_start_segment_index = -1;
    manager->has_unmerged_segments_in_window = false;

    manager->is_initialized = true;
    return SLEEP_ERROR_OK;
}

sleep_error_t sleep_manager_destroy(sleep_manager_t *manager)
{
    if (!manager) {
        return SLEEP_ERROR_INVALID_PARAM;
    }
    sleep_manager_init(manager);
    return SLEEP_ERROR_OK;
}

/**
 * 睡眠类型判断规则：
 * - 夜晚睡眠：一天中第一个时长大于3小时且开始时间在6点前的睡眠
 * - 小憩睡眠：其他有效睡眠（时长大于15分钟且不是夜晚睡眠的睡眠）
 * - 无类型：无效睡眠（时长小于15分钟）或者不是今天的睡眠

 2026_2_26： 67518, 67827单子
 3607的时候是取最长的睡眠时间段放在主图阶段显示，
 epi改成：只有理想睡眠时间内的睡眠记录才在主图阶段显示。不然其他时间段产生的睡眠记录都当成小睡。
 eg:
 如果我把理想时间设定为中午其他时间。然后夜晚8个小时虽然睡了但不是理想睡眠时间的范围。
 产生的睡眠主阶段图应该为空，
 附图，小睡阶段图就是8小时的那个夜晚睡眠。
 */
static void determine_sleep_type(sleep_manager_t *manager)
{
    bool have_night_sleep = false;

    for (uint32_t i = 0; i < manager->segments.count; i++) {
        sleep_segment_t *seg = segment_list_get_by_index(&manager->segments, i);
        if (seg == NULL) {
            continue;
        }

        bool is_today = is_timestamp_today(seg->end_time);
        if (!is_today) {
            seg->sleep_type = NONE_SLEEP_TYPE;
            continue;
        }

        int32_t duration = seg->end_time - seg->start_time;
        if (duration < (int32_t)shub_sleep_param.sleep_min_duration_s) {
            seg->sleep_type = NONE_SLEEP_TYPE;
        }
        else {
            if (!have_night_sleep && segment_overlaps_sleep_ideal_time(seg->start_time, seg->end_time)) {
                have_night_sleep = true;
                seg->sleep_type = NIGHT_SLEEP;
            }
            else {
                seg->sleep_type = NAP_SLEEP;
            }
        }

    }

    return;
}

sleep_error_t sleep_segment_init(sleep_segment_t *segment, const sleep_state_record_t *input)
{
    if (!segment || !input) {
        return SLEEP_ERROR_INVALID_PARAM;
    }

    memset(segment, 0, sizeof(sleep_segment_t));

    segment->start_time = input->time;
    segment->end_time = input->time;

    segment->current_state = input->state;
    segment->is_completed = false;
    segment->is_valid = false;  /* 初始化为无效，完成时才验证 */
    segment->can_merge = true;  /* 默认可以合并，强制终止时会设为false */
    segment->sleep_type = NONE_SLEEP_TYPE;

    return SLEEP_ERROR_OK;
}

static void clear_window_period_cache(sleep_manager_t *manager)
{
    manager->window_start_time = 0;
    manager->window_start_segment_index = -1;
}

static bool check_window_period_is_over(sleep_manager_t *manager,
                                        uint32_t input_time)
{
    if (manager->window_start_time <= 0) {
        return false;
    }
    return (input_time - manager->window_start_time > shub_sleep_param.sleep_no_merge_period_s);
}

static sleep_error_t create_new_segment(sleep_manager_t *manager,
                                        const sleep_state_record_t *input)
{
    if (!manager || !input) {
        return SLEEP_ERROR_INVALID_PARAM;
    }

    sleep_segment_t new_segment;
    sleep_error_t error =
        sleep_segment_init(&new_segment, input);
    if (error != SLEEP_ERROR_OK) {
        return error;
    }

    if (!segment_list_add(&manager->segments, &new_segment)) {
        return SLEEP_ERROR_MEMORY_ALLOC;
    }
    manager->current_segment_index = manager->segments.count - 1;

    return SLEEP_ERROR_OK;
}

static sleep_error_t
merge_with_current_segment(sleep_manager_t *manager,
                           const sleep_state_record_t *input)
{
    if (manager->segments.count == 0) {
        return SLEEP_ERROR_INVALID_STATE;
    }

    sleep_segment_t *last_segment = get_last_segment(manager);
    if (!last_segment) {
        return SLEEP_ERROR_INVALID_STATE;
    }

    last_segment->is_completed = false;
    last_segment->current_state = input->state;
    last_segment->end_time = input->time;

    manager->current_segment_index = manager->segments.count - 1;

    sleep_segment_check_realtime_validity(last_segment, input->time);

    return SLEEP_ERROR_OK;
}

static sleep_error_t update_current_segment(sleep_manager_t *manager,
                                            const sleep_state_record_t *input)
{
    if (!is_sleep_recording(manager)) {
        return SLEEP_ERROR_INVALID_STATE;
    }

    sleep_segment_t *current = get_current_segment(manager);
    if (!current) {
        return SLEEP_ERROR_INVALID_STATE;
    }

    current->current_state = input->state;
    current->end_time = input->time;

    sleep_segment_check_realtime_validity(current, input->time);
    return SLEEP_ERROR_OK;
}

static sleep_error_t
merge_all_segments_in_window_period(sleep_manager_t *manager)
{
    if (!manager->has_unmerged_segments_in_window) {
        return SLEEP_ERROR_OK;
    }
    manager->has_unmerged_segments_in_window = false;

    if (manager->window_start_time <= 0) {
        return SLEEP_ERROR_OK;
    }

    if (manager->segments.count < 2) {
        return SLEEP_ERROR_OK;
    }

    if (manager->window_start_segment_index < 0 ||
        manager->window_start_segment_index >= (int32_t)manager->segments.count) {
        return SLEEP_ERROR_INVALID_PARAM;
    }

    sleep_segment_t *start_node = &manager->segments.data[manager->window_start_segment_index];
    if (start_node->start_time != manager->window_start_time) {
        return SLEEP_ERROR_INVALID_PARAM;
    }

    sleep_segment_t *end_node = get_last_segment(manager);
    if (!end_node) {
        return SLEEP_ERROR_INVALID_PARAM;
    }
    uint32_t end_time = end_node->end_time;

    start_node->current_state = end_node->current_state;
    start_node->end_time = end_node->end_time;
    start_node->is_completed = true;
    start_node->can_merge = true;

    /* 移除窗口开始段之后的所有段 */
    manager->segments.count = manager->window_start_segment_index + 1;
    // printf("->>[sleep] %s endtime = %d, count %d\n", __func__, start_node->end_time, manager->segments.count);

    manager->current_segment_index = -1;

    sleep_segment_check_realtime_validity(start_node, end_time);

    return SLEEP_ERROR_OK;
}

static sleep_error_t end_current_segment(sleep_manager_t *manager,
                                         const sleep_state_record_t *input)
{
    if (!is_sleep_recording(manager)) {
        return SLEEP_ERROR_INVALID_STATE;
    }

    sleep_segment_t *current = get_current_segment(manager);
    if (!current) {
        return SLEEP_ERROR_INVALID_STATE;
    }

    current->end_time = input->time;
    current->is_completed = true;

    sleep_error_t error = sleep_segment_validate(current);
    if (error == SLEEP_ERROR_SEGMENT_TOO_SHORT) {
        current->is_valid = false;
        merge_all_segments_in_window_period(manager);
    }
    else if (error == SLEEP_ERROR_SEGMENT_TOO_LONG) {
        current->is_valid = false;
    }
    else {
        current->is_valid = true;
    }

    manager->current_segment_index = -1;

    if (sleep_is_force_end_state(input->state)) {
        merge_all_segments_in_window_period(manager);
        sleep_segment_t *last_segment = get_last_segment(manager);
        if (last_segment) {
            last_segment->can_merge = false;
        }
        clear_window_period_cache(manager);
    }

    return SLEEP_ERROR_OK;
}

/* 获取跨时间段的合并阈值 */
int32_t sleep_get_merge_threshold_with_cross_time(uint32_t end_time,
                                                  uint32_t start_time)
{
    /* 将原来的夜晚时间段换成可配置的理想睡眠时间段 */
    bool end_is_night = is_sleep_ideal_time(end_time);
    bool start_is_night = is_sleep_ideal_time(start_time);

    if (start_is_night && end_is_night) {
        return shub_sleep_param.sleep_night_merge_threshold_s;
    } else {
        return shub_sleep_param.sleep_day_merge_threshold_s;
    }
}

sleep_merge_status_t sleep_check_merge_status(sleep_manager_t *manager,
                                              uint32_t input_time)
{
    if (!manager || manager->segments.count == 0) {
        return MERGE_STATUS_NO_PREVIOUS_SEGMENT;
    }

    sleep_segment_t *last_segment = get_last_segment(manager);
    if (!last_segment) {
        return MERGE_STATUS_NO_PREVIOUS_SEGMENT;
    }

    if (!last_segment->is_completed) {
        return MERGE_STATUS_SEGMENT_NOT_COMPLETED;
    }

    if (!last_segment->can_merge) {
        return MERGE_STATUS_SEGMENT_NOT_MERGEABLE;
    }

    int32_t threshold = sleep_get_merge_threshold_with_cross_time(
        last_segment->end_time, input_time);

    if (is_time_gap_over_threshold(last_segment->end_time, input_time,
                                   threshold)) {
        return MERGE_STATUS_TIME_GAP_TOO_LARGE;
    }

    if (!last_segment->is_valid) {
        return MERGE_STATUS_SEGMENT_INVALID;
    }

    if (manager->window_start_time > 0) {
        int64_t time_since_window_start =
            sleep_time_gap_s(manager->window_start_time, input_time);
        if (time_since_window_start == 0) {
            return MERGE_STATUS_IN_WINDOW_PERIOD_START;
        }
        else if (time_since_window_start <= shub_sleep_param.sleep_no_merge_period_s) {
            return MERGE_STATUS_IN_WINDOW_PERIOD;
        }
    }

    return MERGE_STATUS_CAN_MERGE;
}

const char *sleep_merge_status_to_string(sleep_merge_status_t status)
{
    switch (status) {
        case MERGE_STATUS_CAN_MERGE:
            return "MERGE_STATUS_CAN_MERGE";
        case MERGE_STATUS_NO_PREVIOUS_SEGMENT:
            return "MERGE_STATUS_NO_PREVIOUS_SEGMENT";
        case MERGE_STATUS_CURRENTLY_RECORDING:
            return "MERGE_STATUS_CURRENTLY_RECORDING";
        case MERGE_STATUS_SEGMENT_NOT_MERGEABLE:
            return "MERGE_STATUS_SEGMENT_NOT_MERGEABLE";
        case MERGE_STATUS_SEGMENT_INVALID:
            return "MERGE_STATUS_SEGMENT_INVALID";
        case MERGE_STATUS_TIME_GAP_TOO_LARGE:
            return "MERGE_STATUS_TIME_GAP_TOO_LARGE";
        case MERGE_STATUS_IN_WINDOW_PERIOD:
            return "MERGE_STATUS_IN_WINDOW_PERIOD";
        case MERGE_STATUS_SEGMENT_NOT_COMPLETED:
            return "MERGE_STATUS_SEGMENT_NOT_COMPLETED";
        default:
            return "UNKNOWN_MERGE_STATUS";
    }
}

/**
 * @brief 处理睡眠状态输入数据 - 睡眠分析系统的核心函数
 *
 * 该函数是睡眠分析系统的核心处理函数，负责处理所有类型的睡眠状态输入，
 * 包括睡眠状态（AWAKE、REM、LIGHT、DEEP）和非睡眠状态（STATIC、WALK等）。
 * 函数实现了完整的睡眠规则逻辑，包括状态过滤、段合并、窗口期管理等。
 *
 * @param manager 睡眠管理器指针，包含所有睡眠段和状态记录
 * @param input   输入的睡眠状态记录，包含状态类型和时间戳
 *
 * @return sleep_error_t 处理结果错误码
 *         - SLEEP_ERROR_OK: 处理成功
 *         - SLEEP_ERROR_INVALID_PARAM: 无效参数（manager或input为NULL）
 *         - SLEEP_ERROR_INVALID_TIME: 无效时间（时间≤0或时间倒退）
 *         - SLEEP_ERROR_MEMORY_ALLOC: 内存分配失败
 *         - 其他错误码: 具体的处理错误
 *
 * @note 睡眠规则实现说明：
 *
 * 【规则1】状态去重：相同状态的连续输入会被忽略，不更新时间戳
 * 【规则2】智能合并：根据时间段采用不同合并阈值
 *   - 白天（7:00-22:00）：20分钟阈值
 *   - 夜晚（22:00-7:00）：1小时阈值
 *   - 跨时间段：使用较短阈值（20分钟）
 * 【规则3】实时更新：每次状态输入都更新睡眠段信息（开始/结束时间、状态等）
 * 【规则4】时长验证：睡眠段最短30分钟，低于此值标记为无效
 * 【规则5】时长限制：睡眠段最长24小时，超过此值标记为无效
 * 【规则7】非惰性：任意时间查看都能获得当前完整睡眠信息
 * 【规则9】时间单位：所有时间计算以秒为单位
 * 【规则10】窗口期延迟合并：
 *   - 从第一个无法合并的睡眠段开始计算3小时窗口期
 *   - 窗口期内满足合并条件的段不立即合并，而是独立创建
 *   - 窗口期结束或新的不可合并段出现时，统一合并窗口期内的段
 * 【规则13】睡眠状态分类：AWAKE、REM、LIGHT、DEEP为睡眠状态，其他为非睡眠状态
 * 【规则14】强制终止：PERSISTENT_MODE、USER_INTERRUPT_END立即终止睡眠且不可合并
 * 【规则15】WALK状态：可合并的非睡眠状态，记录但不计入睡眠时长统计
 * 【规则16】自动清理：支持删除早期睡眠段的功能
 *
 * @warning 线程安全：此函数不是线程安全的，多线程环境下需要外部同步
 * @warning 时间要求：输入时间必须严格递增，不允许时间倒退
 * @warning 内存管理：函数内部会自动管理内存，调用者不需要释放返回的数据
 *
 * @see sleep_manager_init() 管理器初始化
 * @see sleep_manager_destroy() 管理器清理
 * @see sleep_state_t 睡眠状态枚举定义
 * @see sleep_state_record_t 睡眠状态记录结构
 *
 * @example 基本使用示例：
 * @code
 * sleep_manager_t manager;
 * sleep_manager_init(&manager);
 *
 * sleep_state_record_t input = {DATA_MANAGER_ACTIVITY_TYPE_LIGHTSLEEP, 1752657924};
 * sleep_error_t result = sleep_manager_process_input(&manager, &input);
 * if (result == SLEEP_ERROR_OK) {
 *     printf("睡眠状态处理成功\n");
 * }
 *
 * sleep_manager_destroy(&manager);
 * @endcode
 */
sleep_error_t sleep_manager_process_input(sleep_manager_t *manager,
                                          const sleep_state_record_t *input)
{
    if (!manager || !input) {
        return SLEEP_ERROR_INVALID_PARAM;
    }
    if (!manager->is_initialized) {
        sleep_manager_init(manager);
    }
    // printf("%s time: %d, state: %d\n", __func__, input->time, input->state);

    if (input->time <= 0) {
        return SLEEP_ERROR_INVALID_TIME; /* 【规则9】时间必须为正数（以秒为单位） */
    }

    /* 【规则7】非惰性更新：确保时间严格递增，防止时间倒退 */
    if (manager->last_input.time > 0 && input->time < manager->last_input.time) {
        return SLEEP_ERROR_INVALID_TIME;
    }

    sleep_error_t error = SLEEP_ERROR_OK;

    /* === 数据清理阶段 === */
    /* 清理结束时间超过24小时的睡眠段数据 */
    error = sleep_manager_remove_old_segments(manager, input->time);
    if (error != SLEEP_ERROR_OK) {
        return error;
    }

    /* === 状态过滤阶段 === */
    /* 【规则1】状态去重：相同状态的连续输入会被忽略，不更新时间戳 */
    /* 这确保了一个状态的结束时间是下一个状态的开始时间 */
    if (manager->last_input.state == input->state) {
        /* 更新last_input时间但不创建新记录，属于同一段的延续 */
        manager->last_input = *input;
        // printf("[%s], sleep data no change!\n", __func__);
        return error;
    }

    /* === 状态记录阶段 === */
    /* 【规则3】【规则7】实时更新：每次状态输入都记录，确保非惰性更新 */
    sleep_state_record_t new_record = { .state = input->state,
                                        .time = input->time };

    if (!record_list_add(&manager->state_records, &new_record)) {
        return SLEEP_ERROR_INVALID_PARAM;
    }

    /* === 窗口期管理阶段 === */
    /* 【规则10】窗口期延迟合并：检查3小时窗口期是否结束，需要合并 */
    /* 无论睡眠状态还是非睡眠状态都要判断窗口期 */
    if (check_window_period_is_over(manager, input->time)) {
        error = merge_all_segments_in_window_period(manager);
        if (error != SLEEP_ERROR_OK) {
            return error;
        }
    }

    uint8_t send_to_ap_flag = 0;
    uint8_t sleep_end_flag = 0;

    /* === 睡眠状态处理阶段 === */
    /* 【规则13】睡眠状态分类：AWAKE、REM、LIGHT、DEEP为睡眠状态，其他为非睡眠状态
     */
    if (is_sleep_status(input->state)) {
        if (!is_sleep_recording(manager)) {
            /* 非睡眠时进入睡眠：只有浅睡或深睡才允许进入睡眠 */
            if (!can_start_sleep_segment(input->state)) {
                /* REM或AWAKE不触发创建新段，直接返回成功（只记录状态） */
                manager->last_input = *input;
                return SLEEP_ERROR_OK;
            }

            /* 当前没有活跃睡眠段，需要检查是否与前一段合并或创建新段 */
            sleep_merge_status_t merge_status =
                sleep_check_merge_status(manager, input->time);
            // printf("merge_status: %s\n", sleep_merge_status_to_string(merge_status));
            switch (merge_status) {
                case MERGE_STATUS_TIME_GAP_TOO_LARGE:
                    /* 【规则2】时间间隔超过合并阈值（白天20分钟/夜晚1小时/跨时段20分钟） */
                    /* 先合并窗口期内的段，然后标记前段不可合并，创建新段和新窗口期 */
                    merge_all_segments_in_window_period(manager);

                    sleep_segment_t *last_segment = get_last_segment(manager);
                    if (last_segment) {
                        last_segment->can_merge = false; /* 【规则14】标记为不可合并 */
                    }

                    error = create_new_segment(manager, input);
                    /* 【规则10】启动新的3小时窗口期 */
                    manager->window_start_time = input->time;
                    manager->window_start_segment_index = manager->current_segment_index;
                    break;

                case MERGE_STATUS_CAN_MERGE:
                    /* 【规则2】满足合并条件，重新激活上一个睡眠段 */
                    /* 先处理窗口期内的段合并，然后与当前段合并 */
                    error = merge_all_segments_in_window_period(manager);
                    error = merge_with_current_segment(manager, input);
                    break;

                case MERGE_STATUS_IN_WINDOW_PERIOD: {
                    /* 【规则10】在3小时窗口期内，延迟合并，直接创建新段 */
                    error = create_new_segment(manager, input);

                    /* 标记窗口期内有未合并的段 */
                    sleep_segment_t *last_segment = get_last_segment(manager);
                    if (last_segment &&
                        last_segment->start_time - manager->window_start_time > 0) {
                        manager->has_unmerged_segments_in_window = true;
                    }
                    break;
                }
                case MERGE_STATUS_IN_WINDOW_PERIOD_START:
                    /* 【规则10】在窗口期开始点，创建新段但不合并 */
                    error = create_new_segment(manager, input);
                    break;

                case MERGE_STATUS_NO_PREVIOUS_SEGMENT:
                case MERGE_STATUS_SEGMENT_NOT_MERGEABLE:
                case MERGE_STATUS_SEGMENT_INVALID:
                    /* 第一个段或前段不可合并，创建新段 */
                    error = create_new_segment(manager, input);
                    manager->window_start_time = input->time;
                    manager->window_start_segment_index = manager->current_segment_index;
                    manager->has_unmerged_segments_in_window = false;
                    break;

                default:
                    /* 未知状态，默认创建新段 */
                    error = create_new_segment(manager, input);
                    break;
            }

            // 发送进入睡眠标志位
            sensorhub_rpc_enter_sleep_cb(input->state);

            if (error != SLEEP_ERROR_OK) {
                return error;
            }
        }
        else {
            /* 【规则3】【规则7】实时更新：当前有活跃睡眠段，更新段信息 */
            error = update_current_segment(manager, input);
            if (error != SLEEP_ERROR_OK) {
                return error;
            }
        }
    }
    else {
        /* === 非睡眠状态处理阶段 === */
        /* 【规则15】WALK状态等非睡眠状态处理 */
        /* 【规则14】强制终止状态：PERSISTENT_MODE、USER_INTERRUPT_END */
        if (is_sleep_recording(manager)) {
            /* 遇到非睡眠状态，结束当前睡眠段 */
            /* 【规则4】【规则5】在此阶段进行睡眠段时长验证（30分钟-24小时） */
            error = end_current_segment(manager, input);

            if (error != SLEEP_ERROR_OK) {
                return error;
            }

            sleep_end_flag = 1;
        }
        else {
            /* 非睡眠状态不创建新的睡眠段，但会被记录在状态记录中 */

            /* 关机或者低电量模式也发数据到ap */
            if (input->state == DATA_MANAGER_ACTIVITY_TYPE_PERSISTENT_MODE_SLEEP_END) {
                send_to_ap_flag = 1;
            }
        }
    }

    /* === 睡眠类型判断阶段 === */
    determine_sleep_type(manager);

    // case：睡眠没有判断阶段就发出去，可能会导致一些短睡眠显示不出来，比如上个状态睡眠还太短，这个状态来会更新状态
    if (sleep_end_flag || send_to_ap_flag) {
        check_sleep_data_update();
    }
    if (sleep_end_flag) {
        sensorhub_rpc_end_sleep_cb(input->state);
    }

    /* === 最终状态更新阶段 === */
    /* 【规则3】【规则7】保存当前输入作为上一次输入，确保实时状态跟踪 */
    manager->last_input = *input;
#if 0
    sleep_ui_print_all_segments(manager);
    printf("current_segment_index %d, window_start_time %d\n", manager->current_segment_index, manager->window_start_time);
#endif
    return SLEEP_ERROR_OK; /* 处理成功完成 */
}

sleep_error_t sleep_manager_get_ui_data(sleep_manager_t *manager,
                                        sleep_ui_data_t *ui_data)
{
    if (!manager || !ui_data) {
        return SLEEP_ERROR_INVALID_PARAM;
    }

    memset(ui_data, 0, sizeof(sleep_ui_data_t));

    /* 统计总睡眠段数 */
    int32_t valid_segments = 0;
    for (uint32_t i = 0; i < manager->segments.count; i++) {
        const sleep_segment_t *segment = &manager->segments.data[i];
        if (segment->is_completed && segment->is_valid) {
            valid_segments++;
        }
    }

    ui_data->total_segments = valid_segments;

    /* 当前睡眠段信息 */
    if (is_sleep_recording(manager)) {
        const sleep_segment_t *current = get_current_segment(manager);
        if (current) {
            ui_data->has_current_segment = true;
            ui_data->current_start_time = current->start_time;
            ui_data->current_state = current->current_state;
        }
    }

    return SLEEP_ERROR_OK;
}

sleep_error_t sleep_manager_clear_all_records(sleep_manager_t *manager)
{
    if (manager == NULL) {
        return SLEEP_ERROR_INVALID_PARAM;
    }

    // uint32_t cleared_count = manager->state_records.count;
    // printf("[INFO] All sleep state records cleared, %u records in total\n", cleared_count);
    manager->state_records.count = 0;

    return SLEEP_ERROR_OK;
}

sleep_error_t sleep_manager_sync_sleep_data_during_setup(sleep_manager_t *manager, const rpc_shub_sleep_data_t *temp_data)
{
    if (manager == NULL || temp_data == NULL) {
        printf("[ERROR] %s: Invalid parameters\n", __func__);
        return SLEEP_ERROR_INVALID_PARAM;
    }
    // printf("[INFO] %s: Sync sleep data during setup, seg_count: %u, rec_count: %u\n", __func__, temp_data->seg_count, temp_data->rec_count);

    /* 清空现有数据 */
    manager->segments.count = 0;
    manager->current_segment_index = -1;

    for (uint32_t i = 0; i < temp_data->seg_count; i++) {
        // printf("[INFO] %s: Sync sleep data during setup, seg_count: %u, rec_count: %u, seg_index: %u\n", __func__, temp_data->seg_count, temp_data->rec_count, i);
        if (!segment_list_add(&manager->segments, &temp_data->segments[i])) {
            printf("[ERROR] %s: Failed to add segment %u to manager\n", __func__, i);
            continue;
        }
    }

    sleep_ui_print_all_segments(manager);

    // printf("[INFO] %s: Successfully imported %u segments, current segment index: %d\n",
    //        __func__, manager->segments.count, manager->current_segment_index);
    return SLEEP_ERROR_OK;
}

const char *sleep_type_to_string(sleep_type_t sleep_type)
{
    switch (sleep_type) {
        case NONE_SLEEP_TYPE:
            return "No Sleep Type";
        case NAP_SLEEP:
            return "Nap";
        case NIGHT_SLEEP:
            return "Night Sleep";
        default:
            return "Unknown Sleep Type";
    }
}

const char *sleep_state_to_string(sleep_state_t state)
{
    switch (state) {
        case DATA_MANAGER_ACTIVITY_TYPE_UNKNOWN:
            return "Unknown";
        case DATA_MANAGER_ACTIVITY_TYPE_STATIC:
            return "Static";
        case DATA_MANAGER_ACTIVITY_TYPE_WALK:
            return "Walk";
        case DATA_MANAGER_ACTIVITY_TYPE_FASTWALK:
            return "Fast Walk";
        case DATA_MANAGER_ACTIVITY_TYPE_RUN:
            return "Run";
        case DATA_MANAGER_ACTIVITY_TYPE_FASTRUN:
            return "Fast Run";
        case DATA_MANAGER_ACTIVITY_TYPE_BIKE:
            return "Bike";
        case DATA_MANAGER_ACTIVITY_TYPE_OFFWRIST:
            return "Off Wrist";
        case DATA_MANAGER_ACTIVITY_TYPE_AWAKE:
            return "Awake";
        case DATA_MANAGER_ACTIVITY_TYPE_REM:
            return "REM Sleep";
        case DATA_MANAGER_ACTIVITY_TYPE_LIGHTSLEEP:
            return "Light Sleep";
        case DATA_MANAGER_ACTIVITY_TYPE_DEEPSLEEP:
            return "Deep Sleep";
        case DATA_MANAGER_ACTIVITY_TYPE_SWIMMING:
            return "Swimming";
        case DATA_MANAGER_ACTIVITY_TYPE_PERSISTENT_MODE_SLEEP_END:
            return "Persistent Mode Sleep End";
        case DATA_MANAGER_ACTIVITY_TYPE_UI_SLEEP_END:
            return "UI Sleep End";
        case DATA_MANAGER_ACTIVITY_TYPE_UNDEFINED:
            return "Undefined";
        default:
            return "Unknown State";
    }
}

void sleep_print_segment(const sleep_segment_t *segment)
{
    if (!segment) {
        printf("  Invalid sleep segment\n");
        return;
    }

    char start_str[64], end_str[64];
    format_timestamp_readable(segment->start_time, start_str, sizeof(start_str));
    format_timestamp_readable(segment->end_time, end_str, sizeof(end_str));

    printf("  Start time: %s\n", start_str);
    printf("  End time: %s\n", end_str);
    printf("  Current state: %s\n", sleep_state_to_string(segment->current_state));
    printf("  Sleep type: %s\n", sleep_type_to_string(segment->sleep_type));
    printf("  Is completed: %s\n", segment->is_completed ? "Yes" : "No");
    printf("  Is valid: %s\n", segment->is_valid ? "Yes" : "No");
    printf("  Can merge: %s\n", segment->can_merge ? "Yes" : "No");
    if (segment->end_time >= segment->start_time) {
        uint32_t duration = segment->end_time - segment->start_time;
        char duration_str[64];
        format_duration_readable(duration, duration_str, sizeof(duration_str));
        printf("  Duration: %s\n", duration_str);
    }
    else {
        printf("  end_time < start_time\n");
    }
}

void sleep_ui_print_all_segments(const sleep_manager_t *manager)
{
    if (!manager) {
        printf("  Invalid manager pointer\n");
        return;
    }

    if (manager->segments.count == 0) {
        printf("  No sleep segments\n");
        return;
    }

    for (uint32_t i = 0; i < manager->segments.count; i++) {
        printf("Sleep segment %u:\n", i + 1);
        sleep_print_segment(&manager->segments.data[i]);
        printf("\n");
    }
}

/**
 * 清理结束时间超过24小时的睡眠段数据
 * @param manager 睡眠管理器
 * @param current_time 当前时间戳
 * @return 错误码
 */
sleep_error_t sleep_manager_remove_old_segments(sleep_manager_t *manager, uint32_t current_time)
{
    if (!manager) {
        return SLEEP_ERROR_INVALID_PARAM;
    }

    uint32_t write_index = 0;

    /* 遍历所有睡眠段，保留结束时间在24小时内的数据 */
    for (uint32_t read_index = 0; read_index < manager->segments.count; read_index++) {
        sleep_segment_t *segment = &manager->segments.data[read_index];

        /* 计算睡眠段的结束时间 */
        uint32_t segment_end_time = segment->end_time;
        if (!segment->is_completed && segment->start_time > 0) {
            /* 对于未完成的睡眠段，使用当前时间作为结束时间 */
            segment_end_time = current_time;
        }

        /* 检查睡眠段是否在24小时内 */
        if (segment_end_time > 0 && (current_time - segment_end_time) <= shub_sleep_param.sleep_max_duration_s) {
            /* 保留这个睡眠段 */
            if (write_index != read_index) {
                manager->segments.data[write_index] = *segment;
            }

            /* 更新当前活跃睡眠段索引 */
            if (manager->current_segment_index == (int32_t)read_index) {
                manager->current_segment_index = (int32_t)write_index;
            }

            /* 更新窗口期起始段索引 */
            if (manager->window_start_segment_index == (int32_t)read_index) {
                manager->window_start_segment_index = (int32_t)write_index;
            }

            write_index++;
        }
        else {
            /* 删除这个睡眠段 */
            // printf("->>[sleep] Removing expired sleep segment: start_time=%u, end_time=%u, expired for %u seconds\n",
            //        segment->start_time, segment_end_time,
            //        current_time - segment_end_time);

            /* 如果删除的是当前活跃段，需要重置索引 */
            if (manager->current_segment_index == (int32_t)read_index) {
                manager->current_segment_index = -1;
            }

            /* 如果删除的是窗口期起始段，需要重置窗口期 */
            if (manager->window_start_segment_index == (int32_t)read_index) {
                manager->window_start_segment_index = -1;
                manager->window_start_time = 0;
                manager->has_unmerged_segments_in_window = false;
            }
        }
    }

    /* 更新睡眠段数量 */
    //uint32_t removed_count = manager->segments.count - write_index;
    manager->segments.count = write_index;

    /* 调整索引值，确保它们在有效范围内 */
    if (manager->current_segment_index >= (int32_t)manager->segments.count) {
        manager->current_segment_index = -1;
    }

    if (manager->window_start_segment_index >= (int32_t)manager->segments.count) {
        manager->window_start_segment_index = -1;
        manager->window_start_time = 0;
        manager->has_unmerged_segments_in_window = false;
    }

    // if (removed_count > 0) {
    //     printf("->>[sleep] Cleanup completed: %u expired sleep segments removed, %u segments remaining\n",
    //            removed_count, manager->segments.count);
    // }

    return SLEEP_ERROR_OK;
}

sleep_error_t sleep_manager_get_sleep_info(sleep_manager_t *manager, rpc_shub_sleep_data_t *sleep_data)
{
    if (manager == NULL || sleep_data == NULL) {
        return SLEEP_ERROR_INVALID_PARAM;
    }
    sleep_data->seg_count = manager->segments.count;
    sleep_data->segments = manager->segments.data;
    sleep_data->rec_count = manager->state_records.count;
    sleep_data->records = manager->state_records.records;
    return SLEEP_ERROR_OK;
}

bool sleep_manager_has_new_data(sleep_manager_t *manager)
{
    static uint32_t last_check_time = 0;

    if (!manager) {
        return false;
    }
    // printf("->>[sleep] last_check_time %u\n", last_check_time);

    /* 检查是否有新的状态记录数据 */
    sleep_state_record_t *last_record = get_last_record(manager);
    if (last_record == NULL) {
        return false;
    }

    if (last_record->time > last_check_time) {
        last_check_time = last_record->time;
        return true;
    }

    /* 检查最后输入的数据时间 */
    if (manager->last_input.time > last_check_time) {
        last_check_time = manager->last_input.time;
        return true;
    }

    /* 检查是否有新的睡眠段数据 */
    sleep_segment_t *last_segment = get_last_segment(manager);
    if (!last_segment) {
        return false;
    }
    if (last_segment->end_time > last_check_time) {
        last_check_time = last_segment->end_time;
        return true;
    }

    return false;
}

void sleep_param_init(sleep_param_t *sleep_param)
{
    memcpy(&shub_sleep_param, sleep_param, sizeof(sleep_param_t));
}

sleep_param_t *get_sleep_param()
{
    return &shub_sleep_param;
}
