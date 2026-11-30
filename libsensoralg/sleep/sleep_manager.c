/*
 * 1. 管理器只按 item 读取、修改和删除，不遍历块或访问 payload；块 id 与删块回调不对外暴露，内存布局和块释放由 chained_chunk_buffer 管理。例外：恢复收尾标记 synced（sleep_restore_mark_synced）和未同步检查（sleep_chain_has_unsynced）按块遍历。
 * 2. 修改链上元素时先拷贝到局部变量，再用 chained_chunk_buffer_set_item 写回并检查返回值，失败返回 SLEEP_ERROR_INVALID_STATE；不拿可写指针。
 * 3. 开机恢复不判断本地是否已有数据：MCU 帧直接写入活链，不做删除或覆盖判断；管理器不加锁，调用方也不持锁，所有权由 sleep.c 的 sleep_state 决定。理由：开机后、恢复成功前 MCU 拒收增量帧，shub 新采的数据从未同步过，丢弃不会丢已落盘的历史。
 * 4. 过期删除只删连续的过期前缀，且不触发同步：
 *    segments：已结束且已同步并超过 24 小时，或超过 7 天（不区分同步与结束状态）；每删一段，活跃段索引前移。
 *    records：已同步且早于首个保留段 start_time（没有保留段时即全部已同步记录），或超过 7 天；超过 7 天的记录不看同步状态强制删除。
 * 5. sleep_type 只由 shub 维护：沿用本地自然日判断（is_timestamp_today），输入和亮屏补发前刷新，实际变化才写回；写回会把块标为未同步，下一轮同步带上。
 * 6. sleep_ops.xxx() 调用行尾用 // 注明实际注册的函数（注册在 sleep.c 的 sleep_init），改注册时同步改这些注释。
 * 7. sleep_param_t 的 5 个字段按原始结构跨核传输，布局必须与 MCU 侧 libwatch/watchhal/include/sleep_interface.h 一致，两端一起改。
 * 8. 时间宏由本文件包含的 sleep_utils.h 提供；sleep_manager.h 不包含它，时间宏只在实现文件中使用。
 *
 * 关键流程：
 * - 恢复收尾 sleep_manager_finish_restore：标记已同步 -> 恢复 last_input -> 末段未结束时重算活跃段索引。
 * - 段结束或关机低电 sleep_manager_process_input：调用 ops.sync（sleep_sync_send），失败不立即重试，等下一次同步触发。
 * - 过期删除由 sleep.c 触发，管理器只删不同步：收到 synctime 时在 sensorhub 线程执行，抢不到 BUSY 则这次不删；数据输入入口在开机满 1 小时后每 24 小时做一次 7 天兜底（synctime=0）；亮屏、补发、关机低电不删。
 *
 * shortcut: 丢弃时若已在记录睡眠段，不补发 sleep_end（开机到恢复只有几秒，算法来不及判定入睡）。
 */
#include "sleep_manager.h"
#include "sleep_utils.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

static sleep_manager_ops_t sleep_ops;

static sleep_param_t shub_sleep_param;

bool is_sleep_recording(const sleep_manager_t *manager)
{
    return manager && manager->current_segment_index >= 0;
}

const sleep_segment_t *get_current_segment(sleep_manager_t *manager)
{
    if (!is_sleep_recording(manager)) {
        return NULL;
    }
    return chained_chunk_buffer_get_item(&manager->segments, manager->current_segment_index);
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

    segment->is_valid = current_duration >= (int32_t)shub_sleep_param.sleep_min_duration_s &&
                        current_duration <= (int32_t)shub_sleep_param.sleep_max_duration_s;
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
    chained_chunk_buffer_init(&manager->records, sizeof(sleep_state_record_t));
    chained_chunk_buffer_init(&manager->segments, sizeof(sleep_segment_t));

    manager->current_segment_index = -1;
    manager->last_input.time = 0;
    manager->last_input.state = DATA_MANAGER_ACTIVITY_TYPE_UNKNOWN;

    manager->is_initialized = true;
    return SLEEP_ERROR_OK;
}

sleep_error_t sleep_manager_destroy(sleep_manager_t *manager)
{
    if (!manager) {
        return SLEEP_ERROR_INVALID_PARAM;
    }
    chained_chunk_buffer_clear(&manager->records);
    chained_chunk_buffer_clear(&manager->segments);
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
void sleep_manager_update_sleep_type(sleep_manager_t *manager)
{
    if (!manager) {
        return;
    }
    bool have_night_sleep = false;

    for (uint32_t i = 0; i < manager->segments.total_item_count; i++) {
        const sleep_segment_t *stored = chained_chunk_buffer_get_item(&manager->segments, i);
        if (stored == NULL) {
            continue;
        }
        sleep_segment_t seg = *stored;

        bool is_today = sleep_ops.is_today && sleep_ops.is_today(seg.end_time); // is_timestamp_today
        int32_t duration = seg.end_time - seg.start_time;
        if (!is_today || duration < (int32_t)shub_sleep_param.sleep_min_duration_s) {
            seg.sleep_type = NONE_SLEEP_TYPE;
        }
        else if (!have_night_sleep && sleep_ops.overlaps_ideal_time &&
                 sleep_ops.overlaps_ideal_time(seg.start_time, seg.end_time)) { // segment_overlaps_sleep_ideal_time
            have_night_sleep = true;
            seg.sleep_type = NIGHT_SLEEP;
        }
        else {
            seg.sleep_type = NAP_SLEEP;
        }
        if (seg.sleep_type != stored->sleep_type) {
            chained_chunk_buffer_set_item(&manager->segments, i, &seg);
        }
    }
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
    segment->can_merge = true;  /* 默认可以合并 */
    segment->sleep_type = NONE_SLEEP_TYPE;

    return SLEEP_ERROR_OK;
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

    if (!chained_chunk_buffer_append(&manager->segments, &new_segment)) {
        return SLEEP_ERROR_MEMORY_ALLOC;
    }
    manager->current_segment_index = manager->segments.total_item_count - 1;

    return SLEEP_ERROR_OK;
}

static sleep_error_t
merge_with_current_segment(sleep_manager_t *manager,
                           const sleep_state_record_t *input)
{
    const sleep_segment_t *stored = chained_chunk_buffer_back(&manager->segments);
    if (!stored) {
        return SLEEP_ERROR_INVALID_STATE;
    }
    sleep_segment_t last_segment = *stored;

    last_segment.is_completed = false;
    last_segment.current_state = input->state;
    last_segment.end_time = input->time;

    size_t last_index = manager->segments.total_item_count - 1;

    sleep_segment_check_realtime_validity(&last_segment, input->time);
    if (!chained_chunk_buffer_set_item(&manager->segments, last_index, &last_segment)) {
        return SLEEP_ERROR_INVALID_STATE;
    }
    manager->current_segment_index = last_index;

    return SLEEP_ERROR_OK;
}

static sleep_error_t update_current_segment(sleep_manager_t *manager,
                                            const sleep_state_record_t *input)
{
    if (!is_sleep_recording(manager)) {
        return SLEEP_ERROR_INVALID_STATE;
    }

    const sleep_segment_t *stored = get_current_segment(manager);
    if (!stored) {
        return SLEEP_ERROR_INVALID_STATE;
    }
    sleep_segment_t current = *stored;

    current.current_state = input->state;
    current.end_time = input->time;

    sleep_segment_check_realtime_validity(&current, input->time);
    if (!chained_chunk_buffer_set_item(&manager->segments, manager->current_segment_index, &current)) {
        return SLEEP_ERROR_INVALID_STATE;
    }
    return SLEEP_ERROR_OK;
}

static sleep_error_t end_current_segment(sleep_manager_t *manager,
                                         const sleep_state_record_t *input)
{
    if (!is_sleep_recording(manager)) {
        return SLEEP_ERROR_INVALID_STATE;
    }

    const sleep_segment_t *stored = get_current_segment(manager);
    if (!stored) {
        return SLEEP_ERROR_INVALID_STATE;
    }
    sleep_segment_t current = *stored;

    current.end_time = input->time;
    current.is_completed = true;

    sleep_error_t error = sleep_segment_validate(&current);
    if (error == SLEEP_ERROR_SEGMENT_TOO_SHORT) {
        current.is_valid = false;
    }
    else if (error == SLEEP_ERROR_SEGMENT_TOO_LONG) {
        current.is_valid = false;
    }
    else {
        current.is_valid = true;
    }
    if (!chained_chunk_buffer_set_item(&manager->segments, manager->current_segment_index, &current)) {
        return SLEEP_ERROR_INVALID_STATE;
    }

    manager->current_segment_index = -1;

    return SLEEP_ERROR_OK;
}

/* 获取跨时间段的合并阈值：前段结束和新段开始都在理想睡眠时间段内用夜晚阈值，否则用白天阈值 */
int32_t sleep_get_merge_threshold_with_cross_time(uint32_t end_time,
                                                  uint32_t start_time)
{
    /* 将原来的夜晚时间段换成可配置的理想睡眠时间段 */
    bool end_is_night = sleep_ops.in_ideal_time && sleep_ops.in_ideal_time(end_time); // is_sleep_ideal_time
    bool start_is_night = sleep_ops.in_ideal_time && sleep_ops.in_ideal_time(start_time); // is_sleep_ideal_time

    if (start_is_night && end_is_night) {
        return shub_sleep_param.sleep_night_merge_threshold_s;
    } else {
        return shub_sleep_param.sleep_day_merge_threshold_s;
    }
}

sleep_merge_status_t sleep_check_merge_status(sleep_manager_t *manager,
                                              uint32_t input_time)
{
    if (!manager || manager->segments.total_item_count == 0) {
        return MERGE_STATUS_NO_PREVIOUS_SEGMENT;
    }

    const sleep_segment_t *last_segment = chained_chunk_buffer_back(&manager->segments);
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
 * 函数实现了完整的睡眠规则逻辑，包括状态过滤、段合并等。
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
 * 【规则2】合并：两段间隔不超过合并阈值就合并（阈值由 MCU 通过 sleep_param 下发）
 *   - 前段结束和新段开始都在理想睡眠时间段内：sleep_night_merge_threshold_s（当前 24 小时，即都合并）
 *   - 否则：sleep_day_merge_threshold_s（当前 1 分钟，状态间隔都大于 1 分钟，即不合并）
 * 【规则3】实时更新：每次状态输入都更新睡眠段信息（开始/结束时间、状态等）
 * 【规则4】时长验证：睡眠段最短30分钟，低于此值标记为无效
 * 【规则5】时长限制：睡眠段最长24小时，超过此值标记为无效
 * 【规则7】非惰性：任意时间查看都能获得当前完整睡眠信息
 * 【规则9】时间单位：所有时间计算以秒为单位
 * 【规则13】睡眠状态分类：AWAKE、REM、LIGHT、DEEP为睡眠状态，其他为非睡眠状态
 * 【规则14】强制终止：PERSISTENT_MODE立即终止当前睡眠段，但保留后续合并能力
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
    // printf("%s time: %d, state: %d\n", __func__, input->time, input->state);

    if (input->time <= 0) {
        return SLEEP_ERROR_INVALID_TIME; /* 【规则9】时间必须为正数（以秒为单位） */
    }

    /* 【规则7】非惰性更新：确保时间严格递增，防止时间倒退 */
    if (manager->last_input.time > 0 && input->time < manager->last_input.time) {
        return SLEEP_ERROR_INVALID_TIME;
    }

    sleep_error_t error = SLEEP_ERROR_OK;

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

    if (!chained_chunk_buffer_append(&manager->records, &new_record)) {
        return SLEEP_ERROR_INVALID_PARAM;
    }

    uint8_t low_battery_or_shutdown_flag = 0;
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
                case MERGE_STATUS_TIME_GAP_TOO_LARGE: {
                    /* 【规则2】不满足合并间隔：标记前段不可合并，创建新段 */
                    const sleep_segment_t *stored = chained_chunk_buffer_back(&manager->segments);
                    if (stored) {
                        sleep_segment_t last_segment = *stored;
                        last_segment.can_merge = false; /* 【规则14】标记为不可合并 */
                        if (!chained_chunk_buffer_set_item(&manager->segments,
                                                           manager->segments.total_item_count - 1,
                                                           &last_segment)) {
                            error = SLEEP_ERROR_INVALID_STATE;
                            break;
                        }
                    }

                    error = create_new_segment(manager, input);
                    break;
                }

                case MERGE_STATUS_CAN_MERGE:
                    /* 【规则2】满足合并间隔，重新激活上一个睡眠段 */
                    error = merge_with_current_segment(manager, input);
                    break;

                case MERGE_STATUS_NO_PREVIOUS_SEGMENT:
                case MERGE_STATUS_SEGMENT_NOT_MERGEABLE:
                case MERGE_STATUS_SEGMENT_INVALID:
                    /* 第一个段或前段不可合并，创建新段 */
                    error = create_new_segment(manager, input);
                    break;

                default:
                    /* 未知状态，默认创建新段 */
                    error = create_new_segment(manager, input);
                    break;
            }

            // 发送进入睡眠标志位
            if (sleep_ops.sleep_enter) {
                sleep_ops.sleep_enter(input->state); // sensorhub_rpc_enter_sleep_cb
            }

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
                low_battery_or_shutdown_flag = 1;
            }
        }
    }

    /* === 睡眠类型判断阶段 === */
    sleep_manager_update_sleep_type(manager);

    // case：睡眠没有判断阶段就发出去，可能会导致一些短睡眠显示不出来，比如上个状态睡眠还太短，这个状态来会更新状态
    if ((sleep_end_flag || low_battery_or_shutdown_flag) && sleep_ops.sync) {
        sleep_ops.sync(); // sleep_sync_send
    }
    if (sleep_end_flag && sleep_ops.sleep_end) {
        sleep_ops.sleep_end(input->state); // sensorhub_rpc_end_sleep_cb
    }

    /* === 最终状态更新阶段 === */
    /* 【规则3】【规则7】保存当前输入作为上一次输入，确保实时状态跟踪 */
    manager->last_input = *input;
#if 0
    sleep_ui_print_all_segments(manager);
    printf("current_segment_index %d\n", manager->current_segment_index);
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
    for (uint32_t i = 0; i < manager->segments.total_item_count; i++) {
        const sleep_segment_t *segment = chained_chunk_buffer_get_item(&manager->segments, i);
        if (!segment) {
            continue;
        }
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

/* 恢复期间的块是 MCU 已有的历史，标为已同步，下一轮同步不再整段回发 MCU。 */
static void sleep_restore_mark_synced(chained_chunk_buffer_t *chain)
{
    for (chained_chunk_buffer_block_t *block = chain->head; block; block = block->next) {
        block->synced = true;
    }
}

sleep_error_t sleep_manager_finish_restore(sleep_manager_t *manager)
{
    if (!manager) {
        return SLEEP_ERROR_INVALID_PARAM;
    }
    sleep_restore_mark_synced(&manager->records);
    sleep_restore_mark_synced(&manager->segments);

    const sleep_state_record_t *last = chained_chunk_buffer_back(&manager->records);
    if (last) {
        manager->last_input = *last;
    }
    const sleep_segment_t *segment = chained_chunk_buffer_back(&manager->segments);
    if (segment && !segment->is_completed) {
        manager->current_segment_index = (int32_t)manager->segments.total_item_count - 1;
        manager->last_input = (sleep_state_record_t){ .state = segment->current_state,
                                                     .time = segment->end_time };
    }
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

    if (manager->segments.total_item_count == 0) {
        printf("  No sleep segments\n");
        return;
    }

    for (uint32_t i = 0; i < manager->segments.total_item_count; i++) {
        printf("Sleep segment %u:\n", i + 1);
        const sleep_segment_t *segment = chained_chunk_buffer_get_item(&manager->segments, i);
        if (segment) {
            sleep_print_segment(segment);
        }
        printf("\n");
    }
}

static bool sleep_time_older_than(uint32_t now, uint32_t time, uint32_t age)
{
    return now > time && now - time > age;
}

/* 已结束且已同步（不晚于 synctime）超过 24 小时，或超过 7 天（不区分同步与结束状态）。 */
static bool sleep_segment_expired(const sleep_segment_t *segment, uint32_t now, uint32_t synctime)
{
    if (sleep_time_older_than(now, segment->end_time, SLEEP_UNSYNCED_KEEP_S)) {
        return true;
    }
    return segment->is_completed &&
           synctime != 0 &&
           segment->end_time <= synctime &&
           sleep_time_older_than(now, segment->end_time, SLEEP_SYNCED_SEGMENT_KEEP_S);
}

void sleep_manager_register_ops(const sleep_manager_ops_t *ops)
{
    sleep_ops = *ops;
}

bool sleep_manager_remove_expired_data(sleep_manager_t *manager, uint32_t now, uint32_t synctime)
{
    if (!manager) {
        return false;
    }
    bool removed = false;
    while (true) {
        const sleep_segment_t *segment = chained_chunk_buffer_front(&manager->segments);
        if (!segment || !sleep_segment_expired(segment, now, synctime)) {
            break;
        }
        chained_chunk_buffer_pop(&manager->segments);
        removed = true;
        if (manager->current_segment_index >= 0) {
            --manager->current_segment_index;
        }
    }
    const sleep_segment_t *first_segment = chained_chunk_buffer_front(&manager->segments);
    while (true) {
        const sleep_state_record_t *record = chained_chunk_buffer_front(&manager->records);
        if (!record) {
            break;
        }
        bool before_first_segment = !first_segment || record->time < first_segment->start_time;
        bool synced = synctime && record->time <= synctime;
        if (!(before_first_segment && synced) &&
            !sleep_time_older_than(now, record->time, SLEEP_UNSYNCED_KEEP_S)) {
            break;
        }
        chained_chunk_buffer_pop(&manager->records);
        removed = true;
    }
    return removed;
}

static bool sleep_chain_has_unsynced(const chained_chunk_buffer_t *chain)
{
    for (const chained_chunk_buffer_block_t *block = chain->head; block; block = block->next) {
        if (!block->synced) {
            return true;
        }
    }
    return false;
}

bool sleep_manager_has_new_data(sleep_manager_t *manager)
{
    if (!manager) {
        return false;
    }
    return sleep_chain_has_unsynced(&manager->records) ||
           sleep_chain_has_unsynced(&manager->segments);
}

void sleep_param_set(sleep_param_t *sleep_param)
{
    memcpy(&shub_sleep_param, sleep_param, sizeof(sleep_param_t));
}

sleep_param_t *get_sleep_param()
{
    return &shub_sleep_param;
}
