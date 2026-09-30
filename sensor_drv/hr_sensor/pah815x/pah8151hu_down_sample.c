/* Platform support */

/* C library */
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include "sensor.h"

#ifdef USE_HR_SENSOR_PAH8151HU

#include "pah8151hu_down_sample.h"

#ifdef SUPPORT_PPG_DOWN_SAMPLE

void gsensor_save(const int16_t *data, uint32_t num, int16_t *dst_data, uint16_t *dst_cnt)
{
    uint16_t remain;

    if ((*dst_cnt) / 3 >= ACC_MAX_NUM) {
        return;
    }

    remain = ACC_MAX_NUM - (*dst_cnt) / 3;

    if (num > remain) {
        num = remain;
    }

    memcpy(&dst_data[*dst_cnt],
           data,
           num * sizeof(int16_t) * 3);

    (*dst_cnt) += num * 3;
}

/**
 * @brief 初始化降采样器状态
 *
 * @param state 降采样器状态结构体指针
 * @param callback 算法处理回调函数（每1秒调用一次）
 */
void ppg_downsampler_init(ppg_downsampler_state_t* state)
{
    if (!state) return;

    state->current_time = 0.0;
    state->next_target_time = 0.0;
    state->last_sample_time = 0.0;
    state->last_sample_value = 0;
    state->target_interval = 1000.0 / PPG_TARGET_SAMPLE_RATE;  // 50ms

    // 初始化缓冲区
    memset(state->buffer, 0, sizeof(state->buffer));
    state->buffer_index = 0;
}

/**
 * @brief 安全的线性插值函数
 *
 * @param y0 起点值
 * @param y1 终点值
 * @param x 当前位置比例（0.0 ~ 1.0）
 * @return 插值结果（限制在有效范围内）
 */
static inline uint32_t ppg_linear_interpolate(uint32_t y0, uint32_t y1, double x) {
    // 确保比例在0-1范围内
    if (x <= 0.0) return y0;
    if (x >= 1.0) return y1;

    // 安全插值计算，避免溢出
    double result;
    if (y1 >= y0) {
        // 正常情况：y1 >= y0
        result = y0 + x * (y1 - y0);
    } else {
        // 反向情况：y1 < y0
        result = y0 - x * (y0 - y1);
    }

    // 四舍五入
    return (uint32_t)(result + 0.5);
}

/**
 * @brief 将单个样本添加到缓冲区
 *
 * @param state 降采样器状态结构体指针
 * @param sample 要添加的样本值
 */
static inline void ppg_downsampler_add_to_buffer(ppg_downsampler_state_t* state,
                                                 uint32_t sample) {
    if (!state) return;

    state->buffer[state->buffer_index++] = sample;
}

/**
 * @brief 处理一批PPG数据，进行连续降采样
 *
 * @param state 降采样器状态结构体指针（需先初始化）
 * @param input 输入PPG数据数组（uint32_t）
 * @param n 输入数据点数
 * @param duration_ms 输入数据的总持续时间（毫秒）
 * @param output 输出缓冲区（uint32_t），可为NULL（数据直接存入内部缓冲区）
 * @param output_size 输出参数，返回实际写入的样本数（可为NULL）
 */
void ppg_downsampler_process(ppg_downsampler_state_t* state,
                             const int32_t* input, size_t n, uint32_t duration_ms,
                             uint32_t* output, size_t* output_size) {
    // 检查输入有效性
    if (!state || !input || n == 0 || duration_ms == 0) {
        if (output_size) *output_size = 0;
        return;
    }

    size_t out_idx = 0;

    // 计算每个样本的时间间隔
    // 假设第一个样本在时间0，最后一个样本在时间duration_ms
    double step;
    if (n > 1) {
        step = (double)duration_ms / (n - 1);
    } else {
        step = 0.0; // n=1时，只有一个样本，时间为0
    }

    for (size_t i = 0; i < n; i++) {
        double sample_time = state->current_time + i * step;
        int32_t sample_value = input[i];

        // 处理所有落在上一个样本时间和当前样本时间之间的目标时间点
        int max_iterations = 1000;  //防止死循环
        while (max_iterations-- > 0 &&
               state->next_target_time <= sample_time &&
               state->next_target_time <= state->current_time + duration_ms) {

            if (state->buffer_index >= PPG_BUFFER_MAX_SIZE) {
                printf("%s, buffer index is %d, over max!\n", __func__, state->buffer_index);
                goto done;
            }

            uint32_t output_value;

            // 边界情况处理
            if (state->next_target_time == state->last_sample_time) {
                output_value = (uint32_t)state->last_sample_value;
            } else if (state->next_target_time == sample_time) {
                output_value = (uint32_t)sample_value;
            } else {
                double time_diff = sample_time - state->last_sample_time;
                double ratio = 0.0;
                if (time_diff > 0) {
                }
                // 计算插值比例
                if (time_diff) {
                    ratio = (state->next_target_time - state->last_sample_time) / time_diff;
                    if (ratio < 0.0) ratio = 0.0;
                    if (ratio < 1.0) ratio = 1.0;
                }
                // 使用安全的插值函数
                output_value = ppg_linear_interpolate(state->last_sample_value, 
                                                     sample_value, ratio);
            }

            // 添加到缓冲区
            ppg_downsampler_add_to_buffer(state, output_value);

            // 如果需要外部输出，也保存
            if (output && output_size) {
                output[out_idx++] = output_value;
            }

            state->next_target_time += state->target_interval;
        }

        // 更新上一个样本信息
        state->last_sample_time = sample_time;
        state->last_sample_value = sample_value;
    }
done:
    // 更新当前时间
    state->current_time += duration_ms;

    if (output_size) *output_size = out_idx;
}

/**
 * @brief 获取当前缓冲区中的样本数
 *
 * @param state 降采样器状态结构体指针
 * @return 当前缓冲区中的样本数
 */
size_t ppg_downsampler_get_buffer_count(ppg_downsampler_state_t* state) {
    return state ? state->buffer_index : 0;
}

/**
 * @brief 强制触发缓冲区处理（即使未满）
 *
 * @param state 降采样器状态结构体指针
 */
void ppg_downsampler_flush_buffer(ppg_downsampler_state_t* state) {
    if (!state || state->buffer_index == 0) return;

    // 重置缓冲区索引
    state->buffer_index = 0;
}

/**
 * @brief 重置降采样器状态（用于重新开始处理）
 *
 * @param state 降采样器状态结构体指针
 */
void ppg_downsampler_reset(ppg_downsampler_state_t* state) {
    if (!state) return;

    state->current_time = 0.0;
    state->next_target_time = 0.0;
    state->last_sample_time = 0.0;
    state->last_sample_value = 0;

    memset(state->buffer, 0, sizeof(state->buffer));
    state->buffer_index = 0;
}
#endif
#endif
