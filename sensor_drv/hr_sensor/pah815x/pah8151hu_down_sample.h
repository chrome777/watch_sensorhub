#ifndef __PAH8151HU_DOWN_SAMPLE_H__
#define __PAH8151HU_DOWN_SAMPLE__H__

#include "pah8151hu.h"
#include "pah_815x_main.h"
#include "pah_815x_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SUPPORT_PPG_DOWN_SAMPLE

/**
 * @brief PPG信号连续降采样器，带缓冲区管理
 *
 * 支持50Hz、100Hz、200Hz输入，输出固定20Hz（50ms间隔）
 * 每1秒（20个样本）触发算法处理
 */

// 目标采样率配置
#define PPG_TARGET_SAMPLE_RATE    PPG_SAMPLE_20HZ    //20hz
#define PPG_BUFFER_SECONDS        1                  // 缓冲1秒数据
#define PPG_BUFFER_TARGET_SIZE    (PPG_TARGET_SAMPLE_RATE * PPG_BUFFER_SECONDS)    //20个样本
#define PPG_BUFFER_MAX_SIZE       (PPG_BUFFER_TARGET_SIZE * 2)

// 降采样器状态结构体
typedef struct {
    double current_time;          // 当前批次开始时的全局时间（毫秒）
    double next_target_time;      // 下一个目标时间点（初始为0）
    double last_sample_time;     // 上一个原始样本的时间
    uint32_t last_sample_value;  // 上一个原始样本的值
    double target_interval;      // 目标采样间隔（50ms对应20Hz）

    // 缓冲区管理
    uint32_t buffer[PPG_BUFFER_MAX_SIZE];  // 数据缓冲区
    size_t buffer_index;                // 当前缓冲区位置
} ppg_downsampler_state_t;

void gsensor_save(const int16_t *data, uint32_t num, int16_t *dst_data, uint16_t *dst_cnt);
void ppg_downsampler_init(ppg_downsampler_state_t* state);
void ppg_downsampler_process(ppg_downsampler_state_t* state,
                             const int32_t* input, size_t n, uint32_t duration_ms,
                             uint32_t* output, size_t* output_size);
void ppg_downsampler_reset(ppg_downsampler_state_t* state);

#ifdef __cplusplus
}
#endif
#endif
