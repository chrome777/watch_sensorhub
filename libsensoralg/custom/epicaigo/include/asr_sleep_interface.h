#ifndef ASR_SLEEP_INTERFACE_H_
#define ASR_SLEEP_INTERFACE_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
睡眠算法返回状态说明：
0：非睡眠状态；
4：退出睡眠；
6：进入睡眠通知；
7：睡眠中的清醒状态；
8：快速眼动期；
9：浅睡眠；
10：深度睡眠
99：未定义的状态（等同0，都是非睡眠状态）
*/

/**
 * 睡眠状态回调函数类型
 * @param timediff  状态持续时间差（秒）
 * @param type      睡眠状态类型（参见上方说明）
 */
typedef void (*sleep_analysis_type_cb)(int timediff, int type);

/**
 * 睡眠算法上下文结构体（不透明类型，内部实现隐藏）
 * 用户只需声明指针，无需了解内部结构
 */
typedef struct SleepAlgoContextInternal SleepAlgoContext;

/**
 * 获取睡眠算法上下文所需的内存大小
 * @return 上下文结构体大小（字节）
 */
size_t epochai_sleep_analysis_context_size(void);

/**
 * 获取睡眠算法版本号 sleep_alg_v20XX.XX.XX.XX
 * @return 版本号字符串
 */
const char *epochai_sleep_get_version(void);


/**
 * 初始化睡眠算法
 * @param ctx             预分配的上下文内存（大小需 >= epochai_sleep_analysis_context_size()）
 * @param update_callback 睡眠状态变化时的回调函数
 */
void epochai_sleep_analysis_init(SleepAlgoContext *ctx, sleep_analysis_type_cb update_callback);

/**
 * 重置睡眠算法状态
 * @param ctx 上下文实例
 */
void epochai_sleep_analysis_reset(SleepAlgoContext *ctx);

/**
 * 清理并释放睡眠算法资源
 * @param ctx 上下文实例
 */
void epochai_sleep_analysis_cleanup(SleepAlgoContext *ctx);

/**
 * 处理加速度计数据进行睡眠分析
 *
 * @param ctx        上下文实例
 * @param timestamp  加速度计事件时间戳（单位：纳秒）
 * @param ax         加速度计X轴数据（单位：重力加速度g）
 * @param ay         加速度计Y轴数据（单位：重力加速度g）
 * @param az         加速度计Z轴数据（单位：重力加速度g）
 * @param rri        心率间期RRI（单位：毫秒ms），如无RRI数据则传入0
 * @param offwrist   佩戴状态，1=佩戴中，0=离腕
 */
void epochai_sleep_analysis_process(SleepAlgoContext *ctx, uint64_t timestamp, float ax, float ay, float az, float rri, int offwrist);

#ifdef __cplusplus
}
#endif

#endif /* ASR_SLEEP_INTERFACE_H_ */
