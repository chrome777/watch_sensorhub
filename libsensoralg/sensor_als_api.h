#ifndef __SENSOR_ALGO_ALS_H__
#define __SENSOR_ALGO_ALS_H__

#include "sensor_board_api.h"
#include "sensorhub.h"

#ifdef __cpluscplus
extern "C" {
#endif

#define LIGHT_DEFAULT_VALUE       350 /* 当光感sensor失效时，光感sensor输出的默认值为350lux，保证手表保持在level6级别亮度 */

#define MAX_LEVELS  16 /* 分为16个等级 */

/* 由于人眼对亮度感知是对数响应, lux->16级亮度表(伪对数映射) */
#define LIGHT_LEVEL1_UP_DATA       10
#define LIGHT_LEVEL1_DOWN_DATA     8

#define LIGHT_LEVEL2_UP_DATA       20
#define LIGHT_LEVEL2_DOWN_DATA     18

#define LIGHT_LEVEL3_UP_DATA       40
#define LIGHT_LEVEL3_DOWN_DATA     38

#define LIGHT_LEVEL4_UP_DATA       80
#define LIGHT_LEVEL4_DOWN_DATA     76

#define LIGHT_LEVEL5_UP_DATA       160
#define LIGHT_LEVEL5_DOWN_DATA     152

#define LIGHT_LEVEL6_UP_DATA       320
#define LIGHT_LEVEL6_DOWN_DATA     312

#define LIGHT_LEVEL7_UP_DATA       500
#define LIGHT_LEVEL7_DOWN_DATA     490

#define LIGHT_LEVEL8_UP_DATA       800
#define LIGHT_LEVEL8_DOWN_DATA     786

#define LIGHT_LEVEL9_UP_DATA       1200
#define LIGHT_LEVEL9_DOWN_DATA     1180

#define LIGHT_LEVEL10_UP_DATA      2000
#define LIGHT_LEVEL10_DOWN_DATA    1960

#define LIGHT_LEVEL11_UP_DATA      4000
#define LIGHT_LEVEL11_DOWN_DATA    3940

#define LIGHT_LEVEL12_UP_DATA      6000
#define LIGHT_LEVEL12_DOWN_DATA    5900

#define LIGHT_LEVEL13_UP_DATA      10000
#define LIGHT_LEVEL13_DOWN_DATA    9800

#define LIGHT_LEVEL14_UP_DATA      20000
#define LIGHT_LEVEL14_DOWN_DATA    19700

#define LIGHT_LEVEL15_UP_DATA      40000
#define LIGHT_LEVEL15_DOWN_DATA    39500

#define LIGHT_ALPHA_MIN           0.05f
#define LIGHT_ALPHA_MAX           0.5f
#define LIGHT_ADAPT_K             0.001f
#define LIGHT_DELTA_TH            10.0f
#define LIGHT_NIGHT_TH            30
#define LIGHT_NIGHT_HYS           2

typedef enum {
    LOG_OFF     = 0,
    LOG_INFO    = 1,
    LOG_DEBUG   = 2,
} LogLevel;

typedef struct {
    int up;
    int down;
} LightLevelThreshold;

typedef struct {
    float alpha_min;
    float alpha_max;
    float adapt_k;
    float delta_th;
    float last_alpha;
    float last_y;
    int current_level;
    int num_levels;
    LightLevelThreshold thresholds[MAX_LEVELS - 1];

    // 夜间模式
    int night_th;
    int night_hys;
    int night_mode;

    // 调试日志
    LogLevel log_level;
} LightFilter;

// ================== 内部日志接口 ==================
#define LOG_INFO_PRINT(f, fmt, ...) \
        do { if ((f)->log_level >= LOG_INFO) \
             printf("[%lld ms][LightFilter][INFO] " fmt "\n", sensor_get_ms(), ## __VA_ARGS__); } while (0)

#define LOG_DEBUG_PRINT(f, fmt, ...) \
        do { if ((f)->log_level >= LOG_DEBUG) \
             printf("[%lld ms][LightFilter][DEBUG] " fmt "\n", sensor_get_ms(), ## __VA_ARGS__); } while (0)

int LightFilter_Update(int raw, float *filtered_out);

#ifdef SENSOR_ALS_DEBUG_LOG_ENABLE
void LightFilter_ShellCmd(const char *cmd);
#endif

void sensor_algo_als_light_tsrb_init(Sensor_Item *item);

void LightRawBuffer_Init(void);

void LightRawBuffer_Push(int value);

#ifdef __cpluscplus
}
#endif
#endif
