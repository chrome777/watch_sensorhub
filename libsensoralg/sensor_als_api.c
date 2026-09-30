#include "sensor_als_api.h"
#include "sensor_algo_api.h"

#ifdef ALGO_SUPPORT_ALS_FUNC

#define ALS_BUF_SIZE_MAX    64
static char als_buf[ALS_BUF_SIZE_MAX];
static tsrb_t als_rb;
static LightFilter filter;

// ================== 初始化 ==================
static void LightFilter_Init(float alpha_min, float alpha_max, float adapt_k, float delta_th,
                             int night_th, int night_hys,
                             int num_levels, LightLevelThreshold *table)
{
    LightFilter *f = &filter;

    if (num_levels < 2) {
        num_levels = 2;
    }
    if (num_levels > MAX_LEVELS) {
        num_levels = MAX_LEVELS;
    }

    f->alpha_min = (alpha_min < 0) ? 0 : (alpha_min > 1 ? 1 : alpha_min);
    f->alpha_max = (alpha_max < 0) ? 0 : (alpha_max > 1 ? 1 : alpha_max);
    if (f->alpha_min > f->alpha_max) {
        float tmp = f->alpha_min;
        f->alpha_min = f->alpha_max;
        f->alpha_max = tmp;
    }

    f->adapt_k = adapt_k;
    f->delta_th = delta_th;
    f->last_alpha = f->alpha_min;
    f->last_y = 0.0f;
    f->current_level = 2; /* 不设置背光亮度等级等于0,默认亮度等级2 */
    f->num_levels = num_levels;

    f->night_th = night_th;
    f->night_hys = night_hys;
    f->night_mode = 0;

    f->log_level = LOG_OFF; // 默认关闭

    for (int i = 0; i < num_levels - 1; i++) {
        f->thresholds[i] = table[i];
    }
}

// ================== 核心滤波 ==================
static float LightFilter_ComputeAlpha(LightFilter *f, int raw)
{
    float diff = fabsf(raw - f->last_y);

    // 夜间模式判定
    if (!f->night_mode && raw < f->night_th) {
        f->night_mode = 1;
        LOG_INFO_PRINT(f, "Enter NIGHT mode (raw=%d)", raw);
    }
    else if (f->night_mode && raw > f->night_th + f->night_hys) {
        f->night_mode = 0;
        LOG_INFO_PRINT(f, "Exit NIGHT mode (raw=%d)", raw);
    }

    if (f->night_mode) {
        f->last_alpha = f->alpha_max;
        return f->last_alpha;
    }

    if (diff < f->delta_th) {
        return f->last_alpha; // 锁定 α
    }

    float alpha = f->alpha_min + f->adapt_k * diff;
    if (alpha > f->alpha_max) {
        alpha = f->alpha_max;
    }
    if (alpha < f->alpha_min) {
        alpha = f->alpha_min;
    }

    f->last_alpha = alpha;
    return alpha;
}

int LightFilter_Update(int raw, float *filtered_out)
{
    LightFilter *f = &filter;

    float alpha = LightFilter_ComputeAlpha(f, raw);

    float y = alpha * raw + (1.0f - alpha) * f->last_y;

    f->last_y = y;
    if (filtered_out) {
        *filtered_out = y;
    }

    int prev_level = f->current_level;
    int lvl = prev_level;

    // 环境光强上升大于等于1级时调节level
    while (lvl < f->num_levels && y > f->thresholds[lvl - 1].up) {
        lvl++;
    }

    // 环境光强下降大于等于2级时才调节level
    while (lvl > 1 && y < f->thresholds[lvl - 2].down) {
        lvl--;
    }
    // 限制等级不小于 1
    if (lvl < 1) {
        lvl = 1;
    }

    f->current_level = lvl;

    if (lvl != prev_level) {
        LOG_INFO_PRINT(f, "Level change: %d -> %d", prev_level, lvl);
    }

    LOG_DEBUG_PRINT(f, "Raw=%d Filter=%.1f Alpha=%.3f Level=%d Mode=%s",
                    raw, y, alpha, lvl, f->night_mode ? "NIGHT" : "DAY");

    return lvl;
}

#ifdef SENSOR_ALS_DEBUG_LOG_ENABLE
// ================== Shell 命令接口 ==================
void LightFilter_ShellCmd(const char *cmd)
{
    LightFilter *f = &filter;

    if (strcmp(cmd, "off") == 0) {
        f->log_level = LOG_OFF;
        printf("[%lld ms][LightFilter] Log OFF\n", sensor_get_ms());
    }
    else if (strcmp(cmd, "info") == 0) {
        f->log_level = LOG_INFO;
        printf("[%lld ms][LightFilter] Log set to INFO\n", sensor_get_ms());
    }
    else if (strcmp(cmd, "debug") == 0) {
        f->log_level = LOG_DEBUG;
        printf("[%lld ms][LightFilter] Log set to DEBUG\n", sensor_get_ms());
    }
    else {
        printf("[%lld ms][LightFilter] Unknown cmd: %s\n", sensor_get_ms(), cmd);
    }
}
#endif

/* 设备的lux都需要乘以系数矫正成标准lux，eg: STK31860_RAW_TO_LUX_ALPHA，然后通过查表区分是哪个level，对数分区间，共16个level */
void sensor_algo_als_light_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&als_rb, &(als_buf[0]), ALS_BUF_SIZE_MAX);
    item->rb = &als_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);

    LightLevelThreshold table[MAX_LEVELS - 1] = {
        { LIGHT_LEVEL1_UP_DATA, LIGHT_LEVEL1_DOWN_DATA }, \
        { LIGHT_LEVEL2_UP_DATA, LIGHT_LEVEL2_DOWN_DATA }, \
        { LIGHT_LEVEL3_UP_DATA, LIGHT_LEVEL3_DOWN_DATA }, \
        { LIGHT_LEVEL4_UP_DATA, LIGHT_LEVEL4_DOWN_DATA }, \
        { LIGHT_LEVEL5_UP_DATA, LIGHT_LEVEL5_DOWN_DATA }, \
        { LIGHT_LEVEL6_UP_DATA, LIGHT_LEVEL6_DOWN_DATA }, \
        { LIGHT_LEVEL7_UP_DATA, LIGHT_LEVEL7_DOWN_DATA }, \
        { LIGHT_LEVEL8_UP_DATA, LIGHT_LEVEL8_DOWN_DATA }, \
        { LIGHT_LEVEL9_UP_DATA, LIGHT_LEVEL9_DOWN_DATA }, \
        { LIGHT_LEVEL10_UP_DATA, LIGHT_LEVEL10_DOWN_DATA }, \
        { LIGHT_LEVEL11_UP_DATA, LIGHT_LEVEL11_DOWN_DATA }, \
        { LIGHT_LEVEL12_UP_DATA, LIGHT_LEVEL12_DOWN_DATA }, \
        { LIGHT_LEVEL13_UP_DATA, LIGHT_LEVEL13_DOWN_DATA }, \
        { LIGHT_LEVEL14_UP_DATA, LIGHT_LEVEL14_DOWN_DATA }, \
        { LIGHT_LEVEL15_UP_DATA, LIGHT_LEVEL15_DOWN_DATA }, \
    };

    LightFilter_Init(LIGHT_ALPHA_MIN, LIGHT_ALPHA_MAX, LIGHT_ADAPT_K, LIGHT_DELTA_TH, LIGHT_NIGHT_TH, LIGHT_NIGHT_HYS, MAX_LEVELS, table);
}

#endif
