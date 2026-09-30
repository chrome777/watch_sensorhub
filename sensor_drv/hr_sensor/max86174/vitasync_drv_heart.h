#ifndef VITASYNC_DRV_HEART_H_
#define VITASYNC_DRV_HEART_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "board_config.h"
#include "max86174_main.h"

/* ============================================================================
 * Chip-selection macros
 * ============================================================================
 */
#define HEART_I2C_ID                  HR_SENSOR_I2C_INDEX

#if defined(VITASYNC_HEART_CHIP_86181)
    /* MAX86181: 12-bit tag + 20-bit ADC = 4 bytes per FIFO sample */
    #define VITASYNC_HEART_BYTES_PER_SAMPLE   4
#else
    /* MAX86174A: 4-bit tag + 20-bit ADC = 3 bytes per FIFO sample */
    #define VITASYNC_HEART_BYTES_PER_SAMPLE   3
#endif

/* Number of logical PPG channels exposed to the service layer.
 *   86174: 6 ch — 3 MEAS × 2 PPG（Green/Red/IR × PD1/PD2）
 *   86181: 由 driver 内部 g_meas_table[] 行数 × 4 PPG 决定 */
#ifndef VITASYNC_HEART_MAX_CHANNELS
#if defined(VITASYNC_HEART_CHIP_86181)
#define VITASYNC_HEART_MAX_CHANNELS  72
#else
#define VITASYNC_HEART_MAX_CHANNELS  6
#endif
#endif


/* ============================================================================
 * Common types（两颗芯片共用）
 * ============================================================================
 */

typedef enum
{
    HEART_MODE_NORMAL = 0,
    HEART_MODE_DARK_NOISE,
    HEART_MODE_WHITE_CARD,
    HEART_MODE_CROSSTALK,
} vitasync_heart_mode_set_t;

typedef struct
{
    uint8_t green_led_strength;
    uint8_t red_led_strength;
    uint8_t ir_led_strength;
} vitasync_heart_led_level_t;

/*
* MEAS 启用位配置：
*   86174 driver: 实际生效，按下面 6 个标志写 MEAS1..6_EN 到芯片
*   86181 driver: 此参数不生效；MEAS 序列由 driver 内部 g_meas_table[] 决定
*/
typedef struct
{
    uint8_t meas1_enable; /* Green */
    uint8_t meas2_enable; /* Red   */
    uint8_t meas3_enable; /* IR    */
    uint8_t meas4_enable;
    uint8_t meas5_enable;
    uint8_t meas6_enable;
} vitasync_heart_config_led_t;

void vitasync_heart_init(void);
void vitasync_heart_start(void);
int vitasync_check_chip_id(void);

/* ============================================================================
 * 公共 API（service 层使用）
 *
 * service 层只通过下面这几个函数和 driver 交互；切换 86174 ↔ 86181 时
 * 上层完全无感。
 * ========================================================================== */

/* 生命周期 */
int  vitasync_heart_init_from_datasheet(vitasync_heart_config_led_t *measx_cfg);
int  vitasync_drv_heart_close(void);

/* FIFO（chip-agnostic）*/
uint16_t vitasync_heart_get_fifo_count(void);
void     vitasync_heart_read_data(uint8_t *buf, uint16_t len);
int      vitasync_heart_parse_sample(const uint8_t *raw, int8_t *out_ch, int32_t *out_data);

/* 产测模式 */
void                      vitasync_heart_set_mode(vitasync_heart_mode_set_t mode);
vitasync_heart_mode_set_t vitasync_heart_get_mode(void);

/* LED 强度（供产测模式动态调节） */
vitasync_heart_led_level_t vitasync_heart_led_level_get(void);
void                       vitasync_heart_led_level_set(vitasync_heart_led_level_t level);

/* LED 光强扫描：运行时动态刷新所有 MEAS 槽 PA（含 stop→write→start） */
void vitasync_heart_set_led_pa_all(uint8_t pa);

/* LED 光强扫描参数：建议的起始电流、步进、最大值 */
#define HEART_LED_SCAN_START_PA      (0x0AU)  /* 5 mA   (0.5 mA/LSB) */
#define HEART_LED_SCAN_STEP_PA       (0x0AU)  /* +5 mA  per step     */
#define HEART_LED_SCAN_MAX_PA        (0xFFU)  /* 127.5 mA 驱动上限   */


/* ============================================================================
 * 跨文件 driver 内部辅助（86174 和 86181 共用实现，vitasync_drv_heart.c 中定义）
 * ========================================================================== */
uint32_t vitasync_heart_vldo_pin_init(void);
uint32_t vitasync_heart_vldo_pin_ctrl(uint8_t level);
int      vitasync_heart_gsensor_open(void);
int      vitasync_heart_gsensor_read(float (*imuCountArr)[VITASYNC_SENSOR_CH]);
float    convert_20bit_adc_value(int32_t raw_20bit_value);


/* ============================================================================
 * 两颗芯片共用的常量（driver .c 内部使用，不属于 service 层 API）
 * ========================================================================== */

/* LED 默认电流码（0.5 mA/LSB，LED_RGE=0x1 → 128mA full-scale）*/
#define HEART_LED_DEFAULT_GREEN  (0x14U)  /* ~10 mA */
#define HEART_LED_DEFAULT_RED    (0x10U)  /* ~8 mA  */
#define HEART_LED_DEFAULT_IR     (0x10U)  /* ~8 mA  */
#define HEART_LED_DARK_GREEN     (0x00U)  /* 暗电流测试：LED 关闭 */
#define HEART_LED_DARK_RED       (0x00U)
#define HEART_LED_DARK_IR        (0x00U)
#define HEART_LED_CROSSTALK_GREEN (0xF8U) /* 串扰测试：接近满量程 */
#define HEART_LED_CROSSTALK_RED  (0xF8U)
#define HEART_LED_CROSSTALK_IR   (0xF8U)

/* ADC 20-bit 符号扩展帮助宏 */
#define ADC20_BITS               (20U)
#define ADC20_SCALE_SHIFT        (19U)
#define ADC20_SCALE              (1UL << ADC20_SCALE_SHIFT)   /* 2^19 = 524288 */
#define ADC20_FULL_SCALE         (1UL << ADC20_BITS)          /* 2^20 = 0x100000 */
#define ADC20_MASK               (ADC20_FULL_SCALE - 1UL)     /* 0x000FFFFF */
#define ADC20_SIGN_BIT           (1UL << (ADC20_BITS - 1U))   /* 0x00080000 */

/* I2C 默认配置 */
#define VITASYNC_HEART_I2C_SPEED_HZ  (400000U)
#define VITASYNC_HEART_I2C_USE_DMA   (0U)
#define VITASYNC_HEART_I2C_USE_SYNC  (1U)
#define VITASYNC_HEART_I2C_AS_MASTER (1U)

#define VITASYNC_TRIG_MODE            1

#ifdef __cplusplus
};
#endif

#endif // VITASYNC_DRV_HEART_H_
