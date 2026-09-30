#ifndef _NST117_DRIVE_H_
#define _NST117_DRIVE_H_

#include "sensor.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * NST117 I2C 7-bit addresses.
 * Datasheet A0 pin:
 *   A0 = GND   -> 1001000b = 0x48
 *   A0 = VDD   -> 1001001b = 0x49
 *   A0 = float -> 0101100b = 0x2C
 * The vendor demo uses 8-bit address 0x90, which means 7-bit address 0x48.
 */
#define NST117_I2C_ADDR_GND          0x48
#define NST117_I2C_ADDR_VDD          0x49
#define NST117_I2C_ADDR_FLOAT        0x2C
#define NST117_I2C_ADDR_DEFAULT      NST117_I2C_ADDR_GND

/* NST117 pointer/register addresses. */
#define NST117_REG_TEMP              0x00
#define NST117_REG_CONFIG            0x01
#define NST117_REG_TLOW              0x02
#define NST117_REG_THIGH             0x03
#define NST117_REG_PRODUCT_ID        0x07

/* Product ID: high nibble should be 0xA, default value is 0xA1. */
#define NST117_PRODUCT_ID            0xA1
#define NST117_PRODUCT_ID_MASK       0xF0
#define NST117_PRODUCT_ID_VALUE      0xA0

#define NST117_CFG_SD                (1U << 0)  /* Shutdown bit */

/* 12bit: R1=1, R0=1, config value includes 0x60 */
#define NST117_CFG_RES_12BIT         (NST117_CFG_R1 | NST117_CFG_R0)

/* Configuration register bit definition, TMP112/NST112 style. */
#define NST117_CFG_OS                (1U << 7)
#define NST117_CFG_R1                (1U << 6)
#define NST117_CFG_R0                (1U << 5)
#define NST117_CFG_F1                (1U << 4)
#define NST117_CFG_F0                (1U << 3)
#define NST117_CFG_POL               (1U << 2)
#define NST117_CFG_TM                (1U << 1)
#define NST117_CFG_SD                (1U << 0)

#define NST117_CFG_RES_MASK          (NST117_CFG_R1 | NST117_CFG_R0)

#define NST117_CFG_RES_9BIT          0x00
#define NST117_CFG_RES_10BIT         NST117_CFG_R0
#define NST117_CFG_RES_11BIT         NST117_CFG_R1
#define NST117_CFG_RES_12BIT         (NST117_CFG_R1 | NST117_CFG_R0)

#define NST117_CONVERSION_DELAY_MS   50

/*
 * Temperature calibration/model parameters.
 * Unit convention:
 *   *_x1000 means milli-degree Celsius, e.g. 36500 = 36.500 degC.
 *   *_gain_x1000 and *_coeff_x1000 use 1000 as 1.000.
 *
 * Raw NST117 value is contact/skin-side temperature, not core body temperature.
 * Body temperature estimation must be product-calibrated with your structure,
 * skin coupling path, and ambient condition.
 */
typedef struct {
    int32_t skin_offset_x1000;       /* skin_temp = raw_temp + skin_offset */
    int32_t body_gain_x1000;         /* body_temp = skin_temp * gain / 1000 + offsets */
    int32_t body_offset_x1000;       /* fixed offset from skin/contact temp to estimated body temp */
    int32_t ambient_ref_x1000;       /* reference ambient, default 25000 = 25 degC */
    int32_t ambient_coeff_x1000;     /* body compensation per ambient delta */
    uint8_t body_model_enable;       /* 0: report calibrated skin temp; 1: report estimated body temp */
} nst117_temp_calib_t;

extern SensorDevice nst117_tpsensor;

int32_t nst117_set_temp_calib(const nst117_temp_calib_t *cfg);
int32_t nst117_get_temp_calib(nst117_temp_calib_t *cfg);
void nst117_reset_temp_calib(void);

int32_t nst117_calc_skin_temp_x1000(int32_t raw_temp_x1000, int32_t *skin_temp_x1000);
int32_t nst117_calc_body_temp_x1000(int32_t skin_temp_x1000,
                                    int32_t ambient_temp_x1000,
                                    int32_t *body_temp_x1000);

int32_t nst117_read_temperature_x1000(int32_t *temp_x1000);
int32_t nst117_read_calibrated_temperature_x1000(int32_t ambient_temp_x1000,
                                                 int32_t *temp_x1000);

#ifdef __cplusplus
}
#endif

#endif /* _NST117_DRIVE_H_ */
