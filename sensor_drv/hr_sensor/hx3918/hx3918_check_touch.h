#ifndef __HX3918_CHECK_TOUCH_H__
#define __HX3918_CHECK_TOUCH_H__

#include "hx3918_main.h"
#ifdef USE_HR_SENSOR_HX3918

#include <stdint.h>
#include <stdbool.h>
#include "hx3918.h"
//#include "tyhx_hrs_custom.h"

#ifdef __cplusplus
extern "C" {
#endif

#if !defined(__XQ_NO_HEARTBLOOD__)

uint8_t hx3918_check_touch_read(ppg_sensor_data_t *s_dat);
SENSOR_ERROR_T hx3918_check_touch_enable(void);
uint8_t hx3918_check_touch_read(ppg_sensor_data_t *s_dat);
hx3918_wear_msg_code_t hx3690l_check_touch_send_data(int32_t *ir_data, uint8_t count);
hx3918_wear_msg_code_t check_touch_alg(int32_t ir_data);
hx3918_wear_msg_code_t hx3918_check_touch(int32_t *ir_data, uint8_t data_len);

#endif

#ifdef __cplusplus
}
#endif

#endif
#endif
