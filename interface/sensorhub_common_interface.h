#ifndef __SENSORHUB_COMMON_INTERFACE_H__
#define __SENSORHUB_COMMON_INTERFACE_H__

#include <stddef.h>
#include <string.h>
#include "sensorhub_private.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t init_flag;  // 0: not init, 1: init
    uint8_t sex;        // 0:female, 1:male
    uint8_t age;
    uint16_t height;    // in cm
    uint16_t weight;    // in kg
} body_info_t;

typedef enum {
    HAL_CHG_CONNECTED,              // charger connected
    HAL_CHG_DISCONNECTED,           // charger disconnected
} HAL_CHG_STATUS;

void sensor_update_body_info_to_sensorhub(body_info_t *body_info);
void sensor_get_body_info(body_info_t *body_info);
HAL_CHG_STATUS sensor_get_charge_status(void);
void sensor_set_charge_status(uint32_t status);

#ifdef __cplusplus
}
#endif

#endif
