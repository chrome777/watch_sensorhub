#ifndef __MPSC870W_ALG_INTERFACE_H__
#define __MPSC870W_ALG_INTERFACE_H__

#include <stdint.h>
#include "sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct{
    float C00;
    float C10;
    float C20;
    float C01;
    float C11;
    float C21;
    float C02;
    float C12;
} MSPC870W_OTP_Typedef;

void mspc870w_ads1_calc(int32_t Braw, int32_t Tadc, float* Press, float* Temperature);
void mspc870w_ads1_init(uint8_t *temp_data);

#ifdef __cplusplus
}
#endif

#endif
