#ifndef __MPSC110_ALG_INTERFACE_H__
#define __MPSC110_ALG_INTERFACE_H__

#include <stdint.h>
#include "sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float s0;
    float stc1;
    float stc2;
    float ftc1;
    float ftc2;
    float f0;
    float k2;
    float Tbase;
} MSPC110_OTP_Typedef;

void mspc110_ads1_calc(int Praw, int Traw, float *Press, float *Temperature);
void mspc110_ads1_init(uint8_t *temp_data);

#ifdef __cplusplus
}
#endif

#endif
