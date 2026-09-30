#pragma once
/**
 * Copyright (c) 2020 PixArt Imaging Inc.
 * All Rights Reserved.
 * Confidential and Proprietary - PixArt Imaging Inc.
 **/
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

void Full_Channel_SNR_Test(void);

void LLOBNoTouchTest(void);

void LLOBTouchTest(void);

void cap_calibrate_flow(int16_t *cordic_ref, int16_t *cordic_comp, int16_t *cap_delta);

#ifdef __cplusplus
}
#endif
