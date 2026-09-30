// Copyright 2018 Mobvoi Inc. All Rights Reserved.
// Author: yggong@mobvoi.com (Yaguang Gong)
//         jxli@mobvoi.com (Jiaxiang Li)

#ifndef SWIMMING_ANALYSIS_ALGO_API_H_
#define SWIMMING_ANALYSIS_ALGO_API_H_

#include "libsensoralg_rom.h"

#ifdef __cplusplus
extern "C" {
#endif

uint32_t sensor_algo_swimming_analysis_get_operation_cache_size(swimming_analysis_algo_context_t *context);
void sensor_algo_swimming_analysis_context_set_default_value(swimming_analysis_algo_context_t *context);
void sensor_algo_swimming_analysis_init(swimming_analysis_algo_context_t *context, swimming_analysis_cb swim_ala_cb);
void sensor_algo_swimming_analysis_process(swimming_analysis_algo_context_t *context, void *data);
void sensor_algo_swimming_analysis_set_poollen(swimming_analysis_algo_context_t *context, int poolLen);
void sensor_algo_swimming_analysis_check_residue(swimming_analysis_algo_context_t *context);

#ifdef __cplusplus
}
#endif

#endif  // SWIMMING_ANALYSIS_ALGO_API_H_
