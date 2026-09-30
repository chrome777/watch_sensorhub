
#ifndef ASR_SUBSAMPLER_H
#define ASR_SUBSAMPLER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint64_t timestamp;
    float min_rate;
    uint32_t elapsed_time_ns;
    uint32_t sample_interval_ns;
} Subsampler;

void sensor_data_subsampler_init(Subsampler *subsampler, float rate);
bool sensor_data_subsampler_pick_or_not(Subsampler *subsampler, uint64_t timestamp);
void sensor_data_subsampler_reset(Subsampler *subsampler);

#ifdef __cplusplus
}
#endif

#endif
