#include "asr_subsampler.h"

#define SAMPLE_INTERVAL_NS_ERROR_MAX   (7000000)    // 7ms
#define SAMPLE_RATE_MIN                (0.5f)

void sensor_data_subsampler_init(Subsampler *subsampler, float rate)
{
    subsampler->min_rate = rate;
    if (rate < SAMPLE_RATE_MIN) {
        subsampler->min_rate = SAMPLE_RATE_MIN;
    }

    subsampler->timestamp = 0;
    subsampler->elapsed_time_ns = 0;
    // The division here will result in a rounding down.
    subsampler->sample_interval_ns = (uint32_t) (1e9 / subsampler->min_rate) - SAMPLE_INTERVAL_NS_ERROR_MAX;
}

bool sensor_data_subsampler_pick_or_not(Subsampler *subsampler, uint64_t timestamp)  // timestamp(ns)
{
    uint32_t delta_time_ns = 0;

    if (subsampler->timestamp == 0) {
        subsampler->elapsed_time_ns = 0;
        subsampler->timestamp = timestamp;
        return true;
    }
    else {
        delta_time_ns = (uint32_t) (timestamp - subsampler->timestamp);
    }
    subsampler->timestamp = timestamp;

    subsampler->elapsed_time_ns += delta_time_ns;
    if (subsampler->elapsed_time_ns >= subsampler->sample_interval_ns) {
        subsampler->elapsed_time_ns = 0;
        return true;
    }
    return false;
}

void sensor_data_subsampler_reset(Subsampler *subsampler)
{
    subsampler->elapsed_time_ns = 0;
}
