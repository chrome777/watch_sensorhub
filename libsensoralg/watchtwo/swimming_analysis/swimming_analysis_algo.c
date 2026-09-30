/*
 * watchtwo supports NPU, so sensorhub has private swimming algo, instead of sensor_swimming_analysis_api.c(algo api)
 */
#include "swimming_analysis_algo.h"

uint32_t sensor_algo_swimming_analysis_get_operation_cache_size(swimming_analysis_algo_context_t *context)
{
    if (context == NULL) {
        return 0;
    }

    //return mobvoi_motion_swimming_analysis_get_operation_cache_size(context);
    return 0;
}

void sensor_algo_swimming_analysis_context_set_default_value(swimming_analysis_algo_context_t *context)
{
    if (context == NULL) {
        return;
    }

    //mobvoi_motion_swimming_analysis_context_set_default_value(context);
}

void sensor_algo_swimming_analysis_init(swimming_analysis_algo_context_t *context, swimming_analysis_cb swim_ala_cb)
{
    if (context == NULL) {
        return;
    }

    //mobvoi_motion_swimming_analysis_init(context, NULL, swim_ala_cb);
    (void)swim_ala_cb;
}

void sensor_algo_swimming_analysis_process(swimming_analysis_algo_context_t *context, void *data)
{
    if (data == NULL || context == NULL || context->operation_cache == NULL) {
        return;
    }

    //mobvoi_motion_swimming_analysis_process(context, (sensor_data_t *) data);
}

void sensor_algo_swimming_analysis_set_poollen(swimming_analysis_algo_context_t *context, int poolLen)
{
    if (context == NULL) {
        return;
    }

    //mobvoi_motion_swimming_analysis_set_poollen(context, poolLen);
    (void)poolLen;
}

void sensor_algo_swimming_analysis_check_residue(swimming_analysis_algo_context_t *context)
{
    if (context == NULL) {
        return;
    }

    //mobvoi_motion_swimming_analysis_check_residue(context);
}
