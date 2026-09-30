#include "sensor_vad_raw_api.h"
#include "sensor_algo_api.h"

#ifdef USE_VAD_SENSOR
#define VAD_RAW_BUF_SIZE_MAX    128

static char vad_raw_buf[VAD_RAW_BUF_SIZE_MAX];
static tsrb_t vad_raw_rb;

void sensor_algo_vad_raw_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&vad_raw_rb, &(vad_raw_buf[0]), VAD_RAW_BUF_SIZE_MAX);
    item->rb = &vad_raw_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}
#endif
