#include "sensor_temperature_api.h"
#include "sensor_algo_api.h"

#ifdef ALGO_SUPPORT_TEMPERATURE_FUNC

#define TEMPERATURE_BUF_SIZE_MAX    128
static char temperature_buf[TEMPERATURE_BUF_SIZE_MAX];
static tsrb_t temperature_rb;

void sensor_temperature_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&temperature_rb, &(temperature_buf[0]), TEMPERATURE_BUF_SIZE_MAX);
    item->rb = &temperature_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}
#endif
