#include "sensor_3in1_api.h"
#include "sensor_algo_api.h"

#ifdef ALGO_SUPPORT_3IN1_FUNC

#define _3IN1_BUF_SIZE_MAX    64
static char _3in1_buf[_3IN1_BUF_SIZE_MAX];
static tsrb_t _3in1_rb;

void sensor_algo_3in1_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&_3in1_rb, &(_3in1_buf[0]), _3IN1_BUF_SIZE_MAX);
    item->rb = &_3in1_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}
#endif
