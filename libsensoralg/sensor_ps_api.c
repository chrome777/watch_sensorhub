#include "sensor_ps_api.h"
#include "sensor_algo_api.h"

#ifdef ALGO_SUPPORT_PS_FUNC

#define PS_BUF_SIZE_MAX    64
static char ps_buf[PS_BUF_SIZE_MAX];
static tsrb_t ps_rb;

void sensor_ps_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&ps_rb, &(ps_buf[0]), PS_BUF_SIZE_MAX);
    item->rb = &ps_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}
#endif
