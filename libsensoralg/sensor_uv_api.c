#include "sensor_uv_api.h"
#include "sensor_algo_api.h"

#ifdef ALGO_SUPPORT_UV_FUNC

#define UV_BUF_SIZE_MAX    64
static char uv_buf[UV_BUF_SIZE_MAX];
static tsrb_t uv_rb;

void sensor_uv_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&uv_rb, &(uv_buf[0]), UV_BUF_SIZE_MAX);
    item->rb = &uv_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}
#endif
