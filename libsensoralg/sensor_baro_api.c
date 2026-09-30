#include "sensor_baro_api.h"
#include "sensor_algo_api.h"

#ifdef ALGO_SUPPORT_BARO_FUNC

/* 这里把ringbuf的大小设置为1024个字节，主要考虑到跌到检测需要一直开启气压计功能
 * 为了省电气压计需要开启fifo功能，目前lps22htr与msp110支持的最大fifo深度都为32
 * sensor_data_point_t结构体大小为24字节，32 * 24 = 768个字节，设定一定量的冗余空间
 * BARO_BUF_SIZE_MAX设置为1024。
 */

#define BARO_BUF_SIZE_MAX    1024
static char baro_buf[BARO_BUF_SIZE_MAX];
static tsrb_t baro_rb;

void sensor_baro_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&baro_rb, &(baro_buf[0]), BARO_BUF_SIZE_MAX);
    item->rb = &baro_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}
#endif
