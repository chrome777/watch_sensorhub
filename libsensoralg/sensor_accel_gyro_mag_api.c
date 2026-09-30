#include "sensor_accel_gyro_mag_api.h"
#include "sensor_algo_api.h"

#ifdef ALGO_SUPPORT_ACCEL_FUNC
#define ACCEL_BUF_SIZE_MAX    1024
static char accel_buf[ACCEL_BUF_SIZE_MAX];
static tsrb_t accel_rb;
#endif

#ifdef ALGO_SUPPORT_MAG_FUNC
#define MAG_BUF_SIZE_MAX    1024
static char mag_buf[MAG_BUF_SIZE_MAX];
static tsrb_t mag_rb;
#endif

#ifdef ALGO_SUPPORT_GYRO_FUNC
#define GYRO_BUF_SIZE_MAX    1024
static char gyro_buf[GYRO_BUF_SIZE_MAX];
static tsrb_t gyro_rb;
#endif

#ifdef ALGO_SUPPORT_ACCEL_FUNC
void sensor_accel_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&accel_rb, &(accel_buf[0]), ACCEL_BUF_SIZE_MAX);
    item->rb = &accel_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}
#endif

#ifdef ALGO_SUPPORT_GYRO_FUNC
void sensor_gyro_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&gyro_rb, &(gyro_buf[0]), GYRO_BUF_SIZE_MAX);
    item->rb = &gyro_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}
#endif

#ifdef ALGO_SUPPORT_MAG_FUNC
void sensor_mag_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&mag_rb, &(mag_buf[0]), MAG_BUF_SIZE_MAX);
    item->rb = &mag_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}
#endif
