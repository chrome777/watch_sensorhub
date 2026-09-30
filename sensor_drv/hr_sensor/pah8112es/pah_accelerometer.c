#include <stdlib.h>
#include <stdint.h>
#include "pah_accelerometer.h"
#include "pah8series_config.h"

#ifdef USE_HR_SENSOR_PAH8112
bool accelerometer_init(void)
{
    // TODO
    return true;
}

void accelerometer_get_fifo(int16_t **fifo, uint32_t *fifo_size)
{

}

void accelerometer_start(void)
{

}

void accelerometer_stop(void)
{

}
#endif
