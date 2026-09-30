#ifndef __pah_accelerometer_h__
#define __pah_accelerometer_h__

#include <stdint.h>
#include <stdbool.h>

bool accelerometer_init(void);
void accelerometer_get_fifo(int16_t **fifo, uint32_t *fifo_size);
void accelerometer_start(void);
void accelerometer_stop(void);

#endif
