#ifndef _I2C_MONITOR_H_
#define _I2C_MONITOR_H_

#include "sensor_board_private.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifdef SENSOR_I2C_ERR_STAT_ENABLE

#define I2C_TX_FIFO_LEN     8

typedef enum {
    UNKONWN_ERR,
    FIFO_MODE_READ_ERR,
    FIFO_MODE_WRITE_ERR,
    DMA_MODE_READ_ERR,
    DMA_MODE_WRITE_ERR,
} i2c_err_type_t;

typedef struct {
    uint8_t i2c_index;                  // I2C_index
    uint8_t slave_addr;                 // I2C从设备地址
    const char *sensor_name;            // 传感器名称
    uint32_t i2c_err_cnt;               // 总错误次数
    uint32_t fifo_err_read_cnt;         // fifo模式read的错误次数
    uint32_t fifo_err_write_cnt;        // fifo模式write的错误次数
    uint32_t dma_err_read_cnt;          // DMA模式read的错误次数
    uint32_t dma_err_write_cnt;         // DMA模式write的错误次数
    uint32_t i2c_err_last_timestamps;   // 最近1次出错的时间戳
} sensor_i2c_err_t;

void shell_cmd_dump_i2c_err(void);

void record_i2c_err(i2c_t dev, uint8_t slave_addr, i2c_err_type_t type);

i2c_err_type_t get_i2c_err_type(uint8_t flag, uint8_t len);

#endif

#ifdef __cplusplus
}
#endif

#endif
