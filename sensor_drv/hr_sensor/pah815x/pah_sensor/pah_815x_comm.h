#pragma once
/**
 * Copyright (c) 2018-2019 PixArt Imaging Inc.
 * All Rights Reserved.
 * Confidential and Proprietary - PixArt Imaging Inc.
 **/
#include <string.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdlib.h>

/* PXI bsp */
#include "pah_815x.h"
#include "pah_815x_main.h"

#define UNUSED_VAR(var)             (void)(var)

/*=========== log  Define =====================// */
#define DEBUG_LOG
#define ENABLE_DATA_LOG
#define ENABLE_ALG_LOG
#define DATA_LOG_LEN    10    //output in one line, will lost log, max is 196 in one line.

#define uart_print(format, ...) \
        do { \
            printf(format, ## __VA_ARGS__); \
        } while (0)

#define pah_plat_print(plat_printer, fileline, funcname, filename, format, ...) \
        do { \
            printf("[%s],[%s],%d," format, filename, funcname, fileline, ## __VA_ARGS__); \
        } while (0)

#ifdef  DEBUG_LOG
#define DEBUG_PRINT(format, ...)    uart_print(format, ## __VA_ARGS__)
#else
#define DEBUG_PRINT(...) do {} while (0)
#endif

#ifdef  ENABLE_DATA_LOG
#define LOG_PRINT(format, ...)                  \
        do {                                        \
            if (get_hr_sensor_log_on()) {           \
                uart_print(format, ## __VA_ARGS__);  \
            }                                       \
        } while (0)
#else
#define LOG_PRINT(...) do {} while (0)
#endif

#ifdef  ENABLE_ALG_LOG
#define ALG_PRINT(format, ...)                  \
        do {                                        \
            if (get_hr_sensor_log_on()) {           \
                uart_print(format, ## __VA_ARGS__);  \
            }                                       \
        } while (0)
#else
#define ALG_PRINT(...) do {} while (0)
#endif

/*=====================================================// */

/*void pah_plat_print(const pah_plat_printer *plat_printer, int32_t fileline, const char *funcname, const char *filename, const char *format, ...); */
pah_ret pah_plat_comm_i2c_write(pah_plat_comm *plat_comm, uint8_t addr, const uint8_t *data, size_t write_size);
pah_ret pah_plat_comm_i2c_read(pah_plat_comm *plat_comm, uint8_t addr, uint8_t *data, size_t read_size);
void pah_plat_delay_ms(pah_plat_time *plat_time, uint32_t ms);
/*void uart_print(const char* format, ...); */

bool pah_815x_comm_write(uint8_t addr, uint8_t data);
bool pah_815x_comm_read(uint8_t addr, uint8_t *data);
bool pah_815x_comm_burstread(uint8_t addr, uint8_t *data, uint16_t num);
void pah_815x_delay_ms(uint16_t delay_ms);

/**
 * @brief Macro to be used in a formatted string to a pass float number to the log.
 *
 * Macro should be used in formatted string instead of the %f specifier together with
 * @ref LOG_FLOAT macro.
 * Example: LOG_INFO("My float number" LOG_FLOAT_MARKER "\r\n", LOG_FLOAT(f)))
 */

#define LOG_FLOAT_MARKER "%c%d.%05d"

/**
 * @brief Macro for dissecting a float number into two numbers (integer and residuum).
 */
#define LOG_FLOAT(val) ((val >= 0.0f) ? 32 : 45), (int32_t)((val >= 0.0f) ? val : val * -1), (int32_t)(((val > 0) ? (val) - (int32_t)(val) : (int32_t)(val) - (val)) * 100000)
