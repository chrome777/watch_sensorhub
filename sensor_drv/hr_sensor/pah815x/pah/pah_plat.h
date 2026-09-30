#pragma once
/**
 * @file pah_plat.h
 *
 * Copyright (c) 2016-2019 PixArt Imaging Inc.
 * All Rights Reserved.
 * Confidential and Proprietary - PixArt Imaging Inc.
 **/

#include "pah_plat_inc.h"
#include "pah_ret.h"

/*
 * i2c dma buffer 32 align.
 * 0xFF->0x100, avoid graded read, buffer offset addr not 32 align.
 */

#define PXI_I2C_MAX_COMM_SIZE    0x100

/*============================================================================ */
/* Definition */
/*============================================================================ */
typedef enum {
    PAH_PLAT_COMM_I2C,
    PAH_PLAT_COMM_SPI,
    PAH_PLAT_COMM_I3C,
} pah_plat_comm_type;

typedef struct pah_plat_comm {
    void *user_data;
    pah_plat_comm_type type;
    size_t max_length;

    pah_ret (*write)(struct pah_plat_comm *plat_comm, uint8_t addr, const uint8_t *data, size_t write_size);
    pah_ret (*read)(struct pah_plat_comm *plat_comm, uint8_t addr, uint8_t *data, size_t read_size);

    pah_ret (*write_timed)(struct pah_plat_comm *plat_comm, uint8_t addr, const uint8_t *data, size_t write_size, uint64_t *write_time);
    pah_ret (*write_array)(struct pah_plat_comm *plat_comm, const uint8_t reg_array[][2], size_t reg_array_count);
} pah_plat_comm;

typedef struct pah_plat_time {
    void *user_data;

    void (*delay_ms)(struct pah_plat_time *plat_time, uint32_t ms);
    uint64_t (*get_timestamp_ms)(struct pah_plat_time *plat_time);
} pah_plat_time;

typedef struct pah_plat_printer {
    void *user_data;

    void (*print)(const struct pah_plat_printer *plat_printer,
                  int32_t fileline,
                  const char *funcname,
                  const char *filename,
                  const char *format, ...);
} pah_plat_printer;

typedef struct {
    pah_plat_comm comm;
    pah_plat_time time;
    pah_plat_printer printer;
} pah_plat;

/*============================================================================ */
/* Macro */
/*============================================================================ */
#ifndef __FILENAME__
#define __FILENAME__ (strrchr(__FILE__, '\\') ? strrchr(__FILE__, '\\') + 1 : __FILE__)
#endif

#define PAH_PLAT_PRINT(printer, format, ...) \
        do { \
            const struct pah_plat_printer *pah_plat_printer = printer; \
            if (pah_plat_printer->print) \
            pah_plat_printer->print(pah_plat_printer, __LINE__, __func__, __FILENAME__, format, ## __VA_ARGS__); \
        } while (0) \

