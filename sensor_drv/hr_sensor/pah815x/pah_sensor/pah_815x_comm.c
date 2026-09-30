/*#pragma once */
/**
 * Copyright (c) 2018-2021 PixArt Imaging Inc.
 * All Rights Reserved.
 * Confidential and Proprietary - PixArt Imaging Inc.
 **/
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <stdarg.h>
#include <stdio.h>

/* PXI bsp */
#include "pah_815x.h"
/*#include "pah_815x_main.h" */
#include "pah_815x_comm.h"
#include "pah_815x.h"
#include "pah_815x_hal.h"
#include "pah_815x_reg_default.h"

#include "pah8151hu.h"

static uint8_t _curr_bank = 0xFF;

#if 0
void pah_plat_print(const pah_plat_printer *plat_printer, int32_t fileline, const char *funcname, const char *filename, const char *format, ...)
{
    UNUSED_VAR(plat_printer);
    UNUSED_VAR(fileline);
    UNUSED_VAR(funcname);
    UNUSED_VAR(filename);

    char dest[256];
    va_list argptr;

    va_start(argptr, format);
    vsprintf(dest, format, argptr);
    va_end(argptr);

    /*DEBUG_PRINT("%s", dest); */
}

void uart_print(const char *format, ...)
{
    static char dest[256];
    va_list argptr;
    int char_num = 0;

    va_start(argptr, format);
    char_num = vsprintf(dest, format, argptr);
    va_end(argptr);

    /*dest[char_num] = '\n'; */

    pxi_nrf_uart_transmit((uint8_t *)dest, (uint16_t)(char_num + 1));
}

#endif

uint8_t _curr_bank_2 = 0;
pah_ret pah_plat_comm_i2c_write(pah_plat_comm *plat_comm, uint8_t addr, const uint8_t *data, size_t write_size)
{
    (void)plat_comm;
    if (addr == 0x7F) {
        if (_curr_bank_2 == *data) {
            return PAH_RET_SUCCESS;
        }

        if (pah8151hu_i2c_write(0x7F, data, 1)) {
            return PAH_RET_PLAT_FAILED;
        }
        _curr_bank_2 = *data;
        return PAH_RET_SUCCESS;
    }
    if (pah8151hu_i2c_write(addr, data, write_size)) {
        return PAH_RET_PLAT_FAILED;
    }

    return PAH_RET_SUCCESS;
}

pah_ret pah_plat_comm_i2c_read(pah_plat_comm *plat_comm, uint8_t addr, uint8_t *data, size_t read_size)
{
    (void)plat_comm;
    if (pah8151hu_i2c_read(addr, data, read_size)) {
        return PAH_RET_PLAT_FAILED;
    }
    return PAH_RET_SUCCESS;
}

void pah_plat_delay_ms(pah_plat_time *plat_time, uint32_t ms)
{
    UNUSED_VAR(plat_time);

    /*DEBUG_PRINT("delay_ms(%d)", ms); */

    sensor_delay_ms(ms);
}

bool pah_815x_comm_write(uint8_t addr, uint8_t data)
{
    /*PAH_PRINT("w_addr : 0x%02X ,data : 0x%02X \n", addr,data); */
    if (addr == 0x7F) {
        if (_curr_bank == data) {
            return true;
        }
        /*uint8_t TEMP=data; */
        pah8151hu_i2c_write(0x7F, &data, 1);
        _curr_bank = data;
        return true;
    }

    pah8151hu_i2c_write(addr, &data, 1);
    return true;
}

bool pah_815x_comm_read(uint8_t addr, uint8_t *data)
{
    pah8151hu_i2c_read(addr, data, 1);
    return true;
}

bool pah_815x_comm_burstread(uint8_t addr, uint8_t *data, uint16_t num)
{
    pah8151hu_i2c_read(addr, data, num);
    return true;
}

void pah_815x_delay_ms(uint16_t delay_ms)
{
    sensor_delay_ms(delay_ms);
}
