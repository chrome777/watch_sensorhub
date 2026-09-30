/*******************************************************************************
* Copyright (C) 2023 Analog Devices, Inc., All rights Reserved.
* 
* This software is protected by copyright laws of the United States and
* of foreign countries. This material may also be protected by patent laws
* and technology transfer regulations of the United States and of foreign
* countries. This software is furnished under a license agreement and/or a
* nondisclosure agreement and may only be used or reproduced in accordance
* with the terms of those agreements. Dissemination of this information to
* any party or parties not specified in the license agreement and/or
* nondisclosure agreement is expressly prohibited.
*
* The above copyright notice and this permission notice shall be included
* in all copies or substantial portions of the Software.
*
* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS
* OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
* IN NO EVENT SHALL ANALOG DEVICES BE LIABLE FOR ANY CLAIM, DAMAGES
* OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
* ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
* OTHER DEALINGS IN THE SOFTWARE.
*
* Except as contained in this notice, the name of Analog Devices
* Products, Inc. shall not be used except as stated in the Analog Devices
* Products, Inc. Branding Policy.
*
* The mere transfer of this software does not imply any licenses
* of trade secrets, proprietary technology, copyrights, patents,
* trademarks, maskwork rights, or any other form of intellectual
* property whatsoever. Analog Devices Products, Inc. retains all
* ownership rights.
*******************************************************************************
*/

// max86174Asample.c version 20230215

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "max86174_main.h"
#include "sensor_board_api.h"

#define SPI_CSAFE_N             0       /* MCU's GPIO pin that is used for the AFE's SPI CS */

// globals
bool useSpi = false;
//uint8_t readBuf[NUM_SAMPLES_PER_INT*NUM_BYTES_PER_SAMPLE];    // array to store register reads
uint8_t readBuf[round_up(NUM_SAMPLES_PER_INT*NUM_BYTES_PER_SAMPLE, __DMA_ALIGNED_LINE_SIZE)] __attribute__ ((aligned(32)));    // array to store register reads
uint32_t adcCountArr[NUM_SAMPLES_PER_INT];                    // array to store ADC counts

void doSPI(uint8_t csPin, uint8_t *tx_buf, uint8_t tx_len, uint8_t *rx_buf, uint8_t rx_len)
{
    // call MCU's SPI driver here
}

void doI2C(uint8_t i2cAddr, uint8_t *tx_buf, uint8_t tx_len, uint8_t *rx_buf, uint8_t rx_len)
{
    if (rx_len) {    //read
        max86174_i2c_read(*tx_buf, rx_buf, rx_len);
    }
    else {           //write
        max86174_i2c_write(*tx_buf, tx_buf + 1, 1);
    }
}

void regWrite(uint8_t regAddr, uint8_t val)
{
    uint8_t ix=0, tx_len=3, tx_buf[tx_len];
    tx_buf[ix++] = regAddr;
    if (useSpi)
    {
        tx_buf[ix++] = 0x00;
        tx_buf[ix++] = val;
        doSPI(SPI_CSAFE_N, tx_buf, tx_len, NULL, 0);
    }
    else
    {
        tx_buf[ix++] = val;
        doI2C(AFE_I2C_ADDRESS, tx_buf, --tx_len, NULL, 0);
    }
}

void regRead(uint8_t regAddr, uint8_t numBytes)
{
    uint8_t ix=0, tx_len=2, tx_buf[tx_len];
    tx_buf[ix++] = regAddr;
    if (useSpi)
    {
        uint8_t rx_buf[numBytes+tx_len];
        tx_buf[ix++] = 0x80;
        doSPI(SPI_CSAFE_N, tx_buf, tx_len, rx_buf, numBytes+tx_len);
        memcpy(readBuf, rx_buf+tx_len, numBytes);
    }
    else
    {
        doI2C(AFE_I2C_ADDRESS, tx_buf, --tx_len, readBuf, numBytes);
    }
}

void init(void)    // call this on power up
{
    regWrite(0x11, 1);    // RESET
    regRead(0x00, NUM_STATUS_REGS);    // read and clear all status registers
    regWrite(0x08, AFE_FIFO_SIZE-NUM_SAMPLES_PER_INT);    // FIFO_A_FULL; assert A_FULL on NUM_SAMPLES_PER_INT samples
    regWrite(0x25, 0x10);    // MEAS1_DRVA_PA; set current to non-0
    regWrite(0x2d, 0x10);    // MEAS2_DRVA_PA; set current to non-0
    regWrite(0x35, 0x10);    // MEAS3_DRVA_PA; set current to non-0
    regWrite(0x58, 0x80);    // A_FULL_EN1; enable interrupt pin on A_FULL assertion
    // ensure to enable the MCU's interrupt pin before enabling measurements
    regWrite(0x12, 0x07);    // MEAS1-3_EN; enable first NUM_MEAS_PER_FRAME measurements
}

void onAfeInt(SensorDevice *dev)    // call this on AFE interrupt
{
    regRead(0x00, NUM_STATUS_REGS);    // read and clear all status registers
    if (!(readBuf[0]&0x80))    // check A_FULL bit
        return;
    regRead(0x05, 2);    // read FIFO_DATA_COUNT
    uint32_t count = ((readBuf[0]&0x80)<<1)|readBuf[1];    // FIFO_DATA_COUNT should be equal to NUM_SAMPLES_PER_INT
    regRead(0x07, count*NUM_BYTES_PER_SAMPLE);    // read FIFO_DATA
    uint8_t ix=0, jx=0;
    for (ix=0; ix<count*NUM_BYTES_PER_SAMPLE; ix+=NUM_BYTES_PER_SAMPLE)    // parse the FIFO data
        adcCountArr[jx++] = ((readBuf[ix+0]&0xf)<<16) + (readBuf[ix+1]<<8) + readBuf[ix+2];
    dev->data_buf = (void *)adcCountArr;
}
