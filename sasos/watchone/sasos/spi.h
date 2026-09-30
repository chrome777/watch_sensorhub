#ifndef __SASOS_SPI_H__
#define __SASOS_SPI_H__

#include <stdint.h>
#include <stddef.h>
#include "gpio.h"

typedef gpio_t spi_cs_t;

typedef enum {
    SPI_BUS_SSP0,
    SPI_BUS_SSP1,
    SPI_BUS_SSP0_IRQ,
    SPI_BUS_SSP0_POLL,
    SPI_BUS_SSP1_IRQ,
    SPI_BUS_SSP1_POLL,
} spi_t;

typedef enum {
    SPI_CLK_6500KHZ,        /**< drive the SPI bus with 6500KHz */
    SPI_CLK_13MHZ,          /**< drive the SPI bus with 13MHz */
    SPI_CLK_26MHZ,          /**< drive the SPI bus with 26MHz */
    SPI_CLK_52MHZ,          /**< drive the SPI bus with 52MHz */
    SPI_CLK_MAX,
} spi_clk_t;

typedef enum {
    SPI_MODE_0 = 0,         /**< CPOL=0, CPHA=0 */
    SPI_MODE_1,             /**< CPOL=0, CPHA=1 */
    SPI_MODE_2,             /**< CPOL=1, CPHA=0 */
    SPI_MODE_3              /**< CPOL=1, CPHA=1 */
} spi_mode_t;

typedef enum {
    SPI_3_WIRE_MODE,
    SPI_4_WIRE_MODE,
} spi_wire_mode_t;

/**
 * @brief   Basic initialization of the given SPI bus
 *
 * This function does the basic initialization including pin configuration for
 * MISO, MOSI, and CLK pins. After initialization, the given device should be
 * in power down state.
 *
 * This function is intended to be called by the board initialization code
 * during system startup to prepare the (shared) SPI device for further usage.
 * It uses the board specific initialization parameters as defined in the
 * board's `periph_conf.h`.
 *
 * Errors (e.g. invalid @p bus parameter) are not signaled through a return
 * value, but should be signaled using the assert() function internally.
 *
 * @note    This function MUST not be called more than once per bus!
 *
 * @param[in] bus       SPI device to initialize
 */
void sasos_spi_init(spi_t bus);

/**
 * @brief   Start a new SPI transaction
 *
 * Starting a new SPI transaction will get exclusive access to the SPI bus
 * and configure it according to the given values. If another SPI transaction
 * is active when this function is called, this function will block until the
 * other transaction is complete (spi_relase was called).
 *
 * @param[in]   bus     SPI device to access
 * @param[in]   cs      chip select pin/line to use, set to SPI_CS_UNDEF if chip
 *                      select should not be handled by the SPI driver
 * @param[in]   mode    mode to use for the new transaction
 * @param[in]   clk     bus clock speed to use for the transaction
 *
 * @pre     All parameters are valid and supported, otherwise an assertion blows
 *          up (if assertions are enabled).
 */
void sasos_spi_acquire(spi_t bus, spi_cs_t cs, spi_mode_t mode, spi_clk_t clk);

/**
 * @brief   Finish an ongoing SPI transaction by releasing the given SPI bus
 *
 * After release, the given SPI bus should be fully powered down until acquired
 * again.
 *
 * @param[in]   bus     SPI device to release
 */
void sasos_spi_release(spi_t bus);

/**
 * @brief Transfer one byte on the given SPI bus
 *
 * @param[in]   bus     SPI device to use
 * @param[in]   cs      chip select pin/line to use, set to SPI_CS_UNDEF if chip
 *                      select should not be handled by the SPI driver
 * @param[in]   cont    if true, keep device selected after transfer
 * @param[in]   out     byte to send out
 *
 * @return              the received byte
 */
uint8_t sasos_spi_transfer_byte(spi_t bus, spi_cs_t cs, bool cont, uint8_t out);

/**
 * @brief   Transfer a number bytes using the given SPI bus
 *
 * @param[in]   bus     SPI device to use
 * @param[in]   cs      chip select pin/line to use, set to SPI_CS_UNDEF if chip
 *                      select should not be handled by the SPI driver
 * @param[in]   cont    if true, keep device selected after transfer
 * @param[in]   out     buffer to send data from, set NULL if only receiving
 * @param[out]  in      buffer to read into, set NULL if only sending
 * @param[in]   len     number of bytes to transfer
 */
void sasos_spi_transfer_bytes(spi_t bus, spi_cs_t cs, bool cont,
                              const void *out, void *in, size_t len);

/**
 * @brief   Transfer one byte to/from a given register address
 *
 * This function is a shortcut function for easier handling of SPI devices that
 * implement a register based access scheme.
 *
 * @param[in]   bus     SPI device to use
 * @param[in]   cs      chip select pin/line to use, set to SPI_CS_UNDEF if chip
 *                      select should not be handled by the SPI driver
 * @param[in]   reg     register address to transfer data to/from
 * @param[in]   out     byte to send
 *
 * @return              value that was read from the given register address
 */
uint8_t sasos_spi_transfer_reg(spi_t bus, spi_cs_t cs, uint8_t reg, uint8_t out);

/**
 * @brief   Transfer a number of bytes to/from a given register address
 *
 * This function is a shortcut function for easier handling of SPI devices that
 * implement a register based access scheme.
 *
 * @param[in]   bus     SPI device to use
 * @param[in]   cs      chip select pin/line to use, set to SPI_CS_UNDEF if chip
 *                      select should not be handled by the SPI driver
 * @param[in]   reg     register address to transfer data to/from
 * @param[in]   out     buffer to send data from, set NULL if only receiving
 * @param[out]  in      buffer to read into, set NULL if only sending
 * @param[in]   len     number of bytes to transfer
 */
int sasos_spi_transfer_regs(spi_t bus, spi_cs_t cs, uint8_t reg,
                             const void *out, void *in, size_t len);

/**
 * @brief   Set spi wire mode.
 *
 * @param[in]   bus             SPI device to use
 * @param[in]   wire_mode       SPI_3_WIRE_MODE or SPI_4_WIRE_MODE
 */
void sasos_spi_set_wire_mode(spi_t bus, spi_wire_mode_t wire_mode);

#endif
