#ifndef __SASOS_I2C_H__
#define __SASOS_I2C_H__

/**************************************
   copy from drivers/include/periph/i2c.h
 *************************************/

#include <stdint.h>

/**
 * @brief   Default i2c_t type definition
 * @{
 */
typedef uint_fast8_t sasos_i2c_t;


/**
 * @brief   The i2c pin reset callback function is registered by the sensorhub app
 * @{
 */
typedef void (*sasos_i2c_pin_reset_callback)(void);

/**
 * @brief The I2C pin set level callback function is registered by the sensorhub app
 * pin_level: 1: high level, 0: low_level
 * @{
 */
typedef void (*sasos_i2c_pin_set_level_callback)(uint8_t pin_level);

/**
 * @brief   Default mapping of I2C bus speed values
 * @{
 */
typedef enum {
    /*
     * standard: 100K
     * fast: 400K
     * high: 3.3M
     */
    I2C_SPEED_NORMAL,       /* standard & high */
    I2C_SPEED_FAST,         /* fast & high */
} sasos_i2c_speed_t;

/**
 * @brief   I2C transfer flags
 * @{
 */
typedef enum {
    I2C_ADDR10  = 0x01,     /**< use 10-bit device addressing */
    I2C_REG16   = 0x02,     /**< use 16-bit register addressing, big-endian */
    I2C_NOSTOP  = 0x04,     /**< do not issue a STOP condition after transfer */
    I2C_NOSTART = 0x08,     /**< skip START sequence, ignores address field */
    I2C_PIO     = 0x10,     /**< (FIFO + IRQ) mode, the default mode is (FIFO + DMA) mode */
    I2C_REG32   = 0x20,     /**< use 32-bit register addressing, big-endian */
} sasos_i2c_flags_t;

/**
 * @brief   Initialize the given I2C bus
 *
 * The given I2C device will be initialized with the parameters as specified in
 * the boards periph_conf.h, using the pins and the speed value given there.
 *
 * The bus MUST not be acquired before initializing it, as this is handled
 * internally by the i2c_init function!
 *
 * @param[in] dev                the device to initialize
 * @param[in] fifo_buffer        i2c fifo buffer, the address needs to be 4-byte aligned and can dma transfer
 * @param[in] fifo_buffer_size   i2c fifo buffer size, 1 byte data needs 4 bytes buffer
 *                               the final size is: fifo_buffer_size = (<device write addr> + <register addr> + [device read addr] + <data>) * 4;
 *                               <device write addr> is required, takes 1 byte
 *                               <register addr> is required, takes 1 or 2 bytes based on its bit width
 *                               [device read addr] is optional, required when i2c does read operation, takes 1 byte
 *                               Shortly, the fifo buffer size greater than max data transmission size + 16bytes is always sufficient.
 *                               sufficient fifo_buffer_size = (4 + 3584) * 4 = 14352
 * @param[in] reset_cb          callback used to reset the I2C SCL/SDA pins
 * @param[in] set_level_cb      callback used to configure the I2C SCL/SDA pin pull state
 */
void sasos_i2c_init(sasos_i2c_t dev, void *fifo_buffer, size_t fifo_buffer_size,
                    sasos_i2c_pin_reset_callback reset_cb, sasos_i2c_pin_set_level_callback set_level_cb);

/**
 * @brief   Get mutually exclusive access to the given I2C bus
 *
 * In case the I2C device is busy, this function will block until the bus is
 * free again.
 *
 * @pre     Given device is valid, otherwise an assertion blows up
 *          (if assertions are enabled).
 *
 * @param[in] dev           I2C device to access
 */
void sasos_i2c_acquire(sasos_i2c_t dev);

/**
 * @brief   Release the given I2C device to be used by others
 *
 * @param[in] dev           I2C device to release
 */
void sasos_i2c_release(sasos_i2c_t dev);

/**
 * @brief   Reset the given I2C device
 *
 * @param[in] dev           I2C device to reset
 */
void sasos_i2c_reset(sasos_i2c_t dev);

/**
 * @brief   Convenience function for reading one byte from a given register
 *          address
 *
 * @note    This function is using a repeated start sequence for reading from
 *          the specified register address.
 *
 * @pre     i2c_acquire must be called before accessing the bus
 *
 * @param[in]  dev          I2C peripheral device
 * @param[in]  reg          register address to read from (8- or 16- or 32-bit,
 *                          right-aligned)
 * @param[in]  addr         7-bit or 10-bit device address (right-aligned)
 * @param[out] data         memory location to store received data
 * @param[in]  flags        optional flags (see @ref i2c_flags_t)
 *
 * @return                  0 When success
 * @return                  -EIO When slave device doesn't ACK the byte
 * @return                  -ENXIO When no devices respond on the address sent on the bus
 * @return                  -ETIMEDOUT  When timeout occurs before device's response
 * @return                  -EINVAL When an invalid argument is given
 * @return                  -EOPNOTSUPP When MCU driver doesn't support the flag operation
 * @return                  -EAGAIN When a lost bus arbitration occurs
 */
int sasos_i2c_read_reg(sasos_i2c_t dev, uint16_t addr, uint32_t reg,
                       void *data, uint8_t flags);

/**
 * @brief   Convenience function for reading several bytes from a given
 *          register address
 *
 * @note    This function is using a repeated start sequence for reading from
 *          the specified register address.
 *
 * @pre     i2c_acquire must be called before accessing the bus
 *
 * @param[in]  dev          I2C peripheral device
 * @param[in]  reg          register address to read from (8- or 16- or 32-bit,
 *                          right-aligned)
 * @param[in]  addr         7-bit or 10-bit device address (right-aligned)
 * @param[out] data         memory location to store received data
 * @param[in]  len          the number of bytes to read into @p data
 * @param[in]  flags        optional flags (see @ref i2c_flags_t)
 *
 * @return                  0 When success
 * @return                  -EIO When slave device doesn't ACK the byte
 * @return                  -ENXIO When no devices respond on the address sent on the bus
 * @return                  -ETIMEDOUT  When timeout occurs before device's response
 * @return                  -EINVAL When an invalid argument is given
 * @return                  -EOPNOTSUPP When MCU driver doesn't support the flag operation
 * @return                  -EAGAIN When a lost bus arbitration occurs
 */
int sasos_i2c_read_regs(sasos_i2c_t dev, uint16_t addr, uint32_t reg,
                        void *data, size_t len, uint8_t flags);

/**
 * @brief   Convenience function for reading one byte from a device
 *
 * @note    This function is using a repeated start sequence for reading from
 *          the specified register address.
 *
 * @pre     i2c_acquire must be called before accessing the bus
 *
 * @param[in]  dev          I2C peripheral device
 * @param[in]  addr         7-bit or 10-bit device address (right-aligned)
 * @param[out] data         memory location to store received data
 * @param[in]  flags        optional flags (see @ref i2c_flags_t)
 *
 * @return                  0 When success
 * @return                  -EIO When slave device doesn't ACK the byte
 * @return                  -ENXIO When no devices respond on the address sent on the bus
 * @return                  -ETIMEDOUT  When timeout occurs before device's response
 * @return                  -EINVAL When an invalid argument is given
 * @return                  -EOPNOTSUPP When MCU driver doesn't support the flag operation
 * @return                  -EAGAIN When a lost bus arbitration occurs
 */
int sasos_i2c_read_byte(sasos_i2c_t dev, uint16_t addr, void *data, uint8_t flags);

/**
 * @brief   Convenience function for reading bytes from a device
 *
 * @note    This function is using a repeated start sequence for reading from
 *          the specified register address.
 *
 * @pre     i2c_acquire must be called before accessing the bus
 *
 * @param[in]  dev          I2C peripheral device
 * @param[in]  addr         7-bit or 10-bit device address (right-aligned)
 * @param[out] data         memory location to store received data
 * @param[in]  len          the number of bytes to read into @p data
 * @param[in]  flags        optional flags (see @ref i2c_flags_t)
 *
 * @return                  0 When success
 * @return                  -EIO When slave device doesn't ACK the byte
 * @return                  -ENXIO When no devices respond on the address sent on the bus
 * @return                  -ETIMEDOUT  When timeout occurs before device's response
 * @return                  -EINVAL When an invalid argument is given
 * @return                  -EOPNOTSUPP When MCU driver doesn't support the flag operation
 * @return                  -EAGAIN When a lost bus arbitration occurs
 */
int sasos_i2c_read_bytes(sasos_i2c_t dev, uint16_t addr,
                         void *data, size_t len, uint8_t flags);

/**
 * @brief   Convenience function for writing a single byte onto the bus
 *
 * @pre     i2c_acquire must be called before accessing the bus
 *
 * @param[in] dev           I2C peripheral device
 * @param[in] addr          7-bit or 10-bit device address (right-aligned)
 * @param[in] data          byte to write to the device
 * @param[in] flags         optional flags (see @ref i2c_flags_t)
 *
 * @return                  0 When success
 * @return                  -EIO When slave device doesn't ACK the byte
 * @return                  -ENXIO When no devices respond on the address sent on the bus
 * @return                  -ETIMEDOUT  When timeout occurs before device's response
 * @return                  -EINVAL When an invalid argument is given
 * @return                  -EOPNOTSUPP When MCU driver doesn't support the flag operation
 * @return                  -EAGAIN When a lost bus arbitration occurs
 */
int sasos_i2c_write_byte(sasos_i2c_t dev, uint16_t addr, uint8_t data, uint8_t flags);

/**
 * @brief   Convenience function for writing several bytes onto the bus
 *
 * @pre     i2c_acquire must be called before accessing the bus
 *
 * @param[in] dev           I2C peripheral device
 * @param[in] addr          7-bit or 10-bit device address (right-aligned)
 * @param[in] data          array holding the bytes to write to the device
 * @param[in] len           the number of bytes to write
 * @param[in] flags         optional flags (see @ref i2c_flags_t)
 *
 * @return                  0 When success
 * @return                  -EIO When slave device doesn't ACK the byte
 * @return                  -ENXIO When no devices respond on the address sent on the bus
 * @return                  -ETIMEDOUT  When timeout occurs before device's response
 * @return                  -EINVAL When an invalid argument is given
 * @return                  -EOPNOTSUPP When MCU driver doesn't support the flag operation
 * @return                  -EAGAIN When a lost bus arbitration occurs
 */
int sasos_i2c_write_bytes(sasos_i2c_t dev, uint16_t addr, const void *data,
                          size_t len, uint8_t flags);

/**
 * @brief   Convenience function for writing one byte to a given
 *          register address
 *
 * @note    This function is using a continuous sequence for writing to the
 *          specified register address. It first writes the register then data.
 *
 * @pre     i2c_acquire must be called before accessing the bus
 *
 * @param[in]  dev          I2C peripheral device
 * @param[in]  reg          register address to read from (8- or 16- or 32-bit,
 *                          right-aligned)
 * @param[in]  addr         7-bit or 10-bit device address (right-aligned)
 * @param[in]  data         byte to write
 * @param[in]  flags        optional flags (see @ref i2c_flags_t)
 *
 * @return                  0 When success
 * @return                  -EIO When slave device doesn't ACK the byte
 * @return                  -ENXIO When no devices respond on the address sent on the bus
 * @return                  -ETIMEDOUT  When timeout occurs before device's response
 * @return                  -EINVAL When an invalid argument is given
 * @return                  -EOPNOTSUPP When MCU driver doesn't support the flag operation
 * @return                  -EAGAIN When a lost bus arbitration occurs
 */
int sasos__i2c_write_reg(sasos_i2c_t dev, uint16_t addr, uint32_t reg,
                         uint8_t data, uint8_t flags);

/**
 * @brief   Convenience function for writing data to a given register address
 *
 * @note    This function is using a continuous sequence for writing to the
 *          specified register address. It first writes the register then data.
 *
 * @pre     i2c_acquire must be called before accessing the bus
 *
 * @param[in]  dev          I2C peripheral device
 * @param[in]  reg          register address to read from (8- or 16- or 32-bit,
 *                          right-aligned)
 * @param[in]  addr         7-bit or 10-bit device address (right-aligned)
 * @param[out] data         memory location to store received data
 * @param[in]  len          the number of bytes to write
 * @param[in]  flags        optional flags (see @ref i2c_flags_t)
 *
 * @return                  0 When success
 * @return                  -EIO When slave device doesn't ACK the byte
 * @return                  -ENXIO When no devices respond on the address sent on the bus
 * @return                  -ETIMEDOUT  When timeout occurs before device's response
 * @return                  -EINVAL When an invalid argument is given
 * @return                  -EOPNOTSUPP When MCU driver doesn't support the flag operation
 * @return                  -EAGAIN When a lost bus arbitration occurs
 */
int sasos_i2c_write_regs(sasos_i2c_t dev, uint16_t addr, uint32_t reg,
                         const void *data, size_t len, uint8_t flags);

void sasos_i2c_set_speed(sasos_i2c_t dev, sasos_i2c_speed_t speed);

/**
 * @brief Configure the pull state of the specified I2C SCL/SDA pins
 *
 * @param[in] dev   I2C controller index
 * @param[in] pin_level  1 for StrongPullUp, 0 for PullDown
 */
void sasos_i2c_pin_set_level(sasos_i2c_t dev, uint8_t pin_level);

#endif
