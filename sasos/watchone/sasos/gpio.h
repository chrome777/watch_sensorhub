/*
 * This file is subject to the terms and conditions of the GNU Lesser
 * General Public License v2.1. See the file LICENSE in the top level
 * directory for more details.
 */

#ifndef __SASOS_GPIO_H__
#define __SASOS_GPIO_H__

typedef unsigned int gpio_t;

/**
 * @brief   Available pin modes
 *
 * Generally, a pin can be configured to be input or output. In output mode, a
 * pin can further be put into push-pull or open drain configuration. Though
 * this is supported by most platforms, this is not always the case, so driver
 * implementations may return an error code if a mode is not supported.
 */
typedef enum {
    GPIO_IN,                /**< configure as input without pull resistor */
    GPIO_IN_PD,             /**< configure as input with pull-down resistor */
    GPIO_IN_PU,             /**< configure as input with pull-up resistor */
    GPIO_OUT,               /**< configure as output in push-pull mode */
    GPIO_OD,                /**< configure as output in open-drain mode without
                             *   pull resistor */
    GPIO_OD_PU              /**< configure as output in open-drain mode with
                             *   pull resistor enabled */
} gpio_mode_t;

/**
 * @brief   Definition of possible active flanks for external interrupt mode
 */
typedef enum {
    GPIO_FALLING    = 0,    /**< emit interrupt on falling flank */
    GPIO_RISING     = 1,    /**< emit interrupt on rising flank */
    GPIO_BOTH       = 2     /**< emit interrupt on both flanks */
} gpio_flank_t;

/**
 * @brief   Signature of event callback functions triggered from interrupts
 *
 * @param[in] arg       optional context for the callback
 */
typedef void (*gpio_cb_t)(void *arg);

/**
 * @brief   Initialize the given pin as general purpose input or output
 *
 * When configured as output, the pin state after initialization is undefined.
 * The output pin's state **should** be untouched during the initialization.
 * This behavior can however **not be guaranteed** by every platform.
 *
 * @param[in] pin       pin to initialize
 * @param[in] mode      mode of the pin, see @c gpio_mode_t
 *
 * @return              0 on success
 * @return              -1 on error
 */
int sasos_gpio_init(gpio_t pin, gpio_mode_t mode);

/**
 * @brief   Get the current value of the given pin
 *
 * @param[in] pin       the pin to read
 *
 * @return              0 when pin is LOW
 * @return              >0 for HIGH
 */
int sasos_gpio_read(gpio_t pin);

/**
 * @brief   Set the given pin to HIGH
 *
 * @param[in] pin       the pin to set
 */
void sasos_gpio_set(gpio_t pin);

/**
 * @brief   Set the given pin to LOW
 *
 * @param[in] pin       the pin to clear
 */
void sasos_gpio_clear(gpio_t pin);

/**
 * @brief   Toggle the value of the given pin
 *
 * @param[in] pin       the pin to toggle
 */
void sasos_gpio_toggle(gpio_t pin);

/**
 * @brief   Set the given pin to the given value
 *
 * @param[in] pin       the pin to set
 * @param[in] value     value to set the pin to, 0 for LOW, HIGH otherwise
 */
void sasos_gpio_write(gpio_t pin, int value);

/**
 * @brief   register gpio interrupt
 *
 * @param[in] pin       the pin to set
 * @param[in] mode      mode of the pin, see @c gpio_mode_t
 * @param[in] flank     interrupt signal type
 * @param[in] cb        Signature of event callback functions triggered from interrupts
 * @param[in] arg       optional context for the callback
 */
int sasos_gpio_init_int(gpio_t pin, gpio_mode_t mode, gpio_flank_t flank,
                        gpio_cb_t cb, void *arg);

/**
 * @brief   enable the pin gpio irq
 *
 * @param[in] pin       the pin to set
 */
void sasos_gpio_irq_enable(gpio_t pin);

/**
 * @brief   enable the pin gpio irq
 *
 * @param[in] pin       the pin to set
 */
void sasos_gpio_irq_disable(gpio_t pin);

#endif
