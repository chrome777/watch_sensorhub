#ifndef __SASOS_RTT_H__
#define __SASOS_RTT_H__

/**************************************
   copy from drivers/include/periph/rtt.h
 *************************************/

/**
 * @brief       Convert rtt ticks to milliseconds
 * @param[in]   ticks   rtt ticks
 * @return      number of milliseconds
 */
uint32_t sasos_ticks_to_ms(uint32_t ticks_counter);

/**
 * @brief       Convert rtt ticks to milliseconds
 * @param[in]   ticks   rtt ticks
 * @return      number of milliseconds
 */
uint32_t sasos_ticks_to_us(uint32_t ticks_counter);

/**
 * @brief Get the current RTT counter.
 *
 * @return      Current value of the RTT counter
 *              ticks_counter from sensorhub
 */
uint32_t sasos_rtt_get_counter(void);

#endif
