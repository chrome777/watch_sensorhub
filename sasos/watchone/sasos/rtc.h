#ifndef __SASOS_RTC_H__
#define __SASOS_RTC_H__

#include <time.h>

/**************************************
   copy from drivers/include/periph/rtc.h
 *************************************/

#ifdef __cplusplus
extern "C" {
#endif
/**
 * Same as the definition in sasos
 * #define RIOT_EPOCH (1970)
 */

/**
 * @brief Signature for alarm Callback
 *
 * @param[in] arg           optional argument to put the callback in the right context
 */
typedef void (*sasos_rtc_alarm_cb_t)(void *arg);

/**
 * @brief Initialize RTC module
 */
void sasos_rtc_init(void);

/**
 * @brief Set RTC to given time.
 *
 * @param[in] time          Pointer to the struct holding the time to set.
 *
 * @return  0 for success
 * @return -1 an error occurred
 */
int sasos_rtc_set_time(struct tm *time);

/**
 * @brief Set RTC to given time.
 *
 * @param[in] time          Pointer to the struct holding the time to set.
 * @param[in] ms            Millisecond of the time to set.
 *
 * @return  0 for success
 * @return -1 an error occurred
 */
int rtc_set_time_ms(struct tm *time, unsigned ms);

/**
 * @brief Get current RTC time.
 *
 * @param[out] time         Pointer to the struct to write the time to.
 *
 * @return  0 for success
 * @return -1 an error occurred
 */
int sasos_rtc_get_time(struct tm *time);

/**
 * @brief Set an alarm for RTC to the specified value.
 *
 * @note Any already set alarm will be overwritten.
 *
 * @param[in] time          The value to trigger an alarm when hit.
 * @param[in] cb            Callback executed when alarm is hit.
 * @param[in] arg           Argument passed to callback when alarm is hit.
 *
 * @note    The driver must be prepared to work with denormalized time values
 *          (e.g. seconds > 60). The driver may normalize the value, or just
 *          keep it denormalized. In either case, the timeout should occur at
 *          the equivalent normalized time.
 *
 * @retval  0           success
 * @return  -EINVAL     @p time was invalid (e.g. in the past, out of range)
 * @return  <0          other error (negative errno code to indicate cause)
 */
int sasos_rtc_set_alarm(struct tm *time, sasos_rtc_alarm_cb_t cb, void *arg);

/**
 * @brief Gets the current alarm setting
 *
 * @param[out]  time        Pointer to structure to receive alarm time
 *
 * @return  0 for success
 * @return -1 an error occurred
 */
int sasos_rtc_get_alarm(struct tm *time);

/**
 * @brief Clear any set alarm, do nothing if nothing set
 */
void sasos_rtc_clear_alarm(void);

/**
 * @brief Turns the RTC hardware module on
 */
void sasos_rtc_poweron(void);

/**
 * @brief Turns the RTC hardware module off
 */
void sasos_rtc_poweroff(void);

#ifdef __cplusplus
}
#endif

#endif
