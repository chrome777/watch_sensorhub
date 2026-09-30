#ifndef __SASOS_TIMESTAMP_H__
#define __SASOS_TIMESTAMP_H__

#include <stdint.h>
#include <time.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Convert struct tm to timestamp
 *
 * @param[in]  time         Time of structure format
 *                          Standard libc struct:
 *                            tm_mon;    Month (1-12)
 *                            tm_year;   Year
 *
 * @return  timestamp
 */
uint32_t sasos_time_to_seconds(const struct tm *time);

/**
 * @brief Convert timestamp to struct tm
 *
 * @param[in]  tim          Timestamp
 * @param[out] time         Time of structure format
 *                          Standard libc struct:
 *                            tm_mon;    Month (1-12)
 *                            tm_year;   Year
 */
void sasos_seconds_to_time(int32_t tim, struct tm *time);

/**
 * @brief Get the timestamp of the current local time
 *
 * @return  timestamp
 */
uint32_t sasos_get_today_current_sec_timestamps(void);

/**
 * @brief Get the timestamp of the current local date 00:00:00
 *
 * @return  timestamp
 */
uint32_t sasos_get_today_zero_sec_timestamps(void);

/**
 * @brief Get the timestamp of the current utc time
 *
 * @return  timestamp
 */
unsigned int sasos_pmic_rtc_get_utc_sec(void);

/**
 * @brief Get the timestamp of the current utc date 00:00:00
 *
 * @return  timestamp
 */
uint32_t sasos_get_today_utc_zero_sec_timestamps(void);

/**
 * @brief Convert local timestamp to utc timestamp
 *
 * @param[in]  local_sec    Local timestamp
 *
 * @return  Utc timestamp
 */
uint32_t sasos_convert_local_to_utc_sec_timestamps(uint32_t local_sec);

/**
 * @brief Convert utc timestamp to local timestamp
 *
 * @param[in]  local_sec    Utc timestamp
 *
 * @return  Local timestamp
 */
uint32_t sasos_convert_utc_to_local_sec_timestamps(uint32_t utc_sec);

/**
 * @brief Obtain the local time of the structure format
 *
 * @param[out] time         Local time of the structure format
 */
void sasos_hal_rtc_gettime(struct tm *time);


/**
 * @brief Check whether the shub has synchronized the rtc time
 *
 * @return true: time has been synchronized
 *         false: time has not been synchronized
 */
bool sasos_rtc_time_synchronized(void);

#ifdef __cplusplus
}
#endif

#endif
