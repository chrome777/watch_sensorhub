#ifndef __SASOS_THREAD_FLAGS_H__
#define __SASOS_THREAD_FLAGS_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "thread.h"

/**
 * @name reserved thread flags
 * @{
 */

/**
 * @brief Set when a message becomes available
 *
 * This flag is set for a thread if a message becomes available either by being
 * queued in the thread's message queue or by another thread becoming
 * send-blocked.
 *
 * It is only reset through thread_flags_wait_*(), not by msg_receive().
 *
 * One thread flag event might point to one, many or no messages ready to be
 * received.  It is advisable to use the non-blocking @ref msg_try_receive() in
 * a loop to retrieve the messages.
 * Use e.g., the following pattern when waiting for both thread flags and
 * messages:
 *
 *      while(1) {
 *          thread_flags_t flags = thread_flags_wait_any(0xFFFF);
 *          if (flags & THREAD_FLAG_MSG_WAITING) {
 *              msg_t msg;
 *              while (msg_try_receive(&msg) == 1) {
 *                  [ handle msg ]
 *              }
 *          }
 *          ...
 *      }
 */
#define SASOS_THREAD_FLAG_MSG_WAITING     (1u << 15)
/**
 * @brief Set by @ref xtimer_set_timeout_flag() when the timer expires
 *
 * @see xtimer_set_timeout_flag
 */
#define SASOS_THREAD_FLAG_TIMEOUT         (1u << 14)

/**
 * @brief Comprehensive set of all predefined flags
 *
 * This bit mask is set for all thread flag bits that are predefined in RIOT.
 * Flags within this set may be set on a thread by the operating system without
 * the thread soliciting them (though not all are; for example, @ref
 * THREAD_FLAG_TIMEOUT is not).
 *
 * When using custom flags, asserting that they are not in this set can help
 * avoid conflict with future additions to the predefined flags.
 */
#define SASOS_THREAD_FLAG_PREDEFINED_MASK (SASOS_THREAD_FLAG_MSG_WAITING | \
                                           SASOS_THREAD_FLAG_TIMEOUT)

/**
 * @brief Type definition of thread_flags_t
 */
typedef uint16_t sasos_thread_flags_t;

/**
 * @brief Set thread flags, possibly waking it up
 *
 * @param[in]   thread     thread to work on
 * @param[in]   mask    additional flags to be set for the current thread,
 *                      represented as a bitmask
 */
void sasos_thread_flags_set(sasos_thread_t *thread, sasos_thread_flags_t mask);

/**
 * @brief Clear current thread's flags
 *
 * @param[in]   mask    unset flags for the current thread,
 *                      represented as a bitmask
 *
 * @returns     flags that have actually been cleared (mask & thread->flags before clear)
 */
sasos_thread_flags_t sasos_thread_flags_clear(sasos_thread_flags_t mask);

/**
 * @brief Wait for any flag in mask to become set (blocking)
 *
 * If any of the flags in mask are already set, this function will return
 * immediately, otherwise, it will suspend the thread (as
 * THREAD_STATUS_WAIT_ANY) until any of the flags in mask get set.
 *
 * Both ways, it will clear and return (`thread_get_active()->flags & mask`).
 *
 * @param[in]   mask    mask of flags to wait for
 *
 * @returns     flags that caused return/wakeup (`thread_get_active()->flags & mask`).
 */
sasos_thread_flags_t sasos_thread_flags_wait_any(sasos_thread_flags_t mask);

/**
 * @brief Wait for all flags in mask to become set (blocking)
 *
 * If all the flags in mask are already set, this function will return
 * immediately, otherwise, it will suspend the thread (as
 * THREAD_STATUS_WAIT_ALL) until all of the flags in mask have been set.
 *
 * Both ways, it will clear and return (`thread_get_active()->flags & mask`).
 *
 * @param[in]   mask    mask of flags to wait for
 *
 * @returns     mask
 */
sasos_thread_flags_t sasos_thread_flags_wait_all(sasos_thread_flags_t mask);

/**
 * @brief Wait for any flags in mask to become set (blocking), one at a time
 *
 * This function is like thread_flags_wait_any(), but will only clear and return
 * one flag at a time, least significant set bit first.
 *
 * @param[in]   mask    mask of flags to wait for
 *
 * @returns     flag that triggered the return / wait
 */
sasos_thread_flags_t sasos_thread_flags_wait_one(sasos_thread_flags_t mask);

/**
 * @brief Possibly Wake up thread waiting for flags
 *
 * Wakes up a thread if it is thread flag blocked and its condition is met.
 * Has to be called with interrupts disabled.
 * Does not trigger yield.
 *
 * @internal
 *
 * @param[in]   thread  thread to possibly wake up
 * @return      1       if @p thread has been woken up
 *              0       otherwise
 */
int sasos_thread_flags_wake(sasos_thread_t *thread);

#ifdef __cplusplus
}
#endif

#endif
