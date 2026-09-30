#ifndef __SASOS_ZTIMER_H__
#define __SASOS_ZTIMER_H__

#include "msg.h"
#include "mutex.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief sasos_ztimer_base_t forward declaration
 */
typedef struct sasos_ztimer_base sasos_ztimer_base_t;

/**
 * @brief Type of callbacks in @ref ztimer_t "timers"
 */
typedef void (*sasos_ztimer_callback_t)(void *arg);

typedef enum {
    SASOS_ZTIMER_USEC = 0,
    SASOS_ZTIMER_MSEC,
    SASOS_ZTIMER_SEC,
} sasos_ztimer_clock_t;

typedef struct {
    sasos_ztimer_base_t base;           /**< clock list entry */
    sasos_ztimer_callback_t callback;   /**< timer callback function pointer */
    void *arg;                          /**< timer callback argument */
} sasos_ztimer_t;

/**
 * @typedef sasos_ztimer_now_t
 * @brief type for sasos_ztimer_now() result
 *
 * @deprecated use @ref sasos_ztimer_now() returning uint32_t or alternatively use
 *             module `ztimer64` with @ref ztimer64_now() returning uint64_t.
 *             Will be removed after 2022.10 release.
 */
typedef uint32_t sasos_ztimer_now_t;

/**
 * @brief   Set a timer on a clock
 *
 * This will place @p timer in the timer targets queue of @p clock.
 *
 * @note The memory pointed to by @p timer is not copied and must
 *       remain in scope until the callback is fired or the timer
 *       is removed via @ref ztimer_remove
 *
 * @param[in]   clock       ztimer clock to operate on
 * @param[in]   timer       timer entry to set
 * @param[in]   val         timer target (relative ticks from now)
 *
 * @return The value of @ref ztimer_now() that @p timer was set against
 *         (`now() + @p val = absolute trigger time`).
 */
uint32_t sasos_ztimer_set(sasos_ztimer_clock_t clock,
                          sasos_ztimer_t *timer, uint32_t val);

/**
 * @brief   Put the calling thread to sleep for the specified number of ticks
 *
 * @param[in]   clock           ztimer clock to use
 * @param[in]   duration        duration of sleep, in @p ztimer time units
 */
void sasos_ztimer_sleep(sasos_ztimer_clock_t clock,
                        uint32_t duration);

/**
 * @brief   Check if a timer is currently active
 *
 * @param[in]   clock       ztimer clock to operate on
 * @param[in]   timer       timer to check
 *
 * @return  > 0 if timer is active
 * @return 0 if timer is not active
 */
unsigned sasos_ztimer_is_set(const sasos_ztimer_clock_t clock,
                             const sasos_ztimer_t *timer);

/**
 * @brief   Get the current time from a clock
 *
 * There are several caveats to consider when using values returned by
 * `ztimer_now()` (or comparing those values to results of @ref ztimer_set,
 * which are compatible unless MODULE_ZTMIER_NOW64 is in use):
 *
 * * A single value has no meaning of its own. Meaningful results are only ever
 *   produced when subtracting values from each other (in the wrapping fashion
 *   implied by the use of unsigned integers in C).
 *
 *   For example, even though it may be the case in some scenarios, the value
 *   does **not** indicate time since system startup.
 *
 * * Only values obtained from the same clock can be compared.
 *
 * * Two values can only be compared when the clock has been continuously
 *   active between the first and the second reading.
 *
 *   Calling @ref ztimer_acquire before using `ztimer_now()` is the preferred
 *   way to guarantee that a clock is continuously active. Make sure to call
 *   the corresponding @ref ztimer_release after the last `ztimer_now()` call.
 *
 *   A clock is also guaranteed to be active from the time any timer is set
 *   (the first opportunity to get a "now" value from it is the return value of
 *   @ref ztimer_set) until the time the timer's callback returns. The clock
 *   also stays active when timers are set back-to-back (which is the case when
 *   the first timer's callback sets the second timer), or when they overlap
 *   (which can be known by starting the second timer and afterwards observing
 *   that @ref ztimer_is_set or @ref ztimer_remove returns true in a
 *   low-priority context).
 *
 *   In contrast, the clock is not guaranteed to be active if a timer is
 *   removed and then a second one is started (even if the thread does not
 *   block between these events), or when an expiring timer wakes up a thread
 *   that then sets the second timer.
 *
 *   If the clock was active, then the difference between the second value and
 *   the first is then the elapsed time in the clock's unit, **modulo 2³²
 *   ticks** (or 2⁶⁴ when using the ZTIMER_NOW64 module).
 *
 * * A difference between two values (calculated in the usual wrapping way) is
 *   guaranteed to be exactly the elapsed time (not just modulo 2³²) if there
 *   exists a single timer that is continuously set while both
 *   readings are taken (which in particular means that the clock was
 *   continuously active), **and** the timer is observed to be still set when
 *   after the second reading an execution context with lower priority than the
 *   ZTimer interrupt has run. (In particular, this is the case in a thread
 *   context when interrupts are enabled).
 *
 *   For example, this sequence of events will return usable values:
 *
 *   * In a thread, a timer is set.
 *   * Some interrupt fires, and `start = ztimer_now(ZTIMER_MSEC)` is set in
 *     the handler.
 *   * The interrupt fires again, and `duration = start -
 *     ztimer_now(ZTIMER_MSEC)` is stored.
 *   * Back in the thread context, @ref ztimer_remove on the timer returns
 *     true.
 *
 *     Only now, `duration` can be known to be a duration in milliseconds.
 *
 *   (By comparison, if the timer were removed right inside the second
 *   interrupt, then duration might either be correct, or it might be 5
 *   milliseconds when really 2³² + 5 milliseconds have elapsed)
 *
 *   The requirement of the execution contexts can be **dispensed with, if**
 *   the set timer is shorter than the wrap-around time of the clock by at
 *   least the maximum duration the full system is allowed to spend between
 *   interrupt servicing opportunities. That time varies by setup, but an
 *   upper bound of 1 minute is conservative enough for system modules to use.
 *
 *   For example, this sequence of events will also return usable values:
 *
 *   * A mutex is locked, and a timer is set to unlock it on the millisecond
 *     timer after 1 hour. (This is way less than the wrap-around time of
 *     around 50 days).
 *   * The return value of setting the timer is noted as start time.
 *   * Some interrupt fires, and `ztimer_now()` is taken. Then (still inside
 *     the ISR), @ref mutex_trylock is used to test for whether the interrupt
 *     is still locked (indicating that the timer has not been processed). If
 *     locking failed, the difference is valid and can be used immediately.
 *     Otherwise, the mutex needs to be freed again, and the difference is
 *     discarded (it can be stored as "longer than 1 hour").
 *
 * * To compare two values T1 and T2 without additional knowledge (eg. of a
 *   maximum time difference between them), it has to be known which value was
 *   read earlier, so that the earlier can be subtracted from the later.
 *
 *   If that is not known, an easy solution is to store a base value T0 inside
 *   the same single-timer window as T1 and T2, and then compare (T2 - T0) and
 *   (T1 - T0) to see which of the events occurred earlier.
 *
 * The above criteria are conservative API guarantees of `ztimer_now`. There
 * can be additional properties of a system that allow additional usage
 * patterns; these need to be evaluated case-by-case. (For example, a ZTimer
 * backed by a timer that never stops might be comparable even without a
 * running timer.)
 *
 * @warning All the above need to be considered before using the results of
 *          this function. Not considering them may give results that appear to
 *          be valid, but that can change without prior warning, e.g. when
 *          unrelated components are altered that change the systems's power
 *          management behavior.
 *
 * @warning Make sure to call @ref ztimer_acquire(@p clock) before fetching
 *          the clock's current time.
 *
 * @param[in]   clock          ztimer clock to operate on
 *
 * @return  Current count on @p clock
 */
sasos_ztimer_now_t sasos_ztimer_now(sasos_ztimer_clock_t clock);

/**
 * @brief   Busy-wait specified duration
 *
 * @note: This blocks lower priority threads. Use only for *very* short delays.
 *
 * @param[in]   clock           ztimer clock to use
 * @param[in]   duration        duration to spin, in @p clock time units
 */
static inline void sasos_ztimer_spin(sasos_ztimer_clock_t clock, uint32_t duration)
{
    uint32_t end = sasos_ztimer_now(clock) + duration;

    /* Rely on integer overflow. `end - now` will be smaller than `duration`,
     * counting down, until it underflows to UINT32_MAX. Loop ends then. */
    while ((end - sasos_ztimer_now(clock)) <= duration) {}
}

/**
 * @brief   Post a message after a delay
 *
 * This function sets a timer that will send a message @p offset ticks
 * from now.
 *
 * @note The memory pointed to by @p timer and @p msg will not be copied, i.e.
 *       `*timer` and `*msg` needs to remain valid until the timer has triggered.
 *
 * @param[in]   clock           ztimer clock to operate on
 * @param[in]   timer           ztimer timer struct to use
 * @param[in]   offset          ticks from now
 * @param[in]   msg             pointer to msg that will be sent
 * @param[in]   target_pid      pid the message will be sent to
 */
void sasos_ztimer_set_msg(sasos_ztimer_clock_t clock, sasos_ztimer_t *timer, uint32_t offset,
                          sasos_msg_t *msg, kernel_pid_t target_pid);

/**
 * @brief receive a message (blocking, with timeout)
 *
 * Similar to msg_receive(), but with a timeout parameter.
 * The function will return after waiting at most @p timeout ticks.
 *
 * @note: This might function might leave a message with type MSG_ZTIMER in the
 *        thread's message queue, which must be handled (ignored).
 *
 * @param[in]   clock           ztimer clock to operate on
 * @param[out]  msg             pointer to buffer which will be filled if a
 *                              message is received
 * @param[in]   timeout         relative timeout, in @p clock time units
 *
 * @return  >=0 if a message was received
 * @return  -ETIME on timeout
 */
int sasos_ztimer_msg_receive_timeout(sasos_ztimer_clock_t clock, sasos_msg_t *msg,
                                     uint32_t timeout);

/**
 * @brief   Remove a timer from a clock
 *
 * This will remove @p timer from the timer targets queue for @p clock.
 *
 * This function does nothing if @p timer is not found in the timer queue of
 * @p clock.
 *
 * @param[in]   clock       ztimer clock to operate on
 * @param[in]   timer       timer entry to remove
 *
 * @retval  true    The timer was removed (and thus its callback neither was nor
 *                  will be called by ztimer).
 * @retval  false   The timer fired previously or is not set on the @p clock
 *                  at all.
 *
 */
bool sasos_ztimer_remove(sasos_ztimer_clock_t clock, sasos_ztimer_t *timer);

/**
 * @brief ztimer_now() for extending timers
 *
 * @internal
 *
 * @param[in]   clock          ztimer clock to operate on
 * @return  Current count on the clock @p clock
 */
sasos_ztimer_now_t sasos_ztimer_now_extend(sasos_ztimer_clock_t clock);

/**
 * @brief Suspend the calling thread until the time (@p last_wakeup + @p period)
 *
 * This function can be used to create periodic wakeups.
 *
 * When the function returns, @p last_wakeup is set to
 * (@p last_wakeup + @p period).
 *
 * @c last_wakeup should be set to ztimer_now(@p clock) before first call of the
 * function.
 *
 * If the time (@p last_wakeup + @p period) has already passed, the function
 * sets @p last_wakeup to @p last_wakeup + @p period and returns immediately.
 *
 * @warning Make sure to call @ref ztimer_acquire(@p clock) before making use
 *          of @ref ztimer_periodic_wakeup. After usage
 *          @ref ztimer_release(@p clock) should be called.
 *
 * @param[in]   clock           ztimer clock to operate on
 * @param[in]   last_wakeup     base time stamp for the wakeup
 * @param[in]   period          time in ticks that will be added to @p last_wakeup
 */
void sasos_ztimer_periodic_wakeup(sasos_ztimer_clock_t clock, uint32_t *last_wakeup,
                                  uint32_t period);

/**
 * @brief Set a timer that wakes up a thread
 *
 * This function sets a timer that will wake up a thread when the timer has
 * expired.
 *
 * @param[in] clock         ztimer clock to operate on
 * @param[in] timer         timer struct to work with.
 * @param[in] offset        clock ticks from now
 * @param[in] pid           pid of the thread that will be woken up
 */
void sasos_ztimer_set_wakeup(sasos_ztimer_clock_t clock, sasos_ztimer_t *timer, uint32_t offset,
                             kernel_pid_t pid);

/**
 * @brief    Set timeout thread flag after @p timeout
 *
 * This function will set THREAD_FLAG_TIMEOUT on the current thread after @p
 * timeout usec have passed.
 *
 * @param[in]   clock           ztimer clock to operate on
 * @param[in]   timer           timer struct to use
 * @param[in]   timeout         timeout in ztimer_clock's ticks
 */
void sasos_ztimer_set_timeout_flag(sasos_ztimer_clock_t clock, sasos_ztimer_t *timer,
                                   uint32_t timeout);

/**
 * @brief    Unlock mutex after @p timeout
 *
 * This function will unlock the given mutex after the timeout has passed.
 *
 * @param[in]   clock           ztimer clock to operate on
 * @param[in]   timer           timer struct to use
 * @param[in]   timeout         timeout in ztimer_clock's ticks
 * @param[in]   mutex           mutex to unlock after timeout
 */
void sasos_ztimer_mutex_unlock(sasos_ztimer_clock_t clock, sasos_ztimer_t *timer,
                               uint32_t timeout, sasos_mutex_t *mutex);

/**
 * @brief   Try to lock the given mutex, but give up after @p timeout
 *
 * @param[in]       clock       ztimer clock to operate on
 * @param[in,out]   mutex       Mutex object to lock
 * @param[in]       timeout     timeout after which to give up
 *
 * @retval  0               Success, caller has the mutex
 * @retval  -ECANCELED      Failed to obtain mutex within @p timeout
 */
int sasos_ztimer_mutex_lock_timeout(sasos_ztimer_clock_t clock, sasos_mutex_t *mutex,
                                    uint32_t timeout);

/**
 * @brief    Create a oneshot and/or a periodic timer
 *
 * @param[in]  clock            ztimer clock to operate on
 *
 * @retval  The handler pointer to the timer
 * @retval  NULL                Failed to create the timer
 */
void *sasos_ztimer_create(sasos_ztimer_clock_t clock);

/**
 * @brief    Start a oneshot and/or a periodic timer
 *
 * @param[in]  sasos_ztimer_handler    handler returned by sasos_ztimer_create()
 * @param[in]  callback                function to call on each trigger. It is invoked in
 *                                     interrupt context.
 * @param[in]  callback_arg            argument to pass to callback function
 * @param[in]  first_timeout           the timeout for the oneshot timer. If this parameter
 *                                     is not 0, start a oneshort timer.
 * @param[in]  periodic_timeout        the timeout for the period timer. If this parameter
 *                                     is not 0, start a periodic timer after the oneshot
 *                                     timer is fired.
 *
 * @retval  The handler pointer to the timer
 * @retval  NULL                       Failed to start the timer
 */
void sasos_ztimer_start_timer(void *sasos_ztimer_handler,
                              sasos_ztimer_callback_t callback, void *callback_arg,
                              uint32_t first_timeout, uint32_t periodic_timeout);

/**
 * @brief   Stop but not delete the timer started by sasos_ztimer_start_timer(),
 *          user can use sasos_ztimer_start_timer() to start the timer again.
 *
 * @param[in] sasos_ztimer_handler  the return value from sasos_ztimer_start_timer()
 */
void sasos_ztimer_stop_timer(void *sasos_ztimer_handler);

/**
 * @brief   Stop and delete the timer started by sasos_ztimer_start_timer(),
 *          need to use sasos_ztimer_create() before start the next timer.
 *
 * @param[in] sasos_ztimer_handler  the return value from sasos_ztimer_start_timer()
 *                                  After the function returns, the resource pointed
 *                                  by sasos_ztimer_handler is released.
 */
void sasos_ztimer_delete_timer(void *sasos_ztimer_handler);

#endif
