#ifndef __SASOS_THREAD_H__
#define __SASOS_THREAD_H__

#ifdef __cplusplus
extern "C" {
#endif

typedef struct sasos_thread sasos_thread_t;

/**
 * @name Optional flags for controlling a threads initial state
 * @{
 */
/**
 * @brief Set the new thread to sleeping. It must be woken up manually.
 **/
#define THREAD_CREATE_SLEEPING          (1)

/**
 * @brief Currently not implemented
 */
#define THREAD_AUTO_FREE                (2)

/**
 * @brief Do not automatically call thread_yield() after creation: the newly
 *        created thread might not run immediately. Purely for optimization.
 *        Any other context switch (i.e. an interrupt) can still start the
 *        thread at any time!
 */
#define THREAD_CREATE_WOUT_YIELD        (4)

/**
 * @brief Never write markers into the thread's stack to measure stack usage
 *
 * This flag is ignored when DEVELHELP or SCHED_TEST_STACK is not enabled
 */
#define THREAD_CREATE_NO_STACKTEST      (8)

/**
 * @brief Legacy flag kept for compatibility.
 *
 * @deprecated will be removed after 2025.07 release
 *
 * This is always enabled with `DEVELHELP=1` or `SCHED_TEST_STACK`.
 */
#define THREAD_CREATE_STACKTEST         (0)
/** @} */
/**
 * @brief Prototype for a thread entry function
 */
typedef void *(*thread_task_func_t)(void *arg);

/**
 * @brief Creates a new thread.
 *
 * For an in-depth discussion of thread priorities, behavior and and flags,
 * see @ref core_thread.
 *
 * @note Avoid assigning the same priority to two or more threads.
 * @note Creating threads from within an ISR is currently supported, however it
 *       is considered to be a bad programming practice and we strongly
 *       discourage you from doing so.
 *
 * @param[out] stack    start address of the preallocated stack memory
 * @param[in] stacksize the size of the thread's stack in bytes
 * @param[in] priority  priority of the new thread, lower mean higher priority
 * @param[in] flags     optional flags for the creation of the new thread
 * @param[in] task_func pointer to the code that is executed in the new thread
 * @param[in] arg       the argument to the function
 * @param[in] name      a human readable descriptor for the thread
 *
 * @return              PID of newly created task on success
 * @return              -EINVAL, if @p priority is greater than or equal to
 *                      @ref SCHED_PRIO_LEVELS
 * @return              -EOVERFLOW, if there are too many threads running already
 */
kernel_pid_t sasos_thread_create(char *stack,
                                 int stacksize,
                                 uint8_t priority,
                                 int flags,
                                 thread_task_func_t task_func,
                                 void *arg,
                                 const char *name);

/**
 * @brief       Retrieve a thread control block by PID.
 * @details     This is a bound-checked variant of accessing `sched_threads[pid]` directly.
 *              If you know that the PID is valid, then don't use this function.
 * @param[in]   pid   Thread to retrieve.
 * @return      `NULL` if the PID is invalid or there is no such thread.
 */
sasos_thread_t *sasos_thread_get(kernel_pid_t pid);

/**
 * @brief Puts the current thread into sleep mode. Has to be woken up externally.
 */
void sasos_thread_sleep(void);

/**
 * @brief   Lets current thread yield.
 *
 * @details The current thread will resume operation immediately,
 *          if there is no other ready thread with the same or a higher priority.
 *
 *          Differently from thread_yield_higher() the current thread will be put to the
 *          end of the thread's in its priority class.
 *
 * @see     thread_yield_higher()
 */
void sasos_thread_yield(void);

/**
 * @brief   Lets current thread yield in favor of a higher prioritized thread.
 *
 * @details The current thread will resume operation immediately,
 *          if there is no other ready thread with a higher priority.
 *
 *          Differently from thread_yield() the current thread will be scheduled next
 *          in its own priority class, i.e. it stays the first thread in its
 *          priority class.
 *
 * @see     thread_yield()
 */
void sasos_thread_yield_higher(void);

/**
 * @brief   Puts the current thread into zombie state.
 *
 * @details Does nothing when in ISR.
 *          A thread in zombie state will never be scheduled again,
 *          but its scheduler entry and stack will be kept.
 *          A zombie state thread is supposed to be cleaned up
 *          by @ref thread_kill_zombie().
 */
void sasos_thread_zombify(void);

/**
 * @brief Terminates zombie thread.
 *
 * @param[in] pid   the PID of the thread to terminate
 *
 * @return          `1` on success
 * @return          `STATUS_NOT_FOUND` if pid is unknown or not a zombie
 */
int sasos_thread_kill_zombie(kernel_pid_t pid);

/**
 * @brief Wakes up a sleeping thread.
 *
 * @param[in] pid   the PID of the thread to be woken up
 *
 * @return          `1` on success
 * @return          `STATUS_NOT_FOUND` if pid is unknown or not sleeping
 */
int sasos_thread_wakeup(kernel_pid_t pid);

/**
 * @brief Returns the process ID of the currently running thread
 *
 * @return          obviously you are not a golfer.
 */
kernel_pid_t sasos_thread_getpid(void);

/**
 * @brief   Returns a pointer to the Thread Control Block of the currently
 *          running thread
 *
 * @return  Pointer to the TCB of the currently running thread, or `NULL` if
 *          no thread is running
 */
sasos_thread_t *sasos_thread_get_active(void);

#ifdef __cplusplus
}
#endif

#endif
