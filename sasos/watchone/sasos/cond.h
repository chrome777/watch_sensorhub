#ifndef __SASOS_COND_H__
#define __SASOS_COND_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "mutex.h"

typedef struct sasos_cond sasos_cond_t;

/**
 * @brief Initializes a condition variable.
 *
 * @details For initialization of variables use COND_INIT instead.
 *          Only use the function call for dynamically allocated condition
 *          variables.
 *
 * @param[in] cond    Pre-allocated condition structure. Must not be NULL.
 */
void sasos_cond_init(sasos_cond_t *cond);

/**
 * @brief Waits on a condition.
 *
 * @param[in] cond          Condition variable to wait on.
 * @param[in] mutex         Mutex object held by the current thread.
 */
void sasos_cond_wait(sasos_cond_t *cond, sasos_mutex_t *mutex);

/**
 * @brief Wakes up one thread waiting on the condition variable.
 *
 * @details The thread is marked as runnable and will only be scheduled later
 * at the scheduler's whim, so the thread should re-check the condition and wait
 * again if it is not fulfilled.
 *
 * @param[in] cond  Condition variable to signal.
 */
void sasos_cond_signal(sasos_cond_t *cond);

/**
 * @brief Wakes up all threads waiting on the condition variable.
 *
 * @details The threads are marked as runnable and will only be scheduled later
 * at the scheduler's whim, so they should re-check the condition and wait again
 * if it is not fulfilled.
 *
 * @param[in] cond  Condition variable to broadcast.
 */
void sasos_cond_broadcast(sasos_cond_t *cond);

#ifdef __cplusplus
}
#endif

#endif
