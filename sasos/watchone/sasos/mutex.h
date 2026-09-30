#ifndef __SASOS_MUTEX_H__
#define __SASOS_MUTEX_H__

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct sasos_mutex sasos_mutex_t;

/**
 * @brief   Initializes a mutex object.
 * @details For initialization of variables use MUTEX_INIT instead.
 *          Only use the function call for dynamically allocated mutexes.
 *          If USE_MUTEX_TRACE defined, the os trace module will track mutex
 *          usage and allow dumping all mutex status at any time.
 * @param[out]      mutex   pre-allocated mutex structure, must not be NULL.
 * @param[in]       mutex   the name of the mutex.
 */
void sasos_mutex_init(sasos_mutex_t *mutex, const char *name);

/**
 * @brief   Destory the mutex trace record of the mutex object.
 * @details If USE_MUTEX_TRACE defined, the user calls this interface to inform
 *          the os trace module that this mutex no longer needs to be tracked.
 *          If not defined, nothing is done.
 * @param[out]      mutex   pre-allocated mutex structure, must not be NULL.
 */
void sasos_mutex_destory(sasos_mutex_t *mutex);

/**
 * @brief   Tries to get a mutex, non-blocking.
 *
 * @param[in,out]   mutex   Mutex object to lock.
 *
 * @retval  1               if mutex was unlocked, now it is locked.
 * @retval  0               if the mutex was locked.
 *
 * @pre     @p mutex is not `NULL`
 * @pre     Mutex at @p mutex has been initialized
 * @pre     Must be called in thread context
 */
int sasos_mutex_trylock(sasos_mutex_t *mutex);

/**
 * @brief   Locks a mutex, blocking.
 *
 * @param[in,out]   mutex   Mutex object to lock.
 *
 * @pre     @p mutex is not `NULL`
 * @pre     Mutex at @p mutex has been initialized
 * @pre     Must be called in thread context
 *
 * @post    The mutex @p is locked and held by the calling thread.
 */
void sasos_mutex_lock(sasos_mutex_t *mutex);

/**
 * @brief   Unlocks the mutex.
 *
 * @param[in,out]   mutex   Mutex object to unlock.
 *
 * @pre     @p mutex is not `NULL`
 * @note    It is safe to unlock a mutex held by a different thread.
 * @note    It is safe to call this function from IRQ context.
 */
void sasos_mutex_unlock(sasos_mutex_t *mutex);

/**
 * @brief   Unlocks the mutex and sends the current thread to sleep
 *
 * @param[in,out]   mutex   Mutex object to unlock.
 * @pre     @p mutex is not `NULL`
 * @pre     Must be called in thread context.
 */
void sasos_mutex_unlock_and_sleep(sasos_mutex_t *mutex);

/**
 * @brief   check mutex is locked or not
 *
 * @param[in]   mutex   Mutex object
 * @return  mutex locked is true, unlocked is false
 * @pre     @p mutex is not `NULL`
 * @pre     Must be called in thread context.
 */
bool sasos_mutex_is_locked(sasos_mutex_t *mutex);

#ifdef __cplusplus
}
#endif

#endif
