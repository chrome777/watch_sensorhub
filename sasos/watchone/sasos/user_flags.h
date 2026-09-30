#ifndef _SASOS_USER_FLAGS_H
#define _SASOS_USER_FLAGS_H

#include <stdint.h>

/*
 *  The semantic definition refers to the "uos flag" in LVGL and
 *  "osEventFlag" in HarmonyOS
 *
 *  Examples:
 *
 *    #define USER_FLAG0     (1 << 0)
 *    #define USER_FLAG1     (1 << 1)
 *
 *    user_flags_id_t flag_id = user_flags_alloc();
 *
 *    assert(flag_id);
 *    user_flags_t mask = USER_FLAG0 | USER_FLAG1;
 *    user_flags_clear(flag_id, mask);
 *
 *    while (1) {
 *       result = user_flags_wait(flag_id, mask, USER_FLAG_OP_WAIT_ANY,
 *                                USER_FLAG_WAIT_FOREVER);
 *       if (result & USER_FLAG0) {
 *           do_something_for_flag0();
 *       }
 *       if (reslue & USER_FLAG1) {
 *           do_something_for_flag1();
 *       }
 *   }
 */

/*
 * Flag options (user_flags_wait)
 */
/* Wait for any flags */
#define USER_FLAG_OP_WAIT_ANY                (1UL << 0)
/* Wait for all flags */
#define USER_FLAG_OP_WAIT_ALL                (1UL << 1)
/* Do not clear the signaled flags */
#define USER_FLAG_OP_NO_CLEAR                (1UL << 2)
/* Parameter <timeout> in user_flags_wait() */
#define USER_FLAG_WAIT_FOREVER               (0xFFFFFFFFU)

/* Error code returned by user_flags_wait() */
/* The Reserved bit is for error indicator */
#define USER_FLAGS_RESERVED_BIT              0x80000000U
#define USER_FLAGS_ERROR                     USER_FLAGS_RESERVED_BIT
#define USER_FLAGS_ERROR_UNKNOWN             0xFFFFFFFFU /* -1 */
#define USER_FLAGS_ERROR_TIMEOUT             0xFFFFFFFEU /* -2 */

typedef uint32_t user_flags_t;
typedef void *user_flags_id_t;

/*
 * Create and Initialize an User Flags object.
 * Return user flag id for reference by other functions or NULL in case of
 * error.
 */
user_flags_id_t sasos_user_flags_alloc(void);
/*
 * Delete an User Flags object.
 * param[in]    user_flags_id    user flags id obtained by sasos_user_flags_alloc()
 */
void sasos_user_flags_free(user_flags_id_t user_flags_id);
/*
 * Signal the specified User Flags.
 * param[in]    user_flags_id    user flag id obtained by sasos_user_flags_alloc()
 * param[in]    mask    specifies the flags be signaled
 */
void sasos_user_flags_set(user_flags_id_t user_flags_id, user_flags_t mask);
/*
 * Wakes up threads blocked on the user flag and there conditions are met.
 * param[in]    user_flags_id    user flags id obtained by sasos_user_flags_alloc()
 */
int sasos_user_flags_wake(user_flags_id_t user_flags_id);
/*
 * Clear the specified User Flags.
 * param[in]    user_flags_id    user flags id obtained by sasos_user_flags_alloc()
 * param[in]    mask    specifies the flags that shall be cleared
 * return flags that have actually been cleared
 */
user_flags_t sasos_user_flags_clear(user_flags_id_t user_flags_id, user_flags_t mask);
/*
 * Wait for one or more User Flags to become signaled
 * param[in]    user_flags_id    user flags id obtained by sasos_user_flags_alloc()
 * param[in]    mask    specifies the flags to wait for
 * param[in]    options    specifies flags options (USER_FLAG_OP_XXX)
 * param[in]    timout     uint in ms or USER_FLAG_WAIT_FOREVER in case of no
 *                         time-out
 * return flags that caused return/wakeup
 */
user_flags_t sasos_user_flags_wait(user_flags_id_t user_flags_id,
                                   user_flags_t mask, uint32_t options,
                                   uint32_t timeout);

#endif /* _USER_FLAGS_H */
