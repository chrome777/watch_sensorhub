#ifndef __SASOS_ENTITY_H__
#define __SASOS_ENTITY_H__

#include <stddef.h>
#include <inttypes.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef DOXYGEN

#define SASOS_COND_ENTITY_SIZE              0x00000004
#define SASOS_EVENT_ENTITY_SIZE             0x00000008
#define SASOS_BHP_EVENT_ENTITY_SIZE         0x00000014
#define SASOS_EVENT_CALLBACK_ENTITY_SIZE    0x00000010
#define SASOS_MSG_ENTITY_SIZE               0x00000008
#define SASOS_MUTEX_ENTITY_SIZE             0x0000000c
#define SASOS_ZTIMER_BASE_ENTITY_SIZE       0x00000008

/* Consistent with the size of the cond_t */
struct sasos_cond {
    char private_data[SASOS_COND_ENTITY_SIZE];
};

/* Consistent with the size of the event_t */
struct sasos_event {
    char private_data[SASOS_EVENT_ENTITY_SIZE];
};

/* Consistent with the size of the bfp_event_t */
struct sasos_bhp_event {
    char private_data[SASOS_BHP_EVENT_ENTITY_SIZE];
};

/* Consistent with the size of the event_callback_t */
struct sasos_event_callback {
    char private_data[SASOS_EVENT_CALLBACK_ENTITY_SIZE];
};

/* Consistent with the size of the msg_t */
struct sasos_msg {
    char private_data[SASOS_MSG_ENTITY_SIZE];
};

/* Consistent with the size of the mutex_t */
struct sasos_mutex {
    char private_data[SASOS_MUTEX_ENTITY_SIZE];
};

/* Consistent with the size of the mutex_t */
struct sasos_ztimer_base {
    char private_data[SASOS_ZTIMER_BASE_ENTITY_SIZE];
};

/**
 * Unique process identifier
 */
typedef int16_t kernel_pid_t;

#endif /* DOXYGEN */

#ifdef __cplusplus
}
#endif

#endif /* __SASOS_ENTITY_H__ */
