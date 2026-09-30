#ifndef __SASOS_THREAD_PROJECT_CONFIG_H__
#define __SASOS_THREAD_PROJECT_CONFIG_H__

/*
 * This file should be included by sensorhub app.
 * The priority ranges from 0 to 15, where smaller numbers indicate a higher
 * priority. Changing the value defined here changes the priority of the
 * corresponding thread.
 */

/*
 * Therad 1:
 *   Event thread for EVENT_PRIO_HIGHEST.
 *   The stack size if set by sasoscfg.evq_highest_stack_size.
 */
#define EVENT_THREAD_HIGHEST_PRIO                                   0

/*
 * Thread 2:
 *   Event thread for EVENT_PRIO_MEDIUM
 *   The stack size is set by sasoscfg.evq_medium_stack_size.
 */
#define EVENT_THREAD_MEDIUM_PRIO                                    6

/*
 * Thread 3:
 *   Event thread for EVENT_PRIO_LOWEST
 *   This thread is only created when USEMODULE += event_thread_medium is
 *   defined. Otherwise, the lowest event will be handled by the thread of
 *   the medium event.
 *   The stack size if set by sasoscfg.evq_lowest_stack_size.
 */
#define EVENT_THREAD_LOWEST_PRIO                                    14

/*
 * Thread 4:
 *   Idle thread. The priority of it is defined as a fixed value of 15 in
 *   thread_config.h, which is not configurable by the user.
 *   The stack size is set by sasoscfg.idle_stack_size.
 */

/*
 * Thread 5:
 *   After system initialization is completed, the main thread serves as the
 *   service thread for the shell cmd.
 *   The stack size is set by sasoscfg.main_stack_size.
 */
#define THREAD_PRIORITY_MAIN                                        7

/*
 * Thread 6:
 *   The stack size is set by the user within the sensorhub app.
 *   Sensorhub task priority must high sensor_run_loop task priority
 */
#define SENSORHUB_TASK_STACK_SIZE                                   0x4000
#define SENSORHUB_TASK_PRIORITY                                     8

/*
 * Thread 7:
 *   The stack size is set by the user within the sensorhub app.
 */
#define SENSOR_RUN_LOOP_TASK_STACK_SIZE                             0x1400
#define SENSOR_RUN_LOOP_TASK_PRIORITY                               9

/*
 * Thread 8:
 *   The stack size is set by the user within the sensorhub app.
 */
#define RPC_RESPONSE_TASK_STACK_SIZE                                0x1000
#define RPC_RESPONSE_TASK_PRIORITY                                  8

/*
 * Thread 9:
 * hrv thread.
 */
#define HRV_TASK_STACK_SIZE                                         0x1000
#define HRV_TASK_PRIORITY                                           9

/*
 * Thread 10:
 * 24h thread.
 */
#define LASTING_TASK_STACK_SIZE                                     0x1000
#define LASTING_TASK_PRIORITY                                       10

/*
 * Thread 11:
 * hx3918 agc thread.
 */
#define HX3918_AGC_TASK_STACK_SIZE                                  0x1400
#define HX3918_AGC_TASK_PRIORITY                                    9

/* Thread flags definition */
/*
 * Predefined flags in thread_flags.h, can not be override.
 * #define THREAD_FLAG_TIMEOUT                                      (1U << 14)
 * #define THREAD_FLAG_MSG_WAITING                                  (1U << 15)
 */

/* sys/event/event.c */
#define THREAD_FLAG_EVENT                                           (1U << 0)
/* sys/user_flags/user_flags.c */
#define THREAD_FLAG_USER_FLAGS                                      (1U << 1)

#endif /* __SASOS_THREAD_PROJECT_CONFIG_H__ */
