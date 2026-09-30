#ifndef __SASOS_EVENT_H__
#define __SASOS_EVENT_H__

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief   event structure forward declaration
 */
typedef struct sasos_event sasos_event_t;

/**
 * @brief   event based Bottom Half Processor structure forward declaration
 */
typedef struct sasos_bhp_event sasos_bhp_event_t;

/**
 * @brief   event queue structure forward declaration
 */
typedef struct sasos_event_queue sasos_event_queue_t;

/**
 * @brief   event callback structure forward declaration
 */
typedef struct sasos_event_callback sasos_event_callback_t;

/**
 * @brief   Pointer to the event queue handling highest priority events
 */
sasos_event_queue_t *sasos_event_queue_highest(void);
#define EVENT_PRIO_HIGHEST  sasos_event_queue_highest()

/**
 * @brief   Pointer to the event queue handling medium priority events
 */
sasos_event_queue_t *sasos_event_queue_medium(void);
#define EVENT_PRIO_MEDIUM   sasos_event_queue_medium()

/**
 * @brief   Pointer to the event queue handling lowest priority events
 */
sasos_event_queue_t *sasos_event_queue_lowest(void);
#define EVENT_PRIO_LOWEST   sasos_event_queue_lowest()

/**
 * @brief A Bottom Half Processor callback
 *
 * @param[in] arg   Context of the callback
 */
typedef void (*sasos_bhp_cb_t)(void *arg);

/**
 * @brief   Queue an event
 *
 * The given event will be posted on the given @p queue. If the event is already
 * queued when calling this function, the event will not be touched and remain
 * in the previous position on the queue. So reposting an event while it is
 * already on the queue will have no effect.
 *
 * @pre     queue should be initialized
 *
 * @param[in]   queue   event queue to queue event in
 * @param[in]   event   event to queue in event queue
 */
void sasos_event_post(sasos_event_queue_t *queue, sasos_event_t *event);

/**
 * @brief   Cancel a queued event
 *
 * This will remove a queued event from an event queue.
 *
 * @note    Due to the underlying list implementation, this will run in O(n).
 *
 * @param[in]   queue   event queue to remove event from
 * @param[in]   event   event to remove from queue
 */
void sasos_event_cancel(sasos_event_queue_t *queue, sasos_event_t *event);

/**
 * @brief   Check if an event is already queued
 *
 * @param[in]   queue   event queue to check
 * @param[in]   event   event to check
 *
 * @returns true if @p event is in @p queue
 * @returns false otherwise
 */
bool sasos_event_is_queued(const sasos_event_queue_t *queue, const sasos_event_t *event);

/**
 * @brief   event callback initialization function
 *
 * @param[out]  event_callback  object to initialize
 * @param[in]   callback        callback to set up
 * @param[in]   arg             callback argument to set up
 */
void sasos_event_callback_init(sasos_event_callback_t *event_callback,
                               void (*callback)(void *), void *arg);

/**
 * @brief   Generate a one-shot callback event on @p queue
 *
 * This will initialize @p event and post it immediately
 *
 * @param[in]   event           event_callback object to initialize
 * @param[in]   queue           queue that the event will be added to
 * @param[in]   callback        callback to set up
 * @param[in]   arg             callback argument to set up
 */
void sasos_event_callback_oneshot(sasos_event_callback_t *event,
                                  sasos_event_queue_t *queue,
                                  void (*callback)(void *), void *arg);

/**
 * @brief Init a Bottom Half Processor to be used with events
 *
 * @param[in] bhp_ev    The Event based Bottom Half Processor descriptor
 * @param[in] evq       The target event queue to process the Bottom Half Processor
 * @param[in] cb        Bottom Half Processor callback
 * @param[in] ctx       Context of @p cb
 */
void sasos_bhp_event_init(sasos_bhp_event_t *bhp_ev,
                          sasos_event_queue_t *evq,
                          sasos_bhp_cb_t cb,
                          void *ctx);

/**
 * @brief Event based Bottom Half Processor ISR callback
 *        To be called from ISR in order to trigger the Bottom Half Processor.
 *
 * @param[in] bhp_event_ctx     Context (@ref bhp_event_t) of the event based
 *                              Bottom Half Processor.
 */
void sasos_bhp_event_isr_cb(void *bhp_event_ctx);

#ifdef __cplusplus
}
#endif

#endif
