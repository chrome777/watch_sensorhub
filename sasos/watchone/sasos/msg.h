#ifndef __SASOS_MSG_H__
#define __SASOS_MSG_H__

#ifdef __cplusplus
extern "C" {
#endif

typedef struct sasos_msg sasos_msg_t;

/**
 * @brief Send a message (blocking).
 *
 * This function sends a message to another thread. The ``msg_t`` structure has
 * to be allocated (e.g. on the stack) before calling the function and can be
 * freed afterwards. If called from an interrupt, this function will never
 * block.
 *
 * @param[in] m             Pointer to preallocated ``msg_t`` structure, must
 *                          not be NULL.
 * @param[in] target_pid    PID of target thread
 *
 * @return 1, if sending was successful (message delivered directly or to a
 *            queue)
 * @return 0, if called from ISR and receiver cannot receive the message now
 *            (it is not waiting or it's message queue is full)
 * @return -1, on error (invalid PID)
 */
int sasos_msg_send(sasos_msg_t *m, kernel_pid_t target_pid);

/**
 * @brief Send a message (non-blocking).
 *
 * This function sends a message to another thread. The ``msg_t`` structure has
 * to be allocated (e.g. on the stack) before calling the function and can be
 * freed afterwards. This function will never block.
 *
 * @param[in] m             Pointer to preallocated ``msg_t`` structure, must
 *                          not be NULL.
 * @param[in] target_pid    PID of target thread
 *
 * @return 1, if sending was successful (message delivered directly or to a
 *         queue)
 * @return 0, if receiver is not waiting or has a full message queue
 * @return -1, on error (invalid PID)
 */
int sasos_msg_try_send(sasos_msg_t *m, kernel_pid_t target_pid);

/**
 * @brief Send a message to the current thread.
 * @details Will work only if the thread has a message queue.
 *
 * Will be automatically chosen instead of @c msg_send
 * if @c target_pid == @c thread_pid.
 * This function never blocks.
 *
 * @param  m pointer to message structure
 *
 * @return 1 if sending was successful
 * @return 0 if the thread's message queue is full (or inexistent)
 */
int sasos_msg_send_to_self(sasos_msg_t *m);

/**
 * @brief Send message from interrupt.
 *
 * Will be automatically chosen instead of msg_send() if called from an
 * interrupt/ISR.
 *
 * The value of ``m->sender_pid`` is set to @ref KERNEL_PID_ISR.
 *
 * @see msg_sent_by_int()
 *
 * @param[in] m             Pointer to preallocated @ref msg_t structure, must
 *                          not be NULL.
 * @param[in] target_pid    PID of target thread.
 *
 * @return 1, if sending was successful
 * @return 0, if receiver is not waiting and ``block == 0``
 * @return -1, on error (invalid PID)
 */
int sasos_msg_send_int(sasos_msg_t *m, kernel_pid_t target_pid);

/**
 * @brief Test if the message was sent inside an ISR.
 * @see msg_send_int()
 * @param[in] m The message in question.
 * @returns `== 0` if *not* sent by an ISR
 * @returns `!= 0` if sent by an ISR
 */
int sasos_msg_sent_by_int(const sasos_msg_t *m);

/**
 * @brief Receive a message.
 *
 * This function blocks until a message was received.
 *
 * @param[out] m    Pointer to preallocated ``msg_t`` structure, must not be
 *                  NULL.
 *
 * @return  1, Function always succeeds or blocks forever.
 */
int sasos_msg_receive(sasos_msg_t *m);

/**
 * @brief Try to receive a message.
 *
 * This function does not block if no message can be received.
 *
 * @param[out] m    Pointer to preallocated ``msg_t`` structure, must not be
 *                  NULL.
 *
 * @return  1, if a message was received
 * @return  -1, otherwise.
 */
int sasos_msg_try_receive(sasos_msg_t *m);

/**
 * @brief Send a message, block until reply received.
 *
 * This function sends a message to *target_pid* and then blocks until target
 * has sent a reply which is then stored in *reply*. The responding thread must
 * use @ref msg_reply().
 *
 * Any incoming messages other than the reply are put into the queue (if one is
 * configured), block the sender (if sent with @ref msg_send from a thread), or
 * rejected (if sent with @ref msg_try_send or from an interrupt) -- just like
 * if the thread were blocked on anything different than message reception.
 *
 * @pre     @p target_pid is not the PID of the current thread.
 *
 * @param[in] m             Pointer to preallocated ``msg_t`` structure with
 *                          the message to send, must not be NULL.
 * @param[out] reply        Pointer to preallocated msg. Reply will be written
 *                          here, must not be NULL. Can be identical to @p m.
 * @param[in] target_pid    The PID of the target process
 *
 * @return  1, if successful.
 */
int sasos_msg_send_receive(sasos_msg_t *m, sasos_msg_t *reply, kernel_pid_t target_pid);

/**
 * @brief Replies to a message.
 *
 * Sender must have sent the message with msg_send_receive().
 *
 * @param[in] m         message to reply to, must not be NULL.
 * @param[out] reply    message that target will get as reply, must not be NULL.
 *
 * @return 1, if successful
 * @return -1, on error
 */
int sasos_msg_reply(sasos_msg_t *m, sasos_msg_t *reply);

/**
 * @brief Replies to a message from interrupt.
 *
 * An ISR can obviously not receive messages, however a thread might delegate
 * replying to a message to an ISR.
 *
 * @param[in] m         message to reply to, must not be NULL.
 * @param[out] reply    message that target will get as reply, must not be NULL.
 *
 * @return 1, if successful
 * @return -1, on error
 */
int sasos_msg_reply_int(sasos_msg_t *m, sasos_msg_t *reply);

/**
 * @brief Check how many messages are available (waiting) in the message queue
 *        of a specific thread
 *
 * @param[in] pid    a PID
 *
 * @return Number of messages available in queue of @p pid on success
 * @return 0, if no caller's message queue is initialized
 */
unsigned sasos_msg_avail_thread(kernel_pid_t pid);

/**
 * @brief Check how many messages are available (waiting) in the message queue
 *
 * @return Number of messages available in our queue on success
 * @return 0, if no caller's message queue is initialized
 */
unsigned sasos_msg_avail(void);

/**
 * @brief Get maximum capacity of a thread's queue length
 *
 * @return Number of total messages that fit in the queue of @p pid on success
 * @return 0, if no caller's message queue is initialized
 */
unsigned sasos_msg_queue_capacity(kernel_pid_t pid);

/**
 * @brief Initialize the current thread's message queue.
 *
 * @pre @p num **MUST BE A POWER OF TWO!**
 *
 * @param[in] array Pointer to preallocated array of ``msg_t`` structures, must
 *                  not be NULL.
 * @param[in] num   Number of ``msg_t`` structures in array.
 *                  **MUST BE POWER OF TWO!**
 *
 * If array resides on the stack, the containing stack frame must never be
 * left, not even if it is the current thread's entry function.
 */
void sasos_msg_init_queue(sasos_msg_t *array, int num);

/**
 * @brief   Prints the message queue of the current thread.
 */
void sasos_msg_queue_print(void);

#ifdef __cplusplus
}
#endif

#endif
