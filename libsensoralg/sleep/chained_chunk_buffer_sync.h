#ifndef CHAINED_CHUNK_BUFFER_SYNC_H
#define CHAINED_CHUNK_BUFFER_SYNC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "chained_chunk_buffer.h"

/* ==================== 公共：两端共用 ==================== */

/*
 * 接收端回复：负数为拒收（帧损坏、链没注册或接收端未就绪），本层不重发，由上层下一轮再发。
 * UPDATE / DELETE 成功回 OK；START 成功回接收端对齐后的尾块 id（非负，空链为 0）。
 */
#define CHAINED_CHUNK_BUFFER_SYNC_OK 0

typedef enum {
    CHAINED_CHUNK_BUFFER_SYNC_START = 1,
    CHAINED_CHUNK_BUFFER_SYNC_UPDATE,
    CHAINED_CHUNK_BUFFER_SYNC_DELETE,
} chained_chunk_buffer_sync_op_t;

typedef struct chained_chunk_buffer_sync_frame {
    uint32_t op;
    uint32_t buffer_id;
    uint32_t block_id;
    uint32_t last_block_id;
    uintptr_t payload_ptr;
} chained_chunk_buffer_sync_frame_t;

uint32_t chained_chunk_buffer_block_crc32(const void *data, size_t size);

/* ==================== 发送端：使用 slot->tx ==================== */

typedef int (*chained_chunk_buffer_sync_tx_send_fn)(const void *frame);

typedef struct {
    chained_chunk_buffer_block_t *deleted;
    chained_chunk_buffer_sync_tx_send_fn send;
} chained_chunk_buffer_sync_tx_t;

typedef struct {
    uint32_t buffer_id;
    chained_chunk_buffer_t *chain;
    const char *name;
    chained_chunk_buffer_sync_tx_t tx;
} chained_chunk_buffer_sync_slot_t;

bool chained_chunk_buffer_sync_tx_start(chained_chunk_buffer_sync_slot_t *slot);
bool chained_chunk_buffer_sync_tx_changes(chained_chunk_buffer_sync_slot_t *slot);
bool chained_chunk_buffer_sync_tx_delete(chained_chunk_buffer_sync_slot_t *slot, uint32_t block_id);

/* ==================== 接收端：不使用 slot->tx ==================== */

int chained_chunk_buffer_sync_rx_handle_frame(chained_chunk_buffer_sync_slot_t *slot,
                                              const chained_chunk_buffer_sync_frame_t *frame);

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(offsetof(chained_chunk_buffer_sync_frame_t, payload_ptr) == 16,
               "chained chunk buffer sync frame ABI");
#endif

#endif
