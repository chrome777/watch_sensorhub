/*
 * 1. 本 .c/.h 以 sensorhub/libsensoralg/sleep/ 为主，修改后分别复制到 libwatch/watchhal/src/ 和 include/，保持逐字节相同。
 * 2. 帧和操作码只在 chained_chunk_buffer_sync.h 定义。传输层在拷贝前核对帧长；改变布局时两端同时更新并核对偏移断言。
 * 3. 同步是单向的，只用 START、DELETE、UPDATE。接收端直接更新本地链，不使用 slot->tx，不走整链替换。
 *    START 用 int 回复尾块 id，因此块 id 不超过 INT32_MAX，负数表示失败。
 * 4. 每帧本轮只发一次，失败即停止；未同步块和待删块留到上层触发下一轮时再处理。
 * 5. 非头块须通过 tx_delete 摘入待删链：若尾部随后追加了新块，被删块 id 仍可能落在 START 的头尾区间内。
 *    块须通过 chained_chunk_buffer_free_block / free_list 释放，以匹配两端各自的分配方式。
 * 6. UPDATE 只传 payload 地址。发送前写回缓存，接收端读取前使缓存失效；收到回复前发送端不得修改或释放该块。
 *    CRC 只覆盖 data[offset, offset + used)，接收端先校验区间、元素对齐和数量，再计算 CRC。
 *
 * shortcut: 帧不带版本号，同长度的语义变更无法检测；需要独立升级时再加版本字段。
 * shortcut: START 只对齐头尾，发现不了链中间缺块；若允许接收端独立修改链，再增加完整性检查。
 *
 * 关键流程：本地改链 → 逐条链同步 → 整轮结束。
 *
 *   本地改链（不发帧）
 *     append 追加元素，将所在块标为未同步。
 *     tx_delete 只在本地删块。睡眠前缀由 pop 删除：删空的头块靠 START 丢弃，
 *     部分删除的头块靠 UPDATE 覆盖，不产生 DELETE。
 *
 *   发送端                                    接收端
 *
 *   每条链先执行 tx_start
 *     START(头块 id, 尾块 id)   ────────────>  丢弃区间外的块；没有发送端的头块则整条清空
 *                               <────────────  回复对齐后的尾块 id（空链为 0）
 *     将 id 大于回复值的块标为未同步，其余块保留原标记。
 *
 *   tx_changes（START 成功后）
 *     有待删块才逐块发 DELETE    ────────────>  按 id 摘除并释放，没有这块也回 OK
 *       成功一块释放一块
 *     按链顺序为未同步块发 UPDATE ──────────>  校验 payload；已有块就覆盖，缺块则用 append_block 挂到尾部
 *       成功：synced = true
 *       覆盖和追加都走 UPDATE，没有独立的 APPEND 帧。
 *
 *   所有链成功后，由上层 sleep_sync 发送
 *     END（整轮只发一次）       ────────────>  交给上层处理整轮结束，不由本层处理
 */
#include "chained_chunk_buffer_sync.h"

#include <string.h>

/* ==================== 公共：两端共用 ==================== */

/* 对任意数据计算标准 CRC32（反射多项式 0xEDB88320，初值 UINT32_MAX，结果取反）。 */
uint32_t chained_chunk_buffer_block_crc32(const void *data, size_t size)
{
    const uint8_t *bytes = data;
    uint32_t crc = UINT32_MAX;
    /* 逐字节处理：先与当前字节异或，再逐位右移，最低位为 1 时异或多项式。 */
    for (size_t i = 0; i < size; ++i) {
        crc ^= bytes[i];
        /* 每字节 8 位，依次处理。 */
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ (0xedb88320u & (uint32_t)-(int32_t)(crc & 1u));
        }
    }
    return ~crc;
}

/* ==================== 发送端：使用 slot->tx ==================== */

/*
 * 核间 RPC 可靠（收不到回复会直接断言），失败都是接收端拒收，立即重发结果不变，所以每帧只发一次，失败由上层下一轮再发。
 * 两核的 sleep_register_slot 各自绑定本核的帧发送回调，本层不区分发送方向。
 */

bool chained_chunk_buffer_sync_tx_start(chained_chunk_buffer_sync_slot_t *slot)
{
    if (!slot || !slot->chain || !slot->tx.send) {
        return false;
    }
    chained_chunk_buffer_t *chain = slot->chain;
    chained_chunk_buffer_sync_frame_t frame = {
        .op = CHAINED_CHUNK_BUFFER_SYNC_START,
        .buffer_id = slot->buffer_id,
    };
    /* 空链头尾都是 0，接收端整条丢弃。 */
    if (chain->head) {
        frame.block_id = chain->head->payload.id;
        frame.last_block_id = chain->tail->payload.id;
    }
    int rx_tail_id = slot->tx.send(&frame);
    if (rx_tail_id < 0) {
        return false;
    }
    for (chained_chunk_buffer_block_t *block = chain->head; block; block = block->next) {
        if (block->payload.id > (uint32_t)rx_tail_id) {
            block->synced = false;
        }
    }
    return true;
}

bool chained_chunk_buffer_sync_tx_changes(chained_chunk_buffer_sync_slot_t *slot)
{
    if (!slot || !slot->chain || !slot->tx.send) {
        return false;
    }
    chained_chunk_buffer_sync_tx_t *tx = &slot->tx;
    chained_chunk_buffer_sync_frame_t frame = {
        .op = CHAINED_CHUNK_BUFFER_SYNC_DELETE,
        .buffer_id = slot->buffer_id,
    };

    /* 第 1 步：先为待删链逐个发 DELETE（只带 block_id），成功一块释放一块；失败立即返回，主链本轮不发。 */
    while (tx->deleted) {
        chained_chunk_buffer_block_t *block = tx->deleted;
        frame.block_id = block->payload.id;
        if (tx->send(&frame) != CHAINED_CHUNK_BUFFER_SYNC_OK) {
            return false;
        }
        tx->deleted = block->next;
        chained_chunk_buffer_free_block(block);
    }

    /* 第 2 步：按链顺序为每个未同步块发 UPDATE，接收端有这块就覆盖、没有就挂到尾部。 */
    frame.op = CHAINED_CHUNK_BUFFER_SYNC_UPDATE;
    for (chained_chunk_buffer_block_t *block = slot->chain->head; block; block = block->next) {
        if (block->synced) {
            continue;
        }
        /* 帧只带 payload 地址：先原地刷新 payload 的数据 CRC，接收端按地址读取并校验。 */
        block->payload.crc32 = chained_chunk_buffer_block_crc32(block->payload.data + block->payload.offset,
                                                               block->payload.used);
        frame.block_id = block->payload.id;
        frame.payload_ptr = (uintptr_t)&block->payload;
        if (tx->send(&frame) != CHAINED_CHUNK_BUFFER_SYNC_OK) {
            return false;
        }
        block->synced = true;
    }
    return true;
}

/* 从写核链摘除一个块，不发帧；找不到该块返回 false。 */
bool chained_chunk_buffer_sync_tx_delete(chained_chunk_buffer_sync_slot_t *slot, uint32_t block_id)
{
    if (!slot || !slot->chain) {
        return false;
    }
    chained_chunk_buffer_t *chain = slot->chain;
    bool is_head = chain->head && chain->head->payload.id == block_id;
    chained_chunk_buffer_block_t *block = chained_chunk_buffer_detach_block(chain, block_id);
    if (!block) {
        return false;
    }
    /* 头块不用发 DELETE：下一轮 START 带新的头块 id，接收端自己丢弃更旧的块。 */
    if (is_head) {
        chained_chunk_buffer_free_block(block);
        return true;
    }
    block->next = slot->tx.deleted;
    slot->tx.deleted = block;
    return true;
}

/* ==================== 接收端：不使用 slot->tx ==================== */

/*
 * 每个操作码一个方法，由 rx_handle_frame 的 switch 分发，直接改本地链。
 * 只检查帧本身，帧损坏回复 -1；设计保证两端一致，不检查状态冲突；都按幂等处理重发。
 */

/*
 * START：帧里是发送端链的头尾块 id。只留区间内的块；本地没有发送端的头块时一块都不留。
 * 回复对齐后的尾块 id（空链为 0），发送端从它之后接着发。
 */
static int chained_chunk_buffer_sync_rx_start(chained_chunk_buffer_sync_slot_t *slot,
                                              const chained_chunk_buffer_sync_frame_t *frame)
{
    chained_chunk_buffer_t *chain = slot->chain;
    /* 发送端是空链时头块 id 为 0，本地找不到，同样一块都不留。 */
    bool has_head = chained_chunk_buffer_find_block(chain, frame->block_id, NULL) != NULL;
    chained_chunk_buffer_block_t *block = chain->head;
    while (block) {
        chained_chunk_buffer_block_t *next = block->next;
        uint32_t id = block->payload.id;
        if (!has_head || id < frame->block_id || id > frame->last_block_id) {
            (void)chained_chunk_buffer_remove_block(chain, id);
        }
        block = next;
    }
    if (!chain->tail) {
        return 0;
    }
    return (int)chain->tail->payload.id;
}

/* UPDATE：data 是帧所指对端的 payload。本地有这个 id 的块就覆盖内容，没有就整块挂到尾部。 */
static int chained_chunk_buffer_sync_rx_update(chained_chunk_buffer_sync_slot_t *slot,
                                               const chained_chunk_buffer_sync_frame_t *frame,
                                               const chained_chunk_buffer_payload_t *data)
{
    chained_chunk_buffer_t *chain = slot->chain;
    const uint32_t item_size = chain->single_item_size;
    /* 必须带 payload，非空、按本地链 item 大小对齐、条目数一致且 CRC 正确。 */
    if (!frame->block_id || !item_size || !data || !data->used ||
        data->offset % item_size || data->used % item_size ||
        data->item_count != data->used / item_size ||
        chained_chunk_buffer_block_crc32(data->data + data->offset, data->used) != data->crc32) {
        return -1;
    }
    chained_chunk_buffer_block_t *block = chained_chunk_buffer_find_block(chain, frame->block_id, NULL);
    if (!block) {
        if (!chained_chunk_buffer_append_block(chain, data)) {
            return -1;
        }
        return CHAINED_CHUNK_BUFFER_SYNC_OK;
    }
    size_t new_size = chain->total_size - block->payload.used + data->used;
    memcpy(&block->payload, data, sizeof(chained_chunk_buffer_payload_t));
    chain->total_size = new_size;
    chain->total_item_count = new_size / item_size;
    return CHAINED_CHUNK_BUFFER_SYNC_OK;
}

/* DELETE：按 id 摘除并释放块，不带 payload；块不存在时 remove_block 返回 false，幂等返回成功。 */
static int chained_chunk_buffer_sync_rx_delete(chained_chunk_buffer_sync_slot_t *slot,
                                               const chained_chunk_buffer_sync_frame_t *frame)
{
    if (!frame->block_id) {
        return -1;
    }
    (void)chained_chunk_buffer_remove_block(slot->chain, frame->block_id);
    return CHAINED_CHUNK_BUFFER_SYNC_OK;
}

int chained_chunk_buffer_sync_rx_handle_frame(chained_chunk_buffer_sync_slot_t *slot,
                                              const chained_chunk_buffer_sync_frame_t *frame)
{
    if (!slot || !slot->chain || !frame ||
        slot->buffer_id != frame->buffer_id) {
        return -1;
    }
    const chained_chunk_buffer_payload_t *data = NULL;
    if (frame->payload_ptr) {
        const chained_chunk_buffer_payload_t *payload = (const chained_chunk_buffer_payload_t *)frame->payload_ptr;
        if (payload->id != frame->block_id ||
            payload->offset > CHAINED_CHUNK_BUFFER_DATA_SIZE ||
            payload->used > CHAINED_CHUNK_BUFFER_DATA_SIZE - payload->offset) {
            return -1;
        }
        data = payload;
    }
    switch (frame->op) {
        case CHAINED_CHUNK_BUFFER_SYNC_START:
            return chained_chunk_buffer_sync_rx_start(slot, frame);
        case CHAINED_CHUNK_BUFFER_SYNC_UPDATE:
            return chained_chunk_buffer_sync_rx_update(slot, frame, data);
        case CHAINED_CHUNK_BUFFER_SYNC_DELETE:
            return chained_chunk_buffer_sync_rx_delete(slot, frame);
        default:
            return -1;
    }
}
