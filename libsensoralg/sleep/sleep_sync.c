/*
 * 1. 槽下标即帧的 buffer_id；同步表的顺序、链 id 和元素大小须与 MCU 一致。
 * 2. 开机恢复与运行期发送共用同步槽。本层不加锁，活链所有权由 sleep.c 的 sleep_state 管理。
 * 3. 同步失败不回滚已发成功的帧，不立即重试，也不设重试定时器，等下一次同步触发。
 *
 * 关键流程：
 * - 运行期 shub → MCU：按表顺序对每条已注册的链先发 START，再按需发 DELETE 和 UPDATE。
 *   全部成功后发一个 END，MCU 投递异步保存并刷新界面。
 * - 开机恢复 MCU → shub：恢复帧直接改活链；收到 END 后由 sleep.c 校验数据并移交活链所有权。
 */
#include "sensorhub_rpc_client.h"
#include "sleep_sync.h"
#include "sleep_log.h"

static const sync_chain_desc_t sync_chain_table[] = {
    {SYNC_CHAIN_RECORDS,  sizeof(sleep_state_record_t), "records"},
    {SYNC_CHAIN_SEGMENTS, sizeof(sleep_segment_t),      "segments"},
};
#define SYNC_CHAIN_COUNT (sizeof(sync_chain_table) / sizeof(sync_chain_table[0]))

static chained_chunk_buffer_sync_slot_t sleep_sync_slots[SYNC_CHAIN_COUNT];

bool sleep_register_slot(sync_chain_id_t id, chained_chunk_buffer_t *chain)
{
    if (id >= SYNC_CHAIN_COUNT || !chain || chain->single_item_size != sync_chain_table[id].item_size) {
        SLEEP_LOGE("sleep sync register chain %u failed", (unsigned)id);
        return false;
    }
    chained_chunk_buffer_sync_slot_t *slot = &sleep_sync_slots[id];
    *slot = (chained_chunk_buffer_sync_slot_t) {
        .buffer_id = id,
        .chain = chain,
        .name = sync_chain_table[id].name,
        .tx.send = sensorhub_rpc_sync_sleep_frame,
    };
    return true;
}

static bool sleep_sync_records_and_segments(void)
{
    for (size_t i = 0; i < SYNC_CHAIN_COUNT; ++i) {
        chained_chunk_buffer_sync_slot_t *slot = &sleep_sync_slots[i];
        if (!slot->chain) {
            continue;
        }
        if (!chained_chunk_buffer_sync_tx_start(slot) || !chained_chunk_buffer_sync_tx_changes(slot)) {
            SLEEP_LOGE("sleep sync chain %s failed", slot->name);
            return false;
        }
    }
    return true;
}

int sleep_sync_send(void)
{
    if (!sleep_sync_records_and_segments()) {
        return -1;
    }
    int result = sensorhub_rpc_sync_sleep_end();
    if (result == CHAINED_CHUNK_BUFFER_SYNC_OK) {
        return 0;
    }
    SLEEP_LOGE("sleep sync end failed: %d", result);
    return -1;
}

int sleep_receive_frame(const chained_chunk_buffer_sync_frame_t *frame)
{
    if (!frame || frame->buffer_id >= SYNC_CHAIN_COUNT) {
        SLEEP_LOGE("sync invalid frame or chain");
        return -1;
    }
    int ret = chained_chunk_buffer_sync_rx_handle_frame(&sleep_sync_slots[frame->buffer_id], frame);
    if (ret < 0) {
        SLEEP_LOGE("sync reject op=%u chain=%u block=%u rc=%d", (unsigned)frame->op, (unsigned)frame->buffer_id,
                   (unsigned)frame->block_id, ret);
    }
    return ret;
}
