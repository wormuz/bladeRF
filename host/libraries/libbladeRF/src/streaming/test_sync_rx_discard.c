/*
 * sync_rx_discard(): drain the RX ring without copying, with the accounting
 * of sync_rx() unchanged.
 *
 * Drives the real sync_rx()/sync_rx_discard() state machine (sync.c) over a
 * hand-built ring of FULL buffers that carry valid META headers and a counter
 * in the payload (I = counter, Q = ~counter). No device, no worker thread:
 * the ring never runs dry, so the worker is never consulted.
 *
 * Build (from the build directory, after `make libbladerf_shared`):
 *   tools: host/libraries/libbladeRF/src/streaming/test_sync_rx_discard.sh
 * which links this file with the library objects (the shared library hides
 * sync_rx*). Define -DUSE_PARENT_FALLBACK to model a library without
 * sync_rx_discard: "discard" is then sync_rx(NULL), which is BLADERF_ERR_INVAL.
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "host_config.h"
#include "streaming/metadata.h"
#include "streaming/sync.h"

#define NUM_BUFS 8
#define MSGS_PER_BUF 2
#define MSG_SIZE 2048u
#define SPM ((MSG_SIZE - METADATA_HEADER_SIZE) / 4u) /* samples per message */
#define SPB (SPM * MSGS_PER_BUF)                     /* samples per buffer  */
#define T0 UINT64_C(1000000)

static int fail_count;

#define CHECK(c)                                                          \
    do {                                                                  \
        if (!(c)) {                                                       \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);           \
            fail_count++;                                                 \
        }                                                                 \
    } while (0)

static int do_discard(struct bladerf_sync *s, unsigned n,
                      struct bladerf_metadata *m, unsigned timeout_ms)
{
#ifdef USE_PARENT_FALLBACK
    return sync_rx(s, NULL, n, m, timeout_ms);
#else
    return sync_rx_discard(s, n, m, timeout_ms);
#endif
}

/* Fill message `k` (global index) of buffer storage. `epoch_id` < 0: no tag. */
static void fill_msg(uint8_t *msg, uint64_t ts, uint32_t first_counter,
                     int epoch_id)
{
    int16_t *pl = (int16_t *)(msg + METADATA_HEADER_SIZE);
    uint32_t tag = 0;
    unsigned i;

    metadata_set(msg, ts, 0);
    if (epoch_id >= 0) {
        tag = METADATA_RX_EPOCH_TAG_VALID | (uint32_t)epoch_id;
        memcpy(msg, &tag, sizeof(tag));
    }
    for (i = 0; i < SPM; i++) {
        pl[2 * i] = (int16_t)(first_counter + i);
        pl[2 * i + 1] = (int16_t)~(first_counter + i);
    }
}

static void ring_init(struct bladerf_sync *s, struct buffer_mgmt *b)
{
    unsigned i;

    memset(s, 0, sizeof(*s));
    MUTEX_INIT(&s->lock);
    MUTEX_INIT(&s->rx_reader_lock);
    MUTEX_INIT(&s->rx_epoch_generation_lock);
    MUTEX_INIT(&s->buf_mgmt.lock);
    s->rx_reader_lock_initialized = true;
    s->initialized = true;
    s->state = SYNC_STATE_WAIT_FOR_BUFFER;
    s->stream_config.format = BLADERF_FORMAT_SC16_Q11_META;
    s->stream_config.layout = BLADERF_RX_X1;
    s->stream_config.samples_per_buffer = SPB;
    s->stream_config.bytes_per_sample = 4;
    s->meta.msg_size = MSG_SIZE;
    s->meta.msg_per_buf = MSGS_PER_BUF;
    s->meta.samples_per_msg = SPM;
    s->meta.samples_per_ts = 1;
    s->meta.state = SYNC_META_STATE_HEADER;

    b = &s->buf_mgmt;
    b->num_buffers = NUM_BUFS;
    b->status = calloc(NUM_BUFS, sizeof(*b->status));
    b->buffers = calloc(NUM_BUFS, sizeof(void *));
    for (i = 0; i < NUM_BUFS; i++) {
        b->buffers[i] = calloc(1, MSG_SIZE * MSGS_PER_BUF);
        b->status[i] = SYNC_BUFFER_EMPTY;
    }
}

static uint8_t *msg_of(struct bladerf_sync *s, unsigned global_msg)
{
    return (uint8_t *)s->buf_mgmt.buffers[global_msg / MSGS_PER_BUF] +
           MSG_SIZE * (global_msg % MSGS_PER_BUF);
}

static void mark_full(struct bladerf_sync *s, unsigned nbufs)
{
    unsigned i;
    for (i = 0; i < nbufs; i++) {
        s->buf_mgmt.status[i] = SYNC_BUFFER_FULL;
    }
}

static void test_counter_and_timestamp(void)
{
    struct bladerf_sync s;
    struct bladerf_metadata m;
    static int16_t out[5000 * 2];
    unsigned k;
    int status;

    ring_init(&s, NULL);
    for (k = 0; k < NUM_BUFS * MSGS_PER_BUF; k++) {
        fill_msg(msg_of(&s, k), T0 + (uint64_t)k * SPM, k * SPM, -1);
    }
    mark_full(&s, NUM_BUFS);

    /* 1000 is not a multiple of the 508-sample message. */
    memset(&m, 0, sizeof(m));
    m.flags = BLADERF_META_FLAG_RX_NOW;
    status = do_discard(&s, 1000, &m, 200);
    CHECK(status == 0);
    CHECK(m.actual_count == 1000);
    CHECK(m.timestamp == T0);
    CHECK(m.status == 0);

    memset(&m, 0, sizeof(m));
    m.flags = BLADERF_META_FLAG_RX_NOW;
    status = sync_rx(&s, out, 5000, &m, 200);
    CHECK(status == 0);
    CHECK(m.actual_count == 5000);
    CHECK(m.timestamp == T0 + 1000);
    CHECK(m.status == 0);
    CHECK(out[0] == (int16_t)1000);
    CHECK(out[1] == (int16_t)~1000);
    CHECK(out[2 * 4999] == (int16_t)(1000 + 4999));
}

static void test_epoch_transition(void)
{
    struct bladerf_sync s;
    struct bladerf_metadata m;
    static int16_t out[SPM * 2];
    const uint64_t t_new = T0 + 10 * SPM;
    int status;

    ring_init(&s, NULL);
    /* buffer 0: two old-epoch (id 1) messages; buffer 1: two new (id 2). */
    fill_msg(msg_of(&s, 0), T0, 0, 1);
    fill_msg(msg_of(&s, 1), T0 + SPM, SPM, 1);
    fill_msg(msg_of(&s, 2), t_new, 7000, 2);
    fill_msg(msg_of(&s, 3), t_new + SPM, 7000 + SPM, 2);
    mark_full(&s, 2);

    s.meta.rx_epoch_boundary_enabled = true;
    s.meta.rx_epoch_id_filter_enabled = true;
    s.meta.rx_epoch_expected_id = 2;
    s.meta.rx_epoch_min_timestamp = t_new;

    /* One packet: the two old ones are dropped, one new one is drained. */
    memset(&m, 0, sizeof(m));
    m.flags = BLADERF_META_FLAG_RX_NOW;
    status = do_discard(&s, SPM, &m, 200);
    CHECK(status == 0);
    CHECK(m.actual_count == SPM);
    CHECK(m.timestamp == t_new);
    CHECK(m.rx_epoch_id_valid == 1 && m.rx_epoch_id == 2);
    CHECK(!s.meta.rx_epoch_data_invalidated);
    CHECK(s.rx_epoch_generation == 0);
    CHECK(s.buf_mgmt.status[0] == SYNC_BUFFER_EMPTY);

    /* The epoch is still confirmed: the next packet reads normally. */
    memset(&m, 0, sizeof(m));
    m.flags = BLADERF_META_FLAG_RX_NOW;
    status = sync_rx(&s, out, SPM, &m, 200);
    CHECK(status == 0);
    CHECK(m.actual_count == SPM);
    CHECK(m.timestamp == t_new + SPM);
    CHECK(m.rx_epoch_id_valid == 1 && m.rx_epoch_id == 2);
    CHECK(out[0] == (int16_t)(7000 + SPM));
}

int main(void)
{
    test_counter_and_timestamp();
    test_epoch_transition();
    if (fail_count != 0) {
        printf("sync_rx_discard: %d FAILED\n", fail_count);
        return 1;
    }
    printf("sync_rx_discard: ok\n");
    return 0;
}
