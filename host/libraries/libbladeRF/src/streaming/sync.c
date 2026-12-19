/*
 * Copyright (C) 2014-2015 Nuand LLC
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301 USA
 */

#include <string.h>
#include <errno.h>
#include <inttypes.h>

/* Only switch on the verbose debug prints in this file when we *really* want
 * them. Otherwise, compile them out to avoid excessive log level checks
 * in our data path */
#include "log.h"
#ifndef ENABLE_LIBBLADERF_SYNC_LOG_VERBOSE
#undef log_verbose
#define log_verbose(...)
#endif
#include "minmax.h"
#include "rel_assert.h"

#include "async.h"
#include "sync.h"

static bool size_multiplication_overflows(size_t count, size_t element_size)
{
    return count != 0 && element_size > SIZE_MAX / count;
}
#include "sync_worker.h"
#include "metadata.h"

#include "board/board.h"
#include "helpers/timeout.h"
#include "helpers/wallclock.h"
#include "helpers/have_cap.h"
#include "helpers/version.h"
#include "backend/usb/usb.h"

#ifdef ENABLE_LIBBLADERF_SYNC_LOG_VERBOSE
static inline void dump_buf_states(struct bladerf_sync *s)
{
    struct buffer_mgmt *b = &s->buf_mgmt;
    char *statestr        = "UNKNOWN";
    char *out;

    /* The string is only ever consumed by log_verbose(); do not build it
     * on every sync_rx() iteration at the default log level. */
    if (log_get_verbosity() > BLADERF_LOG_LEVEL_VERBOSE) {
        return;
    }

    /* Size per call. A process-wide buffer sized for the first ring was
     * overrun by every later, larger ring (512 then 2048 buffers in one
     * process: "malloc(): corrupted top size"), and it was shared by
     * concurrent sync handles without a lock. */
    out = malloc((b->num_buffers + 1) * sizeof(char));
    if (out == NULL) {
        log_verbose("%s: malloc failed\n", __FUNCTION__);
        return;
    }

    out[b->num_buffers] = '\0';

    for (size_t i = 0; i < b->num_buffers; ++i) {
        switch (b->status[i]) {
            case SYNC_BUFFER_EMPTY:
                out[i] = '_';
                break;
            case SYNC_BUFFER_IN_FLIGHT:
                out[i] = '-';
                break;
            case SYNC_BUFFER_FULL:
                out[i] = '*';
                break;
            case SYNC_BUFFER_PARTIAL:
                out[i] = 'o';
                break;
        }
    }

    switch (s->state) {
        case SYNC_STATE_BUFFER_READY:
            statestr = "BUFFER_READY";
            break;
        case SYNC_STATE_CHECK_WORKER:
            statestr = "CHECK_WORKER";
            break;
        case SYNC_STATE_RESET_BUF_MGMT:
            statestr = "RESET_BUF_MGMT";
            break;
        case SYNC_STATE_START_WORKER:
            statestr = "START_WORKER";
            break;
        case SYNC_STATE_USING_BUFFER:
            statestr = "USING_BUFFER";
            break;
        case SYNC_STATE_USING_BUFFER_META:
            statestr = "USING_BUFFER_META";
            break;
        case SYNC_STATE_USING_PACKET_META:
            statestr = "USING_PACKET_META";
            break;
        case SYNC_STATE_WAIT_FOR_BUFFER:
            statestr = "WAIT_FOR_BUFFER";
            break;
    }

    log_verbose("%s: %s (%s)\n", __FUNCTION__, out, statestr);
    free(out);
}
#else
#define dump_buf_states(...)
#endif  // ENABLE_LIBBLADERF_SYNC_LOG_VERBOSE

static inline size_t samples2bytes(struct bladerf_sync *s, size_t n) {
    return s->stream_config.bytes_per_sample * n;
}

static inline bool sample_count_fits_host_buffer(size_t num_samples)
{
    return num_samples <= SIZE_MAX / (2 * sizeof(int16_t));
}

static inline unsigned int msg_per_buf(size_t msg_size, size_t buf_size,
                                       size_t bytes_per_sample)
{
    size_t n = buf_size / (msg_size / bytes_per_sample);
    assert(n <= UINT_MAX);
    return (unsigned int) n;
}

static inline unsigned int samples_per_msg(size_t msg_size,
                                           size_t bytes_per_sample)
{
    size_t n = (msg_size - METADATA_HEADER_SIZE) / bytes_per_sample;
    assert(n <= UINT_MAX);
    return (unsigned int) n;
}

static uint64_t rx_epoch_generation_snapshot(struct bladerf_sync *sync)
{
    uint64_t generation;
    MUTEX_LOCK(&sync->rx_epoch_generation_lock);
    generation = sync->rx_epoch_generation;
    MUTEX_UNLOCK(&sync->rx_epoch_generation_lock);
    return generation;
}

static uint64_t rx_epoch_generation_advance_with_callback(
    struct bladerf_sync *sync, sync_rx_epoch_revoke_callback revoke,
    void *context)
{
    uint64_t generation;
    MUTEX_LOCK(&sync->rx_epoch_generation_lock);
    generation = ++sync->rx_epoch_generation;
    /* Sync readers publish first-host-data while holding this same lock.
     * Revoke the device certificate in the same lock order (generation,
     * then board async-epoch lock) so either the IQ event commits first or
     * the read observes the new generation and withholds its output. */
    if (revoke != NULL) {
        revoke(context);
    }
    MUTEX_UNLOCK(&sync->rx_epoch_generation_lock);

    /* sync_rx may be waiting while holding sync->lock. Wake it without
     * acquiring that lock so it can observe cancellation and release it. */
    MUTEX_LOCK(&sync->buf_mgmt.lock);
    COND_SIGNAL(&sync->buf_mgmt.buf_ready);
    MUTEX_UNLOCK(&sync->buf_mgmt.lock);
    return generation;
}

static bool rx_epoch_generation_changed(struct bladerf_sync *sync,
                                        uint64_t generation)
{
    return rx_epoch_generation_snapshot(sync) != generation;
}

static bool rx_epoch_delivery_revoked(struct bladerf_sync *sync)
{
    bool revoked;
    MUTEX_LOCK(&sync->rx_epoch_generation_lock);
    revoked = sync->rx_epoch_generation !=
              sync->rx_epoch_certified_generation;
    MUTEX_UNLOCK(&sync->rx_epoch_generation_lock);
    return revoked;
}

int sync_init(struct bladerf_sync *sync,
              struct bladerf *dev,
              bladerf_channel_layout layout,
              bladerf_format format,
              unsigned int num_buffers,
              size_t buffer_size,
              size_t msg_size,
              unsigned int num_transfers,
              unsigned int stream_timeout)

{
    int status = 0;
    size_t i, bytes_per_sample;
    size_t bytes_per_buffer;
    size_t gpif_buffer_size = USB_MSG_SIZE_SS;
    size_t valid_buffer_size = gpif_buffer_size;
    struct bladerf_version fx3_version = FW_LARGER_BUFFER_VERSION;

    if (dev == NULL || num_buffers == 0 || num_transfers == 0 ||
        num_transfers >= num_buffers || buffer_size == 0 ||
        buffer_size > UINT_MAX || buffer_size > SIZE_MAX / 4 ||
        size_multiplication_overflows(num_buffers, sizeof(size_t))) {
        return BLADERF_ERR_INVAL;
    }

    switch (format) {
        case BLADERF_FORMAT_SC8_Q7:
        case BLADERF_FORMAT_SC8_Q7_META:
        case BLADERF_FORMAT_SC16_Q11:
        case BLADERF_FORMAT_SC16_Q11_META:
        case BLADERF_FORMAT_SC16_Q11_PACKED:
        case BLADERF_FORMAT_PACKET_META:
            break;
        default:
            return BLADERF_ERR_INVAL;
    }

    if (format == BLADERF_FORMAT_PACKET_META) {
        if (!have_cap_dev(dev, BLADERF_CAP_FW_SHORT_PACKET)) {
            log_error("Firmware does not support short packets. "
                    "Upgrade to at least firmware version 2.4.0.\n");
            return BLADERF_ERR_UNSUPPORTED;
        }

        if (!have_cap_dev(dev, BLADERF_CAP_FPGA_PACKET_META)) {
            log_error("FPGA does not support packet meta format. "
                    "Upgrade to at least FPGA version 0.12.0.\n");
            return BLADERF_ERR_UNSUPPORTED;
        }
    }

    if (format == BLADERF_FORMAT_SC8_Q7 || format == BLADERF_FORMAT_SC8_Q7_META) {
        if (!have_cap_dev(dev, BLADERF_CAP_FPGA_8BIT_SAMPLES)) {
            log_error("FPGA does not support 8bit mode. "
                      "Upgrade to at least FPGA version 0.15.0.\n");
            return BLADERF_ERR_UNSUPPORTED;
        }
    }

    status = dev->board->get_fw_version(dev, &fx3_version);
    if (status != 0) {
        log_error("Failed to get FX3 firmware version: %s\n",
                  bladerf_strerror(status));
        return status;
    }

    if (version_less_than(&fx3_version, &FW_LARGER_BUFFER_VERSION)) {
        gpif_buffer_size = USB_MSG_SIZE_SS_LEGACY;
    }

    log_debug("FX3 firmware %u.%u.%u GPIF buffer size: %zu%s\n",
        fx3_version.major, fx3_version.minor, fx3_version.patch,
        gpif_buffer_size, gpif_buffer_size == USB_MSG_SIZE_SS_LEGACY ? " (legacy)" : "");

    if (format == BLADERF_FORMAT_SC16_Q11_PACKED) {
        valid_buffer_size = 3*gpif_buffer_size;
    }

    bytes_per_sample = samples_to_bytes(format, 1);
    bytes_per_buffer = samples_to_bytes(format, buffer_size);
    if (bytes_per_buffer < valid_buffer_size || bytes_per_buffer % valid_buffer_size != 0) {
        size_t original_size = buffer_size;

        /* Round up to the next multiple of valid_buffer_size, ensuring at least one GPIF buffer */
        const size_t samples_per_valid_buffer =
            valid_buffer_size / bytes_per_sample;
        size_t valid_buffer_count = bytes_per_buffer / valid_buffer_size;
        if (bytes_per_buffer % valid_buffer_size != 0) {
            ++valid_buffer_count;
        }
        if (valid_buffer_count > SIZE_MAX / samples_per_valid_buffer) {
            return BLADERF_ERR_INVAL;
        }
        buffer_size = valid_buffer_count * samples_per_valid_buffer;
        if (buffer_size > UINT_MAX || buffer_size > SIZE_MAX / 4) {
            return BLADERF_ERR_INVAL;
        }

        log_warning("Requested buffer size %zu samples (%zu bytes) is invalid. "
                    "Adjusting to %zu samples (%zu bytes).\n",
                    original_size, samples_to_bytes(format, original_size),
                    buffer_size, samples_to_bytes(format, buffer_size));

        bytes_per_buffer = samples_to_bytes(format, buffer_size);
    }

    if (bytes_per_buffer > INT_MAX) {
        return BLADERF_ERR_INVAL;
    }

    /* Deinitialize sync handle if it's initialized */
    sync_deinit(sync);

    status = MUTEX_INIT(&sync->lock);
    if (status != THREAD_SUCCESS) {
        status = BLADERF_ERR_UNEXPECTED;
        return status;
    }
    sync->lock_initialized = true;

    status = MUTEX_INIT(&sync->rx_reader_lock);
    if (status != THREAD_SUCCESS) {
        status = BLADERF_ERR_UNEXPECTED;
        goto error;
    }
    sync->rx_reader_lock_initialized = true;

    switch (layout & BLADERF_DIRECTION_MASK) {
        case BLADERF_TX:
            sync->buf_mgmt.submitter = SYNC_TX_SUBMITTER_FN;
            break;
        case BLADERF_RX:
            sync->buf_mgmt.submitter = SYNC_TX_SUBMITTER_INVALID;
            break;
    }

    sync->dev = dev;
    sync->state = SYNC_STATE_CHECK_WORKER;

    sync->buf_mgmt.num_buffers = num_buffers;
    sync->stream_config.layout = layout;
    sync->stream_config.format = format;
    sync->stream_config.samples_per_buffer = (unsigned int)buffer_size;
    sync->stream_config.num_xfers = num_transfers;
    sync->stream_config.timeout_ms = stream_timeout;
    sync->stream_config.bytes_per_sample = bytes_per_sample;

    sync->meta.state = SYNC_META_STATE_HEADER;
    sync->meta.rx_epoch_boundary_enabled = false;
    sync->meta.rx_epoch_min_timestamp = 0;
    sync->meta.rx_epoch_id_filter_enabled = false;
    sync->meta.rx_epoch_transition_pending = false;
    sync->meta.rx_epoch_expected_id = 0;
    sync->meta.msg_size = msg_size;
    sync->meta.msg_per_buf = msg_per_buf(msg_size, buffer_size, bytes_per_sample);
    sync->meta.samples_per_msg = samples_per_msg(msg_size, bytes_per_sample);
    sync->meta.samples_per_ts = (layout == BLADERF_RX_X2 || layout == BLADERF_TX_X2) ? 2:1;

    log_verbose("%s: Buffer size (in bytes): %u\n",
                __FUNCTION__, buffer_size * bytes_per_sample);

    log_verbose("%s: Buffer size (in samples): %u\n",
                __FUNCTION__, buffer_size);

    log_verbose("%s: Msg per buffer: %u\n",
                __FUNCTION__, sync->meta.msg_per_buf);

    log_verbose("%s: Samples per msg: %u\n",
                __FUNCTION__, sync->meta.samples_per_msg);

    status = MUTEX_INIT(&sync->buf_mgmt.lock);
    if (status != THREAD_SUCCESS) {
        status = BLADERF_ERR_UNEXPECTED;
        goto error;
    }
    sync->buf_lock_initialized = true;
    status = COND_INIT(&sync->buf_mgmt.buf_ready);
    if (status != THREAD_SUCCESS) {
        status = BLADERF_ERR_UNEXPECTED;
        goto error;
    }
    sync->buf_cond_initialized = true;

    sync->buf_mgmt.status = (sync_buffer_status*) malloc(num_buffers * sizeof(sync_buffer_status));
    if (sync->buf_mgmt.status == NULL) {
        status = BLADERF_ERR_MEM;
        goto error;
    }

    sync->buf_mgmt.actual_lengths = (size_t *) malloc(num_buffers * sizeof(size_t));
    if (sync->buf_mgmt.actual_lengths == NULL) {
        status = BLADERF_ERR_MEM;
        goto error;
    }

    if ((layout & BLADERF_DIRECTION_MASK) == BLADERF_RX) {
        sync->buf_mgmt.buffer_seq =
            (uint32_t *)malloc(num_buffers * sizeof(uint32_t));
        if (sync->buf_mgmt.buffer_seq == NULL) {
            status = BLADERF_ERR_MEM;
            goto error;
        }
        sync->buf_mgmt.buffer_dropped =
            (bool *)calloc(num_buffers, sizeof(bool));
        if (sync->buf_mgmt.buffer_dropped == NULL) {
            status = BLADERF_ERR_MEM;
            goto error;
        }
    } else {
        sync->buf_mgmt.buffer_seq = NULL;
        sync->buf_mgmt.buffer_dropped = NULL;
    }

    sync->buf_mgmt.expected_seq = 0;
    sync->buf_mgmt.next_seq     = 0;
    sync->buf_mgmt.reorder_len  = 0;
    sync->buf_mgmt.reorder_limit = 0;

    switch (layout & BLADERF_DIRECTION_MASK) {
        case BLADERF_RX:
            /* When starting up an RX stream, the first 'num_transfers'
             * transfers will be submitted to the USB layer to grab data */
            sync->buf_mgmt.prod_i = num_transfers;
            sync->buf_mgmt.cons_i = 0;
            sync->buf_mgmt.partial_off = 0;

            for (i = 0; i < num_buffers; i++) {
                if (sync->buf_mgmt.buffer_dropped != NULL) {
                    sync->buf_mgmt.buffer_dropped[i] = false;
                }
                if (i < num_transfers) {
                    sync->buf_mgmt.status[i] = SYNC_BUFFER_IN_FLIGHT;
                } else {
                    sync->buf_mgmt.status[i] = SYNC_BUFFER_EMPTY;
                }
            }

            sync->meta.msg_timestamp = 0;
            sync->meta.msg_flags = 0;
            sync->meta.have_timestamp = false;
            sync->buf_mgmt.overrun_pending = false;
            sync->buf_mgmt.overrun_source_flags = 0;
            sync->buf_mgmt.overrun_event_published = false;
            sync->buf_mgmt.rx_data_withheld_pending = false;
            sync->buf_mgmt.stale_pending = false;
            sync->buf_mgmt.rx_ring_full_warning_published = false;

            sync_reset_sequence_tracking(&sync->buf_mgmt, num_transfers);

            break;

        case BLADERF_TX:
            sync->buf_mgmt.prod_i = 0;
            sync->buf_mgmt.cons_i = BUFFER_MGMT_INVALID_INDEX;
            sync->buf_mgmt.partial_off = 0;

            for (i = 0; i < num_buffers; i++) {
                sync->buf_mgmt.status[i] = SYNC_BUFFER_EMPTY;
            }

            sync->meta.msg_timestamp = 0;
            sync->meta.in_burst = false;
            sync->meta.now = false;
            /* The sync handle is reused across bladerf_sync_config() calls and
             * the device timestamp counter restarts with the stream. A burst
             * position left over from the previous session made every later
             * BURST_START below it fail with BLADERF_ERR_TIME_PAST (measured
             * 2026-12-19: counter 1052973 after reconfiguration, previous
             * burst at 10210547). */
            sync->meta.curr_timestamp = 0;
            sync->meta.burst_start = 0;
            break;
    }

    status = sync_worker_init(sync);
    if (status < 0) {
        goto error;
    }

    status = MUTEX_INIT(&sync->rx_epoch_generation_lock);
    if (status != THREAD_SUCCESS) {
        status = BLADERF_ERR_UNEXPECTED;
        goto error;
    }
    sync->rx_epoch_lock_initialized = true;
    sync->rx_epoch_generation = 0;
    sync->rx_epoch_certified_generation = 0;
    sync->initialized = true;

    return 0;

error:
    sync_deinit(sync);
    return status;
}

void sync_deinit(struct bladerf_sync *sync)
{
    if (sync->initialized || sync->lock_initialized ||
        sync->rx_reader_lock_initialized ||
        sync->buf_lock_initialized || sync->buf_cond_initialized ||
        sync->rx_epoch_lock_initialized || sync->worker != NULL ||
        sync->buf_mgmt.status != NULL ||
        sync->buf_mgmt.actual_lengths != NULL ||
        sync->buf_mgmt.buffer_seq != NULL ||
        sync->buf_mgmt.buffer_dropped != NULL) {
        /* Retire the handle before tearing anything down.
         *
         * sync_rx() and sync_tx() test sync->initialized without holding any
         * lock - they cannot, since the lock they would take is the one being
         * destroyed here - and then go on to take buf_mgmt.lock. Clearing the
         * flag last leaves a window where a concurrent reader passes the test
         * and then locks a mutex that MUTEX_DESTROY has already reclaimed.
         * Clearing it first closes that window: a reader either sees the
         * handle as live and finishes with the still-valid mutex, or sees it
         * retired and returns without touching it.
         */
        sync->initialized = false;

        if (sync->worker != NULL &&
            (sync->stream_config.layout & BLADERF_DIRECTION_MASK) == BLADERF_TX) {
            async_submit_stream_buffer(sync->worker->stream,
                                       BLADERF_STREAM_SHUTDOWN, NULL, 0, false);
        }

        if (sync->worker != NULL) {
            sync_worker_deinit(sync->worker, &sync->buf_mgmt.lock,
                               &sync->buf_mgmt.buf_ready);
            sync->worker = NULL;
        }

        if (sync->rx_epoch_lock_initialized) {
            MUTEX_DESTROY(&sync->rx_epoch_generation_lock);
            sync->rx_epoch_lock_initialized = false;
        }

        /* De-allocate our buffer management resources */
        if (sync->buf_lock_initialized) {
            MUTEX_DESTROY(&sync->buf_mgmt.lock);
            sync->buf_lock_initialized = false;
        }

        if (sync->buf_cond_initialized) {
            COND_DESTROY(&sync->buf_mgmt.buf_ready);
            sync->buf_cond_initialized = false;
        }

        free(sync->buf_mgmt.status);
        sync->buf_mgmt.status = NULL;
        free(sync->buf_mgmt.actual_lengths);
        sync->buf_mgmt.actual_lengths = NULL;
        free(sync->buf_mgmt.buffer_seq);
        sync->buf_mgmt.buffer_seq = NULL;
        free(sync->buf_mgmt.buffer_dropped);
        sync->buf_mgmt.buffer_dropped = NULL;

        if (sync->lock_initialized) {
            MUTEX_DESTROY(&sync->lock);
            sync->lock_initialized = false;
        }
        if (sync->rx_reader_lock_initialized) {
            MUTEX_DESTROY(&sync->rx_reader_lock);
            sync->rx_reader_lock_initialized = false;
        }
    }
}

static int wait_for_buffer(struct buffer_mgmt *b,
                           unsigned int timeout_ms,
                           const char *dbg_name,
                           unsigned int dbg_idx)
{
    int status;

    if (timeout_ms == 0) {
        log_verbose("%s: Infinite wait for buffer[%d] (status: %d).\n",
                    dbg_name, dbg_idx, b->status[dbg_idx]);
        status = COND_WAIT(&b->buf_ready, &b->lock);
    } else {
        log_verbose("%s: Timed wait for buffer[%d] (status: %d).\n", dbg_name,
                    dbg_idx, b->status[dbg_idx]);
        status = COND_TIMED_WAIT(&b->buf_ready, &b->lock, timeout_ms);
    }

    if (status == THREAD_TIMEOUT) {
        /* Who owns submission matters more than the timeout itself. Once
         * submitter is CALLBACK, only a completing transfer can hand it back,
         * so a timeout with CALLBACK set and nothing in flight is a deadlock
         * on this side rather than a device that went quiet. */
        unsigned int in_flight = 0, full = 0, empty = 0, i;
        for (i = 0; i < b->num_buffers; i++) {
            switch (b->status[i]) {
                case SYNC_BUFFER_IN_FLIGHT: in_flight++; break;
                case SYNC_BUFFER_FULL:      full++;      break;
                case SYNC_BUFFER_EMPTY:     empty++;     break;
                default: break;
            }
        }
#define WAIT_TIMEOUT_LOG(log_fn)                                              \
        log_fn("%s: Timed out waiting for buf_ready after %d ms "             \
               "(submitter=%s, in_flight=%u full=%u empty=%u of %u, "        \
               "prod_i=%u cons_i=%u stale_pending=%u overrun_pending=%u "    \
               "cons_state=%u cons_dropped=%u)\n",                           \
               __FUNCTION__, timeout_ms,                                     \
               b->submitter == SYNC_TX_SUBMITTER_CALLBACK ? "CALLBACK"       \
                   : (b->submitter == SYNC_TX_SUBMITTER_FN ? "FN" : "-"),    \
               in_flight, full, empty, (unsigned)b->num_buffers,             \
               b->prod_i, b->cons_i, b->stale_pending,                       \
               b->overrun_pending,                                           \
               (unsigned)b->status[b->cons_i],                               \
               b->buffer_dropped != NULL ? b->buffer_dropped[b->cons_i] : 0)
        /* With transfers in flight a timeout only says no data arrived within
         * the caller's own deadline - routine for a short poll, at a low
         * sample rate (one 512 KB transfer outlasts the poll) or before the
         * first valid epoch. The caller gets BLADERF_ERR_TIMEOUT and decides.
         * Logged as an error, a draining reader produced ~2000 lines an hour
         * that buried real faults. Nothing in flight cannot recover by
         * itself: that stays an error. */
        if (in_flight == 0) {
            WAIT_TIMEOUT_LOG(log_error);
        } else {
            WAIT_TIMEOUT_LOG(log_debug);
        }
#undef WAIT_TIMEOUT_LOG
        status = BLADERF_ERR_TIMEOUT;
    } else if (status != 0) {
        status = BLADERF_ERR_UNEXPECTED;
    }

    return status;
}

int sync_tx_handle_worker_error(struct bladerf_sync *s)
{
    const int stream_error = sync_worker_peek_error(s->worker);

    if (stream_error != 0) {
        /* Keep the error for CHECK_WORKER. The worker may still be
         * transitioning RUNNING -> IDLE after waking this waiter; consuming
         * it here could make an immediate retry mistake that worker for a
         * healthy running stream and sleep without another buffer signal. */
        s->state = SYNC_STATE_CHECK_WORKER;
    }

    return stream_error;
}

#ifndef SYNC_WORKER_START_TIMEOUT_MS
#   define SYNC_WORKER_START_TIMEOUT_MS 250
#endif

/* Bound synchronous worker startup and buffer waits by the caller's remaining
 * timeout budget. Use CLOCK_MONOTONIC so wall-clock adjustments cannot extend
 * or prematurely expire those waits. */
static int sync_timeout_remaining_ms(uint64_t call_start_ns,
                                     unsigned int timeout_ms,
                                     unsigned int *remaining_ms)
{
    return bladerf_timeout_remaining_ms(call_start_ns, timeout_ms,
                                        remaining_ms);
}

/* TX submission is nonblocking once the stream is running, but
 * async_submit_stream_buffer() can wait for the worker's start condition.
 * Give that wait the caller's remaining budget. If the deadline has just
 * expired, retain a 1 ms handoff window so advance_tx_buffer() can either
 * transfer ownership or run its normal rollback path instead of stranding a
 * full buffer in PARTIAL state. */
static unsigned int sync_tx_submit_timeout_ms(struct bladerf_sync *sync,
                                              uint64_t call_start_ns,
                                              unsigned int timeout_ms)
{
    unsigned int remaining_ms;

    if (timeout_ms == 0) {
        return 0;
    }

    if (sync_timeout_remaining_ms(call_start_ns, timeout_ms,
                                  &remaining_ms) != 0) {
        return 1;
    }
    return remaining_ms;
}

int sync_prime_stream(struct bladerf_sync *sync, unsigned int timeout_ms)
{
    int status;
    unsigned int wait_ms = timeout_ms ? timeout_ms : SYNC_WORKER_START_TIMEOUT_MS;

    if (sync == NULL || !sync->initialized) {
        return 0;
    }

    if ((sync->stream_config.layout & BLADERF_DIRECTION_MASK) != BLADERF_RX) {
        return 0;
    }

    if (sync->worker == NULL) {
        return BLADERF_ERR_INVAL;
    }

    switch (sync_worker_get_state(sync->worker, NULL)) {
        case SYNC_WORKER_STATE_RUNNING:
            return 0;

        case SYNC_WORKER_STATE_IDLE:
            break;

        default:
            return BLADERF_ERR_UNEXPECTED;
    }

    sync_worker_submit_request(sync->worker, SYNC_WORKER_START);

    status = sync_worker_wait_for_state(sync->worker,
                                        SYNC_WORKER_STATE_RUNNING,
                                        wait_ms);

    if (status == 0) {
        /* RUNNING is published before the backend allocates and submits its
         * initial transfers. The caller is about to start the device: with
         * no transfer queued the FX3 cannot drain the FPGA RX FIFO, and the
         * first samples after the epoch fence are counted as lost
         * (sdr-scanner live418 usbmon: 7 of 10 lossy sessions had their
         * first bulk-IN submit 8-17 ms after the RX enable). */
        status = async_wait_initial_submission(sync->worker->stream, wait_ms);
    }

    return status;
}

int sync_rx_epoch_require_metadata(struct bladerf_sync *sync)
{
    int status = 0;

    if (sync == NULL) {
        return BLADERF_ERR_INVAL;
    }

    if (!sync->initialized) {
        return 0;
    }

    MUTEX_LOCK(&sync->lock);
    if (sync->initialized &&
        (sync->stream_config.layout & BLADERF_DIRECTION_MASK) == BLADERF_RX &&
        sync->stream_config.format != BLADERF_FORMAT_SC16_Q11_META &&
        sync->stream_config.format != BLADERF_FORMAT_SC8_Q7_META) {
        status = BLADERF_ERR_UNSUPPORTED;
    }
    MUTEX_UNLOCK(&sync->lock);

    return status;
}

/* Revoke admission of previously certified IQ when a new RF transition
 * starts. A control-only transition has no later FPGA boundary to restore
 * admission, so only a subsequent successful epoch may clear this latch. */
int sync_rx_epoch_invalidate(struct bladerf_sync *sync)
{
    return sync_rx_epoch_invalidate_with_revoke(sync, NULL, NULL);
}

int sync_rx_epoch_invalidate_with_revoke(
    struct bladerf_sync *sync, sync_rx_epoch_revoke_callback revoke,
    void *context)
{
    int status;

    if (sync == NULL) {
        return BLADERF_ERR_INVAL;
    }
    if (!sync->initialized) {
        if (revoke != NULL) {
            revoke(context);
        }
        return 0;
    }

    /* Publish cancellation before taking sync->lock. A blocked sync_rx can
     * otherwise keep consuming epoch-filtered callbacks indefinitely while
     * this transition waits for its lock. */
    (void)rx_epoch_generation_advance_with_callback(sync, revoke, context);

    status = sync_rx_epoch_require_metadata(sync);
    if (status == BLADERF_ERR_UNSUPPORTED) {
        /* Raw/legacy formats carry no certified epoch to revoke. */
        return 0;
    }
    if (status != 0) {
        return status;
    }

    MUTEX_LOCK(&sync->lock);
    if (sync->initialized &&
        (sync->stream_config.layout & BLADERF_DIRECTION_MASK) == BLADERF_RX &&
        (sync->stream_config.format == BLADERF_FORMAT_SC16_Q11_META ||
         sync->stream_config.format == BLADERF_FORMAT_SC8_Q7_META)) {
        /* A first transition must establish the fence too: do not depend on
         * a previous successful epoch having enabled the filter. */
        sync->meta.rx_epoch_boundary_enabled = true;
        sync->meta.rx_epoch_min_timestamp = 0;
        sync->meta.rx_epoch_id_filter_enabled = true;
        sync->meta.rx_epoch_data_invalidated = true;
        sync->meta.rx_epoch_transition_pending = false;
        /* A loss marker staged for the epoch being discarded stays in the
         * RF event history, but must not mark samples from the next epoch. */
        MUTEX_LOCK(&sync->buf_mgmt.lock);
        sync->buf_mgmt.overrun_source_flags &=
            ~BLADERF_RF_STREAM_STATUS_FPGA_RX_LOSS;
        if (sync->buf_mgmt.overrun_source_flags == 0) {
            sync->buf_mgmt.overrun_pending = false;
            sync->buf_mgmt.overrun_event_published = false;
        }
        MUTEX_UNLOCK(&sync->buf_mgmt.lock);
        sync_worker_discard_rx_epoch(sync);
        if (sync->state == SYNC_STATE_BUFFER_READY ||
            sync->state == SYNC_STATE_USING_BUFFER_META) {
            sync->state = SYNC_STATE_WAIT_FOR_BUFFER;
            sync->meta.state = SYNC_META_STATE_HEADER;
            sync->meta.msg_num = 0;
            sync->meta.curr_msg_off = 0;
            sync->meta.msg_epoch_filtered_out = false;
            sync->meta.msg_epoch_id_valid = false;
        }
    }
    MUTEX_UNLOCK(&sync->lock);
    return 0;
}

void sync_rx_epoch_revoke_delivery(struct bladerf_sync *sync)
{
    sync_rx_epoch_revoke_delivery_with_callback(sync, NULL, NULL);
}

void sync_rx_epoch_revoke_delivery_with_callback(
    struct bladerf_sync *sync, sync_rx_epoch_revoke_callback revoke,
    void *context)
{
    if (sync == NULL || !sync->initialized) {
        if (revoke != NULL) {
            revoke(context);
        }
        return;
    }
    (void)rx_epoch_generation_advance_with_callback(sync, revoke, context);
}

/* The FPGA counts sample-loss episodes that do not necessarily overflow the
 * host USB queue. Carry that discontinuity to the next sync read so META
 * callers receive BLADERF_META_STATUS_OVERRUN and raw callers still trigger
 * the common RX_STREAM_OVERRUN event path. The current buffered prefix stays
 * readable; timestamps determine where continuity resumes. */
void sync_rx_report_fpga_loss(struct bladerf_sync *sync,
                              void (*publish_event)(struct bladerf_sync *,
                                                    void *),
                              void *context)
{
    if (sync == NULL || !sync->initialized) {
        if (publish_event != NULL) {
            publish_event(sync, context);
        }
        return;
    }

    MUTEX_LOCK(&sync->buf_mgmt.lock);
    /* Publish first. A reader cannot observe the overrun until this mutex is
     * released, and a stale hardware observation must not poison a newer
     * epoch's sync stream. */
    if (publish_event != NULL) {
        publish_event(sync, context);
    }
    MUTEX_UNLOCK(&sync->buf_mgmt.lock);
}

void sync_rx_stage_fpga_loss_locked(struct bladerf_sync *sync)
{
    if (sync == NULL || !sync->initialized) {
        return;
    }
    sync->buf_mgmt.overrun_pending = true;
    sync->buf_mgmt.overrun_source_flags |=
        BLADERF_RF_STREAM_STATUS_FPGA_RX_LOSS;
}

bool sync_rx_epoch_filter_enabled(struct bladerf_sync *sync)
{
    bool enabled = false;

    if (sync == NULL) {
        return false;
    }

    MUTEX_LOCK(&sync->lock);
    enabled = sync->initialized &&
        (sync->stream_config.layout & BLADERF_DIRECTION_MASK) == BLADERF_RX &&
        (sync->stream_config.format == BLADERF_FORMAT_SC16_Q11_META ||
         sync->stream_config.format == BLADERF_FORMAT_SC8_Q7_META) &&
        sync->meta.rx_epoch_id_filter_enabled;
    MUTEX_UNLOCK(&sync->lock);
    return enabled;
}

static int sync_rx_epoch_check_deadline(uint64_t deadline_ns)
{
    uint64_t now_ns;
    if (bladerf_monotonic_now_ns(&now_ns) != 0) {
        return BLADERF_ERR_UNEXPECTED;
    }
    return now_ns >= deadline_ns ? BLADERF_ERR_TIMEOUT : 0;
}

/* A stream parser replacement loses packet state and metadata queued under
 * the previous stream. Keep certified RX fail-closed until a fresh hardware
 * transition supplies the new epoch ID and first-valid timestamp. */
int sync_rx_epoch_require_transition(struct bladerf_sync *sync)
{
    int status = sync_rx_epoch_require_metadata(sync);
    if (status != 0 || sync == NULL || !sync->initialized) {
        return status;
    }

    MUTEX_LOCK(&sync->lock);
    if (!sync->initialized ||
        (sync->stream_config.layout & BLADERF_DIRECTION_MASK) != BLADERF_RX) {
        status = BLADERF_ERR_INVAL;
    } else {
        sync->meta.rx_epoch_min_timestamp = 0;
        sync->meta.rx_epoch_boundary_enabled = true;
        sync->meta.rx_epoch_expected_id = 0;
        sync->meta.rx_epoch_id_filter_enabled = true;
        sync->meta.rx_epoch_data_invalidated = true;
        sync->meta.rx_epoch_transition_pending = false;
        sync->meta.have_timestamp = false;
    }
    MUTEX_UNLOCK(&sync->lock);
    return status;
}

int sync_rx_epoch_set_min_timestamp(struct bladerf_sync *sync,
                                    uint64_t min_timestamp,
                                    uint8_t epoch_id)
{
    return sync_rx_epoch_set_min_timestamp_before_deadline(
        sync, min_timestamp, epoch_id, UINT64_MAX);
}

int sync_rx_epoch_set_min_timestamp_before_deadline(
    struct bladerf_sync *sync, uint64_t min_timestamp, uint8_t epoch_id,
    uint64_t deadline_ns)
{
    int status = sync_rx_epoch_stage_min_timestamp_before_deadline(
        sync, min_timestamp, epoch_id, deadline_ns);
    if (status == 0) {
        status = sync_rx_epoch_activate_before_deadline(sync, deadline_ns);
    }
    return status;
}

int sync_rx_epoch_stage_min_timestamp_before_deadline(
    struct bladerf_sync *sync, uint64_t min_timestamp, uint8_t epoch_id,
    uint64_t deadline_ns)
{
    int status = sync_rx_epoch_require_metadata(sync);
    if (status != 0 || sync == NULL) {
        return status;
    }
    if (!sync->initialized) {
        /* Async-only RX has no sync parser lock, but the transition deadline
         * still applies before its epoch-valid event is published. */
        return sync_rx_epoch_check_deadline(deadline_ns);
    }

    MUTEX_LOCK(&sync->lock);
    if (!sync->initialized ||
        (sync->stream_config.layout & BLADERF_DIRECTION_MASK) != BLADERF_RX) {
        status = BLADERF_ERR_INVAL;
    } else {
        /* Keep queued IQ fenced if the RF transition's deadline expired
         * while this thread waited for sync->lock. */
        status = sync_rx_epoch_check_deadline(deadline_ns);
        if (status == 0) {
            sync->meta.rx_epoch_min_timestamp = min_timestamp;
            sync->meta.rx_epoch_boundary_enabled = true;
            sync->meta.rx_epoch_expected_id = epoch_id;
            sync->meta.rx_epoch_id_filter_enabled = true;
            /* Do not release samples until RX_EPOCH_VALID is durable in the
             * device event history. The commit function clears this latch. */
            sync->meta.rx_epoch_data_invalidated = true;
            sync->meta.rx_epoch_transition_pending = true;
            sync->buf_mgmt.rx_epoch_trace_remaining = 4;
        }
    }
    MUTEX_UNLOCK(&sync->lock);

    return status;
}

int sync_rx_epoch_activate_before_deadline(struct bladerf_sync *sync,
                                           uint64_t deadline_ns)
{
    return sync_rx_epoch_activate_with_admission_before_deadline(
        sync, deadline_ns, NULL, NULL, NULL);
}

int sync_rx_epoch_activate_with_admission_before_deadline(
    struct bladerf_sync *sync, uint64_t deadline_ns,
    sync_rx_epoch_admission_prepare_fn prepare,
    sync_rx_epoch_admission_finish_fn finish, void *context)
{
    int status = sync_rx_epoch_require_metadata(sync);
    if (status != 0 || sync == NULL) {
        return status;
    }
    if ((prepare == NULL) != (finish == NULL)) {
        return BLADERF_ERR_INVAL;
    }
    if (!sync->initialized) {
        status = sync_rx_epoch_check_deadline(deadline_ns);
        if (status == 0 && prepare != NULL) {
            status = prepare(context, deadline_ns);
            if (status == 0 && finish != NULL) {
                finish(context);
            }
        }
        return status;
    }

    MUTEX_LOCK(&sync->lock);
    if (!sync->initialized ||
        (sync->stream_config.layout & BLADERF_DIRECTION_MASK) != BLADERF_RX) {
        status = BLADERF_ERR_INVAL;
    } else if (!sync->meta.rx_epoch_boundary_enabled ||
               !sync->meta.rx_epoch_id_filter_enabled) {
        status = BLADERF_ERR_UNEXPECTED;
    } else {
        /* If the event publication or lock acquisition crossed the wait
         * deadline, keep the parser fenced and let the caller abort FPGA. */
        status = sync_rx_epoch_check_deadline(deadline_ns);
        if (status == 0) {
            /* Keep epoch generation and the parser latch one commit: an
             * invalidator either advances first and leaves IQ fenced, or
             * advances afterward and revokes this newly certified epoch. */
            MUTEX_LOCK(&sync->rx_epoch_generation_lock);
            if (prepare != NULL) {
                status = prepare(context, deadline_ns);
            }
            if (status == 0) {
                sync->rx_epoch_certified_generation =
                    sync->rx_epoch_generation;
                sync->meta.rx_epoch_data_invalidated = false;
                sync->meta.rx_epoch_transition_pending = false;
                if (prepare != NULL && finish != NULL) {
                    /* The async admission lock stays held while the sync
                     * latch changes. Neither stream can observe a half
                     * commit, and no later failure can revoke this success. */
                    finish(context);
                }
            }
            MUTEX_UNLOCK(&sync->rx_epoch_generation_lock);
        }
    }
    MUTEX_UNLOCK(&sync->lock);
    return status;
}

/* Fence queued USB messages as soon as an RX epoch transition is requested.
 * The FPGA's first-valid timestamp is not available until the transition
 * completes, but the new epoch ID is known before ARM. Installing this
 * filter first prevents old-epoch samples from escaping during a failed or
 * still-pending RFIC transition. The timestamp-boundary setter tightens
 * the same filter after FPGA reports the exact boundary. */
int sync_rx_epoch_expect_id(struct bladerf_sync *sync, uint8_t epoch_id)
{
    int status = sync_rx_epoch_require_metadata(sync);
    if (status != 0 || sync == NULL || !sync->initialized) {
        return status;
    }

    MUTEX_LOCK(&sync->lock);
    if (!sync->initialized ||
        (sync->stream_config.layout & BLADERF_DIRECTION_MASK) != BLADERF_RX) {
        status = BLADERF_ERR_INVAL;
    } else {
        sync->meta.rx_epoch_min_timestamp = 0;
        sync->meta.rx_epoch_boundary_enabled = true;
        sync->meta.rx_epoch_expected_id = epoch_id;
        sync->meta.rx_epoch_id_filter_enabled = true;
        sync->meta.rx_epoch_data_invalidated = true;
        sync->meta.rx_epoch_transition_pending = true;
        /* Timestamp continuity is scoped to an RX epoch. The first packet
         * admitted for the next epoch must not be compared with the prior
         * epoch's final sample coordinate. */
        sync->meta.have_timestamp = false;
        if (sync->state == SYNC_STATE_USING_BUFFER_META &&
            sync->meta.state == SYNC_META_STATE_SAMPLES) {
            sync->meta.msg_epoch_filtered_out = true;
        }
    }
    MUTEX_UNLOCK(&sync->lock);

    return status;
}

/* Returns # of timestamps (or time steps) left in a message.
 *
 * curr_msg_off counts SAMPLES (it is advanced by samples_to_copy and
 * compared against samples_per_msg), so it has to be subtracted before
 * converting to time steps. Subtracting it from samples_per_msg /
 * samples_per_ts mixed the units: correct for single-channel layouts
 * where samples_per_ts == 1, but in X2 mode the unsigned subtraction
 * underflowed once the offset passed half a message, and the huge
 * result sent the seek logic down the wrong branch. */
static inline unsigned int ts_remaining(struct bladerf_sync *s)
{
    size_t ret = (s->meta.samples_per_msg - s->meta.curr_msg_off) /
                 s->meta.samples_per_ts;
    assert(s->meta.curr_msg_off <= s->meta.samples_per_msg);
    assert(ret <= UINT_MAX);

    return (unsigned int) ret;
}

/* Returns # of samples left in a message (SC16Q11 mode only) */
static inline unsigned int left_in_msg(struct bladerf_sync *s)
{
    size_t ret = s->meta.samples_per_msg - s->meta.curr_msg_off;
    assert(ret <= UINT_MAX);

    return (unsigned int) ret;
}

static inline void advance_rx_buffer(struct buffer_mgmt *b)
{
    log_verbose("%s: Marking buf[%u] empty.\n", __FUNCTION__, b->cons_i);

    b->status[b->cons_i] = SYNC_BUFFER_EMPTY;
    b->cons_i = (b->cons_i + 1) % b->num_buffers;
}

static inline unsigned int timestamp_to_msg(struct bladerf_sync *s, uint64_t t)
{
    uint64_t m =  t / s->meta.samples_per_msg;
    assert(m <= UINT_MAX);
    return (unsigned int) m;
}

static void sync_rx_note_withheld(struct bladerf_sync *s,
                                  bool allow_immediate, uint32_t reason,
                                  uint64_t timestamp, bool timestamp_valid,
                                  uint8_t epoch_id,
                                  uint32_t *stored_reason,
                                  uint64_t *stored_timestamp,
                                  bool *stored_timestamp_valid,
                                  uint8_t *stored_epoch_id,
                                  bool *event_published)
{
    if (*stored_reason == 0) {
        *stored_reason = reason;
        *stored_timestamp = timestamp;
        *stored_timestamp_valid = timestamp_valid;
        *stored_epoch_id = epoch_id;
        if (allow_immediate && s->dev != NULL && s->dev->board != NULL &&
            s->dev->board->rx_data_withheld_at != NULL) {
            /* The bladeRF2 hook only takes the epoch and event-history
             * locks, so the wrapper poller can see a long-running read's
             * first invalid-data cause before sync_rx reaches its deadline.
             * Do not publish early after a valid prefix: that prefix's
             * host-data event is intentionally ordered before the gap. */
            s->dev->board->rx_data_withheld_at(
                s->dev, reason, epoch_id, timestamp, timestamp_valid);
            *event_published = true;
        }
    }
}

static bool sync_rx_overrun_was_published(uint32_t source_flags)
{
    return (source_flags & BLADERF_RF_STREAM_STATUS_FPGA_RX_LOSS) != 0 &&
           (source_flags & ~BLADERF_RF_STREAM_STATUS_FPGA_RX_LOSS) == 0;
}

static int sync_rx_common(struct bladerf_sync *s, void *samples,
                          unsigned num_samples,
                          struct bladerf_metadata *user_meta,
                          unsigned int timeout_ms, bool discard)
{
    struct buffer_mgmt *b;

    int status = 0;
    bool exit_early = false;
    bool copied_data = false;
    bool notify_overrun = false;
    bool overrun_already_published = false;
    uint32_t overrun_source_flags = 0;
    uint32_t withheld_reason = 0;
    uint64_t withheld_timestamp = 0;
    uint8_t withheld_epoch_id = 0;
    bool withheld_timestamp_valid = false;
    bool withheld_event_published = false;
    uint64_t sync_timestamp = 0;
    uint8_t sync_epoch_id = 0;
    bool sync_timestamp_valid = false;
    unsigned int samples_returned = 0;
    size_t samples_written_bytes = 0;
    /* In discard mode samples is NULL and never dereferenced or offset: every
     * use of samples_dest below is guarded by !discard. */
    uint8_t *samples_dest = (uint8_t*)samples;
    uint8_t *buf_src = NULL;
    unsigned int samples_to_copy = 0;
    unsigned int samples_per_buffer = 0;
    uint64_t target_timestamp = UINT64_MAX;
    unsigned int pkt_len_dwords = 0;
    uint64_t call_start_ns = 0;
    uint64_t rx_epoch_generation = 0;
    uint64_t first_sync_admission_ns = 0;

    if (s == NULL || (samples == NULL && !discard) ||
        !sample_count_fits_host_buffer(num_samples)) {
        log_debug("Invalid sample buffer or size passed to %s\n",
                  __FUNCTION__);
        return BLADERF_ERR_INVAL;
    } else if (!s->initialized) {
        return BLADERF_ERR_INVAL;
    }

    if (!sync_format_count_aligned(s->stream_config.format, num_samples,
                                   s->meta.samples_per_ts)) {
        log_debug("%s: %u samples %% %u channels != 0\n",
                  __FUNCTION__, num_samples, s->meta.samples_per_ts);
        return BLADERF_ERR_INVAL;
    }

    if (timeout_ms != 0) {
        if (bladerf_monotonic_now_ns(&call_start_ns) != 0) {
            return BLADERF_ERR_UNEXPECTED;
        }
    }

    MUTEX_LOCK(&s->rx_reader_lock);

    rx_epoch_generation = rx_epoch_generation_snapshot(s);

    MUTEX_LOCK(&s->lock);

    if (s->stream_config.format == BLADERF_FORMAT_SC16_Q11_META ||
          s->stream_config.format == BLADERF_FORMAT_SC8_Q7_META ||
          s->stream_config.format == BLADERF_FORMAT_PACKET_META) {
        if (user_meta == NULL) {
            log_debug("NULL metadata pointer passed to %s\n", __FUNCTION__);
            status = BLADERF_ERR_INVAL;
            goto out;
        } else {
            user_meta->status = 0;
            user_meta->actual_count = 0;
            user_meta->rx_epoch_id = 0;
            user_meta->rx_epoch_id_valid = 0;
            user_meta->rx_clipping_flags = 0;
            memset(user_meta->reserved, 0, sizeof(user_meta->reserved));
            target_timestamp = user_meta->timestamp;

            /* Report an overrun the worker recovered from. Its recovery
             * resubmits buffers, so the gap is not visible in the message
             * timestamps this call will see. */
            MUTEX_LOCK(&s->buf_mgmt.lock);
            if (s->buf_mgmt.overrun_pending) {
                user_meta->status |= BLADERF_META_STATUS_OVERRUN;
                s->buf_mgmt.overrun_pending = false;
                overrun_source_flags |= s->buf_mgmt.overrun_source_flags;
                s->buf_mgmt.overrun_source_flags = 0;
                notify_overrun = true;
                overrun_already_published |=
                    s->buf_mgmt.overrun_event_published ||
                    sync_rx_overrun_was_published(overrun_source_flags);
                s->buf_mgmt.overrun_event_published = false;
            }
            MUTEX_UNLOCK(&s->buf_mgmt.lock);
        }
    }

    /* A revoked epoch cannot satisfy this read. Only a transition that has
     * installed its expected FPGA epoch may keep a blocking caller waiting;
     * legacy setters and stream reconfiguration fail closed immediately. */
    if ((s->stream_config.layout & BLADERF_DIRECTION_MASK) == BLADERF_RX &&
        (s->stream_config.format == BLADERF_FORMAT_SC16_Q11_META ||
         s->stream_config.format == BLADERF_FORMAT_SC8_Q7_META) &&
        s->meta.rx_epoch_id_filter_enabled &&
        rx_epoch_delivery_revoked(s) &&
        (!s->meta.rx_epoch_transition_pending || timeout_ms == 0)) {
        status = BLADERF_ERR_WOULD_BLOCK;
        withheld_reason = BLADERF_RF_WITHHELD_EPOCH_UNCERTIFIED;
        goto out;
    }

    if ((s->stream_config.layout & BLADERF_DIRECTION_MASK) == BLADERF_RX &&
        (s->stream_config.format == BLADERF_FORMAT_SC16_Q11_META ||
         s->stream_config.format == BLADERF_FORMAT_SC8_Q7_META) &&
        s->meta.rx_epoch_id_filter_enabled &&
        s->meta.rx_epoch_data_invalidated &&
        (!s->meta.rx_epoch_transition_pending || timeout_ms == 0)) {
        /* A nonblocking caller cannot wait for a pending transition. */
        status = BLADERF_ERR_WOULD_BLOCK;
        withheld_reason = BLADERF_RF_WITHHELD_EPOCH_UNCERTIFIED;
        goto out;
    }

    b = &s->buf_mgmt;
    samples_per_buffer = s->stream_config.samples_per_buffer;
    log_verbose("%s: stream format=%d state=%d\n", __FUNCTION__, (int)s->stream_config.format, (int)s->state);

    log_verbose("%s: Requests %u samples.\n", __FUNCTION__, num_samples);

    while (!exit_early && samples_returned < num_samples && status == 0) {
        if ((s->stream_config.layout & BLADERF_DIRECTION_MASK) == BLADERF_RX &&
            rx_epoch_generation_changed(s, rx_epoch_generation)) {
            status = BLADERF_ERR_WOULD_BLOCK;
            withheld_reason = BLADERF_RF_WITHHELD_EPOCH_UNCERTIFIED;
            withheld_epoch_id = s->meta.rx_epoch_expected_id;
            break;
        }

        /* Enforce the caller's watchdog while consuming ready buffers too.
         * A timestamped read can discard many packets while searching for a
         * future target; checking the deadline only in WAIT_FOR_BUFFER lets
         * a continuously busy stream run past timeout indefinitely. */
        if (timeout_ms != 0) {
            unsigned int remaining_ms;
            status = sync_timeout_remaining_ms(call_start_ns, timeout_ms,
                                               &remaining_ms);
            if (status != 0) {
                break;
            }
        }
        dump_buf_states(s);

        switch (s->state) {
            case SYNC_STATE_CHECK_WORKER: {
                int stream_error;
                sync_worker_state worker_state =
                    sync_worker_get_state(s->worker, &stream_error);

                /* Propagate stream error back to the caller.
                 * They can call this function again to restart the stream and
                 * try again.
                 */
                if (stream_error != 0) {
                    status = stream_error;
                } else {
                    if (worker_state == SYNC_WORKER_STATE_IDLE) {
                        log_debug("%s: Worker is idle. Going to reset buf "
                                  "mgmt.\n", __FUNCTION__);
                        s->state = SYNC_STATE_RESET_BUF_MGMT;
                    } else if (worker_state == SYNC_WORKER_STATE_RUNNING) {
                        s->state = SYNC_STATE_WAIT_FOR_BUFFER;
                    } else {
                        status = BLADERF_ERR_UNEXPECTED;
                        log_debug("%s: Unexpected worker state=%d\n",
                                __FUNCTION__, worker_state);
                    }
                }

                break;
            }

            case SYNC_STATE_RESET_BUF_MGMT:
                MUTEX_LOCK(&b->lock);
                /* When the RX stream starts up, it will submit the first T
                 * transfers, so the consumer index must be reset to 0.
                 *
                 * For TX the consumer index means the opposite thing: it names
                 * the buffer the callback should ship out next, and
                 * BUFFER_MGMT_INVALID_INDEX is how sync_init() says "nothing
                 * is deferred yet". Resetting it to 0 here makes a restarted
                 * TX worker believe buffer 0 is a deferred, full buffer, so
                 * tx_callback submits a buffer the producer has not filled and
                 * the ring accounting drifts from that point on.
                 */
                if ((s->stream_config.layout & BLADERF_DIRECTION_MASK) ==
                    BLADERF_TX) {
                    b->cons_i = BUFFER_MGMT_INVALID_INDEX;
                } else {
                    b->cons_i = 0;
                }
                MUTEX_UNLOCK(&b->lock);
                /* The restarted stream begins a fresh timestamp sequence, so
                 * its first header must not be reported as a discontinuity. */
                s->meta.have_timestamp = false;
                log_debug("%s: Reset buf_mgmt consumer index\n", __FUNCTION__);
                s->state = SYNC_STATE_START_WORKER;
                break;


            case SYNC_STATE_START_WORKER: {
                sync_worker_submit_request(s->worker, SYNC_WORKER_START);

                unsigned int start_timeout_ms = timeout_ms == 0
                    ? 0 : SYNC_WORKER_START_TIMEOUT_MS;
                if (timeout_ms != 0) {
                    unsigned int remaining_ms;
                    status = sync_timeout_remaining_ms(
                        call_start_ns, timeout_ms, &remaining_ms);
                    if (status != 0) {
                        break;
                    }
                    if (remaining_ms < start_timeout_ms) {
                        start_timeout_ms = remaining_ms;
                    }
                }

                status = sync_worker_wait_for_state(
                                                s->worker,
                                                SYNC_WORKER_STATE_RUNNING,
                                                start_timeout_ms);

                if (status == 0) {
                    s->state = SYNC_STATE_WAIT_FOR_BUFFER;
                    log_debug("%s: Worker is now running.\n", __FUNCTION__);
                } else {
                    /* At debug level this was invisible in practice: the
                     * caller then waits out its timeout and reports a
                     * timeout, which reads like a device that went quiet
                     * rather than a worker that never started. */
                    log_warning("%s: worker did not reach RUNNING in %u ms: "
                                "%s\n", __FUNCTION__,
                                start_timeout_ms,
                                bladerf_strerror(status));
                }
                break;
            }

            case SYNC_STATE_WAIT_FOR_BUFFER:
                MUTEX_LOCK(&b->lock);

                if (b->rx_data_withheld_pending) {
                    b->rx_data_withheld_pending = false;
                    if (timeout_ms == 0) {
                        status = BLADERF_ERR_WOULD_BLOCK;
                        MUTEX_UNLOCK(&b->lock);
                        break;
                    }
                    /* The withheld META slot was already reported through
                     * the durable RX_DATA_WITHHELD event. A blocking RX_NOW
                     * read with a deadline should continue to the next
                     * buffer instead of forcing an application retry. */
                }

                /* A rejected USB transfer never reached the normal RX
                 * callback, so its ring slot cannot become FULL. Skip only
                 * slots explicitly marked by that rejection path; transport
                 * ownership remains IN_FLIGHT until the buffer is reused. */
                if (b->buffer_dropped != NULL) {
                    unsigned int skipped = 0;
                    unsigned int skip_start = b->cons_i;
                    while (skipped < b->num_buffers &&
                           b->buffer_dropped[b->cons_i]) {
                        b->buffer_dropped[b->cons_i] = false;
                        b->cons_i = (b->cons_i + 1) % b->num_buffers;
                        skipped++;
                    }
                    if (skipped != 0) {
                        log_warning("%s: skipped %u rejected RX ring slot%s "
                                  "from=%u to=%u expected_seq=%u stop_dropped=%u "
                                  "stop_state=%u stop_seq=%u\n",
                                  __FUNCTION__, skipped,
                                  skipped == 1 ? "" : "s", skip_start,
                                  b->cons_i, b->expected_seq,
                                  b->buffer_dropped[b->cons_i],
                                  (unsigned)b->status[b->cons_i],
                                  b->buffer_seq != NULL
                                      ? b->buffer_seq[b->cons_i] : 0);
                    }
                    if (sync_worker_reanchor_rx_consumer_to_oldest(s)) {
                        log_warning("%s: re-anchored consumer to oldest RX "
                                  "sequence=%u buffer=%u state=%u "
                                  "expected_seq=%u after %u rejected slots "
                                  "(ring=%u)\n", __FUNCTION__,
                                  b->buffer_seq[b->cons_i], b->cons_i,
                                  (unsigned)b->status[b->cons_i],
                                  b->expected_seq, skipped, b->num_buffers);
                    }
                }

                /* An overrun means every buffer that is full right now was
                 * produced BEFORE the gap: the worker stopped storing when
                 * the ring filled, so this backlog is the oldest data, not
                 * the newest. Drop it and resume at the live edge. Without
                 * this, the first (num_buffers - num_transfers) reads after
                 * a consumer stall return history, and with a non-metadata
                 * format nothing marks it as such. In this state cons_i is
                 * never PARTIAL, so the contiguous FULL run is safe to walk;
                 * the producer resumes storing at the slots freed here.
                 *
                 * Timestamp-targeted metadata reads retain the backlog
                 * because a scheduled capture may seek through it to reach
                 * its requested time. RX_NOW asks for the live edge, so
                 * retaining stale pre-gap buffers only delays recovery and
                 * can fill the ring again while waiting for fresh samples. */
                const bool metadata_rx_now = user_meta != NULL &&
                    (user_meta->flags & BLADERF_META_FLAG_RX_NOW) != 0 &&
                    (s->stream_config.format ==
                         BLADERF_FORMAT_SC16_Q11_META ||
                     s->stream_config.format ==
                         BLADERF_FORMAT_SC8_Q7_META);
                if (b->stale_pending &&
                    sync_rx_should_drop_stale(
                        s->stream_config.format,
                        user_meta != NULL ? user_meta->flags : 0)) {
                    unsigned int dropped = 0;

                    if (metadata_rx_now) {
                        /* After recovery, completion order and ring indices
                         * need not line up. Every FULL slot present when the
                         * overrun was observed is stale; clear them all so
                         * one out-of-order FULL slot cannot keep prod_i
                         * blocked while cons_i waits on an IN_FLIGHT slot. */
                        for (unsigned int i = 0; i < b->num_buffers; ++i) {
                            if (b->status[i] == SYNC_BUFFER_FULL) {
                                b->status[i] = SYNC_BUFFER_EMPTY;
                                dropped++;
                            }
                        }

                        /* A partially consumed buffer also predates the
                         * overrun. Drop its remainder and restart metadata
                         * parsing at the next ring slot. */
                        if (b->status[b->cons_i] == SYNC_BUFFER_PARTIAL) {
                            b->status[b->cons_i] = SYNC_BUFFER_EMPTY;
                            b->cons_i = (b->cons_i + 1) % b->num_buffers;
                            s->meta.state = SYNC_META_STATE_HEADER;
                            s->meta.msg_num = 0;
                            s->meta.curr_msg_off = 0;
                            s->state = SYNC_STATE_WAIT_FOR_BUFFER;
                            if (samples_returned != 0) {
                                user_meta->status |=
                                    BLADERF_META_STATUS_OVERRUN;
                                exit_early = true;
                            }
                            dropped++;
                        }
                    } else {
                        /* Producer slots are not filled in index order, so
                         * a contiguous walk from cons_i can leave stale FULL
                         * slots that a sample-only reader would later return
                         * as live IQ. Every FULL slot predates the overrun. */
                        for (unsigned int i = 0; i < b->num_buffers; ++i) {
                            if (b->status[i] == SYNC_BUFFER_FULL) {
                                b->status[i] = SYNC_BUFFER_EMPTY;
                                dropped++;
                            }
                        }
                    }

                    b->stale_pending = false;

                    if (dropped != 0) {
                        log_warning("%s: dropped %u stale buffer%s after "
                                  "overrun\n", __FUNCTION__, dropped,
                                  1 == dropped ? "" : "s");
                    }
                }

                /* Check the buffer state, as the worker may have produced one
                 * since we last queried the status */
                if (b->status[b->cons_i] == SYNC_BUFFER_FULL) {
                    s->state = SYNC_STATE_BUFFER_READY;
                    log_verbose("%s: buffer %u is ready to consume\n",
                                __FUNCTION__, b->cons_i);
                } else {
                    unsigned int wait_timeout_ms = timeout_ms;
                    if (timeout_ms != 0) {
                        status = sync_timeout_remaining_ms(
                            call_start_ns, timeout_ms, &wait_timeout_ms);
                        if (status != 0) {
                            MUTEX_UNLOCK(&b->lock);
                            break;
                        }
                    }
                    /* Transition waiters must install the new epoch boundary
                     * while this read is blocked. The condition wait returns
                     * with buf_mgmt.lock held; release it before reacquiring
                     * sync->lock, then take it again in the normal
                     * sync->lock -> buf_mgmt.lock order. Otherwise epoch
                     * invalidation can hold sync->lock while waiting for the
                     * buffer lock as this reader holds the buffer lock while
                     * waiting for sync->lock.
                     */
                    MUTEX_UNLOCK(&s->lock);
                    status = wait_for_buffer(b, wait_timeout_ms,
                                             __FUNCTION__, b->cons_i);
                    MUTEX_UNLOCK(&b->lock);
                    MUTEX_LOCK(&s->lock);
                    MUTEX_LOCK(&b->lock);

                    if (status == 0) {
                        if (b->status[b->cons_i] != SYNC_BUFFER_FULL) {
                            s->state = SYNC_STATE_CHECK_WORKER;
                        } else {
                            s->state = SYNC_STATE_BUFFER_READY;
                            log_verbose("%s: buffer %u is ready to consume\n",
                                        __FUNCTION__, b->cons_i);
                        }
                    } else {
                        /* Go re-examine the worker instead of waiting on the
                         * same buffer again.
                         *
                         * Leaving the state at WAIT_FOR_BUFFER makes the
                         * timeout permanent whenever the worker is no longer
                         * there to free anything: every later call re-enters
                         * this branch, waits out the full timeout, and
                         * returns the same error. The worker's START path
                         * already knows how to recover -- it clears buffers
                         * that were left IN_FLIGHT by a cancelled stream --
                         * but it is only reachable through CHECK_WORKER, so
                         * that recovery never runs.
                         *
                         * This is what turns one hiccup into a dead stream.
                         * Measured on a bladeRF 2.0 micro xA4 at 15.36 MSps:
                         * after enable_module(TX, false)/(true) the worker
                         * failed to stop ("Timed out while stopping worker.
                         * Canceling thread."), and from then on the feeding
                         * thread submitted 0 buffers/s instead of 1917, with
                         * a 1000 ms timeout on every sync_tx(). Downstream
                         * the RFIC repeats its last sample, so it reads as a
                         * dead transmitter rather than a stalled queue.
                         */
                        s->state = SYNC_STATE_CHECK_WORKER;
                    }
                }

                MUTEX_UNLOCK(&b->lock);
                break;

            case SYNC_STATE_BUFFER_READY:
                MUTEX_LOCK(&b->lock);
                b->status[b->cons_i] = SYNC_BUFFER_PARTIAL;
                b->partial_off = 0;

                switch (s->stream_config.format) {
                    case BLADERF_FORMAT_SC16_Q11:
                    case BLADERF_FORMAT_SC16_Q11_PACKED:
                    case BLADERF_FORMAT_SC8_Q7:
                        s->state = SYNC_STATE_USING_BUFFER;
                        break;

                    case BLADERF_FORMAT_SC16_Q11_META:
                    case BLADERF_FORMAT_SC8_Q7_META:
                        s->state = SYNC_STATE_USING_BUFFER_META;
                        s->meta.curr_msg_off = 0;
                        s->meta.msg_num = 0;
                        break;

                    case BLADERF_FORMAT_PACKET_META:
                        s->state = SYNC_STATE_USING_PACKET_META;
                        break;

                    default:
                        assert(!"Invalid stream format");
                        status = BLADERF_ERR_UNEXPECTED;
                }
                log_verbose("%s: BUFFER_READY -> state=%d (format=%d)\n", __FUNCTION__, (int)s->state, (int)s->stream_config.format);

                MUTEX_UNLOCK(&b->lock);
                break;

            case SYNC_STATE_USING_BUFFER: /* SC16Q11 buffers w/o metadata */
                MUTEX_LOCK(&b->lock);

                /* A sample-only stream cannot attach an overrun status bit
                 * to returned IQ. Once the worker reports a dropped USB
                 * buffer, fail this read before exposing more samples; the
                 * deferred board event is dispatched after both stream locks
                 * are released below. */
                if (b->overrun_pending) {
                    status = BLADERF_ERR_WOULD_BLOCK;
                    MUTEX_UNLOCK(&b->lock);
                    break;
                }

                buf_src = (uint8_t*)b->buffers[b->cons_i];

                samples_to_copy = uint_min(num_samples - samples_returned,
                                           samples_per_buffer - b->partial_off);

                if (discard) {
                    /* Accounting only: no copy, no destination pointer. */
                } else if (s->stream_config.format == BLADERF_FORMAT_SC16_Q11_PACKED) {
                    uint8_t *meta_sample_ptr = buf_src + samples2bytes(s, b->partial_off);
                    int16_t *dest_ptr = (int16_t *)(samples_dest +
                        2 * sizeof(int16_t) * samples_returned);
                    sc16q11_unpack_samples(meta_sample_ptr, dest_ptr,
                                           samples_to_copy);
                    samples_written_bytes +=
                        samples_to_copy * 2 * sizeof(int16_t);
                } else {
                    const size_t bytes_to_copy =
                        samples2bytes(s, samples_to_copy);
                    memcpy(samples_dest + samples2bytes(s, samples_returned),
                        buf_src + samples2bytes(s, b->partial_off),
                        bytes_to_copy);
                    samples_written_bytes += bytes_to_copy;
                }

                b->partial_off += samples_to_copy;
                samples_returned += samples_to_copy;

                log_verbose("%s: Provided %u samples to caller\n",
                            __FUNCTION__, samples_to_copy);

                /* We've finished consuming this buffer and can start looking
                 * for available samples in the next buffer */
                if (b->partial_off >= samples_per_buffer) {

                    /* Check for symptom of out-of-bounds accesses */
                    assert(b->partial_off == samples_per_buffer);

                    advance_rx_buffer(b);
                    s->state = SYNC_STATE_WAIT_FOR_BUFFER;
                }

                MUTEX_UNLOCK(&b->lock);
                break;


            case SYNC_STATE_USING_BUFFER_META: /* SC16Q11 buffers w/ metadata */
                MUTEX_LOCK(&b->lock);

                switch (s->meta.state) {
                    case SYNC_META_STATE_HEADER:

                        assert(s->meta.msg_num < s->meta.msg_per_buf);

                        buf_src = (uint8_t*)b->buffers[b->cons_i];

                        s->meta.curr_msg =
                            buf_src + s->meta.msg_size * s->meta.msg_num;

                        s->meta.msg_timestamp =
                            metadata_get_timestamp(s->meta.curr_msg);

                        s->meta.msg_flags =
                            metadata_get_flags(s->meta.curr_msg);
                        s->meta.msg_epoch_id_valid =
                            metadata_get_rx_epoch_id(s->meta.curr_msg,
                                &s->meta.msg_epoch_id);
                        s->meta.msg_channel_filtered_out = false;
                        s->meta.msg_admission_withheld_reason = 0;

                        if (!s->meta.rx_epoch_boundary_enabled ||
                            metadata_timestamp_at_or_after(
                                s->meta.msg_timestamp,
                                s->meta.rx_epoch_min_timestamp)) {
                            user_meta->status |= metadata_flags_to_sync_status(
                                s->meta.msg_flags);
                        }

                        s->meta.curr_msg_off = 0;

                        /* We've encountered a discontinuity. Report it via
                         * the status flags whether or not samples have been
                         * copied yet: a gap that lands on the first message
                         * of a read is still a gap, and the caller has no
                         * other way to learn about it.
                         *
                         * Only the early return is conditional. With data
                         * already copied we must hand it back before the
                         * discontinuity; with none copied there is nothing
                         * to preserve, so the read continues and returns
                         * contiguous samples that start after the gap.
                         */
                        const bool epoch_matches =
                            !s->meta.rx_epoch_data_invalidated &&
                            (!s->meta.rx_epoch_id_filter_enabled ||
                             metadata_rx_epoch_matches(
                                 s->meta.curr_msg,
                                 s->meta.rx_epoch_expected_id));
                        s->meta.msg_epoch_filtered_out =
                            s->meta.rx_epoch_boundary_enabled &&
                            s->meta.rx_epoch_id_filter_enabled &&
                            !epoch_matches;
                        const enum metadata_rx_epoch_disposition epoch_disposition =
                            metadata_rx_epoch_disposition(
                                s->meta.rx_epoch_boundary_enabled,
                                s->meta.rx_epoch_id_filter_enabled,
                                epoch_matches,
                                s->meta.msg_timestamp,
                                s->meta.curr_timestamp,
                                s->meta.rx_epoch_min_timestamp,
                                s->meta.have_timestamp,
                                copied_data);

                        if (epoch_disposition ==
                                METADATA_RX_EPOCH_RETURN_VALID_PREFIX ||
                            epoch_disposition ==
                                METADATA_RX_EPOCH_DISCONTINUITY) {
                            log_debug("RX META discontinuity disposition=%u "
                                      "copied=%u off=%u msg_samples=%u "
                                      "expected_epoch=%u msg_epoch=%u "
                                      "epoch_match=%u timestamp=%" PRIu64 " "
                                      "previous=%" PRIu64 " have_previous=%u "
                                      "boundary=%" PRIu64 "\n",
                                      (unsigned)epoch_disposition,
                                      copied_data,
                                      s->meta.curr_msg_off,
                                      s->meta.samples_per_msg,
                                      s->meta.rx_epoch_expected_id,
                                      s->meta.msg_epoch_id,
                                      epoch_matches,
                                      s->meta.msg_timestamp,
                                      s->meta.curr_timestamp,
                                      s->meta.have_timestamp,
                                      s->meta.rx_epoch_min_timestamp);
                        }

                        if (epoch_disposition ==
                            METADATA_RX_EPOCH_RETURN_VALID_PREFIX) {
                            /* A packet from another epoch after current-epoch
                             * samples is a real stream discontinuity. Return
                             * the contiguous prefix and retry this message on
                             * the next call, where it can be discarded. */
                            user_meta->status |= BLADERF_META_STATUS_OVERRUN;
                            sync_rx_note_withheld(s, !copied_data,
                                BLADERF_RF_WITHHELD_EPOCH_OR_TIMESTAMP_MISMATCH,
                                s->meta.msg_timestamp, true,
                                s->meta.msg_epoch_id_valid
                                    ? s->meta.msg_epoch_id
                                    : s->meta.rx_epoch_expected_id,
                                &withheld_reason, &withheld_timestamp,
                                &withheld_timestamp_valid, &withheld_epoch_id,
                                &withheld_event_published);
                            exit_early = true;
                            s->meta.state = SYNC_META_STATE_HEADER;
                            break;
                        }

                        if (epoch_disposition ==
                            METADATA_RX_EPOCH_DISCONTINUITY) {
                            user_meta->status |= BLADERF_META_STATUS_OVERRUN;
                            sync_rx_note_withheld(s, !copied_data,
                                BLADERF_RF_WITHHELD_TIMESTAMP_DISCONTINUITY,
                                s->meta.have_timestamp
                                    ? s->meta.curr_timestamp
                                    : s->meta.msg_timestamp,
                                true,
                                s->meta.msg_epoch_id_valid
                                    ? s->meta.msg_epoch_id
                                    : s->meta.rx_epoch_expected_id,
                                &withheld_reason, &withheld_timestamp,
                                &withheld_timestamp_valid, &withheld_epoch_id,
                                &withheld_event_published);
                            exit_early = copied_data;
                            log_debug("Sample discontinuity detected @ "
                                      "buffer %u, message %u: Expected t=%llu, "
                                      "got t=%llu\n",
                                      b->cons_i, s->meta.msg_num,
                                      (unsigned long long)s->meta.curr_timestamp,
                                      (unsigned long long)s->meta.msg_timestamp);
                        } else if (epoch_disposition ==
                                   METADATA_RX_EPOCH_ACCEPT) {
                            log_verbose("Got header for message %u: "
                                        "t_new=%u, t_old=%u\n",
                                        s->meta.msg_num,
                                        s->meta.msg_timestamp,
                                        s->meta.curr_timestamp);
                        } else if (epoch_disposition ==
                                   METADATA_RX_EPOCH_DROP_MESSAGE) {
                            sync_rx_note_withheld(s, !copied_data,
                                s->meta.rx_epoch_data_invalidated
                                    ? BLADERF_RF_WITHHELD_EPOCH_UNCERTIFIED
                                    : BLADERF_RF_WITHHELD_EPOCH_OR_TIMESTAMP_MISMATCH,
                                s->meta.msg_timestamp, true,
                                s->meta.msg_epoch_id_valid
                                    ? s->meta.msg_epoch_id
                                    : s->meta.rx_epoch_expected_id,
                                &withheld_reason, &withheld_timestamp,
                                &withheld_timestamp_valid, &withheld_epoch_id,
                                &withheld_event_published);
                        } else if (epoch_disposition ==
                                   METADATA_RX_EPOCH_SKIP_TIMESTAMP_PREFIX) {
                            sync_rx_note_withheld(s, !copied_data,
                                BLADERF_RF_WITHHELD_EPOCH_OR_TIMESTAMP_MISMATCH,
                                s->meta.msg_timestamp, true,
                                s->meta.msg_epoch_id_valid
                                    ? s->meta.msg_epoch_id
                                    : s->meta.rx_epoch_expected_id,
                                &withheld_reason, &withheld_timestamp,
                                &withheld_timestamp_valid, &withheld_epoch_id,
                                &withheld_event_published);
                        }

                        /* Old-epoch messages are drained while a new epoch
                         * is pending. Their timestamps cannot seed continuity
                         * for the first matching packet of the new epoch. */
                        if (!s->meta.msg_epoch_filtered_out) {
                            s->meta.curr_timestamp = s->meta.msg_timestamp;
                            s->meta.have_timestamp = true;
                        }
                        s->meta.state = SYNC_META_STATE_SAMPLES;
                        break;

                    case SYNC_META_STATE_SAMPLES:
                        if (s->meta.rx_epoch_data_invalidated ||
                            s->meta.msg_epoch_filtered_out) {
                            if (withheld_reason == 0) {
                                sync_rx_note_withheld(s, !copied_data,
                                    s->meta.msg_channel_filtered_out
                                        ? BLADERF_RF_WITHHELD_RX_CHANNEL_SELECTION
                                        : (s->meta.msg_admission_withheld_reason != 0
                                            ? s->meta.msg_admission_withheld_reason
                                            : (s->meta.rx_epoch_data_invalidated
                                            ? BLADERF_RF_WITHHELD_EPOCH_UNCERTIFIED
                                            : BLADERF_RF_WITHHELD_EPOCH_OR_TIMESTAMP_MISMATCH)),
                                    s->meta.msg_channel_filtered_out
                                        ? s->meta.msg_timestamp
                                        : s->meta.curr_timestamp,
                                    true,
                                    s->meta.msg_epoch_id_valid
                                        ? s->meta.msg_epoch_id
                                        : s->meta.rx_epoch_expected_id,
                                    &withheld_reason, &withheld_timestamp,
                                    &withheld_timestamp_valid,
                                    &withheld_epoch_id,
                                    &withheld_event_published);
                            }
                            unsigned int left = left_in_msg(s);
                            s->meta.curr_msg_off += left;
                            s->meta.curr_timestamp +=
                                left / s->meta.samples_per_ts;
                            s->meta.state = SYNC_META_STATE_HEADER;
                            s->meta.msg_num++;
                            if (s->meta.msg_num >= s->meta.msg_per_buf) {
                                advance_rx_buffer(b);
                                s->meta.msg_num = 0;
                                s->state = SYNC_STATE_WAIT_FOR_BUFFER;
                            }
                            if (s->meta.msg_admission_withheld_reason ==
                                BLADERF_RF_WITHHELD_SYNC_TIMEOUT) {
                                status = BLADERF_ERR_TIMEOUT;
                            } else if (s->meta.msg_channel_filtered_out ||
                                       s->meta.msg_admission_withheld_reason != 0) {
                                /* An RX_NOW caller with a deadline asks for
                                 * the next valid live-edge IQ, not a report
                                 * about an intermediate META slot fenced by
                                 * an epoch transition. Keep consuming and
                                 * waiting under the same call deadline. With
                                 * timeout_ms==0 preserve the nonblocking API
                                 * and report WOULD_BLOCK. */
                                if (!copied_data && timeout_ms == 0) {
                                    status = BLADERF_ERR_WOULD_BLOCK;
                                } else if (copied_data) {
                                    user_meta->status |=
                                        BLADERF_META_STATUS_OVERRUN;
                                    exit_early = true;
                                }
                            }
                            break;
                        }

                        if (s->meta.rx_epoch_boundary_enabled &&
                            !metadata_timestamp_at_or_after(
                                s->meta.curr_timestamp,
                                s->meta.rx_epoch_min_timestamp)) {
                            uint64_t timestamps_to_skip =
                                s->meta.rx_epoch_min_timestamp -
                                s->meta.curr_timestamp;
                            unsigned int left = left_in_msg(s);
                            uint64_t timestamps_to_end =
                                (left + s->meta.samples_per_ts - 1) /
                                s->meta.samples_per_ts;

                            if (timestamps_to_skip >= timestamps_to_end) {
                                s->meta.curr_msg_off += left;
                                s->meta.curr_timestamp +=
                                    left / s->meta.samples_per_ts;
                                s->meta.state = SYNC_META_STATE_HEADER;
                                s->meta.msg_num++;
                                if (s->meta.msg_num >= s->meta.msg_per_buf) {
                                    advance_rx_buffer(b);
                                    s->meta.msg_num = 0;
                                    s->state = SYNC_STATE_WAIT_FOR_BUFFER;
                                }
                            } else {
                                const unsigned int skip_samples =
                                    (unsigned int)(timestamps_to_skip *
                                                   s->meta.samples_per_ts);
                                s->meta.curr_msg_off += skip_samples;
                                s->meta.curr_timestamp += timestamps_to_skip;
                            }
                            break;
                        }

                        if (!copied_data &&
                            (user_meta->flags & BLADERF_META_FLAG_RX_NOW) == 0 &&
                            !metadata_timestamp_at_or_after(
                                target_timestamp, s->meta.curr_timestamp)) {

                            log_debug("Current timestamp is %llu, "
                                      "target=%llu (user=%llu)\n",
                                      (unsigned long long)s->meta.curr_timestamp,
                                      (unsigned long long)target_timestamp,
                                      (unsigned long long)user_meta->timestamp);

                            status = BLADERF_ERR_TIME_PAST;
                        } else if ((user_meta->flags & BLADERF_META_FLAG_RX_NOW) ||
                                   target_timestamp == s->meta.curr_timestamp) {

                            /* Copy the request amount up to the end of a
                             * this message in the current buffer */
                            samples_to_copy =
                                uint_min(num_samples - samples_returned,
                                         left_in_msg(s));

                            /* Recheck the board certificate and any required
                             * first-host-data deadline at the last point
                             * before copying META IQ to application memory. */
                            if (samples_to_copy != 0 &&
                                s->meta.rx_epoch_id_filter_enabled &&
                                s->dev != NULL && s->dev->board != NULL &&
                                s->dev->board->rx_sync_data_admission_reason !=
                                    NULL) {
                                uint64_t admission_ns = 0;
                                const uint32_t admission_reason =
                                    s->dev->board->rx_sync_data_admission_reason(
                                        s->dev, s->stream_config.layout,
                                        s->meta.msg_epoch_id,
                                        s->meta.curr_timestamp,
                                        samples_to_copy,
                                        &admission_ns);
                                if (admission_reason != 0) {
                                    s->meta.msg_admission_withheld_reason =
                                        admission_reason;
                                    s->meta.msg_channel_filtered_out =
                                        admission_reason ==
                                        BLADERF_RF_WITHHELD_RX_CHANNEL_SELECTION;
                                    s->meta.msg_epoch_filtered_out = true;
                                    break;
                                }
                                if (first_sync_admission_ns == 0) {
                                    /* The board callback returns the exact
                                     * monotonic admission instant. Preserve
                                     * it for post-copy event commit. */
                                    first_sync_admission_ns =
                                        admission_ns;
                                }
                            }

                            if (s->meta.msg_epoch_filtered_out) {
                                break;
                            }

                            user_meta->rx_clipping_flags |=
                                metadata_get_rx_clipping_flags(
                                    s->meta.curr_msg);

                            if (!discard) {
                                const size_t bytes_to_copy =
                                    samples2bytes(s, samples_to_copy);
                                memcpy(samples_dest +
                                           samples2bytes(s, samples_returned),
                                       s->meta.curr_msg +
                                            METADATA_HEADER_SIZE +
                                            samples2bytes(s, s->meta.curr_msg_off),
                                       bytes_to_copy);
                                samples_written_bytes += bytes_to_copy;
                            }

                            samples_returned += samples_to_copy;
                            if (!copied_data &&
                                s->meta.msg_epoch_id_valid) {
                                user_meta->rx_epoch_id =
                                    s->meta.msg_epoch_id;
                                user_meta->rx_epoch_id_valid = 1;
                            }
                            s->meta.curr_msg_off += samples_to_copy;

                            if (!copied_data &&
                                (user_meta->flags & BLADERF_META_FLAG_RX_NOW)) {

                                /* Provide the user with the timestamp at the
                                 * first returned sample when the
                                 * NOW flag has been provided */
                                user_meta->timestamp = s->meta.curr_timestamp;
                                log_verbose("Updated user meta timestamp with: "
                                            "%llu\n", (unsigned long long)
                                            user_meta->timestamp);
                            }

                            copied_data = true;

                            s->meta.curr_timestamp += samples_to_copy / s->meta.samples_per_ts;

                            /* We've begun copying samples, so our target will
                             * just keep tracking the current timestamp. */
                            target_timestamp = s->meta.curr_timestamp;

                            log_verbose("After copying samples, t=%llu\n",
                                        (unsigned long long)s->meta.curr_timestamp);

                            if (left_in_msg(s) == 0) {
                                assert(s->meta.curr_msg_off == s->meta.samples_per_msg);

                                s->meta.state = SYNC_META_STATE_HEADER;
                                s->meta.msg_num++;

                                if (s->meta.msg_num >= s->meta.msg_per_buf) {
                                    assert(s->meta.msg_num == s->meta.msg_per_buf);
                                    advance_rx_buffer(b);
                                    s->meta.msg_num = 0;
                                    s->state = SYNC_STATE_WAIT_FOR_BUFFER;
                                }
                            }

                        } else {
                            const uint64_t time_delta = target_timestamp - s->meta.curr_timestamp;
                            uint64_t left_in_buffer =
                                (uint64_t) s->meta.samples_per_msg *
                                    (s->meta.msg_per_buf - s->meta.msg_num);

                            /* Account for current position in buffer */
                            left_in_buffer -= s->meta.curr_msg_off;
                            assert(left_in_buffer <= UINT_MAX);
                            /* A distant timestamp can make delta * 2 wrap in
                             * RX_X2. Clamp the seek to this buffer before
                             * converting timestamps to interleaved samples. */
                            const unsigned int samples_left =
                                sync_timestamp_delta_to_samples(
                                    time_delta, s->meta.samples_per_ts,
                                    (unsigned int)left_in_buffer);

                            if (samples_left >= left_in_buffer) {
                                /* Discard the remainder of this buffer. The
                                 * skipped samples are consumed stream time:
                                 * advance curr_timestamp so the next header is
                                 * checked against where the stream really is,
                                 * not reported as a discontinuity. */
                                s->meta.curr_timestamp +=
                                    left_in_buffer / s->meta.samples_per_ts;
                                advance_rx_buffer(b);
                                s->state = SYNC_STATE_WAIT_FOR_BUFFER;
                                s->meta.state = SYNC_META_STATE_HEADER;

                                log_verbose("%s: Discarding rest of buffer.\n",
                                            __FUNCTION__);

                            } else if (time_delta <= ts_remaining(s)) {
                                /* Fast forward within the current message */
                                assert(time_delta <= SIZE_MAX);

                                s->meta.curr_msg_off += (size_t)samples_left;
                                s->meta.curr_timestamp += time_delta;

                                log_verbose("%s: Seeking within message (t=%llu)\n",
                                            __FUNCTION__,
                                            s->meta.curr_timestamp);
                            } else {
                                const unsigned int skip_msgs =
                                    timestamp_to_msg(s, samples_left);
                                /* Same accounting as the discard branch: the
                                 * next header starts skip_msgs messages after
                                 * the current message start. */
                                const int64_t skipped =
                                    (int64_t)skip_msgs * s->meta.samples_per_msg -
                                    (int64_t)s->meta.curr_msg_off;
                                s->meta.curr_timestamp = (uint64_t)(
                                    (int64_t)s->meta.curr_timestamp +
                                    skipped / (int64_t)s->meta.samples_per_ts);
                                s->meta.state = SYNC_META_STATE_HEADER;
                                s->meta.msg_num += skip_msgs;

                                log_verbose("%s: Seeking to message %u.\n",
                                            __FUNCTION__, s->meta.msg_num);
                            }
                        }
                        break;

                    default:
                        assert(!"Invalid state");
                        status = BLADERF_ERR_UNEXPECTED;
                }

                MUTEX_UNLOCK(&b->lock);
                break;

            case SYNC_STATE_USING_PACKET_META: /* Packet buffers w/ metadata */
                MUTEX_LOCK(&b->lock);

                buf_src = (uint8_t*)b->buffers[b->cons_i];

                user_meta->flags = metadata_get_packet_flags(buf_src);
                user_meta->timestamp = metadata_get_timestamp(buf_src);

                pkt_len_dwords = metadata_get_packet_len(buf_src);
                if (!metadata_rx_packet_fits_output(buf_src, num_samples)) {
                    /* PACKET_META lengths are supplied by the incoming
                     * packet. Do not let a valid packet exceed the caller's
                     * destination capacity. The worker has already checked
                     * the declaration against the actual USB transfer. */
                    status = BLADERF_ERR_MEM;
                    user_meta->actual_count = 0;
                } else if (pkt_len_dwords > 0) {
                    const size_t bytes_to_copy =
                        samples2bytes(s, pkt_len_dwords);
                    samples_returned = pkt_len_dwords;
                    user_meta->actual_count = pkt_len_dwords;
                    if (!discard) {
                        memcpy(samples_dest, buf_src + METADATA_HEADER_SIZE,
                               bytes_to_copy);
                        samples_written_bytes += bytes_to_copy;
                    }
                }

                /* PACKET_META carries one timestamp and flag set for one
                 * packet. Do not keep reading to fill num_samples: a later
                 * packet would overwrite both the payload and provenance of
                 * this packet, and variable packet lengths cannot be
                 * concatenated into one metadata result. */
                exit_early = true;

                advance_rx_buffer(b);
                s->state = SYNC_STATE_WAIT_FOR_BUFFER;
                MUTEX_UNLOCK(&b->lock);
                break;


        }
    }

    if (user_meta && s->stream_config.format != BLADERF_FORMAT_PACKET_META) {
        user_meta->actual_count = samples_returned;
    }

out:
    /* A blocking read may wait through an in-flight transition instead of
     * returning WOULD_BLOCK immediately. If its deadline expires before any
     * sample arrives, preserve the epoch-invalid reason as well as the
     * separate sync-timeout event below. */
    if (withheld_reason == 0 && status == BLADERF_ERR_TIMEOUT &&
        samples_returned == 0 &&
        (s->stream_config.layout & BLADERF_DIRECTION_MASK) == BLADERF_RX &&
        (s->stream_config.format == BLADERF_FORMAT_SC16_Q11_META ||
         s->stream_config.format == BLADERF_FORMAT_SC8_Q7_META) &&
        s->meta.rx_epoch_id_filter_enabled &&
        s->meta.rx_epoch_data_invalidated) {
        withheld_reason = BLADERF_RF_WITHHELD_EPOCH_UNCERTIFIED;
        withheld_epoch_id = s->meta.rx_epoch_expected_id;
        withheld_timestamp_valid = false;
    }

    /* The worker can detect a USB overrun in every sync format. Metadata
     * callers also receive the status bit above; the RF event must not depend
     * on that optional format. The worker publishes queue overruns immediately
     * through its lock-safe hook; parser and FPGA-loss events use this path. */
    MUTEX_LOCK(&s->buf_mgmt.lock);
    if (s->buf_mgmt.overrun_pending) {
        s->buf_mgmt.overrun_pending = false;
        overrun_source_flags |= s->buf_mgmt.overrun_source_flags;
        s->buf_mgmt.overrun_source_flags = 0;
        notify_overrun = true;
        overrun_already_published |=
            s->buf_mgmt.overrun_event_published ||
            sync_rx_overrun_was_published(overrun_source_flags);
        s->buf_mgmt.overrun_event_published = false;
        if (user_meta != NULL &&
            (s->stream_config.format == BLADERF_FORMAT_SC16_Q11_META ||
             s->stream_config.format == BLADERF_FORMAT_SC8_Q7_META ||
             s->stream_config.format == BLADERF_FORMAT_PACKET_META)) {
            user_meta->status |= BLADERF_META_STATUS_OVERRUN;
        }
    }
    MUTEX_UNLOCK(&s->buf_mgmt.lock);
    if ((s->stream_config.format == BLADERF_FORMAT_SC16_Q11_META ||
         s->stream_config.format == BLADERF_FORMAT_SC8_Q7_META) &&
        s->meta.have_timestamp && !s->meta.rx_epoch_data_invalidated) {
        sync_timestamp = s->meta.curr_timestamp;
        sync_timestamp_valid = true;
        sync_epoch_id = s->meta.msg_epoch_id_valid
            ? s->meta.msg_epoch_id : s->meta.rx_epoch_expected_id;
    }

    /* Linearize delivery against RF invalidation. The invalidator publishes
     * a generation change before waiting for sync->lock. Holding the
     * generation lock through sync->lock release makes this read either
     * precede invalidation or fail closed. */
    if ((s->stream_config.layout & BLADERF_DIRECTION_MASK) == BLADERF_RX) {
        MUTEX_LOCK(&s->rx_epoch_generation_lock);
        if (s->rx_epoch_generation != rx_epoch_generation) {
            status = BLADERF_ERR_WOULD_BLOCK;
            withheld_reason = BLADERF_RF_WITHHELD_EPOCH_UNCERTIFIED;
            withheld_epoch_id = s->meta.rx_epoch_expected_id;
            sync_timestamp_valid = false;
            /* IQ may have been copied after the loop's last generation
             * check but before this return fence. Do not leave rejected
             * samples in the caller's buffer with actual_count == 0. */
            if (samples_written_bytes != 0) {
                memset(samples, 0, samples_written_bytes);
            }
            if (user_meta != NULL) {
                user_meta->actual_count = 0;
                user_meta->rx_epoch_id_valid = 0;
                user_meta->rx_epoch_id = 0;
                user_meta->rx_clipping_flags = 0;
            }
        }
        /* Commit first-host-data evidence before releasing the generation
         * lock. An invalidator takes this lock before revoking the board's
         * epoch certificate, so the durable event is ordered either before
         * invalidation or the read is rejected above. */
        /* A timed-out or otherwise incomplete request may still return a
         * valid contiguous prefix. Certify that prefix after the same final
         * generation fence; the read error and withheld-data event describe
         * the missing suffix separately. */
        if ((status == 0 || samples_returned != 0) &&
            s->dev != NULL && s->dev->board != NULL &&
            s->dev->board->rx_sync_data_valid != NULL &&
            metadata_rx_has_epoch_samples(user_meta)) {
            s->dev->board->rx_sync_data_valid(
                s->dev, user_meta, s->stream_config.layout,
                first_sync_admission_ns);
        }
        MUTEX_UNLOCK(&s->lock);
        MUTEX_UNLOCK(&s->rx_epoch_generation_lock);
    } else {
        MUTEX_UNLOCK(&s->lock);
    }
    MUTEX_UNLOCK(&s->rx_reader_lock);

    /* Keep stream discontinuities in the same device event history as RF
     * invalidation. Invoke only after dropping sync->lock: RF setters acquire
     * dev->lock before touching sync state. */
    if (!overrun_already_published && (notify_overrun ||
         (user_meta != NULL &&
          (s->stream_config.format == BLADERF_FORMAT_SC16_Q11_META ||
           s->stream_config.format == BLADERF_FORMAT_SC8_Q7_META ||
           s->stream_config.format == BLADERF_FORMAT_PACKET_META) &&
          (user_meta->status & BLADERF_META_STATUS_OVERRUN) != 0)) &&
        s->dev != NULL && s->dev->board != NULL &&
        s->dev->board->rx_stream_overrun != NULL) {
        s->dev->board->rx_stream_overrun(
            s->dev, overrun_source_flags,
            withheld_reason != 0 ? withheld_epoch_id : sync_epoch_id,
            withheld_reason != 0 ? withheld_timestamp : sync_timestamp,
            withheld_reason != 0 ? withheld_timestamp_valid :
                                   sync_timestamp_valid);
    }

    if (withheld_reason != 0 && !withheld_event_published &&
        s->dev != NULL && s->dev->board != NULL &&
        (s->dev->board->rx_data_withheld_at != NULL ||
         s->dev->board->rx_data_withheld != NULL)) {
        if (s->dev->board->rx_data_withheld_at != NULL) {
            s->dev->board->rx_data_withheld_at(
                s->dev, withheld_reason, withheld_epoch_id,
                withheld_timestamp, withheld_timestamp_valid);
        } else if (s->dev->board->rx_data_withheld != NULL) {
            s->dev->board->rx_data_withheld(s->dev, withheld_reason);
        }
    }

    /* Preserve both facts when a parser rejects data and the caller then
     * reaches its deadline: the first reason explains why IQ was withheld;
     * SYNC_TIMEOUT describes the failed read. Do not replace the more
     * specific parser/epoch reason with the read outcome. A timeout is never
     * evidence of valid IQ. */
    if (status == BLADERF_ERR_TIMEOUT && s->dev != NULL &&
        s->dev->board != NULL &&
        (s->dev->board->rx_data_withheld_at != NULL ||
         s->dev->board->rx_data_withheld != NULL)) {
        if (s->dev->board->rx_data_withheld_at != NULL) {
            s->dev->board->rx_data_withheld_at(
                s->dev, BLADERF_RF_WITHHELD_SYNC_TIMEOUT, sync_epoch_id,
                sync_timestamp, sync_timestamp_valid);
        } else if (s->dev->board->rx_data_withheld != NULL) {
            s->dev->board->rx_data_withheld(
                s->dev, BLADERF_RF_WITHHELD_SYNC_TIMEOUT);
        }
    }

    return status;
}

/* Try to ship the buffer the worker callback was told to ship, and take
 * submission duty back if that works.
 *
 * Assumes the buffer lock is held. Drops it around the submission, the same
 * way advance_tx_buffer() does, because submitting takes the stream lock.
 */
/* Oldest buffer the callback still owes a submission for, or INVALID.
 *
 * cons_i alone is not enough. When transfers are cancelled - a teardown, an
 * error, a timeout - libusb returns them through its own callback path, which
 * never runs the sync callback, so cons_i keeps pointing at a buffer that has
 * already been marked IN_FLIGHT and will never come back. The data waiting to
 * go out is in the FULL buffers behind it.
 */
/* Is submission parked on a callback with data waiting behind it?
 *
 * Submission duty is handed to the worker callback when every transfer is
 * busy, and only that callback hands it back. The callback runs on a
 * completion, and a completion that libusb delivers through its own
 * cancellation path never reaches it. So the ring can end up with buffers
 * FULL, the duty with the callback, and nothing able to move either.
 *
 * ⛔ Buffer status is not a reliable count of live transfers: IN_FLIGHT is
 * only cleared in the sync callback, so a cancelled transfer leaves its
 * buffer marked IN_FLIGHT forever. Which is exactly why this asks whether
 * anything is waiting, not how many transfers are out.
 */
static unsigned int oldest_full_buffer(struct buffer_mgmt *b);

static bool tx_submission_parked(struct buffer_mgmt *b)
{
    if (b->submitter == SYNC_TX_SUBMITTER_CALLBACK) {
        return b->cons_i != BUFFER_MGMT_INVALID_INDEX;
    }

    /* Duty is ours, but buffers are still waiting to go out.
     *
     * Reached after the duty comes back from the callback: the callback path
     * shipped what it could and handed submission back, and sync_tx() then
     * only ever submits the buffer prod_i points at - so anything that piled
     * up while the duty was parked stays FULL, with no transfer in flight to
     * bring a callback that would move it. Measured on hardware: submitter
     * FN, 0 in flight, 26 of 64 buffers FULL, and sync_tx timing out.
     */
    return b->submitter == SYNC_TX_SUBMITTER_FN &&
           oldest_full_buffer(b) != BUFFER_MGMT_INVALID_INDEX;
}

static unsigned int oldest_full_buffer(struct buffer_mgmt *b)
{
    unsigned int i, idx;

    /* Where to start looking. cons_i names the buffer the callback was told
     * to ship; with the duty back with us it is INVALID, and then the oldest
     * data is just ahead of the producer. */
    const unsigned int from = (b->cons_i == BUFFER_MGMT_INVALID_INDEX)
                                  ? b->prod_i : b->cons_i;

    for (i = 0; i < b->num_buffers; i++) {
        idx = (from + i) % b->num_buffers;
        if (b->status[idx] == SYNC_BUFFER_FULL) {
            return idx;
        }
    }

    return BUFFER_MGMT_INVALID_INDEX;
}

static int reclaim_tx_submission(struct bladerf_sync *s, struct buffer_mgmt *b,
                                 unsigned int submit_timeout_ms)
{
    const unsigned int idx = oldest_full_buffer(b);
    size_t len;
    int status;

    if (idx == BUFFER_MGMT_INVALID_INDEX) {
        /* Nothing is waiting to go out, so the callback owes nothing and the
         * duty is ours again. Reached when every buffer the callback was
         * tracking came back through the cancellation path. */
        b->submitter = SYNC_TX_SUBMITTER_FN;
        b->cons_i    = BUFFER_MGMT_INVALID_INDEX;
        return 0;
    }

    if (s->stream_config.format == BLADERF_FORMAT_PACKET_META) {
        len = b->actual_lengths[idx];
    } else {
        len = async_stream_buf_bytes(s->worker->stream);
    }

    b->status[idx] = SYNC_BUFFER_IN_FLIGHT;

    MUTEX_UNLOCK(&b->lock);
    status = async_submit_stream_buffer(s->worker->stream, b->buffers[idx],
                                       &len, submit_timeout_ms, true);
    MUTEX_LOCK(&b->lock);

    if (status == 0) {
        b->cons_i = (idx + 1) % b->num_buffers;
        if (oldest_full_buffer(b) == BUFFER_MGMT_INVALID_INDEX) {
            /* Nothing else waiting, so we own submission again. */
            b->submitter = SYNC_TX_SUBMITTER_FN;
            b->cons_i    = BUFFER_MGMT_INVALID_INDEX;
        }
        log_verbose("%s: reclaimed submission of buf[%u]\n", __FUNCTION__, idx);
        return 0;
    }

    /* Still nothing free, or a real failure. Leave the buffer as the callback
     * found it and let the caller wait; WOULD_BLOCK is not an error here. */
    b->status[idx] = SYNC_BUFFER_FULL;
    return status == BLADERF_ERR_WOULD_BLOCK ? 0 : status;
}

/* Assumes buffer lock is held */
static int advance_tx_buffer(struct bladerf_sync *s, struct buffer_mgmt *b,
                             uint64_t call_start_ns,
                             unsigned int timeout_ms)
{
    int status = 0;
    const unsigned int idx = b->prod_i;
    const unsigned int submit_timeout_ms =
        sync_tx_submit_timeout_ms(s, call_start_ns, timeout_ms);

    if (b->submitter == SYNC_TX_SUBMITTER_FN) {
        /* Mark buffer in flight because we're going to send it out.
         * This ensures that if the callback fires before this function
         * completes, its state will be correct. */
        b->status[idx] = SYNC_BUFFER_IN_FLIGHT;

        /* This call may block and it results in a per-stream lock being held,
         * so the buffer lock must be dropped.
         *
         * A callback may occur in the meantime, but this will not touch the
         * status for this this buffer, or the producer index.
         */
        MUTEX_UNLOCK(&b->lock);
        size_t len;
        if (s->stream_config.format == BLADERF_FORMAT_PACKET_META) {
           len = b->actual_lengths[idx];
        } else {
           len = async_stream_buf_bytes(s->worker->stream);
        }

        /* Do NOT pace timestamped buffers against the device clock here.
         * A pacing loop lived in this spot briefly and it broke scheduled
         * playback outright: the FPGA metadata engine wants each message
         * delivered BEFORE its timestamp so META_WAIT can hold it, and
         * releasing a buffer at (end - 2048) hands every message over after
         * its own start tick. Measured on a bladeRF 2.0 micro loopback: with
         * pacing a scheduled tone burst never airs (noise floor in its bin);
         * with the buffer preloaded ahead of the timestamp the same burst
         * plays at +87 dB starting exactly at its tick.
         *
         * The "data ahead of its timestamp wedges the endpoint" result that
         * justified pacing was measured while the FPGA-side AXI DAC core was
         * left uninitialized (DAC played its DDS, never draining the DMA
         * path). With the DAC core initialized, holding future data is
         * exactly what the engine is designed to do. */
        status = async_submit_stream_buffer(s->worker->stream,
                                            b->buffers[idx],
                                            &len,
                                            submit_timeout_ms, true);
        MUTEX_LOCK(&b->lock);

        if (status == 0) {
            log_verbose("%s: buf[%u] submitted.\n",
                        __FUNCTION__, idx);

        } else if (status == BLADERF_ERR_WOULD_BLOCK) {
            log_verbose("%s: Deferring buf[%u] submission to worker callback.\n",
                        __FUNCTION__, idx);

            /* Mark this buffer as being full of data, but not in flight */
            b->status[idx] = SYNC_BUFFER_FULL;

            /* Assign callback the duty of submitting deferred buffers,
             * and use buffer_mgmt.cons_i to denote which it should submit
             * (i.e., consume). */
            b->submitter = SYNC_TX_SUBMITTER_CALLBACK;
            b->cons_i = idx;

            /* This is expected and we are handling it. Don't propagate this
             * status back up */
            status = 0;
        } else {
            /* This buffer belongs to the sync_tx() call that is returning
             * this error. It was not accepted by the backend, so retaining
             * it as FULL would let a later call (after TX admission recovers)
             * submit the failed call's samples as if they had been accepted.
             * Reuse the same slot for the next caller instead. Already
             * accepted/deferred buffers remain owned by their existing
             * submission path. */
            b->status[idx] = SYNC_BUFFER_EMPTY;
            b->partial_off = 0;
            if (s->stream_config.format == BLADERF_FORMAT_SC16_Q11_META ||
                s->stream_config.format == BLADERF_FORMAT_SC8_Q7_META ||
                s->stream_config.format == BLADERF_FORMAT_PACKET_META) {
                s->meta.state = SYNC_META_STATE_HEADER;
                s->meta.curr_msg_off = 0;
                s->meta.msg_num = 0;
            }
            s->state = SYNC_STATE_BUFFER_READY;

            log_warning("%s: Failed to submit buf[%u].\n", __FUNCTION__, idx);
            return status;
       }
    } else {
        /* Submission is currently the callback's job. Mark the buffer full so
         * the callback can ship it. */
        b->status[idx] = SYNC_BUFFER_FULL;

        /* Then try to ship the oldest deferred buffer ourselves.
         *
         * Handing submission over is meant to be temporary - the callback is
         * supposed to give it back once nothing is left deferred. In a steady
         * feed that never happens: sync_tx() fills buffers faster than
         * transfers complete, so the callback always finds the next one FULL,
         * takes the shipping branch, and never reaches the branch that
         * restores submitter=FN. Measured on a bladeRF 2.0 micro: 588
         * deferred submissions in one run and zero handovers back.
         *
         * That makes the whole feed depend on an unbroken chain of
         * completions. Miss one and nothing submits again: the callback only
         * runs on a completion, and this function refuses to submit while the
         * callback owns the duty. Trying here breaks the cycle - the attempt
         * is non-blocking, so it does nothing when transfers really are all
         * busy, and when one is free the feed keeps moving.
         */
        if (b->submitter == SYNC_TX_SUBMITTER_CALLBACK &&
            b->cons_i != BUFFER_MGMT_INVALID_INDEX) {
            status = reclaim_tx_submission(s, b, submit_timeout_ms);
            if (status != 0) {
                return status;
            }
        }
    }

    /* Advance "producer" insertion index. */
    b->prod_i = (idx + 1) % b->num_buffers;

    /* Determine our next state based upon the state of the next buffer we
     * want to use. */
    if (b->status[b->prod_i] == SYNC_BUFFER_EMPTY) {
        /* Buffer is empty and ready for use */
        s->state = SYNC_STATE_BUFFER_READY;
    } else {
        /* We'll have to wait on this buffer to become ready. First, we'll
         * verify that the worker is running. */
        s->state = SYNC_STATE_CHECK_WORKER;
    }

    return status;
}

static inline bool timestamp_in_past(struct bladerf_metadata *user_meta,
                                     struct bladerf_sync *s)
{
    const bool in_past = !metadata_timestamp_at_or_after(
        user_meta->timestamp, s->meta.curr_timestamp);

    if (in_past) {
        log_debug("Provided timestamp=%"PRIu64" is in past: current=%"PRIu64"\n",
                  user_meta->timestamp, s->meta.curr_timestamp);
    }

    return in_past;
}

struct tx_options {
    bool flush;
    bool zero_pad;
};

static inline int handle_tx_parameters(struct bladerf_metadata *user_meta,
                                       struct bladerf_sync *s,
                                       struct tx_options *options)
{
    if (s->stream_config.format == BLADERF_FORMAT_SC16_Q11_META) {
        if (user_meta == NULL) {
            log_debug("NULL metadata pointer passed to %s\n", __FUNCTION__);
            return BLADERF_ERR_INVAL;
        }

        if (user_meta->flags & BLADERF_META_FLAG_TX_BURST_START) {
            bool now = user_meta->flags & BLADERF_META_FLAG_TX_NOW;

            if (s->meta.in_burst) {
                log_debug("%s: BURST_START provided while already in a burst.\n",
                          __FUNCTION__);
                return BLADERF_ERR_INVAL;
            } else if (!now && timestamp_in_past(user_meta, s)) {
                return BLADERF_ERR_TIME_PAST;
            }

            s->meta.in_burst = true;
            if (now) {
                s->meta.now = true;
                log_verbose("%s: Starting burst \"now\"\n", __FUNCTION__);
            } else {
                s->meta.curr_timestamp = user_meta->timestamp;
                s->meta.burst_start    = user_meta->timestamp;
                log_verbose("%s: Starting burst @ %llu\n", __FUNCTION__,
                            (unsigned long long)s->meta.curr_timestamp);
            }

            if (user_meta->flags & BLADERF_META_FLAG_TX_UPDATE_TIMESTAMP) {
                log_debug("UPDATE_TIMESTAMP ignored; BURST_START flag was used.\n");
            }

        } else if (user_meta->flags & BLADERF_META_FLAG_TX_NOW) {
            log_debug("%s: TX_NOW was specified without BURST_START.\n",
                    __FUNCTION__);
            return BLADERF_ERR_INVAL;
        } else if (user_meta->flags & BLADERF_META_FLAG_TX_UPDATE_TIMESTAMP) {
            if (timestamp_in_past(user_meta, s)) {
                return BLADERF_ERR_TIME_PAST;
            } else {
                options->zero_pad = true;
            }
        }

        if (user_meta->flags & BLADERF_META_FLAG_TX_BURST_END) {
            if (s->meta.in_burst) {
                options->flush = true;
            } else {
                log_debug("%s: BURST_END provided while not in a burst.\n",
                          __FUNCTION__);
                return BLADERF_ERR_INVAL;
            }
        }

        user_meta->status = 0;
    }

    return 0;
}

int sync_rx(struct bladerf_sync *s, void *samples, unsigned num_samples,
            struct bladerf_metadata *user_meta, unsigned int timeout_ms)
{
    return sync_rx_common(s, samples, num_samples, user_meta, timeout_ms,
                          false);
}

int sync_rx_discard(struct bladerf_sync *s, unsigned num_samples,
                    struct bladerf_metadata *user_meta,
                    unsigned int timeout_ms)
{
    return sync_rx_common(s, NULL, num_samples, user_meta, timeout_ms, true);
}

int sync_tx(struct bladerf_sync *s,
            void const *samples,
            unsigned int num_samples,
            struct bladerf_metadata *user_meta,
            unsigned int timeout_ms)
{
    struct buffer_mgmt *b = NULL;

    int status                      = 0;
    unsigned int samples_written    = 0;
    unsigned int samples_to_copy    = 0;
    unsigned int samples_per_buffer = 0;
    uint8_t const *samples_src      = (uint8_t const *)samples;
    uint8_t *buf_dest               = NULL;
    struct tx_options op            = {
        FIELD_INIT(.flush, false), FIELD_INIT(.zero_pad, false),
    };
    uint64_t call_start_ns = 0;
    size_t packet_length_bytes = 0;

    log_verbose("%s: called for %u samples.\n", __FUNCTION__, num_samples);

    if (s == NULL || samples == NULL || !s->initialized ||
        !sample_count_fits_host_buffer(num_samples)) {
        return BLADERF_ERR_INVAL;
    }

    /* TX_X2 data is interleaved as paired lane samples. In sample-META
     * formats the timestamp advances once per pair, so accepting an odd count
     * would truncate timestamp advancement. PACKET_META counts opaque DWORDs
     * and has no lane-pair alignment requirement. */
    if (!sync_format_count_aligned(s->stream_config.format, num_samples,
                                   s->meta.samples_per_ts)) {
        return BLADERF_ERR_INVAL;
    }

    if (s->stream_config.format == BLADERF_FORMAT_PACKET_META) {
        size_t buffer_bytes;
        if (size_multiplication_overflows(
                s->stream_config.samples_per_buffer,
                s->stream_config.bytes_per_sample)) {
            return BLADERF_ERR_INVAL;
        }
        buffer_bytes = (size_t)s->stream_config.samples_per_buffer *
                       s->stream_config.bytes_per_sample;
        if (!metadata_tx_packet_payload_length_bytes(
                buffer_bytes, num_samples, &packet_length_bytes)) {
            return BLADERF_ERR_MEM;
        }
    }

    if (timeout_ms != 0) {
        if (bladerf_monotonic_now_ns(&call_start_ns) != 0) {
            return BLADERF_ERR_UNEXPECTED;
        }
    }

    MUTEX_LOCK(&s->lock);

    status = handle_tx_parameters(user_meta, s, &op);
    if (status != 0) {
        goto out;
    }

    b                  = &s->buf_mgmt;
    samples_per_buffer = s->stream_config.samples_per_buffer;

    while (status == 0 && ((samples_written < num_samples) || op.flush)) {
        if (timeout_ms != 0) {
            unsigned int remaining_ms;
            status = sync_timeout_remaining_ms(call_start_ns, timeout_ms,
                                               &remaining_ms);
            if (status != 0) {
                break;
            }
        }

        switch (s->state) {
            case SYNC_STATE_CHECK_WORKER: {
                int stream_error;
                sync_worker_state worker_state =
                    sync_worker_get_state(s->worker, &stream_error);

                if (stream_error != 0) {
                    status = stream_error;
                } else {
                    if (worker_state == SYNC_WORKER_STATE_IDLE) {
                        /* No need to reset any buffer management for TX since
                         * the TX stream does not submit an initial set of
                         * buffers.  Therefore the RESET_BUF_MGMT state is
                         * skipped here. */
                        s->state = SYNC_STATE_START_WORKER;
                    } else {
                        bladerf_stream_state stream_state;

                        MUTEX_LOCK(&s->worker->stream->lock);
                        stream_state = s->worker->stream->state;
                        MUTEX_UNLOCK(&s->worker->stream->lock);

                        if (stream_state == STREAM_DONE ||
                            stream_state == STREAM_SHUTTING_DOWN) {
                            /* The worker publishes IDLE immediately after
                             * async_run_stream() returns. During that short
                             * handoff, do not treat its completed backend as
                             * a live stream and wait for a callback that can
                             * no longer arrive. */
                            status = BLADERF_ERR_WOULD_BLOCK;
                        } else {
                            /* Worker and backend are active - continue onto
                             * checking for an available buffer. */
                            s->state = SYNC_STATE_WAIT_FOR_BUFFER;
                        }
                    }
                }
                break;
            }

            case SYNC_STATE_RESET_BUF_MGMT:
                assert(!"Bug");
                break;

            case SYNC_STATE_START_WORKER: {
                sync_worker_submit_request(s->worker, SYNC_WORKER_START);

                unsigned int start_timeout_ms = timeout_ms == 0
                    ? 0 : SYNC_WORKER_START_TIMEOUT_MS;
                if (timeout_ms != 0) {
                    unsigned int remaining_ms;
                    status = sync_timeout_remaining_ms(
                        call_start_ns, timeout_ms, &remaining_ms);
                    if (status != 0) {
                        break;
                    }
                    if (remaining_ms < start_timeout_ms) {
                        start_timeout_ms = remaining_ms;
                    }
                }

                status = sync_worker_wait_for_state(
                    s->worker, SYNC_WORKER_STATE_RUNNING,
                    start_timeout_ms);

                if (status == 0) {
                    s->state = SYNC_STATE_WAIT_FOR_BUFFER;
                    log_debug("%s: Worker is now running.\n", __FUNCTION__);
                } else {
                    log_warning("%s: worker did not reach RUNNING in %u ms: "
                                "%s\n", __FUNCTION__,
                                start_timeout_ms,
                                bladerf_strerror(status));
                }
                break;
            }

            case SYNC_STATE_WAIT_FOR_BUFFER:
                MUTEX_LOCK(&b->lock);

                /* Check the buffer state, as the worker may have consumed one
                 * since we last queried the status */
                if (b->status[b->prod_i] == SYNC_BUFFER_EMPTY) {
                    s->state = SYNC_STATE_BUFFER_READY;
                } else {
                    /* Submission may have been handed to the worker callback
                     * back when every transfer was busy. The callback only
                     * runs when a transfer completes, so if none ever does,
                     * nothing hands submission back and this wait can never
                     * be satisfied: the ring stays full, sync_tx() times out,
                     * and only tearing the stream down clears it.
                     *
                     * Try the deferred buffer ourselves first. The attempt is
                     * non-blocking, so it only succeeds if a transfer really
                     * is free - if they are all still busy this changes
                     * nothing and we wait exactly as before.
                     */
                    /* Do not start waiting while the ring is in a state no
                     * callback can get it out of. Submission duty sits with
                     * the callback, buffers are waiting to go out, and the
                     * callback only runs when a transfer completes - so if
                     * none can, waiting just burns the timeout. Try the
                     * submission here first; the attempt is non-blocking, so
                     * when transfers really are busy nothing changes and we
                     * wait exactly as before. */
                    /* Loop: one submission is not enough. Each buffer still
                     * FULL behind the first would need its own callback to be
                     * shipped, and the callbacks that would have run were
                     * consumed by the cancellation path. Keep going while the
                     * backend accepts buffers - WOULD_BLOCK leaves the ring
                     * untouched, which ends the loop. */
                    while (status == 0 && tx_submission_parked(b)) {
                        const unsigned int before = b->cons_i;
                        const unsigned int submit_timeout_ms =
                            sync_tx_submit_timeout_ms(
                                s, call_start_ns, timeout_ms);
                        status = reclaim_tx_submission(
                            s, b, submit_timeout_ms);
                        if (b->cons_i == before) {
                            break;      /* nothing moved: transfers all busy */
                        }
                    }

                    if (status == 0 &&
                        b->status[b->prod_i] != SYNC_BUFFER_EMPTY) {
                        unsigned int wait_timeout_ms = timeout_ms;
                        if (timeout_ms != 0) {
                            status = sync_timeout_remaining_ms(
                                call_start_ns, timeout_ms, &wait_timeout_ms);
                        }
                        /* Check before sleeping as well as after waking.
                         * The worker publishes its error before taking
                         * buf_mgmt.lock to signal; holding that lock here
                         * makes the check-to-wait handoff race-free. */
                        if (status == 0) {
                            status = sync_tx_handle_worker_error(s);
                        }
                        if (status == 0) {
                            status = wait_for_buffer(b, wait_timeout_ms,
                                                     __FUNCTION__, b->prod_i);
                            if (status == 0) {
                                status = sync_tx_handle_worker_error(s);
                            }
                        }

                        /* Same check after the wait: a completion may have
                         * arrived and left the duty parked again. */
                        if (status == BLADERF_ERR_TIMEOUT &&
                            tx_submission_parked(b) &&
                            reclaim_tx_submission(s, b,
                                sync_tx_submit_timeout_ms(
                                    s, call_start_ns, timeout_ms)) == 0 &&
                            b->submitter == SYNC_TX_SUBMITTER_FN) {
                            status = 0;
                        }
                    }
                }

                MUTEX_UNLOCK(&b->lock);
                break;

            case SYNC_STATE_BUFFER_READY:
                MUTEX_LOCK(&b->lock);
                b->status[b->prod_i] = SYNC_BUFFER_PARTIAL;
                b->partial_off       = 0;

                switch (s->stream_config.format) {
                    case BLADERF_FORMAT_SC16_Q11:
                    case BLADERF_FORMAT_SC16_Q11_PACKED:
                    case BLADERF_FORMAT_SC8_Q7:
                        s->state = SYNC_STATE_USING_BUFFER;
                        break;

                    case BLADERF_FORMAT_SC16_Q11_META:
                    case BLADERF_FORMAT_SC8_Q7_META:
                        s->state             = SYNC_STATE_USING_BUFFER_META;
                        s->meta.curr_msg_off = 0;
                        s->meta.msg_num      = 0;
                        break;

                    case BLADERF_FORMAT_PACKET_META:
                        s->state             = SYNC_STATE_USING_PACKET_META;
                        s->meta.curr_msg_off = 0;
                        s->meta.msg_num      = 0;
                        break;

                    default:
                        assert(!"Invalid stream format");
                        status = BLADERF_ERR_UNEXPECTED;
                }

                MUTEX_UNLOCK(&b->lock);
                break;


            case SYNC_STATE_USING_BUFFER:
                MUTEX_LOCK(&b->lock);

                buf_dest        = (uint8_t *)b->buffers[b->prod_i];
                samples_to_copy = uint_min(num_samples - samples_written,
                                           samples_per_buffer - b->partial_off);

                if (s->stream_config.format == BLADERF_FORMAT_SC16_Q11_PACKED) {
                    /* Pack each complex sample independently. The former
                     * two-sample loop read four scalar components even when
                     * only one complex sample remained, overrunning caller
                     * input and the packed destination for odd-sized writes.
                     * Byte stores also avoid unaligned uint16_t accesses at
                     * odd sample offsets and signed-shift undefined behavior.
                     */
                    uint8_t *packed_dest = buf_dest + samples2bytes(s, b->partial_off);
                    int16_t const *src_ptr = (int16_t const *)(samples_src + 2*sizeof(int16_t)*samples_written);
                    sc16q11_pack_samples(src_ptr, packed_dest,
                                         samples_to_copy);
                } else {
                    memcpy(buf_dest + samples2bytes(s, b->partial_off),
                           samples_src + samples2bytes(s, samples_written),
                           samples2bytes(s, samples_to_copy));
                }

                b->partial_off += samples_to_copy;
                samples_written += samples_to_copy;

                log_verbose("%s: Buffered %u samples from caller\n",
                            __FUNCTION__, samples_to_copy);

                if (b->partial_off >= samples_per_buffer) {
                    /* Check for symptom of out-of-bounds accesses */
                    assert(b->partial_off == samples_per_buffer);

                    /* Submit buffer and advance to the next one */
                    status = advance_tx_buffer(s, b, call_start_ns,
                                               timeout_ms);
                }

                MUTEX_UNLOCK(&b->lock);
                break;

            case SYNC_STATE_USING_BUFFER_META: /* SC16Q11 buffers w/ metadata */
                MUTEX_LOCK(&b->lock);

                switch (s->meta.state) {
                    case SYNC_META_STATE_HEADER:
                        buf_dest = (uint8_t *)b->buffers[b->prod_i];

                        s->meta.curr_msg =
                            buf_dest + s->meta.msg_size * s->meta.msg_num;

                        log_verbose("%s: Set curr_msg to: %p (buf @ %p)\n",
                                    __FUNCTION__, s->meta.curr_msg, buf_dest);

                        s->meta.curr_msg_off = 0;

                        if (s->meta.now) {
                            // fifo_reader.vhd defines "constant META_NOW" as all 1's
                            // fifo_reader.vhd also subtracts 1 from the timestamp it receives
                            // Sending 0 here becomes 0 - 1 in fifo_reader.vhd which wraps to all 1's and signals "tx now"
                            metadata_set(s->meta.curr_msg, 0, 0);
                        } else {
                            metadata_set(s->meta.curr_msg,
                                         s->meta.curr_timestamp, 0);
                        }

                        s->meta.state = SYNC_META_STATE_SAMPLES;

                        log_verbose("%s: Filled in header (t=%llu)\n",
                                    __FUNCTION__,
                                    (unsigned long long)s->meta.curr_timestamp);
                        break;

                    case SYNC_META_STATE_SAMPLES:
                        if (op.zero_pad) {
                            const uint64_t delta =
                                user_meta->timestamp - s->meta.curr_timestamp;

                            size_t to_zero;

                            log_verbose("%s: User requested zero padding to "
                                        "t=%" PRIu64 " (%" PRIu64 " + %" PRIu64
                                        ")\n",
                                        __FUNCTION__, user_meta->timestamp,
                                        s->meta.curr_timestamp, delta);

                            to_zero = sync_timestamp_delta_to_samples(
                                delta, s->meta.samples_per_ts,
                                left_in_msg(s));
                            if (to_zero < left_in_msg(s)) {
                                log_verbose("%s: Padded subset of msg "
                                            "(%" PRIu64 " samples)\n",
                                            __FUNCTION__, (uint64_t)to_zero);
                            } else {
                                log_verbose("%s: Padded remainder of msg "
                                            "(%" PRIu64 " samples)\n",
                                            __FUNCTION__, (uint64_t)to_zero);
                            }

                            memset(s->meta.curr_msg + METADATA_HEADER_SIZE +
                                       samples2bytes(s, s->meta.curr_msg_off),
                                   0, samples2bytes(s, to_zero));

                            s->meta.curr_msg_off += to_zero;

                            /* If we're going to supply the FPGA with a
                             * discontinuity, it is required that the last three
                             * samples provided be zero in order to hold the
                             * DAC @ (0 + 0j).
                             *
                             * See "Figure 9: TX data interface" in the LMS6002D
                             * data sheet for the register stages that create
                             * this requirement.
                             *
                             * If we're ending a burst with < 3 zeros samples at
                             * the end of the message, we'll need to continue
                             * onto the next message. At this next message,
                             * we'll either encounter the requested timestamp or
                             * zero-fill the message to fulfil this "three zero
                             * sample" requirement, and set the timestamp
                             * appropriately at the following message.
                             */
                            if (to_zero < 3 && left_in_msg(s) == 0) {
                                s->meta.curr_timestamp +=
                                    sync_samples_to_timestamp_delta(
                                        to_zero, s->meta.samples_per_ts);
                                log_verbose("Ended msg with < 3 zero samples. "
                                            "Padding into next message.\n");
                            } else {
                                s->meta.curr_timestamp = user_meta->timestamp;
                                op.zero_pad            = false;
                            }
                        }

                        samples_to_copy = uint_min(
                            num_samples - samples_written, left_in_msg(s));

                        if (samples_to_copy != 0) {
                            /* We have user data to copy into the current
                             * message within the buffer */
                            memcpy(s->meta.curr_msg + METADATA_HEADER_SIZE +
                                       samples2bytes(s, s->meta.curr_msg_off),
                                   samples_src +
                                       samples2bytes(s, samples_written),
                                   samples2bytes(s, samples_to_copy));

                            s->meta.curr_msg_off += samples_to_copy;
                            if (s->stream_config.layout == BLADERF_TX_X2)
                               s->meta.curr_timestamp += samples_to_copy / 2;
                            else
                               s->meta.curr_timestamp += samples_to_copy;

                            samples_written += samples_to_copy;

                            log_verbose("%s: Copied %u samples. "
                                        "Current message offset is now: %u\n",
                                        __FUNCTION__, samples_to_copy,
                                        s->meta.curr_msg_off);
                        }

                        if (left_in_msg(s) != 0 && op.flush) {
                            /* We're ending this buffer early and need to
                             * flush the remaining samples by setting all
                             * samples in the messages to (0 + 0j) */
                            const unsigned int to_zero = left_in_msg(s);

                            const size_t off =
                                METADATA_HEADER_SIZE +
                                samples2bytes(s, s->meta.curr_msg_off);

                            /* If we're here, we should have already copied
                             * all requested data to the buffer */
                            assert(num_samples == samples_written);

                            memset(s->meta.curr_msg + off, 0,
                                   samples2bytes(s, to_zero));

                            log_verbose(
                                "%s: Flushed %u samples @ %u (0x%08x)\n",
                                __FUNCTION__, to_zero, s->meta.curr_msg_off,
                                off);

                            s->meta.curr_msg_off += to_zero;
                            s->meta.curr_timestamp +=
                                sync_samples_to_timestamp_delta(
                                    to_zero, s->meta.samples_per_ts);
                        }

                        if (left_in_msg(s) == 0) {
                            s->meta.msg_num++;
                            s->meta.state = SYNC_META_STATE_HEADER;

                            log_verbose("%s: Advancing to next message (%u)\n",
                                        __FUNCTION__, s->meta.msg_num);
                        }

                        if (s->meta.msg_num >= s->meta.msg_per_buf) {
                            assert(s->meta.msg_num == s->meta.msg_per_buf);

                            if (op.flush && samples_written == num_samples) {
                                /* This buffer ends the burst: tell the FPGA
                                 * reader that running dry after its last
                                 * message is intended. */
                                metadata_mark_tx_burst_end(
                                    (uint8_t *)b->buffers[b->prod_i] +
                                    (s->meta.msg_per_buf - 1) *
                                        s->meta.msg_size);
                            }

                            /* Submit buffer of samples for transmission */
                            status = advance_tx_buffer(s, b, call_start_ns,
                                                       timeout_ms);

                            s->meta.msg_num = 0;
                            s->state        = SYNC_STATE_WAIT_FOR_BUFFER;

                            /* We want to clear the flush flag if we've written
                             * all of our data, but keep it set if we have more
                             * data and need wrap around to another buffer */
                            op.flush =
                                op.flush && (samples_written != num_samples);
                        }

                        break;

                    default:
                        assert(!"Invalid state");
                        status = BLADERF_ERR_UNEXPECTED;
                }

                MUTEX_UNLOCK(&b->lock);
                break;

            case SYNC_STATE_USING_PACKET_META: /* Packet buffers w/ metadata */
                MUTEX_LOCK(&b->lock);

                buf_dest = (uint8_t *)b->buffers[b->prod_i];

                memcpy(buf_dest + METADATA_HEADER_SIZE, samples_src,
                       packet_length_bytes - METADATA_HEADER_SIZE);

                b->actual_lengths[b->prod_i] = packet_length_bytes;

                metadata_set_packet(buf_dest, 0, 0, num_samples, 0, 0);

                samples_written = num_samples;

                status = advance_tx_buffer(s, b, call_start_ns, timeout_ms);

                s->meta.msg_num = 0;
                s->state        = SYNC_STATE_WAIT_FOR_BUFFER;

                MUTEX_UNLOCK(&b->lock);
                break;

        }
    }

    if (status == 0 &&
        s->stream_config.format == BLADERF_FORMAT_SC16_Q11_META &&
        (user_meta->flags & BLADERF_META_FLAG_TX_BURST_END)) {
        s->meta.in_burst = false;
        s->meta.now      = false;
    }

out:
    MUTEX_UNLOCK(&s->lock);

    return status;
}

unsigned int sync_buf2idx(struct buffer_mgmt *b, void *addr)
{
    unsigned int i;

    for (i = 0; i < b->num_buffers; i++) {
        if (b->buffers[i] == addr) {
            return i;
        }
    }

    /* Not the start of a buffer, so look for the buffer it falls inside.
     *
     * A TX transfer that stalls part-way is resumed from where the device
     * stopped rather than from the start, so its address is the buffer base
     * plus what already went out. Matching only exact bases turns that into
     * "Buffer not found" and takes the process down with it. */
    {
        const uint8_t *want  = (const uint8_t *)addr;
        unsigned int best    = b->num_buffers;
        const uint8_t *bestp = NULL;

        for (i = 0; i < b->num_buffers; i++) {
            const uint8_t *base = (const uint8_t *)b->buffers[i];

            if (base < want && (bestp == NULL || base > bestp)) {
                bestp = base;
                best  = i;
            }
        }

        if (best < b->num_buffers) {
            return best;
        }
    }

    assert(!"Bug: Buffer not found.");

    /* Assertions are intended to always remain on. If someone turned them
     * off, do the best we can...complain loudly and clobber a buffer */
    log_critical("Bug: Buffer not found.");
    return 0;
}
