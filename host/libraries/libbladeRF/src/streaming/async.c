/*
 * This file is part of the bladeRF project:
 *   http://www.github.com/nuand/bladeRF
 *
 * Copyright (C) 2014 Nuand LLC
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
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

#include <stdint.h>
#include <stdlib.h>
#include <errno.h>
#include <limits.h>
#include <string.h>

#include "log.h"

#include "backend/usb/usb.h"

#include "async.h"
#include "metadata.h"
#include "board/board.h"
#include "helpers/timeout.h"
#include "helpers/have_cap.h"
#include "helpers/version.h"

/* Keep async RX discontinuities in the device-wide RF event history, just as
 * sync RX does. RX transfer-size faults and malformed PACKET_META framing use
 * this path; it must not be called for TX or normal stream teardown. */
void async_notify_rx_overrun(struct bladerf_stream *stream)
{
    struct bladerf *dev;

    if (stream == NULL || stream->dev == NULL ||
        (stream->layout & BLADERF_DIRECTION_MASK) != BLADERF_RX) {
        return;
    }

    dev = stream->dev;
    if (dev->board != NULL && dev->board->rx_async_stream_overrun != NULL) {
        dev->board->rx_async_stream_overrun(dev);
    }
}

static void async_notify_rx_data_withheld(struct bladerf_stream *stream,
                                          uint32_t reason)
{
    struct bladerf *dev;

    if (stream == NULL || stream->dev == NULL ||
        (stream->layout & BLADERF_DIRECTION_MASK) != BLADERF_RX) {
        return;
    }

    dev = stream->dev;
    if (dev->board != NULL && dev->board->rx_data_withheld != NULL) {
        dev->board->rx_data_withheld(dev, reason);
    }
}

/* RX backends call into this file with stream->lock held. Do not execute
 * application code under that lock: callbacks may re-enter wrapper code that
 * needs to inspect or update active stream state. */
static void *async_call_rx_callback_unlocked(
    struct bladerf_stream *stream, struct bladerf_metadata *metadata,
    void *samples, size_t num_samples)
{
    void *result;
    MUTEX_UNLOCK(&stream->lock);
    result = stream->cb(stream->dev, stream, metadata, samples, num_samples,
                        stream->user_data);
    MUTEX_LOCK(&stream->lock);
    return result;
}

void async_notify_rx_transport_failure(struct bladerf_stream *stream,
                                       uint32_t reason)
{
    struct bladerf_metadata metadata = {0};

    if (stream == NULL || stream->cb == NULL || stream->dev == NULL ||
        (stream->layout & BLADERF_DIRECTION_MASK) != BLADERF_RX) {
        return;
    }

    stream->rx_withheld_notice_active = true;
    async_notify_rx_data_withheld(stream, reason);
    async_notify_rx_overrun(stream);
    (void)async_call_rx_callback_unlocked(stream, &metadata, NULL, 0);
}

static bool async_stream_owns_buffer(const struct bladerf_stream *stream,
                                    const void *buffer)
{
    for (size_t i = 0; i < stream->num_buffers; ++i) {
        if (stream->buffers[i] == buffer) {
            return true;
        }
    }
    return false;
}

void *async_rx_process_buffer(struct bladerf_stream *stream,
                              struct bladerf_metadata *metadata,
                              void *samples,
                              size_t received_bytes)
{
    void *next_buffer;
    void *rejected_replacement = samples;
    const size_t buffer_bytes = stream != NULL
        ? async_stream_buf_bytes(stream) : 0;

    if (stream == NULL || stream->cb == NULL || samples == NULL ||
        metadata == NULL) {
        return BLADERF_STREAM_SHUTDOWN;
    }

    const bool malformed_packet_meta =
        stream->format == BLADERF_FORMAT_PACKET_META &&
        !metadata_rx_packet_payload_length_valid(
            samples, received_bytes, buffer_bytes);

    /* RX metadata is callback-scoped. Clear it on every transfer so a
     * withheld buffer cannot inherit the preceding buffer's epoch identity. */
    metadata->timestamp = 0;
    metadata->flags = 0;
    metadata->status = 0;
    metadata->actual_count = 0;
    metadata->rx_epoch_id = 0;
    metadata->rx_epoch_id_valid = 0;
    metadata->rx_clipping_flags = 0;
    memset(metadata->reserved, 0, sizeof(metadata->reserved));

    if (received_bytes > buffer_bytes || malformed_packet_meta ||
        (stream->format != BLADERF_FORMAT_PACKET_META &&
         received_bytes != buffer_bytes)) {
        const uint32_t reason = received_bytes > buffer_bytes
            || malformed_packet_meta
            ? BLADERF_RF_WITHHELD_USB_TRANSFER_ERROR
            : BLADERF_RF_WITHHELD_SHORT_TRANSFER;
        /* Publish the native reason before sync-worker bookkeeping can wake
         * a blocked sync_rx caller. Otherwise that read could return and the
         * wrapper drain the event ring before the transfer fault is appended. */
        async_notify_rx_data_withheld(stream, reason);
        async_notify_rx_overrun(stream);
        if (stream->rx_buffer_rejected != NULL) {
            rejected_replacement = stream->rx_buffer_rejected(
                stream->user_data, samples);
        }
        /* Invalid transfer lengths are individual transport faults, so every
         * occurrence gets its own event-only callback even when another
         * withholding interval is already active. */
        stream->rx_withheld_notice_active = true;
        next_buffer = async_call_rx_callback_unlocked(
            stream, metadata, NULL, 0);
    } else if (stream->dev != NULL && stream->dev->board != NULL &&
               stream->dev->board->rx_async_buffer_valid != NULL &&
               !stream->dev->board->rx_async_buffer_valid(
                   stream->dev, stream->layout, stream->format,
                   samples, received_bytes, metadata)) {
        /* Notify once when a continuous invalid-data interval begins. The
         * native event history records its reason; repeated rejected buffers
         * owned by libbladeRF can be recycled without another callback. Keep
         * calling back for caller-supplied buffers, whose ownership must be
         * returned explicitly. */
        if (stream->rx_withheld_notice_active &&
            async_stream_owns_buffer(stream, samples)) {
            if (stream->rx_buffer_rejected != NULL) {
                rejected_replacement = stream->rx_buffer_rejected(
                    stream->user_data, samples);
            }
            return rejected_replacement != NULL &&
                   rejected_replacement != BLADERF_STREAM_REUSE_BUFFER
                ? rejected_replacement : samples;
        }
        if (stream->rx_buffer_rejected != NULL) {
            rejected_replacement = stream->rx_buffer_rejected(
                stream->user_data, samples);
        }
        stream->rx_withheld_notice_active = true;
        next_buffer = async_call_rx_callback_unlocked(
            stream, metadata, NULL, 0);
    } else {
        stream->rx_withheld_notice_active = false;
        metadata->actual_count = (unsigned int)bytes_to_samples(
            stream->format, received_bytes);
        next_buffer = async_call_rx_callback_unlocked(
            stream, metadata, samples,
            bytes_to_samples(stream->format, received_bytes));
    }

    /* A concurrent stop may have changed the state while application code
     * ran. Do not let the backend resubmit a buffer into a stopped stream. */
    if (stream->state != STREAM_RUNNING) {
        return BLADERF_STREAM_SHUTDOWN;
    }

    /* A zero-sample callback is an event-only wakeup. It may return a
     * replacement buffer as usual, or use REUSE_BUFFER to recycle the
     * withheld transfer without advancing an application buffer pool. */
    if (next_buffer == BLADERF_STREAM_SHUTDOWN ||
        next_buffer == BLADERF_STREAM_NO_DATA) {
        return next_buffer;
    }
    /* A callback that normally rotates buffers may use this sentinel to
     * acknowledge that no application buffer was consumed for this wakeup. */
    if (next_buffer != BLADERF_STREAM_REUSE_BUFFER) {
        return next_buffer;
    }
    return rejected_replacement != NULL &&
           rejected_replacement != BLADERF_STREAM_REUSE_BUFFER
        ? rejected_replacement : samples;
}

bool async_tx_buffer_valid(struct bladerf_stream *stream)
{
    if (stream == NULL ||
        (stream->layout & BLADERF_DIRECTION_MASK) != BLADERF_TX ||
        stream->dev == NULL || stream->dev->board == NULL ||
        stream->dev->board->tx_async_buffer_valid == NULL) {
        return true;
    }

    return stream->dev->board->tx_async_buffer_valid(stream->dev);
}

bool async_tx_buffer_valid_now(struct bladerf_stream *stream)
{
    if (stream == NULL ||
        (stream->layout & BLADERF_DIRECTION_MASK) != BLADERF_TX ||
        stream->dev == NULL || stream->dev->board == NULL) {
        return true;
    }

    if (stream->dev->board->tx_async_buffer_valid_now != NULL) {
        return stream->dev->board->tx_async_buffer_valid_now(stream->dev);
    }

    return async_tx_buffer_valid(stream);
}

int async_tx_buffer_validate(struct bladerf_stream *stream,
                             const struct bladerf_metadata *metadata,
                             const void *buffer, size_t length)
{
    bladerf_stream_state state_before;
    uint64_t generation_before;
    int status;

    if (stream == NULL || stream->dev == NULL) {
        return BLADERF_ERR_INVAL;
    }

    if (!async_tx_buffer_valid(stream)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    if (stream->dev->board == NULL ||
        stream->dev->board->tx_async_buffer_timestamp_check == NULL) {
        return 0;
    }

    /* A blocking first-buffer validation may have waited for the initial TX
     * RFIC certificate. That positive transition can advance the admission
     * generation while async_tx_buffer_valid() is waiting, so the snapshot
     * taken by the callback before entering this helper is stale by design.
     * Anchor timestamp validation to the current generation, recheck validity
     * against it, and confirm it stayed stable across that recheck. Any later
     * revocation still changes the generation and is caught below. */
    state_before = stream->state;
    generation_before = stream->tx_admission_generation;
    if (stream->dev->board != NULL &&
        stream->dev->board->tx_async_buffer_generation != NULL) {
        generation_before =
            stream->dev->board->tx_async_buffer_generation(stream->dev);
        stream->tx_admission_generation = generation_before;
    }
    if (!async_tx_buffer_valid_now(stream)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    if (stream->dev->board != NULL &&
        stream->dev->board->tx_async_buffer_generation != NULL &&
        generation_before != stream->dev->board->tx_async_buffer_generation(
            stream->dev)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    MUTEX_UNLOCK(&stream->lock);
    status = stream->dev->board->tx_async_buffer_timestamp_check(
        stream->dev, stream->format, metadata, buffer, length);
    MUTEX_LOCK(&stream->lock);

    if (stream->state != state_before) {
        return BLADERF_ERR_ABORTED;
    }
    if (stream->dev->board->tx_async_buffer_generation != NULL &&
        generation_before != stream->dev->board->tx_async_buffer_generation(
            stream->dev)) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    return status;
}

void async_tx_buffer_generation_snapshot(struct bladerf_stream *stream)
{
    if (stream == NULL) {
        return;
    }
    stream->tx_admission_generation = 0;
    if (stream->dev != NULL &&
        stream->dev->board != NULL &&
        stream->dev->board->tx_async_buffer_generation != NULL) {
        stream->tx_admission_generation =
            stream->dev->board->tx_async_buffer_generation(stream->dev);
    }
}

bool async_tx_buffer_generation_matches(struct bladerf_stream *stream)
{
    if (stream == NULL ||
        (stream->layout & BLADERF_DIRECTION_MASK) != BLADERF_TX ||
        stream->dev == NULL || stream->dev->board == NULL ||
        stream->dev->board->tx_async_buffer_generation == NULL) {
        return true;
    }

    return stream->tx_admission_generation ==
        stream->dev->board->tx_async_buffer_generation(stream->dev);
}

bool async_tx_buffer_generation_is_current(struct bladerf_stream *stream,
                                           uint64_t generation)
{
    if (stream == NULL ||
        (stream->layout & BLADERF_DIRECTION_MASK) != BLADERF_TX ||
        stream->dev == NULL || stream->dev->board == NULL ||
        stream->dev->board->tx_async_buffer_generation == NULL) {
        return true;
    }
    return generation ==
        stream->dev->board->tx_async_buffer_generation(stream->dev);
}

void async_tx_buffer_submission_cancelled(struct bladerf_stream *stream)
{
    if (stream != NULL) {
        stream->tx_admission_generation = 0;
    }
}

void async_tx_buffer_submitted(struct bladerf_stream *stream,
                               uint64_t generation)
{
    if (stream == NULL) {
        return;
    }
    if (stream->dev != NULL && stream->dev->board != NULL &&
        stream->dev->board->tx_async_buffer_submitted != NULL) {
        stream->dev->board->tx_async_buffer_submitted(
            stream->dev, generation);
    }
}

int async_tx_submit_lease_acquire(struct bladerf_stream *stream,
                                  uint64_t generation)
{
    if (stream == NULL || stream->dev == NULL || stream->dev->board == NULL ||
        stream->dev->board->tx_async_submit_lease_acquire == NULL) {
        return 0;
    }
    return stream->dev->board->tx_async_submit_lease_acquire(
        stream->dev, generation);
}

void async_tx_submit_lease_release(struct bladerf_stream *stream)
{
    if (stream != NULL && stream->dev != NULL && stream->dev->board != NULL &&
        stream->dev->board->tx_async_submit_lease_release != NULL) {
        stream->dev->board->tx_async_submit_lease_release(stream->dev);
    }
}

int async_request_stream_shutdown(struct bladerf_stream *stream)
{
    int status = 0;

    if (stream == NULL) {
        return BLADERF_ERR_INVAL;
    }

    MUTEX_LOCK(&stream->lock);
    if (stream->state == STREAM_RUNNING ||
        stream->state == STREAM_SHUTTING_DOWN) {
        stream->shutdown_requested = true;
        stream->state = STREAM_SHUTTING_DOWN;
        if (stream->dev->backend->shutdown_stream == NULL) {
            status = BLADERF_ERR_UNSUPPORTED;
        } else {
            status = stream->dev->backend->shutdown_stream(stream);
        }
    }
    MUTEX_UNLOCK(&stream->lock);
    return status;
}

int async_tx_packet_meta_transfer_length(
    struct bladerf_stream *stream, const struct bladerf_metadata *metadata,
    size_t *length_bytes)
{
    if (stream == NULL || metadata == NULL || length_bytes == NULL ||
        stream->format != BLADERF_FORMAT_PACKET_META ||
        (stream->layout & BLADERF_DIRECTION_MASK) != BLADERF_TX) {
        return BLADERF_ERR_INVAL;
    }

    return metadata_tx_packet_length_bytes(async_stream_buf_bytes(stream),
                                           metadata->actual_count,
                                           length_bytes)
        ? 0 : BLADERF_ERR_CALLBACK;
}

void async_notify_tx_transport_failure(struct bladerf_stream *stream,
                                       int error_code)
{
    if (stream == NULL || stream->dev == NULL ||
        (stream->layout & BLADERF_DIRECTION_MASK) != BLADERF_TX ||
        stream->dev->board == NULL ||
        stream->dev->board->tx_async_transport_failure == NULL ||
        error_code == 0) {
        return;
    }

    stream->dev->board->tx_async_transport_failure(stream->dev, error_code);
}

/* Kernel default for /sys/module/usbcore/parameters/usbfs_memory_mb.
 * Used when the sysfs entry cannot be read (non-Linux, restricted /sys). */
#define USBFS_MEMORY_MB_DEFAULT 16

/* Reserve part of the budget for other users of the bus: the limit is
 * per-host, not per-device, and a bladeRF is rarely alone on it. */
/**
 * Verify that a stream configuration fits in the kernel's usbfs memory
 * budget. Each in-flight transfer is pinned for its lifetime, so a stream
 * needs num_transfers * buffer_size_bytes of it simultaneously.
 *
 * @return 0 if the configuration fits, BLADERF_ERR_INVAL otherwise.
 */
static int usbfs_budget_check(size_t num_transfers, size_t buffer_size_bytes)
{
    size_t limit_mb = USBFS_MEMORY_MB_DEFAULT;
    size_t needed, budget;

#if BLADERF_OS_LINUX
    FILE *f = fopen("/sys/module/usbcore/parameters/usbfs_memory_mb", "r");
    if (f != NULL) {
        unsigned int v = 0;
        if (fscanf(f, "%u", &v) == 1 && v > 0) {
            limit_mb = v;
        }
        fclose(f);
    }
#endif

    if (buffer_size_bytes == 0 ||
        num_transfers > SIZE_MAX / buffer_size_bytes) {
        return BLADERF_ERR_INVAL;
    }
    needed = num_transfers * buffer_size_bytes;

    const size_t bytes_per_mb = 1024u * 1024u;
    const size_t limit_bytes = limit_mb > SIZE_MAX / bytes_per_mb
        ? SIZE_MAX : limit_mb * bytes_per_mb;
    budget = limit_bytes - limit_bytes / 10;

    if (needed > budget) {
        size_t max_transfers = budget / buffer_size_bytes;

        log_error("Stream needs %zu MiB of in-flight USB buffers "
                  "(%zu transfers x %zu bytes), but usbfs_memory_mb is %zu. "
                  "Use at most %zu transfers, or raise the limit with "
                  "'echo <MiB> > /sys/module/usbcore/parameters/"
                  "usbfs_memory_mb'.\n",
                  needed / (1024 * 1024), num_transfers, buffer_size_bytes,
                  limit_mb, max_transfers);
        return BLADERF_ERR_INVAL;
    }

    return 0;
}

int async_init_stream(struct bladerf_stream **stream,
                      struct bladerf *dev,
                      bladerf_stream_cb callback,
                      void ***buffers,
                      size_t num_buffers,
                      bladerf_format format,
                      size_t samples_per_buffer,
                      size_t num_transfers,
                      void *user_data)
{
    struct bladerf_stream *lstream = NULL;
    size_t buffer_size_bytes;
    size_t bytes_per_sample;
    size_t gpif_buffer_size = USB_MSG_SIZE_SS;
    struct bladerf_version fx3_version = FW_LARGER_BUFFER_VERSION;
    size_t i;
    int status = 0;
    bool mutex_initialized = false;
    bool can_submit_initialized = false;
    bool stream_started_initialized = false;

    if (stream == NULL || dev == NULL || callback == NULL ||
        num_buffers == 0 || num_transfers == 0 ||
        num_transfers > num_buffers) {
        return BLADERF_ERR_INVAL;
    }
    *stream = NULL;
    if (buffers != NULL) {
        *buffers = NULL;
    }

    switch (format) {
        case BLADERF_FORMAT_SC8_Q7:
        case BLADERF_FORMAT_SC8_Q7_META:
            bytes_per_sample = 2;
            break;
        case BLADERF_FORMAT_SC16_Q11:
        case BLADERF_FORMAT_SC16_Q11_META:
        case BLADERF_FORMAT_PACKET_META:
            bytes_per_sample = 4;
            break;
        case BLADERF_FORMAT_SC16_Q11_PACKED:
        default:
            return BLADERF_ERR_INVAL;
    }

    if (samples_per_buffer == 0 ||
        samples_per_buffer > SIZE_MAX / bytes_per_sample ||
        samples_per_buffer > (size_t)INT_MAX / bytes_per_sample) {
        return BLADERF_ERR_INVAL;
    }
    buffer_size_bytes = samples_per_buffer * bytes_per_sample;

    if (dev->board == NULL || dev->board->get_fw_version == NULL ||
        dev->board->get_capabilities == NULL || dev->backend == NULL ||
        dev->backend->init_stream == NULL ||
        dev->backend->deinit_stream == NULL) {
        return BLADERF_ERR_UNSUPPORTED;
    }

    /* Reject image/firmware formats before allocating the stream object and
     * its synchronization primitives. Every error path below then has one
     * unambiguous ownership cleanup. */
    if (format == BLADERF_FORMAT_PACKET_META &&
        (!have_cap_dev(dev, BLADERF_CAP_FW_SHORT_PACKET) ||
         !have_cap_dev(dev, BLADERF_CAP_FPGA_PACKET_META))) {
        return BLADERF_ERR_UNSUPPORTED;
    }
    if ((format == BLADERF_FORMAT_SC8_Q7 ||
         format == BLADERF_FORMAT_SC8_Q7_META) &&
        !have_cap_dev(dev, BLADERF_CAP_FPGA_8BIT_SAMPLES)) {
        return BLADERF_ERR_UNSUPPORTED;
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

    if (buffer_size_bytes < gpif_buffer_size || buffer_size_bytes % gpif_buffer_size != 0) {
        log_error("Samples_per_buffer must be multiples of %u\n",
                  bytes_to_samples(format, gpif_buffer_size));
        return BLADERF_ERR_INVAL;
    }

    /* Reject configurations that cannot fit in the kernel's usbfs memory
     * budget. Every in-flight transfer is pinned by the kernel, so the
     * stream needs num_transfers * buffer_size_bytes available at once.
     *
     * Without this check the failure is reported far from its cause:
     * bladerf_sync_config() succeeds, submit_transfer() then fails
     * asynchronously with LIBUSB_ERROR_NO_MEM, and the caller only sees
     * BLADERF_ERR_MEM from the first bladerf_sync_rx().
     */
    status = usbfs_budget_check(num_transfers, buffer_size_bytes);
    if (status != 0) {
        return status;
    }

    /* Create a stream and populate it with the appropriate information */
    lstream = malloc(sizeof(struct bladerf_stream));

    if (!lstream) {
        return BLADERF_ERR_MEM;
    }

    memset(lstream, 0, sizeof(*lstream));
    status = MUTEX_INIT(&lstream->lock);
    if (status != THREAD_SUCCESS) {
        status = BLADERF_ERR_UNEXPECTED;
        goto cleanup;
    }
    mutex_initialized = true;

    if (COND_INIT(&lstream->can_submit_buffer) != THREAD_SUCCESS) {
        status = BLADERF_ERR_UNEXPECTED;
        goto cleanup;
    }
    can_submit_initialized = true;

    if (COND_INIT(&lstream->stream_started) != THREAD_SUCCESS) {
        status = BLADERF_ERR_UNEXPECTED;
        goto cleanup;
    }
    stream_started_initialized = true;

    lstream->dev = dev;
    lstream->error_code = 0;
    lstream->state = STREAM_IDLE;
    lstream->samples_per_buffer = samples_per_buffer;
    lstream->num_buffers = num_buffers;
    lstream->format = format;
    lstream->transfer_timeout = BULK_TIMEOUT_MS;
    lstream->cb = callback;
    lstream->user_data = user_data;
    lstream->buffers = NULL;

    if (!status) {
        lstream->buffers = calloc(num_buffers, sizeof(lstream->buffers[0]));
        if (lstream->buffers) {
            for (i = 0; i < num_buffers && !status; i++) {
                lstream->buffers[i] = calloc(1, buffer_size_bytes);
                if (!lstream->buffers[i]) {
                    status = BLADERF_ERR_MEM;
                }
            }
        } else {
            status = BLADERF_ERR_MEM;
        }
    }

    if (status != 0) {
        goto cleanup;
    } else {
        /* Perform any backend-specific stream initialization */
        status = dev->backend->init_stream(lstream, num_transfers);

        if (status != 0) {
            async_deinit_stream(lstream);
        } else {
            /* Update the caller's pointers */
            *stream = lstream;

            if (buffers) {
                *buffers = lstream->buffers;
            }
        }
    }

    return status;

cleanup:
    if (lstream != NULL) {
        if (lstream->buffers != NULL) {
            for (i = 0; i < num_buffers; ++i) {
                free(lstream->buffers[i]);
            }
            free(lstream->buffers);
        }
        if (stream_started_initialized) {
            COND_DESTROY(&lstream->stream_started);
        }
        if (can_submit_initialized) {
            COND_DESTROY(&lstream->can_submit_buffer);
        }
        if (mutex_initialized) {
            MUTEX_DESTROY(&lstream->lock);
        }
        free(lstream);
    }
    return status;
}

int async_set_transfer_timeout(struct bladerf_stream *stream,
                               unsigned int transfer_timeout_ms)
{
    MUTEX_LOCK(&stream->lock);
    stream->transfer_timeout = transfer_timeout_ms;
    MUTEX_UNLOCK(&stream->lock);

    return 0;
}

int async_get_transfer_timeout(struct bladerf_stream *stream,
                               unsigned int *transfer_timeout_ms)
{
    MUTEX_LOCK(&stream->lock);
    *transfer_timeout_ms = stream->transfer_timeout;
    MUTEX_UNLOCK(&stream->lock);

    return 0;
}

int async_wait_initial_submission(struct bladerf_stream *stream,
                                  unsigned int timeout_ms)
{
    int status = 0;
    uint64_t start_ns = 0;

    if (bladerf_monotonic_now_ns(&start_ns) != 0) {
        return BLADERF_ERR_UNEXPECTED;
    }

    MUTEX_LOCK(&stream->lock);
    /* The flag is cleared when the worker accepts START and set by the
     * backend after its initial submissions, or by async_run_stream() when
     * the run ends without them; stream->state cannot serve here because it
     * still reads DONE between the START request and the new run. */
    while (!stream->initial_set_submitted) {
        unsigned int remaining_ms;

        if (bladerf_timeout_remaining_ms(start_ns, timeout_ms,
                                         &remaining_ms) != 0) {
            status = BLADERF_ERR_TIMEOUT;
            break;
        }
        (void)COND_TIMED_WAIT(&stream->stream_started, &stream->lock,
                              remaining_ms);
    }
    MUTEX_UNLOCK(&stream->lock);

    return status;
}

int async_run_stream(struct bladerf_stream *stream, bladerf_channel_layout layout)
{
    int status;
    int stream_error;
    bool shutdown_requested;
    struct bladerf *dev = stream->dev;

    MUTEX_LOCK(&stream->lock);
    if (stream->deinit_requested) {
        stream->initial_set_submitted = true;
        COND_BROADCAST(&stream->stream_started);
        MUTEX_UNLOCK(&stream->lock);
        return BLADERF_ERR_ABORTED;
    }
    stream->layout = layout;
    /* error_code belongs to this run. Sync workers may restart the same
     * backend stream after a terminal transfer error; carry no stale result
     * into that new run. */
    stream->error_code = 0;
    stream->shutdown_requested = false;
    stream->state = STREAM_RUNNING;
    stream->initial_set_submitted = false;
    stream->tx_buffer_rejected = NULL;
    stream->rx_withheld_notice_active = false;
    COND_SIGNAL(&stream->stream_started);
    MUTEX_UNLOCK(&stream->lock);

    status = dev->backend->stream(stream, layout);

    MUTEX_LOCK(&stream->lock);
    /* A run that is over has nothing left to submit: release any waiter. */
    stream->initial_set_submitted = true;
    COND_BROADCAST(&stream->stream_started);
    shutdown_requested = stream->shutdown_requested;
    stream_error = stream->error_code;
    MUTEX_UNLOCK(&stream->lock);

    /* Backend cancellation can make its blocking event call return an
     * interruption/timeout even though every transfer drained as requested.
     * Treat that as a clean stop only when no independent stream error was
     * recorded. */
    if (shutdown_requested && stream_error == 0) {
        status = 0;
    }

    if ((layout & BLADERF_DIRECTION_MASK) == BLADERF_TX) {
        int tx_status = status == 0 ? stream_error : status;
        if (tx_status != 0 && tx_status != BLADERF_ERR_WOULD_BLOCK &&
            tx_status != BLADERF_ERR_CALLBACK &&
            tx_status != BLADERF_ERR_TIME_PAST) {
            async_notify_tx_transport_failure(stream, tx_status);
        }
    }

    /* Return the error snapshot captured under stream->lock above. Reading
     * stream->error_code here races with a concurrent stop or a subsequent
     * run reusing this stream object, and can report that other operation's
     * result instead of the run that just completed. */
    return status == 0 ? stream_error : status;
}

int async_submit_stream_buffer(struct bladerf_stream *stream,
                               void *buffer, size_t *length,
                               unsigned int timeout_ms,
                               bool nonblock)
{
    int status = 0;
    uint64_t start_ns = 0;
    uint64_t tx_admission_generation = 0;
    unsigned int backend_timeout_ms = timeout_ms;

    if (stream == NULL || length == NULL) {
        return BLADERF_ERR_INVAL;
    }

    if (timeout_ms != 0 &&
        bladerf_monotonic_now_ns(&start_ns) != 0) {
        return BLADERF_ERR_UNEXPECTED;
    }

    MUTEX_LOCK(&stream->lock);

    if (buffer != BLADERF_STREAM_SHUTDOWN &&
        (stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX) {
        async_tx_buffer_generation_snapshot(stream);
        tx_admission_generation = stream->tx_admission_generation;
    }

    if (buffer != BLADERF_STREAM_SHUTDOWN) {
        const bool tx_validity_waited = !async_tx_buffer_valid_now(stream);
        status = nonblock
            ? (tx_validity_waited ? BLADERF_ERR_WOULD_BLOCK : 0)
            : async_tx_buffer_validate(stream, NULL, buffer, *length);
        if (status != 0) {
            goto error;
        }
    }

    if (buffer != BLADERF_STREAM_SHUTDOWN) {
        while (stream->state != STREAM_RUNNING) {
            /* The non-blocking API promises to return when submission would
             * have to wait. This includes waiting for the stream worker to
             * start, not only waiting for a backend transfer slot. */
            if (nonblock) {
                status = BLADERF_ERR_WOULD_BLOCK;
                goto error;
            }

            log_debug("Buffer submitted while stream's not running. "
                    "Waiting for stream to start.\n");

            if (timeout_ms == 0) {
                status = COND_WAIT(&stream->stream_started,
                                           &stream->lock);
            } else {
                unsigned int remaining_ms;
                status = bladerf_timeout_remaining_ms(
                    start_ns, timeout_ms, &remaining_ms);
                if (status == 0) {
                    status = COND_TIMED_WAIT(&stream->stream_started,
                                             &stream->lock, remaining_ms);
                }
            }

            if (status == THREAD_TIMEOUT) {
                if (stream->state == STREAM_RUNNING) {
                    status = 0;
                } else {
                    status = BLADERF_ERR_TIMEOUT;
                    log_warning("%s: %u ms timeout expired",
                              __FUNCTION__, timeout_ms);
                    goto error;
                }
            } else if (status == BLADERF_ERR_TIMEOUT) {
                goto error;
            } else if (status != 0) {
                status = BLADERF_ERR_UNEXPECTED;
                goto error;
            }
        }
    }

    if (buffer != BLADERF_STREAM_SHUTDOWN) {
        if (nonblock) {
            if (!async_tx_buffer_valid_now(stream)) {
                status = BLADERF_ERR_WOULD_BLOCK;
                goto error;
            }
        } else {
            status = async_tx_buffer_validate(
                stream, NULL, buffer, *length);
            if (status != 0) {
                goto error;
            }
        }
    }

    if (buffer != BLADERF_STREAM_SHUTDOWN && timeout_ms != 0) {
        status = bladerf_timeout_remaining_ms(start_ns, timeout_ms,
                                              &backend_timeout_ms);
        if (status != 0) {
            goto error;
        }
    }

    if (buffer != BLADERF_STREAM_SHUTDOWN &&
        (stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX &&
        stream->dev->board != NULL &&
        stream->dev->board->tx_async_buffer_generation != NULL &&
        tx_admission_generation !=
            stream->dev->board->tx_async_buffer_generation(stream->dev)) {
        status = BLADERF_ERR_WOULD_BLOCK;
        goto error;
    }

    status = stream->dev->backend->submit_stream_buffer(stream, buffer,
                                           length, backend_timeout_ms,
                                           nonblock,
                                           tx_admission_generation);
    async_tx_buffer_submission_cancelled(stream);
    if (status != 0 && status != BLADERF_ERR_WOULD_BLOCK &&
        status != BLADERF_ERR_TIMEOUT && status != BLADERF_ERR_ABORTED) {
        async_notify_tx_transport_failure(stream, status);
    }

error:
    if (stream != NULL &&
        (stream->layout & BLADERF_DIRECTION_MASK) == BLADERF_TX) {
        async_tx_buffer_submission_cancelled(stream);
    }
    MUTEX_UNLOCK(&stream->lock);
    return status;
}

void async_deinit_stream(struct bladerf_stream *stream)
{
    int status;
    size_t i;
    unsigned int wait_seconds = 0;
    bladerf_stream_state state;
    bool terminal;

    if (!stream) {
        log_debug("%s called with NULL stream\n", __FUNCTION__);
        return;
    }

    MUTEX_LOCK(&stream->lock);
    stream->deinit_requested = true;
    MUTEX_UNLOCK(&stream->lock);

    /* Public async streams may still be running when their owner deinitializes
     * them. Request backend cancellation here as well as from sync-worker
     * teardown, then wait until callbacks and transfer storage are drained. */
    status = async_request_stream_shutdown(stream);
    if (status != 0) {
        log_warning("Failed to request async stream shutdown: %s\n",
                    bladerf_strerror(status));
    }

    do {
        MUTEX_LOCK(&stream->lock);
        state = stream->state;
        terminal = (state == STREAM_DONE || state == STREAM_IDLE) &&
                   stream->active_stream_calls == 0;
        MUTEX_UNLOCK(&stream->lock);

        if (terminal) {
            break;
        }

        if ((wait_seconds % 5) == 0) {
            log_warning("async_deinit_stream: waiting for terminal state=%d stream=%p (%u s)\n",
                      (int)state, (void *)stream, wait_seconds);
        }
        log_verbose( "Stream not done...\n" );
        usleep(1000000);
        ++wait_seconds;
    } while (!terminal);

    /* Free up the backend data */
    stream->dev->backend->deinit_stream(stream);

    COND_DESTROY(&stream->stream_started);
    COND_DESTROY(&stream->can_submit_buffer);
    MUTEX_DESTROY(&stream->lock);

    /* Free up the buffers */
    for (i = 0; i < stream->num_buffers; i++) {
        free(stream->buffers[i]);
    }

    /* Free up the pointer to the buffers */
    free(stream->buffers);

    /* Free up the stream itself */
    free(stream);
}
