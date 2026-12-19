/*
 * This file is part of the bladeRF project:
 *   http://www.github.com/nuand/bladeRF
 *
 * Copyright (C) 2015 Nuand LLC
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

#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>
#include <time.h>

#if !BLADERF_OS_WINDOWS
#include <unistd.h>
#endif

#include "log.h"
#include "conversions.h"

#include "usb.h"
#include "nios_access.h"
#include "nios_completion_policy.h"
#include "nios_transaction.h"
#include "nios_deadline_policy.h"
#include "nios_pkt_formats.h"

/* Untagged NOW retains the legacy synchronous API while NIOS yields through
 * the retained profile/PLL/TXQ worker. The TXQ source permits 35 calibration
 * starts; UG-570's 94,464 CLKRF cycles per TX channel and the locally derived
 * minimum CLKRF give about 3.22 s of calibration wait. Keep its existing
 * 120 s failure watchdog until whole-command/service-gap bounds close. RX
 * has no TXQ phase; its 18-step profile upload has a conservative 540 ms
 * adapter-only bound (18 writes × 10 ms acquire + transfer + release), so
 * use a separate 5 s watchdog for the remaining recall/readback and transport
 * work. Neither timeout establishes success; ordinary peripheral operations
 * retain 250 ms.
 */
#define NIOS_RETUNE2_LEGACY_RX_RESPONSE_TIMEOUT_MS 5000u
#define NIOS_RETUNE2_LEGACY_TX_RESPONSE_TIMEOUT_MS 120000u

#include "board/board.h"
#include "helpers/have_cap.h"
#include "helpers/version.h"
#include "helpers/timeout.h"

#if 0
static void print_buf(const char *msg, const uint8_t *buf, size_t len)
{
    size_t i;
    if (msg != NULL) {
        fputs(msg, stderr);
    }

    for (i = 0; i < len; i++) {
        fprintf(stderr, " %02x", buf[i]);
    }

    fputc('\n', stderr);
}
#else
#define print_buf(msg, data, len) do {} while(0)
#endif

static uint64_t monotonic_ns(void)
{
    uint64_t now_ns = 0;
    (void)bladerf_monotonic_now_ns(&now_ns);
    return now_ns;
}

struct nios_trace_context {
    struct bladerf *dev;
    bool enabled;
};

static void nios_trace_out_complete(void *context)
{
    struct nios_trace_context *trace = context;
    if (trace->enabled) {
        trace->dev->nios_retune_trace.usb_out_done_ns = monotonic_ns();
    }
}

/* Buf is assumed to be NIOS_PKT_LEN bytes */
static int nios_access_with_response_timeout(struct bladerf *dev, uint8_t *buf,
                                             uint32_t response_timeout_ms)
{
    struct bladerf_usb *usb = dev->backend_data;
    uint8_t request[NIOS_PKT_LEN];
    int status;
    const bool trace_retune2 = buf[0] == NIOS_PKT_RETUNE2_MAGIC;
    uint64_t transfer_started_ns = 0;
    uint64_t transfer_out_done_ns = 0;
    struct nios_trace_context trace = { dev, trace_retune2 };
    enum nios_transaction_stage stage;

    if (trace_retune2) {
        transfer_started_ns = monotonic_ns();
        dev->nios_retune_trace.request_begin_ns = transfer_started_ns;
        dev->nios_retune_trace.usb_out_done_ns = 0;
        dev->nios_retune_trace.response_done_ns = 0;
        dev->nios_retune_trace.status = 0;
        dev->nios_retune_trace.device_failure_stage =
            NIOS_PKT_RETUNE2_FAILURE_NONE;
        dev->nios_retune_trace.retune2_terminal_unknown = false;
        dev->nios_retune_trace.valid = true;
    }

    memcpy(request, buf, sizeof(request));

    print_buf("NIOS II REQ:", buf, NIOS_PKT_LEN);

    status = nios_usb_transaction(usb, buf, NIOS_PKT_LEN,
                                  response_timeout_ms,
                                  nios_trace_out_complete, &trace, &stage);
    if (status != 0) {
        log_debug("NIOS USB transaction failed at stage %u (status=%d)\n",
                  (unsigned int)stage, status);
        if (stage == NIOS_TRANSACTION_RESPONSE_MISMATCH) {
            size_t i;
            log_debug("NIOS response mismatch request/response:");
            for (i = 0; i < NIOS_PKT_LEN; i++) {
                log_debug(" %02x/%02x", request[i], buf[i]);
            }
            log_debug("\n");
        }
        if (stage == NIOS_TRANSACTION_DESYNCHRONIZED) {
            log_error("NIOS request channel is desynchronized; reopen the device\n");
        } else if (stage == NIOS_TRANSACTION_RESPONSE_MISMATCH) {
            log_error("NIOS response identity did not match the request; "
                      "reopen the device\n");
        } else if (stage == NIOS_TRANSACTION_OUT_FAILED) {
            log_error("Failed to send NIOS II request: %s\n", bladerf_strerror(status));
        } else {
            log_error("Failed to receive NIOS II response: %s\n", bladerf_strerror(status));
        }
    }

    if (trace_retune2) {
        const uint64_t transfer_done_ns = monotonic_ns();
        transfer_out_done_ns = dev->nios_retune_trace.usb_out_done_ns;
        dev->nios_retune_trace.response_done_ns = transfer_done_ns;
        dev->nios_retune_trace.status = status;
        if (transfer_out_done_ns >= transfer_started_ns) {
            log_debug("NIOS retune2 USB OUT=%" PRIu64 " us IN=%" PRIu64
                      " us total=%" PRIu64 " us\n",
                      (transfer_out_done_ns - transfer_started_ns) / 1000ULL,
                      (transfer_done_ns - transfer_out_done_ns) / 1000ULL,
                      (transfer_done_ns - transfer_started_ns) / 1000ULL);
        } else {
            log_debug("NIOS retune2 USB transaction failed before OUT completed\n");
        }
    }

    print_buf("NIOS II res:", buf, NIOS_PKT_LEN);

    return status;
}

static int nios_access(struct bladerf *dev, uint8_t *buf)
{
    return nios_access_with_response_timeout(
        dev, buf, PERIPHERAL_TIMEOUT_MS);
}

static int nios_8x8_read(struct bladerf *dev, uint8_t id,
                         uint8_t addr, uint8_t *data)
{
    int status;
    uint8_t buf[NIOS_PKT_LEN];
    bool success;

    if (data == NULL) {
        return BLADERF_ERR_INVAL;
    }
    *data = 0;

    nios_pkt_8x8_pack(buf, id, false, addr, 0);

    status = nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_8x8_resp_unpack(buf, NULL, NULL, NULL, data, &success);

    if (success) {
        return 0;
    } else {
        log_debug("%s: response packet reported failure.\n", __FUNCTION__);
        *data = 0;
        return BLADERF_ERR_FPGA_OP;
    }
}

static int nios_8x8_write(struct bladerf *dev, uint8_t id,
                          uint8_t addr, uint8_t data)
{
    int status;
    uint8_t buf[NIOS_PKT_LEN];
    bool success;

    nios_pkt_8x8_pack(buf, id, true, addr, data);

    status = nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_8x8_resp_unpack(buf, NULL, NULL, NULL, NULL, &success);

    if (success) {
        return 0;
    } else {
        log_debug("%s: response packet reported failure.\n", __FUNCTION__);
        return BLADERF_ERR_FPGA_OP;
    }
}

static int nios_8x16_read(struct bladerf *dev, uint8_t id,
                          uint8_t addr, uint16_t *data)
{
    int status;
    uint8_t buf[NIOS_PKT_LEN];
    bool success;
    uint16_t tmp;

    if (data == NULL) {
        return BLADERF_ERR_INVAL;
    }
    *data = 0;

    nios_pkt_8x16_pack(buf, id, false, addr, 0);

    status = nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_8x16_resp_unpack(buf, NULL, NULL, NULL, &tmp, &success);

    if (success) {
        *data = tmp;
        return 0;
    } else {
        *data = 0;
        log_debug("%s: response packet reported failure.\n", __FUNCTION__);
        return BLADERF_ERR_FPGA_OP;
    }
}

/* BUSY means NIOS rejected the write unexecuted; bound the retries. */
#define NIOS_8X16_BUSY_RETRY_NS 1000000000ULL

static int nios_8x16_write(struct bladerf *dev, uint8_t id,
                           uint8_t addr, uint16_t data)
{
    int status;
    uint8_t buf[NIOS_PKT_LEN];
    bool success;
    uint64_t now_ns = 0;
    uint64_t deadline_ns;
    bool expired = false;

    status = bladerf_monotonic_now_ns(&now_ns);
    if (!nios_deadline_start(status, now_ns, NIOS_8X16_BUSY_RETRY_NS,
                             &deadline_ns)) {
        return BLADERF_ERR_UNEXPECTED;
    }
    while (true) {
        nios_pkt_8x16_pack(buf, id, true, addr, data);

        status = nios_access(dev, buf);
        if (status != 0) {
            return status;
        }

        nios_pkt_8x16_resp_unpack(buf, NULL, NULL, NULL, NULL, &success);

        if ((buf[NIOS_PKT_8x16_IDX_FLAGS] &
             NIOS_PKT_8x16_FLAG_BUSY) != 0) {
            /* NIOS explicitly rejected this request before executing it, so
             * retrying the same peripheral write cannot duplicate a side
             * effect. */
            status = bladerf_monotonic_now_ns(&now_ns);
            if (!nios_deadline_check(status, now_ns, deadline_ns, &expired)) {
                return BLADERF_ERR_UNEXPECTED;
            }
            if (expired) {
                log_debug("%s: peripheral BUSY past deadline.\n",
                          __FUNCTION__);
                return BLADERF_ERR_TIMEOUT;
            }
            usleep(120);
            continue;
        }

        if (success) {
            return 0;
        }

        log_debug("%s: response packet reported failure.\n", __FUNCTION__);
        return BLADERF_ERR_FPGA_OP;
    }
}

static void log_debug_8x32_pkt(const uint8_t *buf) {
    if (buf == NULL) {
        log_debug("Failed to log packet: packet buffer is NULL\n");
        return;
    }

    uint8_t target_id;
    bool write;
    uint8_t addr;
    uint32_t data;
    bool success;

    nios_pkt_8x32_resp_unpack(buf, &target_id, &write, &addr, &data, &success);

    const char *operation = write ? "Write" : "Read";
    const char *status = success ? "Success" : "Failure";

    log_debug("Packet Magic:      0x%02x\n", buf[NIOS_PKT_8x32_IDX_MAGIC]);
    log_debug("Packet Target:     %s\n", target2str(target_id));
    log_debug("Packet Operation:  %s\n", operation);
    log_debug("Packet Address:    0x%02x\n", addr);
    log_debug("Packet Data:       0x%08x\n", data);
    log_debug("Packet Status:     %s\n", status);
}

static int nios_8x32_read(struct bladerf *dev, uint8_t id,
                          uint8_t addr, uint32_t *data)
{
    int status;
    uint8_t buf[NIOS_PKT_LEN];
    bool success;

    if (data == NULL) {
        return BLADERF_ERR_INVAL;
    }
    *data = 0;

    nios_pkt_8x32_pack(buf, id, false, addr, 0);

    status = nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_8x32_resp_unpack(buf, NULL, NULL, NULL, data, &success);

    if (success) {
        return 0;
    } else {
        *data = 0;
        log_debug("%s: response packet reported failure.\n", __FUNCTION__);
        log_debug_8x32_pkt(buf);
        return BLADERF_ERR_FPGA_OP;
    }
}

static int nios_8x32_write(struct bladerf *dev, uint8_t id,
                           uint8_t addr, uint32_t data)
{
    int status;
    uint8_t buf[NIOS_PKT_LEN];
    bool success;

    nios_pkt_8x32_pack(buf, id, true, addr, data);

    status = nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_8x32_resp_unpack(buf, NULL, NULL, NULL, NULL, &success);

    if (success) {
        return 0;
    } else {
        log_debug("%s: response packet reported failure.\n", __FUNCTION__);
        log_debug_8x32_pkt(buf);
        return BLADERF_ERR_FPGA_OP;
    }
}

/* NIOS services requests from its main loop. A full AD9361 initialization
 * and other RFIC writes are queued, then their ADI callback executes
 * synchronously in deferred work. FPGA protocol 0.18.0 tags RFIC writes so a
 * late queue-acceptance reply can be correlated after an IN timeout; actual
 * operation completion still comes from the queue retirement/status record.
 * This response watchdog reports transport failure only and never certifies
 * RF state or IQ validity. */
static int nios_rfic_access_wait_response(struct bladerf *dev, uint8_t *buf)
{
    struct bladerf_usb *usb = dev->backend_data;
    int status;

    print_buf("NIOS II REQ:", buf, NIOS_PKT_LEN);
    status = nios_usb_transaction(usb, buf, NIOS_PKT_LEN,
                                  NIOS_RFIC_RESPONSE_TIMEOUT_MS, NULL, NULL,
                                  NULL);

    print_buf("NIOS II res:", buf, NIOS_PKT_LEN);
    return status;
}

static int nios_16x64_read(struct bladerf *dev,
                           uint8_t id,
                           uint16_t addr,
                           uint64_t *data)
{
    int status;
    uint8_t buf[NIOS_PKT_LEN];
    bool success;

    if (data == NULL) {
        return BLADERF_ERR_INVAL;
    }
    /* A missing/late NIOS response must not leave a previous RFIC register
     * value in the caller's output slot. */
    *data = 0;

    nios_pkt_16x64_pack(buf, id, false, addr, 0);

    /* Wait for the response without retransmitting the command. */
    if (NIOS_PKT_16x64_TARGET_RFIC == id) {
        status = nios_rfic_access_wait_response(dev, buf);
    } else {
        status = nios_access(dev, buf);
    }

    if (status != 0) {
        return status;
    }

    nios_pkt_16x64_resp_unpack(buf, NULL, NULL, NULL, data, &success);

    if (success) {
        return 0;
    } else {
        log_error("16x64 read was rejected (target=0x%02x, address=0x%04x, response=0x%016" PRIx64 ")\n",
                  id, addr, *data);
        *data = 0;
        log_debug("%s: response packet reported failure.\n", __FUNCTION__);
        return BLADERF_ERR_FPGA_OP;
    }
}

static int nios_16x64_write_with_transaction_id(struct bladerf *dev,
                                                uint8_t id,
                                                uint16_t addr,
                                                uint64_t data,
                                                uint16_t transaction_id)
{
    int status;
    uint8_t buf[NIOS_PKT_LEN];
    uint64_t response_data = 0;
    bool success;

    nios_pkt_16x64_pack_with_transaction_id(
        buf, id, true, addr, data, transaction_id);

    /* A timed-out response leaves command execution uncertain. Do not
     * retransmit a potentially non-idempotent RFIC command. */
    if (NIOS_PKT_16x64_TARGET_RFIC == id) {
        status = nios_rfic_access_wait_response(dev, buf);
    } else {
        status = nios_access(dev, buf);
    }

    if (status != 0) {
        return status;
    }

    if (id == NIOS_PKT_16x64_TARGET_RFIC &&
        nios_pkt_16x64_resp_is_busy(buf)) {
        log_debug("RFIC tagged write BUSY (address=0x%04x id=%u capability=%u)\n",
                  addr, (unsigned int)transaction_id,
                  (unsigned int)have_cap_dev(
                      dev, BLADERF_CAP_RFIC_BUSY_RESPONSE));
        return have_cap_dev(dev, BLADERF_CAP_RFIC_BUSY_RESPONSE)
                   ? BLADERF_ERR_WOULD_BLOCK
                   : BLADERF_ERR_FPGA_OP;
    }

    if (id == NIOS_PKT_16x64_TARGET_RFIC &&
        nios_pkt_16x64_resp_is_queue_full(buf)) {
        log_debug("RFIC write refused: NIOS command queue full "
                  "(address=0x%04x id=%u)\n",
                  addr, (unsigned int)transaction_id);
        return BLADERF_ERR_QUEUE_FULL;
    }

    nios_pkt_16x64_resp_unpack(buf, NULL, NULL, NULL, &response_data,
                               &success);

    if (success) {
        return 0;
    } else {
        log_debug("%s: response packet reported failure (address=0x%04x, data=0x%016" PRIx64 ").\n",
                  __FUNCTION__, addr, response_data);
        return BLADERF_ERR_FPGA_OP;
    }
}

static int nios_16x64_write(struct bladerf *dev, uint8_t id, uint16_t addr,
                            uint64_t data)
{
    return nios_16x64_write_with_transaction_id(dev, id, addr, data, 0);
}

static int nios_32x32_read(struct bladerf *dev, uint32_t id,
                          uint32_t addr, uint32_t *data)
{
    int status;
    uint8_t buf[NIOS_PKT_LEN];
    bool success;

    if (data == NULL) {
        return BLADERF_ERR_INVAL;
    }
    *data = 0;

    nios_pkt_32x32_pack(buf, id, false, addr, 0);

    status = nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_32x32_resp_unpack(buf, NULL, NULL, NULL, data, &success);

    if (success) {
        return 0;
    } else {
        *data = 0;
        log_debug("%s: response packet reported failure.\n", __FUNCTION__);
        return BLADERF_ERR_FPGA_OP;
    }
}

static int nios_32x32_write(struct bladerf *dev, uint32_t id,
                           uint32_t addr, uint32_t data)
{
    int status;
    uint8_t buf[NIOS_PKT_LEN];
    bool success;

    nios_pkt_32x32_pack(buf, id, true, addr, data);

    status = nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_32x32_resp_unpack(buf, NULL, NULL, NULL, NULL, &success);

    if (success) {
        return 0;
    } else {
        log_debug("%s: response packet reported failure.\n", __FUNCTION__);
        return BLADERF_ERR_FPGA_OP;
    }
}

static int nios_32x32_masked_read(struct bladerf *dev, uint8_t id,
                                  uint32_t mask, uint32_t *val)
{
    int status;
    bool success;
    uint8_t buf[NIOS_PKT_LEN];

    if (val == NULL) {
        return BLADERF_ERR_INVAL;
    }
    *val = 0;

    /* The address is used as a mask of bits to read and return */
    nios_pkt_32x32_pack(buf, id, false, mask, 0);

    status = nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_32x32_resp_unpack(buf, NULL, NULL, NULL, val, &success);

    if (success) {
        return 0;
    } else {
        *val = 0;
        log_debug("%s: response packet reported failure.\n", __FUNCTION__);
        return BLADERF_ERR_FPGA_OP;
    }
}

static int nios_32x32_masked_write(struct bladerf *dev, uint8_t id,
                                   uint32_t mask, uint32_t val)
{
    int status;
    bool success;
    uint8_t buf[NIOS_PKT_LEN];

    /* The address is used as a mask of bits to read and return */
    nios_pkt_32x32_pack(buf, id, true, mask, val);

    status = nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_32x32_resp_unpack(buf, NULL, NULL, NULL, NULL, &success);

    if (success) {
        return 0;
    } else {
        log_debug("%s: response packet reported failure.\n", __FUNCTION__);
        return BLADERF_ERR_FPGA_OP;
    }
}

int nios_config_read(struct bladerf *dev, uint32_t *val)
{
    int status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_CONTROL, 0, val);

    if (status == 0) {
        log_verbose("%s: Read 0x%08x\n", __FUNCTION__, *val);
    }

    return status;
}

int nios_config_write(struct bladerf *dev, uint32_t val)
{
    int status = nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_CONTROL, 0, val);

    if (status == 0) {
        log_verbose("%s: Wrote 0x%08x\n", __FUNCTION__, val);
    } else {
        log_error("%s: Failed to write 0x%08x\n", __FUNCTION__, val);
    }

    return status;
}

int nios_get_fpga_version(struct bladerf *dev, struct bladerf_version *ver)
{
    uint32_t regval;
    int status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_VERSION, 0, &regval);

    if (status == 0) {
        log_verbose("%s: Read FPGA version word: 0x%08x\n",
                    __FUNCTION__, regval);

        ver->major = (regval >> 24) & 0xff;
        ver->minor = (regval >> 16) & 0xff;
        ver->patch = LE16_TO_HOST(regval & 0xffff);

        snprintf((char*)ver->describe, BLADERF_VERSION_STR_MAX,
                 "%d.%d.%d", ver->major, ver->minor, ver->patch);

        return 0;
    }

    return status;
}

int nios_get_timestamp(struct bladerf *dev,
                       bladerf_direction dir,
                       uint64_t *timestamp)
{
    int status;
    uint8_t buf[NIOS_PKT_LEN];
    uint8_t addr;
    bool success;

    switch (dir) {
        case BLADERF_RX:
            addr = NIOS_PKT_8x64_TIMESTAMP_RX;
            break;

        case BLADERF_TX:
            addr = NIOS_PKT_8x64_TIMESTAMP_TX;
            break;

        default:
            log_debug("Invalid direction: %d\n", dir);
            return BLADERF_ERR_INVAL;
    }

    nios_pkt_8x64_pack(buf, NIOS_PKT_8x64_TARGET_TIMESTAMP, false, addr, 0);

    status = nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_8x64_resp_unpack(buf, NULL, NULL, NULL, timestamp, &success);

    if (success) {
        log_verbose("%s: Read %s timestamp: %" PRIu64 "\n", __FUNCTION__,
                    direction2str(dir), *timestamp);
        return 0;
    } else {
        log_debug("%s: response packet reported failure.\n", __FUNCTION__);
        *timestamp = 0;
        return BLADERF_ERR_FPGA_OP;
    }
}

int nios_si5338_read(struct bladerf *dev, uint8_t addr, uint8_t *data)
{
    int status = nios_8x8_read(dev, NIOS_PKT_8x8_TARGET_SI5338, addr, data);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: Read 0x%02x from addr 0x%02x\n",
                    __FUNCTION__, *data, addr);
    }
#endif

    return status;
}

int nios_si5338_write(struct bladerf *dev, uint8_t addr, uint8_t data)
{
    int status = nios_8x8_write(dev, NIOS_PKT_8x8_TARGET_SI5338, addr, data);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: Wrote 0x%02x to addr 0x%02x\n",
                    __FUNCTION__, data, addr);
    }
#endif

    return status;
}

int nios_lms6_read(struct bladerf *dev, uint8_t addr, uint8_t *data)
{
    int status = nios_8x8_read(dev, NIOS_PKT_8x8_TARGET_LMS6, addr, data);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: Read 0x%02x from addr 0x%02x\n",
                    __FUNCTION__, *data, addr);
    }
#endif

    return status;
}

int nios_lms6_write(struct bladerf *dev, uint8_t addr, uint8_t data)
{
    int status = nios_8x8_write(dev, NIOS_PKT_8x8_TARGET_LMS6, addr, data);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: Wrote 0x%02x to addr 0x%02x\n",
                    __FUNCTION__, data, addr);
    }
#endif

    return status;
}

int nios_ina219_read(struct bladerf *dev, uint8_t addr, uint16_t *data)
{
    int status;

    status = nios_8x16_read(dev, NIOS_PKT_8x16_TARGET_INA219, addr, data);
    if (status == 0) {
        log_verbose("%s: Read 0x%04x from addr 0x%02x\n",
                    __FUNCTION__, *data, addr);
    }

    return status;
}

int nios_ina219_write(struct bladerf *dev, uint8_t addr, uint16_t data)
{
    int status;

    status = nios_8x16_write(dev, NIOS_PKT_8x16_TARGET_INA219, addr, data);
    if (status == 0) {
        log_verbose("%s: Wrote 0x%04x to addr 0x%02x\n",
                    __FUNCTION__, data, addr);
    }

    return status;
}

#define VERBOSE_OUT_SINGLEBYTE "%s: %s 0x%02x @ addr 0x%04x\n"
#define VERBOSE_OUT_MULTIBYTE "%s: %s 0x%02x @ addr 0x%04x (%d/%d)\n"

int nios_ad9361_spi_read(struct bladerf *dev, uint16_t cmd, uint64_t *data)
{
    int status;

    status = nios_16x64_read(dev, NIOS_PKT_16x64_TARGET_AD9361, cmd, data);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (log_get_verbosity() == BLADERF_LOG_LEVEL_VERBOSE && status == 0) {
        size_t bytes = (((cmd >> 12) & 0x7) + 1);
        size_t addr  = cmd & 0xFFF;

        if (bytes > 1) {
            size_t i;
            for (i = 0; i < bytes; ++i) {
                uint8_t byte = (*data >> (56 - 8 * i)) & 0xFF;
                log_verbose(VERBOSE_OUT_MULTIBYTE, "ad9361_spi", " MRead", byte,
                            addr - i, i + 1, bytes);
            }
        } else {
            uint8_t byte = (*data >> 56) & 0xFF;
            log_verbose(VERBOSE_OUT_SINGLEBYTE, "ad9361_spi", "  Read", byte,
                        addr);
        }
    }
#endif

    return status;
}

int nios_ad9361_spi_write(struct bladerf *dev, uint16_t cmd, uint64_t data)
{
    int status;

    status = nios_16x64_write(dev, NIOS_PKT_16x64_TARGET_AD9361, cmd, data);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (log_get_verbosity() == BLADERF_LOG_LEVEL_VERBOSE && status == 0) {
        size_t bytes = (((cmd >> 12) & 0x7) + 1) & 0xFF;
        size_t addr  = cmd & 0xFFF;

        if (bytes > 1) {
            size_t i;
            for (i = 0; i < bytes; ++i) {
                uint8_t byte = (data >> (56 - 8 * i)) & 0xFF;
                log_verbose(VERBOSE_OUT_MULTIBYTE, "ad9361_spi", "MWrite", byte,
                            addr - i, i + 1, bytes);
            }
        } else {
            uint8_t byte = (data >> 56) & 0xFF;
            log_verbose(VERBOSE_OUT_SINGLEBYTE, "ad9361_spi", " Write", byte,
                        addr);
        }
    }
#endif

    return status;
}

int nios_ad9361_spi_write_batch(struct bladerf *dev,
                                const uint16_t *regs,
                                const uint8_t *values, uint8_t count)
{
    const uint8_t max_count = 3;
    const uint8_t unsupported_marker =
        NIOS_PKT_16x64_BATCH_UNSUPPORTED_MARKER;
    uint8_t buf[NIOS_PKT_LEN];
    uint64_t data = (uint64_t)unsupported_marker << 56;
    uint64_t response_data = 0;
    bool success = false;
    uint8_t i;
    int status;

    if (dev == NULL || regs == NULL || values == NULL || count == 0 ||
        count > max_count) {
        return BLADERF_ERR_INVAL;
    }

    for (i = 0; i < count; i++) {
        if (regs[i] > 0x3ff) {
            return BLADERF_ERR_INVAL;
        }
        data |= ((uint64_t)(regs[i] | ((uint16_t)values[i] << 10)))
                << (18 * i);
    }

    nios_pkt_16x64_pack(buf, NIOS_PKT_16x64_TARGET_AD9361_WRITE_BATCH,
                        true, count, data);
    status = nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_16x64_resp_unpack(buf, NULL, NULL, NULL, &response_data,
                               &success);
    if (!success && (response_data >> 56) == unsupported_marker) {
        return BLADERF_ERR_UNSUPPORTED;
    }
    if (!success || response_data != count) {
        log_debug("AD9361 SPI script failed after %" PRIu64
                  " of %u writes (response=0x%016" PRIx64 ")\n",
                  response_data, count, response_data);
        return BLADERF_ERR_FPGA_OP;
    }

    return 0;
}

int nios_ad9361_spi_update_bits(struct bladerf *dev, uint16_t reg,
                                uint8_t mask, uint8_t value)
{
    const uint64_t request_data =
        NIOS_PKT_16x64_UPDATE_BITS_REQUEST(
            NIOS_PKT_16x64_UPDATE_BITS_MARKER, mask, value);
    uint8_t buf[NIOS_PKT_LEN];
    uint64_t response_data = 0;
    bool success = false;
    int status;

    if (dev == NULL || reg > 0x03ff || mask == 0 || (value & ~mask) != 0) {
        return BLADERF_ERR_INVAL;
    }

    nios_pkt_16x64_pack(buf, NIOS_PKT_16x64_TARGET_AD9361_UPDATE_BITS,
                        true, reg, request_data);
    status = nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_16x64_resp_unpack(buf, NULL, NULL, NULL, &response_data,
                               &success);
    if (!success && response_data == request_data) {
        return BLADERF_ERR_UNSUPPORTED;
    }
    if (!success || response_data > UINT8_MAX) {
        return BLADERF_ERR_FPGA_OP;
    }

    return 0;
}

int nios_ad9361_gain_table_row(struct bladerf *dev, uint16_t row,
                               uint8_t data1, uint8_t data2, uint8_t data3,
                               uint8_t config, uint32_t delay_us)
{
    uint64_t data;

    /* This packet command represents the AD9361 gain-table row sequence,
     * including its required post-commit delay. Reject requests that would
     * silently change that hardware timing contract. */
    if (delay_us != 2) {
        return BLADERF_ERR_INVAL;
    }

    data = (uint64_t)data1 | ((uint64_t)data2 << 8) |
           ((uint64_t)data3 << 16) | ((uint64_t)config << 24);
    return nios_16x64_write(dev, NIOS_PKT_16x64_TARGET_GAIN_TABLE_ROW,
                            row, data);
}

int nios_ad9361_gain_table_region_matches(struct bladerf *dev, uint8_t region,
                                          bool split, uint8_t rows,
                                          uint8_t (*tab)[3], bool *match)
{
    uint64_t digest = 0;
    int status;

    if (tab == NULL || match == NULL || region > 2 || rows == 0) {
        return BLADERF_ERR_INVAL;
    }
    *match = false;
    status = nios_16x64_read(
        dev, NIOS_PKT_16x64_TARGET_GAIN_TABLE_REGION,
        nios_pkt_16x64_gain_table_region_addr(region, split, rows), &digest);
    if (status == 0) {
        *match = digest == nios_pkt_16x64_gain_table_digest(tab, rows);
    }
    return status;
}

int nios_ad9361_gain_table_region_write(struct bladerf *dev, uint8_t region,
                                        bool split, uint8_t rows,
                                        uint8_t lna, uint8_t config)
{
    if (region > 2 || rows == 0) {
        return BLADERF_ERR_INVAL;
    }
    return nios_16x64_write(
        dev, NIOS_PKT_16x64_TARGET_GAIN_TABLE_REGION,
        nios_pkt_16x64_gain_table_region_addr(region, split, rows),
        (uint64_t)lna | ((uint64_t)config << 8));
}

int nios_adi_axi_read(struct bladerf *dev, uint32_t addr, uint32_t *data)
{
    int status;

    status = nios_32x32_read(dev, NIOS_PKT_32x32_TARGET_ADI_AXI, addr, data);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s:  Read  0x%08" PRIx32 " from addr 0x%04" PRIx32 "\n",
                    __FUNCTION__, *data, addr);
    }
#endif

    return status;
}

int nios_adi_axi_write(struct bladerf *dev, uint32_t addr, uint32_t data)
{
    int status;

    status = nios_32x32_write(dev, NIOS_PKT_32x32_TARGET_ADI_AXI, addr, data);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: Wrote 0x%08" PRIx32 " to   addr 0x%04" PRIx32 "\n",
                    __FUNCTION__, data, addr);
    }
#endif

    return status;
}

int nios_wishbone_master_read(struct bladerf *dev, uint32_t addr, uint32_t *data)
{
    int status;

    status = nios_32x32_read(dev, NIOS_PKT_32x32_TARGET_WB_MSTR, addr, data);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s:  Read  0x%08" PRIx32 " from addr 0x%04" PRIx32 "\n",
                    __FUNCTION__, *data, addr);
    }
#endif

    return status;
}

int nios_wishbone_master_write(struct bladerf *dev, uint32_t addr, uint32_t data)
{
    int status;

    status = nios_32x32_write(dev, NIOS_PKT_32x32_TARGET_WB_MSTR, addr, data);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: Wrote 0x%08" PRIx32 " to   addr 0x%04" PRIx32 "\n",
                    __FUNCTION__, data, addr);
    }
#endif

    return status;
}

int nios_rfic_command_read(struct bladerf *dev, uint16_t cmd, uint64_t *data)
{
    int status;

    status = nios_16x64_read(dev, NIOS_PKT_16x64_TARGET_RFIC, cmd, data);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: Read 0x%04x 0x%08x\n", __FUNCTION__, cmd, *data);
    }
#endif

    return status;
}

int nios_rfic_command_write(struct bladerf *dev, uint16_t cmd, uint64_t data,
                            uint16_t transaction_id)
{
    int status;

    status = nios_16x64_write_with_transaction_id(
        dev, NIOS_PKT_16x64_TARGET_RFIC, cmd, data, transaction_id);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: Write 0x%04x 0x%08x\n", __FUNCTION__, cmd, data);
    }
#endif

    return status;
}

int nios_rffe_control_read(struct bladerf *dev, uint32_t *value)
{
    int status;

    status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_RFFE_CSR, 0, value);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: Read 0x%08x\n", __FUNCTION__, *value);
    }
#endif

    return status;
}

int nios_rffe_control_write(struct bladerf *dev, uint32_t value)
{
    int status;

    status = nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_RFFE_CSR, 0, value);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: Wrote 0x%08x\n", __FUNCTION__, value);
    }
#endif

    return status;
}

int nios_rf_link_status_read(struct bladerf *dev, uint32_t *value)
{
    int status;

    status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_RF_LINK_STATUS, 0,
                            value);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: Read 0x%08x\n", __FUNCTION__, *value);
    }
#endif

    return status;
}

int nios_rx_fault_causes_read(struct bladerf *dev, uint32_t *value)
{
    int status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_RX_FAULT_CAUSES, 0,
                                value);

    /* A fence snapshot is not the context of a fault: fault readers get the
     * sticky bits alone (see nios_rx_fence_context_read). */
    if (status == 0 && (*value & NIOS_PKT_8x32_RX_CTX_FENCE_SNAPSHOT) != 0) {
        *value &= NIOS_PKT_8x32_RX_FAULT_STICKY_MASK;
    }
    return status;
}

int nios_rx_fence_context_read(struct bladerf *dev, uint32_t *value)
{
    int status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_RX_FAULT_CAUSES, 0,
                                value);

    if (status == 0 && (*value & NIOS_PKT_8x32_RX_CTX_FENCE_SNAPSHOT) == 0) {
        *value = 0;
    }
    return status;
}

int nios_loss_counter_read(struct bladerf *dev, uint8_t half, uint32_t *value)
{
    int status;

    status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_LOSS_COUNTERS, half,
                            value);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: half %u = 0x%08x\n", __FUNCTION__, half, *value);
    }
#endif

    return status;
}

int nios_boot_nonce_read(struct bladerf *dev, uint32_t *nonce)
{
    if (nonce == NULL) {
        return BLADERF_ERR_INVAL;
    }
    return nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_BOOT_NONCE, 0, nonce);
}

int nios_boot_nonce_write(struct bladerf *dev, uint32_t nonce)
{
    return nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_BOOT_NONCE, 0, nonce);
}

int nios_rx_gain_table_index_write(struct bladerf *dev, uint8_t region,
                                   uint32_t indices)
{
    if (!nios_pkt_8x32_rx_gt_index_valid(region, indices)) {
        return BLADERF_ERR_INVAL;
    }
    return nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_RX_GAIN_TABLE_INDEX,
                           region, indices);
}

int nios_ram_usage_read(struct bladerf *dev, uint8_t field, uint32_t *value)
{
    return nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_NIOS_RAM, field, value);
}

int nios_i2c_diag_read(struct bladerf *dev, uint8_t field, uint32_t *value)
{
    return nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_I2C_DIAG, field, value);
}

int nios_retune2_failure_count_read(struct bladerf *dev,
                                    bladerf_module module,
                                    uint32_t *value)
{
    uint8_t addr;

    if (value == NULL) {
        return BLADERF_ERR_INVAL;
    }
    if (module == BLADERF_MODULE_RX) {
        addr = NIOS_PKT_8x32_RETUNE2_FAILURES_RX_ADDR;
    } else if (module == BLADERF_MODULE_TX) {
        addr = NIOS_PKT_8x32_RETUNE2_FAILURES_TX_ADDR;
    } else {
        return BLADERF_ERR_INVAL;
    }

    return nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_RETUNE2_FAILURES,
                          addr, value);
}

int nios_command_session_generation_read(struct bladerf *dev,
                                         uint32_t *generation)
{
    if (generation == NULL) {
        return BLADERF_ERR_INVAL;
    }
    return nios_8x32_read(
        dev, NIOS_PKT_8x32_TARGET_COMMAND_SESSION_GENERATION, 0,
        generation);
}

int nios_retune2_success_count_read(struct bladerf *dev,
                                    bladerf_module module,
                                    uint32_t *value)
{
    uint8_t addr;

    if (value == NULL) {
        return BLADERF_ERR_INVAL;
    }
    if (module == BLADERF_MODULE_RX) {
        addr = NIOS_PKT_8x32_RETUNE2_SUCCESSES_RX_ADDR;
    } else if (module == BLADERF_MODULE_TX) {
        addr = NIOS_PKT_8x32_RETUNE2_SUCCESSES_TX_ADDR;
    } else {
        return BLADERF_ERR_INVAL;
    }

    return nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_RETUNE2_SUCCESSES,
                          addr, value);
}

int nios_retune2_completion_read(struct bladerf *dev,
                                 bladerf_module module,
                                 uint32_t sequence,
                                 uint64_t *frequency_hz,
                                 uint64_t *scheduled_timestamp,
                                 uint16_t *nios_profile,
                                 uint32_t *session_generation,
                                 uint16_t *request_token)
{
    uint8_t select_addr;
    uint32_t first_sequence;
    uint32_t last_sequence;
    uint32_t lo;
    uint32_t hi;
    uint32_t profile;
    uint32_t session = 0;
    uint32_t token = 0;
    uint32_t timestamp_lo;
    uint32_t timestamp_hi;
    int status;

    if (frequency_hz == NULL || scheduled_timestamp == NULL ||
        nios_profile == NULL || session_generation == NULL ||
        request_token == NULL) {
        return BLADERF_ERR_INVAL;
    }
    *frequency_hz = 0;
    *scheduled_timestamp = 0;
    *nios_profile = 0;
    *session_generation = 0;
    *request_token = 0;
    if (module == BLADERF_MODULE_RX) {
        select_addr = NIOS_PKT_8x32_RETUNE2_COMPLETION_SELECT_RX;
    } else if (module == BLADERF_MODULE_TX) {
        select_addr = NIOS_PKT_8x32_RETUNE2_COMPLETION_SELECT_TX;
    } else {
        return BLADERF_ERR_INVAL;
    }

    status = nios_8x32_write(dev,
                             NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
                             select_addr, sequence);
    if (status != 0) {
        return status;
    }

    status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
                            NIOS_PKT_8x32_RETUNE2_COMPLETION_SEQUENCE,
                            &first_sequence);
    if (status == 0) {
        status = nios_8x32_read(dev,
                                NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
                                NIOS_PKT_8x32_RETUNE2_COMPLETION_FREQ_LO,
                                &lo);
    }
    if (status == 0) {
        status = nios_8x32_read(dev,
                                NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
                                NIOS_PKT_8x32_RETUNE2_COMPLETION_FREQ_HI,
                                &hi);
    }
    if (status == 0) {
        status = nios_8x32_read(dev,
                                NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
                                NIOS_PKT_8x32_RETUNE2_COMPLETION_PROFILE,
                                &profile);
    }
    if (status == 0) {
        status = nios_8x32_read(dev,
                                NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
                                NIOS_PKT_8x32_RETUNE2_COMPLETION_TS_LO,
                                &timestamp_lo);
    }
    if (status == 0) {
        status = nios_8x32_read(dev,
                                NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
                                NIOS_PKT_8x32_RETUNE2_COMPLETION_TS_HI,
                                &timestamp_hi);
    }
    if (status == 0 &&
        have_cap_dev(dev, BLADERF_CAP_RETUNE2_REQUEST_TOKEN)) {
        status = nios_8x32_read(
            dev, NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
            NIOS_PKT_8x32_RETUNE2_COMPLETION_SESSION_GENERATION, &session);
    }
    if (status == 0 &&
        have_cap_dev(dev, BLADERF_CAP_RETUNE2_REQUEST_TOKEN)) {
        status = nios_8x32_read(
            dev, NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
            NIOS_PKT_8x32_RETUNE2_COMPLETION_REQUEST_TOKEN, &token);
    }
    if (status == 0) {
        status = nios_8x32_read(dev,
                                NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
                                NIOS_PKT_8x32_RETUNE2_COMPLETION_SEQUENCE,
                                &last_sequence);
    }
    if (status != 0) {
        return status;
    }
    if (first_sequence != sequence || last_sequence != sequence) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    /* The completion record stores this field as uint16_t. Reject corrupt
     * peripheral data instead of silently narrowing it to a plausible saved
     * profile ID that could update the AD9361 fastlock cache incorrectly. */
    if (!nios_retune_profile_word_valid(profile) || token > UINT16_MAX) {
        return BLADERF_ERR_UNEXPECTED;
    }

    *frequency_hz = ((uint64_t)hi << 32) | lo;
    *scheduled_timestamp = ((uint64_t)timestamp_hi << 32) | timestamp_lo;
    *nios_profile = (uint16_t)profile;
    *session_generation = session;
    *request_token = (uint16_t)token;
    return 0;
}

int nios_retune2_failure_completion_read(struct bladerf *dev,
                                         bladerf_module module,
                                         uint32_t sequence,
                                         uint64_t *scheduled_timestamp,
                                         uint16_t *nios_profile,
                                         uint8_t *failure_stage,
                                         uint32_t *session_generation,
                                         uint16_t *request_token)
{
    uint8_t select_addr;
    uint32_t first_sequence;
    uint32_t last_sequence;
    uint32_t timestamp_lo;
    uint32_t timestamp_hi;
    uint32_t profile;
    uint32_t stage;
    uint32_t session = 0;
    uint32_t token = 0;
    int status;

    if (scheduled_timestamp == NULL || nios_profile == NULL ||
        failure_stage == NULL || session_generation == NULL ||
        request_token == NULL) {
        return BLADERF_ERR_INVAL;
    }
    *scheduled_timestamp = 0;
    *nios_profile = 0;
    *failure_stage = NIOS_PKT_RETUNE2_FAILURE_NONE;
    *session_generation = 0;
    *request_token = 0;
    if (module == BLADERF_MODULE_RX) {
        select_addr = NIOS_PKT_8x32_RETUNE2_FAILURE_SELECT_RX;
    } else if (module == BLADERF_MODULE_TX) {
        select_addr = NIOS_PKT_8x32_RETUNE2_FAILURE_SELECT_TX;
    } else {
        return BLADERF_ERR_INVAL;
    }

    status = nios_8x32_write(dev,
                             NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
                             select_addr, sequence);
    if (status != 0) {
        return status;
    }
    status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
                            NIOS_PKT_8x32_RETUNE2_COMPLETION_SEQUENCE,
                            &first_sequence);
    if (status == 0) {
        status = nios_8x32_read(dev,
                                NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
                                NIOS_PKT_8x32_RETUNE2_COMPLETION_FREQ_LO,
                                &timestamp_lo);
    }
    if (status == 0) {
        status = nios_8x32_read(dev,
                                NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
                                NIOS_PKT_8x32_RETUNE2_COMPLETION_FREQ_HI,
                                &timestamp_hi);
    }
    if (status == 0) {
        status = nios_8x32_read(dev,
                                NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
                                NIOS_PKT_8x32_RETUNE2_COMPLETION_PROFILE,
                                &profile);
    }
    if (status == 0) {
        status = nios_8x32_read(dev,
                                NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
                                NIOS_PKT_8x32_RETUNE2_FAILURE_STAGE,
                                &stage);
    }
    if (status == 0 &&
        have_cap_dev(dev, BLADERF_CAP_RETUNE2_REQUEST_TOKEN)) {
        status = nios_8x32_read(
            dev, NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
            NIOS_PKT_8x32_RETUNE2_FAILURE_SESSION_GENERATION, &session);
    }
    if (status == 0 &&
        have_cap_dev(dev, BLADERF_CAP_RETUNE2_REQUEST_TOKEN)) {
        status = nios_8x32_read(
            dev, NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
            NIOS_PKT_8x32_RETUNE2_FAILURE_REQUEST_TOKEN, &token);
    }
    if (status == 0) {
        status = nios_8x32_read(dev,
                                NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION,
                                NIOS_PKT_8x32_RETUNE2_COMPLETION_SEQUENCE,
                                &last_sequence);
    }
    if (status != 0) {
        return status;
    }
    if (first_sequence != sequence || last_sequence != sequence) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    if (!nios_retune_profile_word_valid(profile) ||
        stage == NIOS_PKT_RETUNE2_FAILURE_NONE ||
        stage > NIOS_PKT_RETUNE2_FAILURE_GAIN_TABLE ||
        token > UINT16_MAX) {
        return BLADERF_ERR_UNEXPECTED;
    }

    *scheduled_timestamp = ((uint64_t)timestamp_hi << 32) | timestamp_lo;
    *nios_profile = (uint16_t)profile;
    *failure_stage = (uint8_t)stage;
    *session_generation = session;
    *request_token = (uint16_t)token;
    return 0;
}

int nios_dwell_status_read(struct bladerf *dev, uint32_t *value)
{
    int status;

    status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_DWELL_STATUS, 0, value);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: Read 0x%08x\n", __FUNCTION__, *value);
    }
#endif

    return status;
}

int nios_dwell_cfg_write(struct bladerf *dev, uint64_t threshold,
                         uint8_t settle_sel)
{
    uint32_t mantissa = 0;
    uint32_t shift    = 0;

    if (dev == NULL || settle_sel > 3) {
        return BLADERF_ERR_INVAL;
    }

    /* Encode as mantissa << shift. The loop stops at 24 because that is
     * where the fabric saturates; going further would encode a value the
     * hardware cannot represent and the two sides would disagree about what
     * was set. */
    while ((threshold >> shift) > 0xffffffULL && shift < 24) {
        shift++;
    }
    mantissa = (uint32_t)((threshold >> shift) & 0xffffffULL);

    /* A non-zero threshold that rounds to a zero mantissa would silently
     * disable the trigger -- zero means disabled. Round up to one instead:
     * the caller asked for a threshold, and the smallest representable one
     * is closer to that intent than none at all. */
    if (threshold != 0 && mantissa == 0) {
        mantissa = 1;
    }

    return nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_DWELL_READOUT, 0,
                           mantissa
                           | (shift << 24)
                           | (((uint32_t)(settle_sel & 0x3u)) << 30));
}

int nios_dwell_summary_read(struct bladerf *dev, uint32_t *words, uint32_t *gen)
{
    uint32_t snapshot[BLADERF_DWELL_WORD_COUNT];
    int status;
    unsigned attempt;

    if (dev == NULL || words == NULL) {
        return BLADERF_ERR_INVAL;
    }
    memset(words, 0, sizeof(snapshot));
    if (gen != NULL) {
        *gen = 0;
    }

    for (attempt = 0; attempt < 4; attempt++) {
        uint32_t before, after;
        uint8_t i;

        status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_DWELL_READOUT,
                                BLADERF_DWELL_WORD_GENERATION, &before);
        if (status != 0) {
            return status;
        }

        for (i = 0; i < BLADERF_DWELL_WORD_COUNT; i++) {
            status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_DWELL_READOUT,
                                    i, &snapshot[i]);
            if (status != 0) {
                return status;
            }
        }

        status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_DWELL_READOUT,
                                BLADERF_DWELL_WORD_GENERATION, &after);
        if (status != 0) {
            return status;
        }

        /* Same generation either side means no dwell boundary landed while
         * the words were being read, so they describe one measurement. A
         * differing one is not an error -- it is the mechanism working. */
        if (before == after) {
            memcpy(words, snapshot, sizeof(snapshot));
            if (gen != NULL) {
                *gen = before;
            }
            return 0;
        }
    }

    /* Dwells are 102.5 ms apart and this is fifteen USB control transfers.
     * Failing four times means the device is retuning far faster than a
     * sweep does, or something else is wrong; looping forever would hide
     * that. */
    log_debug("%s: summary torn on four consecutive attempts\n",
              __FUNCTION__);
    return BLADERF_ERR_UNEXPECTED;
}

int nios_pretrig_read(struct bladerf *dev, uint16_t index, uint32_t *value)
{
    int status;

    if (dev == NULL || value == NULL) {
        return BLADERF_ERR_INVAL;
    }
    *value = 0;

    /* Paged: the packet's address field is 8 bits and the ring is 4096
     * deep. Write the page base, then read the offset within it. Two
     * transactions per sample would be wasteful, so callers draining the
     * whole ring should use nios_pretrig_read_block() below. */
    status = nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_PRETRIG_READ, 0,
                             index & ~0xffu);
    if (status != 0) {
        return status;
    }

    return nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_PRETRIG_READ,
                          (uint8_t)(index & 0xff), value);
}

int nios_pretrig_read_block(struct bladerf *dev, uint16_t start,
                            uint32_t *buf, size_t count)
{
    int status;
    size_t i;
    uint16_t base = 0xffff;   /* impossible, forces the first write */

    if (dev == NULL || (count != 0 && buf == NULL) ||
        count > BLADERF_PRETRIG_DEPTH) {
        return BLADERF_ERR_INVAL;
    }
    if (count == 0) {
        return 0;
    }
    memset(buf, 0, count * sizeof(*buf));

    for (i = 0; i < count; i++) {
        uint16_t index = (uint16_t)((start + i) & (BLADERF_PRETRIG_DEPTH - 1));
        uint16_t page  = index & ~0xffu;

        /* One base write per page rather than per sample. The ring is read
         * in oldest-first order, which wraps, so the page changes at most
         * seventeen times over a full drain -- sixteen pages plus the wrap
         * back to where it started. */
        if (page != base) {
            status = nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_PRETRIG_READ,
                                     0, page);
            if (status != 0) {
                memset(buf, 0, count * sizeof(*buf));
                return status;
            }
            base = page;
        }

        status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_PRETRIG_READ,
                                (uint8_t)(index & 0xff), &buf[i]);
        if (status != 0) {
            memset(buf, 0, count * sizeof(*buf));
            return status;
        }
    }

    return 0;
}

/* The command goes in the address field, not the data field. The underlying
 * hardware bits are toggles, so "start" is a transition rather than a value,
 * and keeping that knowledge in the Nios means the host cannot desynchronise
 * a shadow copy of them by retrying a write. */
int nios_rf_link_cfg_cmd(struct bladerf *dev, uint8_t cmd, uint32_t data)
{
    int status;

    status = nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_RF_LINK_CFG, cmd,
                             data);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: cmd 0x%02x data 0x%08x\n", __FUNCTION__, cmd, data);
    }
#endif

    return status;
}

/* Command goes in the address field, same reasoning as
 * nios_rf_link_cfg_cmd above: bits 0..2 of the underlying word are toggles,
 * so the Nios decides what changed, not a host-side shadow copy. */
int nios_rx_epoch_ctrl_cmd(struct bladerf *dev, uint8_t cmd, uint32_t data)
{
    int status;

    status = nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_RX_EPOCH_CTRL, cmd,
                             data);
    /* Capability is established by the preceding status read. Preserve
     * FPGA_OP here: the packet handler also uses it for a rejected control
     * PIO readback, which must remain a transition failure, not be relabeled
     * as missing hardware support. */

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: cmd 0x%02x data 0x%08x\n", __FUNCTION__, cmd, data);
    }
#endif

    return status;
}

int nios_rx_epoch_status_read(struct bladerf *dev, uint32_t *value)
{
    int status;

    status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_RX_EPOCH_STATUS, 0,
                            value);
    if (status == BLADERF_ERR_FPGA_OP) {
        status = BLADERF_ERR_UNSUPPORTED;
    }

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: Read 0x%08x\n", __FUNCTION__, *value);
    }
#endif

    return status;
}

int nios_rx_sfir_write(struct bladerf *dev, uint8_t idx, uint32_t word)
{
    if (idx >= NIOS_PKT_8x32_SFIR_NUM_COEF) {
        return BLADERF_ERR_INVAL;
    }
    return nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_RX_SPATIAL_FIR, idx,
                           word);
}

int nios_rx_sfir_commit(struct bladerf *dev, uint8_t tag)
{
    int status = nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_RX_SPATIAL_FIR,
                                 NIOS_PKT_8x32_SFIR_CMD_COMMIT, tag);
#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: tag 0x%02x\n", __FUNCTION__, tag);
    }
#endif
    return status;
}

int nios_rx_sfir_identity(struct bladerf *dev)
{
    return nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_RX_SPATIAL_FIR,
                           NIOS_PKT_8x32_SFIR_CMD_IDENTITY, 0);
}

int nios_rx_sfir_status_read(struct bladerf *dev, uint32_t *value)
{
    int status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_RX_SPATIAL_FIR,
                                NIOS_PKT_8x32_SFIR_ADDR_STATUS, value);
    /* Same rule as nios_rx_epoch_status_read: a rejected status read is a
     * firmware without the target. */
    if (status == BLADERF_ERR_FPGA_OP) {
        status = BLADERF_ERR_UNSUPPORTED;
    }
    return status;
}

int nios_rx_sfir_mirror_read(struct bladerf *dev, uint8_t idx,
                             uint32_t *word)
{
    if (idx >= NIOS_PKT_8x32_SFIR_NUM_COEF) {
        return BLADERF_ERR_INVAL;
    }
    return nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_RX_SPATIAL_FIR, idx,
                          word);
}

int nios_rx_epoch_status_snapshot_read(struct bladerf *dev,
                                       uint32_t *status_word,
                                       uint32_t *timestamp_lo)
{
    int status;
    uint8_t buf[NIOS_PKT_LEN];
    uint64_t data = 0;
    bool success = false;

    if (dev == NULL || status_word == NULL || timestamp_lo == NULL) {
        return BLADERF_ERR_INVAL;
    }
    *status_word = 0;
    *timestamp_lo = 0;

    nios_pkt_16x64_pack(buf, NIOS_PKT_16x64_TARGET_RX_EPOCH_SNAPSHOT,
                        false, 0, 0);
    status = nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_16x64_resp_unpack(buf, NULL, NULL, NULL, &data, &success);
    if (!success) {
        return BLADERF_ERR_UNSUPPORTED;
    }

    *status_word = (uint32_t)(data >> 32);
    *timestamp_lo = (uint32_t)data;
    return 0;
}

int nios_rx_epoch_ts_read(struct bladerf *dev, bool is_high, uint32_t *value)
{
    int status;
    uint8_t target = is_high ? NIOS_PKT_8x32_TARGET_RX_EPOCH_TS_HI
                             : NIOS_PKT_8x32_TARGET_RX_EPOCH_TS_LO;

    status = nios_8x32_read(dev, target, 0, value);
    if (status == BLADERF_ERR_FPGA_OP) {
        status = BLADERF_ERR_UNSUPPORTED;
    }

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: %s = 0x%08x\n", __FUNCTION__,
                   is_high ? "hi" : "lo", *value);
    }
#endif

    return status;
}

int nios_tx_retune_gate_cmd(struct bladerf *dev, uint8_t cmd)
{
    return nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_TX_RETUNE_GATE,
                           cmd, 0);
}

int nios_tx_retune_gate_abort(struct bladerf *dev)
{
    const unsigned int poll_interval_us = 120;
    uint64_t now_ns = 0;
    uint64_t deadline_ns;
    int status = nios_tx_retune_gate_cmd(
        dev, NIOS_PKT_8x32_TX_RETUNE_CMD_ABORT);
    if (status == 0) {
        bool acknowledged = false;
        bool expired = false;

        status = bladerf_monotonic_now_ns(&now_ns);
        if (!nios_deadline_start(status, now_ns, 1000000000ULL,
                                 &deadline_ns)) {
            return BLADERF_ERR_UNEXPECTED;
        }

        while (!expired) {
            uint32_t gate_status = 0;
            uint32_t state;

            status = bladerf_monotonic_now_ns(&now_ns);
            if (!nios_deadline_check(status, now_ns, deadline_ns, &expired)) {
                status = BLADERF_ERR_UNEXPECTED;
                break;
            }
            if (expired) {
                break;
            }

            status = nios_tx_retune_gate_status_read(dev, &gate_status);
            if (status != 0) {
                break;
            }
            state = gate_status &
                NIOS_PKT_8x32_TX_RETUNE_STATUS_STATE_MASK;
            if (state == NIOS_PKT_8x32_TX_RETUNE_STATE_ERROR &&
                (gate_status & NIOS_PKT_8x32_TX_RETUNE_STATUS_MUTED) != 0) {
                acknowledged = true;
                break;
            }
            usleep(poll_interval_us);
        }

        if (status == 0 && !acknowledged) {
            status = BLADERF_ERR_TIMEOUT;
        }
    }
    return status;
}

int nios_tx_retune_gate_arm(struct bladerf *dev, uint64_t timestamp,
                            bool immediate)
{
    const unsigned int poll_interval_us = 120;
    uint32_t status_before = 0;
    uint32_t status_after = 0;
    uint64_t now_ns = 0;
    uint64_t deadline_ns;
    int status = nios_tx_retune_gate_status_read(dev, &status_before);
    if (status == 0) {
        status = nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_TX_RETUNE_GATE,
            NIOS_PKT_8x32_TX_RETUNE_CMD_TARGET_LO, (uint32_t)timestamp);
    }
    if (status == 0) {
        status = nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_TX_RETUNE_GATE,
            NIOS_PKT_8x32_TX_RETUNE_CMD_TARGET_HI,
            (uint32_t)(timestamp >> 32));
    }
    if (status == 0) {
        status = nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_TX_RETUNE_GATE,
            NIOS_PKT_8x32_TX_RETUNE_CMD_ARM, immediate ? 1u : 0u);
    }
    if (status == 0) {
        bool acknowledged = false;
        bool expired = false;

        status = bladerf_monotonic_now_ns(&now_ns);
        if (!nios_deadline_start(status, now_ns, 1000000000ULL,
                                 &deadline_ns)) {
            return BLADERF_ERR_UNEXPECTED;
        }

        while (!expired) {
            uint32_t gate_status = 0;
            uint32_t state;

            status = bladerf_monotonic_now_ns(&now_ns);
            if (!nios_deadline_check(status, now_ns, deadline_ns, &expired)) {
                status = BLADERF_ERR_UNEXPECTED;
                break;
            }
            if (expired) {
                break;
            }

            status = nios_tx_retune_gate_status_read(dev, &gate_status);
            if (status != 0) {
                break;
            }
            status_after = gate_status;
            state = gate_status & NIOS_PKT_8x32_TX_RETUNE_STATUS_STATE_MASK;
            /* State alone is not an acknowledgement: an earlier scheduled
             * request may already have left the gate ARMED. Wait for the
             * mailbox to capture this command's ARM toggle first. */
            if (((gate_status ^ status_before) &
                 NIOS_PKT_8x32_TX_RETUNE_STATUS_ARM_ACK_TOGGLE) != 0 &&
                ((immediate &&
                  state == NIOS_PKT_8x32_TX_RETUNE_STATE_MUTED) ||
                 (!immediate &&
                  (state == NIOS_PKT_8x32_TX_RETUNE_STATE_ARMED ||
                   state == NIOS_PKT_8x32_TX_RETUNE_STATE_MUTED)))) {
                acknowledged = true;
                break;
            }
            usleep(poll_interval_us);
        }
        if (status == 0 && !acknowledged) {
            log_warning("TX retune gate ARM acknowledgement timed out: "
                        "immediate=%u status_before=0x%08x status_after=0x%08x\n",
                        immediate, status_before, status_after);
            status = BLADERF_ERR_TIMEOUT;
        }
    }
    return status;
}

int nios_tx_retune_gate_status_read(struct bladerf *dev, uint32_t *value)
{
    if (value == NULL) {
        return BLADERF_ERR_INVAL;
    }
    return nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_TX_RETUNE_GATE,
        NIOS_PKT_8x32_TX_RETUNE_CMD_STATUS, value);
}

int nios_tx_fifo_fault_flush_start(struct bladerf *dev)
{
    const uint32_t busy_mask =
        NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_FLUSH_BUSY;
    const uint32_t drain_progress_mask =
        NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_DRAIN_ARMED |
        NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_DRAIN_READY;
    uint32_t gate_status = 0;
    int status = nios_tx_retune_gate_status_read(dev, &gate_status);
    if (status != 0) {
        return status;
    }
    if ((gate_status & NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_FLUSH_ERROR)
        != 0) {
        return BLADERF_ERR_FPGA_OP;
    }

    /* The previous command may have reached the FPGA even if its USB
     * response was lost. Any busy state means the start was accepted; the
     * caller's wait() remains responsible for requiring the full drain-ready
     * mask before touching FX3 or claiming recovery progress. */
    if ((gate_status & busy_mask) != 0) {
        return 0;
    }

    /* This dedicated host-authorized recovery command must not depend on the
     * TX-clock retune state, whose status freezes if ad9361.clock disappears. */
    if ((gate_status & drain_progress_mask) != 0) {
        /* Progress without BUSY is an impossible/stale status combination. */
        return BLADERF_ERR_FPGA_OP;
    }

    status = nios_tx_retune_gate_cmd(
        dev, NIOS_PKT_8x32_TX_RETUNE_CMD_FIFO_FLUSH);
    if (status != 0) {
        /* Command response failure is ambiguous. Re-read the independent
         * sys_clock status before returning the transport error. */
        int command_status = status;
        status = nios_tx_retune_gate_status_read(dev, &gate_status);
        if (status != 0) {
            return command_status;
        }
        if ((gate_status & NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_FLUSH_ERROR)
            != 0) {
            return BLADERF_ERR_FPGA_OP;
        }
        if ((gate_status & busy_mask) != 0) {
            return 0;
        }
        return command_status;
    }
    return 0;
}

int nios_tx_fifo_fault_flush_wait(struct bladerf *dev,
                                  unsigned int timeout_ms)
{
    const unsigned int poll_interval_us = 120;
    uint64_t now_ns = 0;
    uint64_t deadline_ns;
    bool expired = false;
    int status = bladerf_monotonic_now_ns(&now_ns);

    if (!nios_deadline_start(status, now_ns,
                             (uint64_t)timeout_ms * 1000000ULL,
                             &deadline_ns)) {
        return BLADERF_ERR_UNEXPECTED;
    }

    while (!expired) {
        uint32_t gate_status = 0;
        status = bladerf_monotonic_now_ns(&now_ns);
        if (!nios_deadline_check(status, now_ns, deadline_ns, &expired)) {
            return BLADERF_ERR_UNEXPECTED;
        }
        if (expired) {
            break;
        }
        status = nios_tx_retune_gate_status_read(dev, &gate_status);
        if (status != 0) {
            return status;
        }
        if ((gate_status & NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_FLUSH_ERROR)
            != 0) {
            return BLADERF_ERR_FPGA_OP;
        }
        if ((gate_status & (NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_FLUSH_BUSY |
                            NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_DRAIN_ARMED |
                            NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_DRAIN_READY)) ==
            (NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_FLUSH_BUSY |
             NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_DRAIN_ARMED |
             NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_DRAIN_READY)) {
            /* PCLK has blocked FIFO writes and stopped TX parser acknowledgments.
             * FIFO empty is not certified until AD9361 clock restoration and
             * clear release. */
            return 0;
        }
        usleep(poll_interval_us);
    }
    return BLADERF_ERR_TIMEOUT;
}

int nios_tx_fifo_fault_flush_release(struct bladerf *dev,
                                     unsigned int timeout_ms)
{
    const unsigned int poll_interval_us = 120;
    uint32_t gate_status = 0;
    uint64_t now_ns = 0;
    uint64_t deadline_ns;
    bool expired = false;
    int status = nios_tx_retune_gate_status_read(dev, &gate_status);

    if (status != 0) {
        return status;
    }
    if ((gate_status & NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_FLUSH_ERROR) != 0 ||
        (gate_status & (NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_FLUSH_BUSY |
                        NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_DRAIN_ARMED |
                        NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_DRAIN_READY)) !=
        (NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_FLUSH_BUSY |
         NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_DRAIN_ARMED |
         NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_DRAIN_READY)) {
        return BLADERF_ERR_INVAL;
    }

    status = nios_tx_retune_gate_cmd(
        dev, NIOS_PKT_8x32_TX_RETUNE_CMD_FIFO_RELEASE);
    if (status != 0) {
        return status;
    }
    status = bladerf_monotonic_now_ns(&now_ns);
    if (!nios_deadline_start(status, now_ns,
                             (uint64_t)timeout_ms * 1000000ULL,
                             &deadline_ns)) {
        return BLADERF_ERR_UNEXPECTED;
    }

    while (!expired) {
        status = bladerf_monotonic_now_ns(&now_ns);
        if (!nios_deadline_check(status, now_ns, deadline_ns, &expired)) {
            return BLADERF_ERR_UNEXPECTED;
        }
        if (expired) {
            break;
        }
        status = nios_tx_retune_gate_status_read(dev, &gate_status);
        if (status != 0) {
            return status;
        }
        if ((gate_status & NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_FLUSH_ERROR)
            != 0) {
            return BLADERF_ERR_FPGA_OP;
        }
        if ((gate_status & NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_FLUSH_BUSY)
                == 0 &&
            (gate_status & (NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_RELEASED |
                            NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFOS_EMPTY)) ==
                (NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_RELEASED |
                 NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFOS_EMPTY)) {
            return 0;
        }
        usleep(poll_interval_us);
    }
    return BLADERF_ERR_TIMEOUT;
}

int nios_rffe_fastlock_save(struct bladerf *dev, bool is_tx,
                            uint8_t rffe_profile, uint16_t nios_profile)
{
    int status;
    uint8_t  addr;
    uint32_t data = 0;

    addr = is_tx ? 1 : 0;
    data = (rffe_profile << 16) | nios_profile;

    status = nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_FASTLOCK, addr, data);

#ifdef ENABLE_LIBBLADERF_NIOS_ACCESS_LOG_VERBOSE
    if (status == 0) {
        log_verbose("%s: Wrote 0x%08x\n", __FUNCTION__, data);
    }
#endif

    return status;
}

static int nios_fastlock_profile_status(uint64_t response_data, bool success)
{
    int code;

    if (success) {
        return 0;
    }

    code = nios_pkt_16x64_fastlock_profile_error_code(response_data);
    switch (code) {
        case NIOS_PKT_16x64_FASTLOCK_PROFILE_ERR_INVALID:
            return BLADERF_ERR_INVAL;
        case NIOS_PKT_16x64_FASTLOCK_PROFILE_ERR_EMPTY:
            log_debug("NIOS fastlock profile slot holds no profile\n");
            return BLADERF_ERR_INVAL;
        case NIOS_PKT_16x64_FASTLOCK_PROFILE_ERR_LOADING:
        case NIOS_PKT_16x64_FASTLOCK_PROFILE_ERR_QUEUED:
        case NIOS_PKT_16x64_FASTLOCK_PROFILE_ERR_RFIC_OWNED:
            log_debug("NIOS fastlock profile slot busy (code %d)\n", code);
            return BLADERF_ERR_WOULD_BLOCK;
        case NIOS_PKT_16x64_FASTLOCK_PROFILE_ERR_NOT_STAGED:
            /* The two halves did not reach NIOS as one staged profile. */
            return BLADERF_ERR_UNEXPECTED;
        default:
            /* Firmware without the target echoes the request. */
            return BLADERF_ERR_UNSUPPORTED;
    }
}

static int nios_fastlock_profile_access(struct bladerf *dev, bool write,
                                        uint16_t addr, uint64_t *data)
{
    uint8_t buf[NIOS_PKT_LEN];
    uint64_t response_data = 0;
    bool success = false;
    int status;

    nios_pkt_16x64_pack(buf, NIOS_PKT_16x64_TARGET_FASTLOCK_PROFILE, write,
                        addr, write ? *data : 0);
    status = nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_16x64_resp_unpack(buf, NULL, NULL, NULL, &response_data,
                               &success);
    status = nios_fastlock_profile_status(response_data, success);
    if (status == 0 && !write) {
        *data = response_data;
    }
    return status;
}

int nios_fastlock_profile_write(struct bladerf *dev, bool is_tx,
                                uint8_t nios_profile, const uint8_t *words)
{
    uint64_t data;
    uint8_t op;
    int status;

    if (dev == NULL || words == NULL) {
        return BLADERF_ERR_INVAL;
    }

    for (op = NIOS_PKT_16x64_FASTLOCK_PROFILE_OP_HALF0;
         op <= NIOS_PKT_16x64_FASTLOCK_PROFILE_OP_HALF1; op++) {
        data = nios_pkt_16x64_fastlock_profile_half_pack(&words[8u * op]);
        status = nios_fastlock_profile_access(
            dev, true,
            nios_pkt_16x64_fastlock_profile_addr(is_tx, nios_profile, op),
            &data);
        if (status != 0) {
            return status;
        }
    }

    data = 0;
    return nios_fastlock_profile_access(
        dev, true,
        nios_pkt_16x64_fastlock_profile_addr(
            is_tx, nios_profile, NIOS_PKT_16x64_FASTLOCK_PROFILE_OP_COMMIT),
        &data);
}

int nios_fastlock_profile_read(struct bladerf *dev, bool is_tx,
                               uint8_t nios_profile, uint8_t *words)
{
    uint8_t staged[NIOS_PKT_16x64_FASTLOCK_PROFILE_LEN];
    uint64_t data;
    uint8_t op;
    int status;

    if (dev == NULL || words == NULL) {
        return BLADERF_ERR_INVAL;
    }

    for (op = NIOS_PKT_16x64_FASTLOCK_PROFILE_OP_HALF0;
         op <= NIOS_PKT_16x64_FASTLOCK_PROFILE_OP_HALF1; op++) {
        status = nios_fastlock_profile_access(
            dev, false,
            nios_pkt_16x64_fastlock_profile_addr(is_tx, nios_profile, op),
            &data);
        if (status != 0) {
            return status;
        }
        nios_pkt_16x64_fastlock_profile_half_unpack(data, &staged[8u * op]);
    }

    /* Publish only a complete profile; a failed second read must not leave
     * a half-old, half-new image that still looks valid. */
    memcpy(words, staged, sizeof(staged));
    return 0;
}

int nios_fastlock_profile_state(struct bladerf *dev, bool is_tx,
                                uint8_t nios_profile, uint8_t *state,
                                uint8_t *rffe_profile)
{
    uint64_t data = 0;
    int status;

    if (dev == NULL) {
        return BLADERF_ERR_INVAL;
    }

    status = nios_fastlock_profile_access(
        dev, false,
        nios_pkt_16x64_fastlock_profile_addr(
            is_tx, nios_profile, NIOS_PKT_16x64_FASTLOCK_PROFILE_OP_COMMIT),
        &data);
    if (status != 0) {
        return status;
    }
    if (state != NULL) {
        *state = (uint8_t)data;
    }
    if (rffe_profile != NULL) {
        *rffe_profile = (uint8_t)(data >> 8);
    }
    return 0;
}

static int nios_retune2_record_access(struct bladerf *dev, uint16_t addr,
                                      uint64_t request, uint64_t *data)
{
    uint8_t buf[NIOS_PKT_LEN];
    uint64_t response_data = 0;
    bool success = false;
    int status;

    nios_pkt_16x64_pack(buf, NIOS_PKT_16x64_TARGET_RETUNE2_RECORD, false,
                        addr, request);
    status = nios_access(dev, buf);
    if (status != 0) {
        return status;
    }
    nios_pkt_16x64_resp_unpack(buf, NULL, NULL, NULL, &response_data,
                               &success);
    if (success) {
        *data = response_data;
        return 0;
    }
    if ((response_data >> 56) !=
        NIOS_PKT_16x64_RETUNE2_RECORD_ERROR_MARKER) {
        /* Firmware without the target echoes the request. */
        return BLADERF_ERR_UNSUPPORTED;
    }
    return (response_data & 0xffu) == NIOS_PKT_16x64_RETUNE2_RECORD_ERR_SEQUENCE
        ? BLADERF_ERR_WOULD_BLOCK : BLADERF_ERR_INVAL;
}

int nios_retune2_record_counts(struct bladerf *dev, bladerf_module module,
                               uint32_t *success_count,
                               uint32_t *failure_count)
{
    uint64_t data = 0;
    int status;

    if (dev == NULL || success_count == NULL || failure_count == NULL ||
        (module != BLADERF_MODULE_RX && module != BLADERF_MODULE_TX)) {
        return BLADERF_ERR_INVAL;
    }
    status = nios_retune2_record_access(
        dev,
        nios_pkt_16x64_retune2_record_addr(
            false, module == BLADERF_MODULE_TX,
            NIOS_PKT_16x64_RETUNE2_RECORD_WORD_COUNTS),
        0, &data);
    if (status != 0) {
        return status;
    }
    *success_count = (uint32_t)data;
    *failure_count = (uint32_t)(data >> 32);
    return 0;
}

typedef char nios_retune2_record_synth_len[
    sizeof(((struct nios_retune2_record *)0)->synth) ==
            NIOS_PKT_RETUNE2_SYNTH_LEN ? 1 : -1];

int nios_retune2_record_read(struct bladerf *dev, bladerf_module module,
                             bool failure, uint32_t sequence,
                             bool read_synth,
                             struct nios_retune2_record *record)
{
    const bool tx = module == BLADERF_MODULE_TX;
    const uint64_t known_flags = NIOS_PKT_RETUNE2_EXEC_TS_VALID |
                                 NIOS_PKT_RETUNE2_EXEC_PLL_LOCKED |
                                 NIOS_PKT_RETUNE2_EXEC_GT_VALID |
                                 NIOS_PKT_RETUNE2_EXEC_GT_LOADED |
                                 (0x3u << NIOS_PKT_RETUNE2_EXEC_GT_SHIFT);
    uint64_t identity = 0;
    uint64_t execution = 0;
    uint64_t synth = 0;
    unsigned int i;
    int status;

    if (dev == NULL || record == NULL || sequence == 0 ||
        (module != BLADERF_MODULE_RX && module != BLADERF_MODULE_TX)) {
        return BLADERF_ERR_INVAL;
    }
    memset(record, 0, sizeof(*record));

    status = nios_retune2_record_access(
        dev,
        nios_pkt_16x64_retune2_record_addr(
            failure, tx, NIOS_PKT_16x64_RETUNE2_RECORD_WORD_IDENTITY),
        sequence, &identity);
    /* Failure records have no execution or synthesizer word; a success
     * record's further words are answered only while the slot still holds
     * this sequence. */
    if (status == 0 && !failure) {
        status = nios_retune2_record_access(
            dev,
            nios_pkt_16x64_retune2_record_addr(
                false, tx, NIOS_PKT_16x64_RETUNE2_RECORD_WORD_EXECUTION),
            sequence, &execution);
    }
    if (status == 0 && !failure && read_synth) {
        status = nios_retune2_record_access(
            dev,
            nios_pkt_16x64_retune2_record_addr(
                false, tx, NIOS_PKT_16x64_RETUNE2_RECORD_WORD_SYNTH),
            sequence, &synth);
    }
    if (status != 0) {
        return status;
    }
    if ((identity >> 48) != 0 || (identity >> 24 & 0xffu) & ~known_flags ||
        (synth & 0xffu & ~known_flags) != 0) {
        /* Unknown layout; do not reinterpret. */
        return BLADERF_ERR_UNEXPECTED;
    }

    record->request_token = (uint16_t)identity;
    record->nios_profile = (uint8_t)(identity >> 16);
    record->execution_flags = (uint8_t)(identity >> 24);
    record->session_generation_low = (uint8_t)(identity >> 32);
    record->failure_stage = (uint8_t)(identity >> 40);
    record->executed_delta = (uint32_t)execution;
    record->readback_frequency_hz = (execution >> 32) << 1;
    if (!failure && read_synth) {
        for (i = 0; i < NIOS_PKT_RETUNE2_SYNTH_LEN; i++) {
            record->synth[i] = (uint8_t)(synth >> (8 * (i + 1)));
        }
        record->synth_read = true;
    }
    return 0;
}

int nios_retune2_completion_device_timing_read(
    struct bladerf *dev, bladerf_module module, uint32_t sequence,
    struct nios_retune2_device_timing *timing)
{
    uint64_t data = 0;
    uint64_t gain_detail = 0;
    const uint64_t unit = NIOS_PKT_16x64_RETUNE2_TIMING_TICKS_PER_UNIT;
    int status;

    if (dev == NULL || timing == NULL ||
        sequence == 0 ||
        (module != BLADERF_MODULE_RX && module != BLADERF_MODULE_TX)) {
        return BLADERF_ERR_INVAL;
    }
    memset(timing, 0, sizeof(*timing));
    status = nios_retune2_record_access(
        dev,
        nios_pkt_16x64_retune2_record_addr(
            false, module == BLADERF_MODULE_TX,
            NIOS_PKT_16x64_RETUNE2_RECORD_WORD_TIMING),
        sequence, &data);
    if (status != 0) {
        return status;
    }
    if ((data & NIOS_PKT_16x64_RETUNE2_TIMING_PROFILE_VALID) != 0) {
        timing->profile_load_ticks =
            (uint32_t)((data >> NIOS_PKT_16x64_RETUNE2_TIMING_PROFILE_SHIFT) &
                       NIOS_PKT_16x64_RETUNE2_TIMING_VALUE_MASK) * unit;
        timing->valid_mask |= NIOS_RETUNE2_TIMING_PROFILE_VALID;
    }
    if ((data & NIOS_PKT_16x64_RETUNE2_TIMING_GAIN_VALID) != 0) {
        timing->gain_table_ticks =
            (uint32_t)((data >> NIOS_PKT_16x64_RETUNE2_TIMING_GAIN_SHIFT) &
                       NIOS_PKT_16x64_RETUNE2_TIMING_VALUE_MASK) * unit;
        timing->valid_mask |= NIOS_RETUNE2_TIMING_GAIN_VALID;
    }
    if ((data & NIOS_PKT_16x64_RETUNE2_TIMING_PLL_VALID) != 0) {
        timing->pll_ticks =
            (uint32_t)((data >> NIOS_PKT_16x64_RETUNE2_TIMING_PLL_SHIFT) &
                       NIOS_PKT_16x64_RETUNE2_TIMING_VALUE_MASK) * unit;
        timing->valid_mask |= NIOS_RETUNE2_TIMING_PLL_VALID;
    }
    if ((data & NIOS_PKT_16x64_RETUNE2_TIMING_OTHER_VALID) != 0) {
        timing->other_ticks =
            (uint32_t)((data >> NIOS_PKT_16x64_RETUNE2_TIMING_OTHER_SHIFT) &
                       NIOS_PKT_16x64_RETUNE2_TIMING_VALUE_MASK) * unit;
        timing->valid_mask |= NIOS_RETUNE2_TIMING_OTHER_VALID;
    }

    status = nios_retune2_record_access(
        dev,
        nios_pkt_16x64_retune2_record_addr(
            false, module == BLADERF_MODULE_TX,
            NIOS_PKT_16x64_RETUNE2_RECORD_WORD_GAIN_DETAIL),
        sequence, &gain_detail);
    if (status != 0) {
        return status;
    }
    if ((gain_detail & NIOS_PKT_16x64_RETUNE2_GAIN_DETAIL_GAP_VALID) != 0 &&
        (gain_detail & NIOS_PKT_16x64_RETUNE2_GAIN_DETAIL_SPI_VALID) != 0 &&
        (gain_detail & NIOS_PKT_16x64_RETUNE2_GAIN_DETAIL_ARBITER_VALID) != 0) {
        timing->gain_loader_gap_ticks = (uint32_t)(
            (gain_detail >> NIOS_PKT_16x64_RETUNE2_GAIN_DETAIL_GAP_SHIFT) &
            NIOS_PKT_16x64_RETUNE2_GAIN_DETAIL_VALUE_MASK);
        if (timing->gain_loader_gap_ticks > timing->gain_table_ticks) {
            return BLADERF_ERR_UNEXPECTED;
        }
        timing->gain_loader_active_ticks = timing->gain_table_ticks -
                                           timing->gain_loader_gap_ticks;
        timing->gain_loader_spi_command_us = (uint32_t)(
            (gain_detail >> NIOS_PKT_16x64_RETUNE2_GAIN_DETAIL_SPI_SHIFT) &
            NIOS_PKT_16x64_RETUNE2_GAIN_DETAIL_VALUE_MASK);
        timing->gain_loader_arbiter_us = (uint32_t)(
            (gain_detail >> NIOS_PKT_16x64_RETUNE2_GAIN_DETAIL_ARBITER_SHIFT) &
            NIOS_PKT_16x64_RETUNE2_GAIN_DETAIL_VALUE_MASK);
        timing->valid_mask |= NIOS_RETUNE2_TIMING_GAIN_DETAIL_VALID;
    }
    return 0;
}

int nios_ad56x1_vctcxo_trim_dac_read(struct bladerf *dev, uint16_t *value)
{
    int status;

    status = nios_8x16_read(dev, NIOS_PKT_8x16_TARGET_AD56X1_DAC, 0, value);
    if (status == 0) {
        log_verbose("%s: Read 0x%04x\n", __FUNCTION__, *value);
    }

    return status;
}

int nios_ad56x1_vctcxo_trim_dac_write(struct bladerf *dev, uint16_t value)
{
    int status;

    status = nios_8x16_write(dev, NIOS_PKT_8x16_TARGET_AD56X1_DAC, 0, value);
    if (status == 0) {
        log_verbose("%s: Wrote 0x%04x\n", __FUNCTION__, value);
    }

    return status;
}

int nios_adf400x_read(struct bladerf *dev, uint8_t addr, uint32_t *data)
{
    int status;

    status = nios_8x32_read(dev, NIOS_PKT_8x32_TARGET_ADF400X, addr, data);
    if (status == 0) {
        log_verbose("%s: Read 0x%08x from addr 0x%02x\n", __FUNCTION__, *data, addr);
    }

    return status;
}

int nios_adf400x_write(struct bladerf *dev, uint8_t addr, uint32_t data)
{
    int status;

    data &= ~(0x3);

    status = nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_ADF400X, 0, data | (addr & 0x3));
    if (status == 0) {
        log_verbose("%s: Wrote 0x%08x to addr 0x%02x\n", __FUNCTION__, data, addr);
    }

    return status;
}

int nios_vctcxo_trim_dac_write(struct bladerf *dev, uint8_t addr, uint16_t value)
{
    return nios_8x16_write(dev, NIOS_PKT_8x16_TARGET_VCTCXO_DAC, addr, value);
}

int nios_vctcxo_trim_dac_read(struct bladerf *dev, uint8_t addr, uint16_t *value)
{
    return nios_8x16_read(dev, NIOS_PKT_8x16_TARGET_VCTCXO_DAC, addr, value);
}

int nios_set_vctcxo_tamer_mode(struct bladerf *dev,
                               bladerf_vctcxo_tamer_mode mode)
{
    int status;

    status = nios_8x8_write(dev,
                            NIOS_PKT_8x8_TARGET_VCTCXO_TAMER, 0xff,
                            (uint8_t) mode);

    if (status == 0) {
        log_verbose("%s: Wrote mode=0x%02x\n", __FUNCTION__, mode);
    }

    return status;
}

int nios_get_vctcxo_tamer_mode(struct bladerf *dev,
                               bladerf_vctcxo_tamer_mode *mode)
{
    int status;
    uint8_t tmp;

    *mode = BLADERF_VCTCXO_TAMER_INVALID;

    status = nios_8x8_read(dev, NIOS_PKT_8x8_TARGET_VCTCXO_TAMER, 0xff, &tmp);
    if (status == 0) {
        log_verbose("%s: Read mode=0x%02x\n", __FUNCTION__, tmp);

        switch ((bladerf_vctcxo_tamer_mode) tmp) {
            case BLADERF_VCTCXO_TAMER_DISABLED:
            case BLADERF_VCTCXO_TAMER_1_PPS:
            case BLADERF_VCTCXO_TAMER_10_MHZ:
                *mode = (bladerf_vctcxo_tamer_mode) tmp;
                break;

            default:
                status = BLADERF_ERR_UNEXPECTED;
        }
    }

    return status;
}


int nios_get_iq_gain_correction(struct bladerf *dev, bladerf_channel ch,
                                int16_t *value)
{
    int status = BLADERF_ERR_INVAL;
    uint16_t tmp = 0;

    switch (ch) {
        case BLADERF_CHANNEL_RX(0):
            status = nios_8x16_read(dev, NIOS_PKT_8x16_TARGET_IQ_CORR,
                                    NIOS_PKT_8x16_ADDR_IQ_CORR_RX_GAIN, &tmp);
            break;

        case BLADERF_CHANNEL_TX(0):
            status = nios_8x16_read(dev, NIOS_PKT_8x16_TARGET_IQ_CORR,
                                    NIOS_PKT_8x16_ADDR_IQ_CORR_TX_GAIN, &tmp);
            break;

        default:
            log_debug("Invalid channel: 0x%x\n", ch);
    }

    *value = (int16_t) tmp;

    if (status == 0) {
        log_verbose("%s: Read %s %d\n",
                    __FUNCTION__, channel2str(ch), *value);
    }

    return status;
}

int nios_get_iq_phase_correction(struct bladerf *dev, bladerf_channel ch,
                                 int16_t *value)
{
    int status = BLADERF_ERR_INVAL;
    uint16_t tmp = 0;

    switch (ch) {
        case BLADERF_CHANNEL_RX(0):
            status = nios_8x16_read(dev, NIOS_PKT_8x16_TARGET_IQ_CORR,
                                    NIOS_PKT_8x16_ADDR_IQ_CORR_RX_PHASE, &tmp);
            break;

        case BLADERF_CHANNEL_TX(0):
            status = nios_8x16_read(dev, NIOS_PKT_8x16_TARGET_IQ_CORR,
                                    NIOS_PKT_8x16_ADDR_IQ_CORR_TX_PHASE, &tmp);
            break;

        default:
            log_debug("Invalid channel: 0x%x\n", ch);
    }

    *value = (int16_t) tmp;

    if (status == 0) {
        log_verbose("%s: Read %s %d\n",
                    __FUNCTION__, channel2str(ch), *value);
    }

    return status;
}

int nios_set_iq_gain_correction(struct bladerf *dev, bladerf_channel ch,
                                int16_t value)
{
    int status = BLADERF_ERR_INVAL;

    switch (ch) {
        case BLADERF_CHANNEL_RX(0):
            log_verbose("Setting RX IQ Correction gain: %d\n", value);
            status = nios_8x16_write(dev, NIOS_PKT_8x16_TARGET_IQ_CORR,
                                     NIOS_PKT_8x16_ADDR_IQ_CORR_RX_GAIN, value);
            break;

        case BLADERF_CHANNEL_TX(0):
            log_verbose("Setting TX IQ Correction gain: %d\n", value);
            status = nios_8x16_write(dev, NIOS_PKT_8x16_TARGET_IQ_CORR,
                                     NIOS_PKT_8x16_ADDR_IQ_CORR_TX_GAIN, value);
            break;

        default:
            log_debug("Invalid channel: 0x%x\n", ch);
    }

    if (status == 0) {
        log_verbose("%s: Wrote %s %d\n",
                    __FUNCTION__, channel2str(ch), value);
    }

    return status;
}

int nios_set_iq_phase_correction(struct bladerf *dev, bladerf_channel ch,
                                 int16_t value)
{
    int status = BLADERF_ERR_INVAL;

    switch (ch) {
        case BLADERF_CHANNEL_RX(0):
            log_verbose("Setting RX IQ Correction phase: %d\n", value);
            status = nios_8x16_write(dev, NIOS_PKT_8x16_TARGET_IQ_CORR,
                                     NIOS_PKT_8x16_ADDR_IQ_CORR_RX_PHASE, value);
            break;

        case BLADERF_CHANNEL_TX(0):
            log_verbose("Setting TX IQ Correction phase: %d\n", value);
            status = nios_8x16_write(dev, NIOS_PKT_8x16_TARGET_IQ_CORR,
                                     NIOS_PKT_8x16_ADDR_IQ_CORR_TX_PHASE, value);
            break;

        default:
            log_debug("Invalid channel: 0x%x\n", ch);
    }

    if (status == 0) {
        log_verbose("%s: Wrote %s %d\n",
                    __FUNCTION__, channel2str(ch), value);
    }


    return status;
}

int nios_set_agc_dc_correction(struct bladerf *dev, int16_t q_max, int16_t i_max,
                               int16_t q_mid, int16_t i_mid,
                               int16_t q_low, int16_t i_low)
{
    int status;

    status = nios_8x16_write(dev, NIOS_PKT_8x16_TARGET_AGC_CORR, NIOS_PKT_8x16_ADDR_AGC_DC_Q_MAX, q_max);

    if (!status)
        status = nios_8x16_write(dev, NIOS_PKT_8x16_TARGET_AGC_CORR, NIOS_PKT_8x16_ADDR_AGC_DC_I_MAX, i_max);
    if (!status)
        status = nios_8x16_write(dev, NIOS_PKT_8x16_TARGET_AGC_CORR, NIOS_PKT_8x16_ADDR_AGC_DC_Q_MID, q_mid);
    if (!status)
        status = nios_8x16_write(dev, NIOS_PKT_8x16_TARGET_AGC_CORR, NIOS_PKT_8x16_ADDR_AGC_DC_I_MID, i_mid);
    if (!status)
        status = nios_8x16_write(dev, NIOS_PKT_8x16_TARGET_AGC_CORR, NIOS_PKT_8x16_ADDR_AGC_DC_Q_MIN, q_low);
    if (!status)
        status = nios_8x16_write(dev, NIOS_PKT_8x16_TARGET_AGC_CORR, NIOS_PKT_8x16_ADDR_AGC_DC_I_MIN, i_low);

    return status;
}

int nios_xb200_synth_write(struct bladerf *dev, uint32_t value)
{
    int status = nios_8x32_write(dev, NIOS_PKT_8x32_TARGET_ADF4351, 0, value);

    if (status == 0) {
        log_verbose("%s: Wrote 0x%08x\n", __FUNCTION__, value);
    }

    return status;
}

int nios_expansion_gpio_read(struct bladerf *dev, uint32_t *val)
{
    int status = nios_32x32_masked_read(dev, NIOS_PKT_32x32_TARGET_EXP,
                                        0xffffffff, val);

    if (status == 0) {
        log_verbose("%s: Read 0x%08x\n", __FUNCTION__, *val);
    }

    return status;
}

int nios_expansion_gpio_write(struct bladerf *dev, uint32_t mask, uint32_t val)
{
    int status = nios_32x32_masked_write(dev, NIOS_PKT_32x32_TARGET_EXP,
                                         mask, val);

    if (status == 0) {
        log_verbose("%s: Wrote 0x%08x (with mask 0x%08x)\n",
                    __FUNCTION__, val, mask);
    }

    return status;
}

int nios_expansion_gpio_dir_read(struct bladerf *dev, uint32_t *val)
{
    int status = nios_32x32_masked_read(dev, NIOS_PKT_32x32_TARGET_EXP_DIR,
                                        0xffffffff, val);

    if (status == 0) {
        log_verbose("%s: Read 0x%08x\n", __FUNCTION__, *val);
    }

    return status;
}

int nios_expansion_gpio_dir_write(struct bladerf *dev,
                                  uint32_t mask, uint32_t val)
{
    int status = nios_32x32_masked_write(dev, NIOS_PKT_32x32_TARGET_EXP_DIR,
                                         mask, val);

    if (status == 0) {
        log_verbose("%s: Wrote 0x%08x (with mask 0x%08x)\n",
                    __FUNCTION__, val, mask);
    }

    return status;
}

/* Queue clear is completed by a timestamp-domain ACK. Let NIOS keep servicing
 * commands between polls, and use a host deadline only as a failure watchdog. */
static int nios_retune_clear_wait(struct bladerf *dev, uint8_t *buf,
                                  size_t flags_index, uint8_t pending_flag)
{
    uint8_t request[NIOS_PKT_LEN];
    uint64_t now_ns = 0;
    uint64_t deadline_ns;
    bool expired = false;
    int status;

    memcpy(request, buf, sizeof(request));
    status = bladerf_monotonic_now_ns(&now_ns);
    if (!nios_deadline_start(status, now_ns, 1000000000ULL, &deadline_ns)) {
        return BLADERF_ERR_UNEXPECTED;
    }

    while (true) {
        status = bladerf_monotonic_now_ns(&now_ns);
        if (!nios_deadline_check(status, now_ns, deadline_ns, &expired)) {
            return BLADERF_ERR_UNEXPECTED;
        }
        if (expired) {
            break;
        }

        memcpy(buf, request, sizeof(request));
        status = nios_access(dev, buf);
        if (status == BLADERF_ERR_TIMEOUT) {
            /* nios_usb_transaction() retains a timed-out RETUNE2 identity
             * when the session generation is known. Reissuing CLEAR_QUEUE
             * drains a late response and remains idempotent while the queue
             * cancellation is pending. Keep the outer deadline authoritative. */
            continue;
        }
        if (status != 0 || (buf[flags_index] & pending_flag) == 0) {
            return status;
        }

        usleep(120);
    }

    return BLADERF_ERR_TIMEOUT;
}

int nios_retune(struct bladerf *dev, bladerf_channel ch,
                uint64_t timestamp, uint16_t nint, uint32_t nfrac,
                uint8_t freqsel, uint8_t vcocap, bool low_band,
                uint8_t xb_gpio, bool quick_tune)
{
    int status;
    uint8_t buf[NIOS_PKT_LEN];

    uint8_t resp_flags;
    uint64_t duration;

    if (timestamp == NIOS_PKT_RETUNE_CLEAR_QUEUE) {
        log_verbose("Clearing %s retune queue.\n", channel2str(ch));
    } else {
        log_verbose("%s: channel=%s timestamp=%"PRIu64" nint=%u nfrac=%u\n\t\t\t\t"
                    "freqsel=0x%02x vcocap=0x%02x low_band=%d quick_tune=%d\n",
                    __FUNCTION__, channel2str(ch), timestamp, nint, nfrac,
                    freqsel, vcocap, low_band, quick_tune);
    }

    nios_pkt_retune_pack(buf, ch, timestamp,
                         nint, nfrac, freqsel, vcocap, low_band,
                         xb_gpio, quick_tune);

    status = timestamp == NIOS_PKT_RETUNE_CLEAR_QUEUE
        ? nios_retune_clear_wait(dev, buf, NIOS_PKT_RETUNERESP_IDX_FLAGS,
                                 NIOS_PKT_RETUNERESP_FLAG_CANCEL_PENDING)
        : nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_retune_resp_unpack(buf, &duration, &vcocap, &resp_flags);

    if ((resp_flags & NIOS_PKT_RETUNERESP_FLAG_BUSY) != 0) {
        return have_cap_dev(dev, BLADERF_CAP_RFIC_BUSY_RESPONSE)
                   ? BLADERF_ERR_WOULD_BLOCK
                   : BLADERF_ERR_FPGA_OP;
    }

    if (resp_flags & NIOS_PKT_RETUNERESP_FLAG_TSVTUNE_VALID) {
        log_verbose("%s retune operation: vcocap=%u, duration=%"PRIu64"\n",
                    channel2str(ch), vcocap, duration);
    } else {
        log_verbose("%s operation duration: %"PRIu64"\n",
                    channel2str(ch), duration);
    }

    if ((resp_flags & NIOS_PKT_RETUNERESP_FLAG_SUCCESS) == 0) {
        if (nios_retune_clear_is_pending(
                timestamp == NIOS_PKT_RETUNE_CLEAR_QUEUE, resp_flags,
                NIOS_PKT_RETUNERESP_FLAG_CANCEL_PENDING)) {
            /* nios_retune_clear_wait() owns retry and deadline policy. */
            status = 0;
        } else if (timestamp == BLADERF_RETUNE_NOW) {
            log_debug("FPGA tuning reported failure.\n");
            status = BLADERF_ERR_UNEXPECTED;
        } else if ((resp_flags &
                    NIOS_PKT_RETUNERESP_FLAG_CANCEL_FAILED) != 0) {
            log_error("FPGA time-tamer failed to acknowledge retune cancel.\n");
            status = BLADERF_ERR_UNEXPECTED;
        } else {
            log_debug("The FPGA's retune queue is full. Try again after "
                      "a previous request has completed.\n");
            status = BLADERF_ERR_QUEUE_FULL;
        }
    }

    return status;
}

static int nios_retune2_wait_now_terminal(
    struct bladerf *dev, bladerf_channel ch, uint16_t nios_profile,
    uint16_t request_token, uint32_t session_generation,
    uint32_t success_baseline, uint32_t failure_baseline,
    uint8_t *failure_stage)
{
    bladerf_module const module = BLADERF_CHANNEL_IS_TX(ch)
        ? BLADERF_MODULE_TX : BLADERF_MODULE_RX;
    /* The same bound as the tokenless NOW response wait: profile upload,
     * RX gain table and recall, or TX quadrature calibration. Past it the
     * outcome is unknown (BLADERF_ERR_TIMEOUT), never success. */
    uint64_t const wait_ns = 1000000ULL *
        (BLADERF_CHANNEL_IS_TX(ch) ? NIOS_RETUNE2_LEGACY_TX_RESPONSE_TIMEOUT_MS
                                   : NIOS_RETUNE2_LEGACY_RX_RESPONSE_TIMEOUT_MS);
    uint64_t now_ns = 0;
    uint64_t deadline_ns;
    bool expired = false;
    int status;

    status = bladerf_monotonic_now_ns(&now_ns);
    if (!nios_deadline_start(status, now_ns, wait_ns, &deadline_ns)) {
        return BLADERF_ERR_UNEXPECTED;
    }

    for (;;) {
        uint32_t success_count;
        uint32_t failure_count;
        uint32_t success_delta;
        uint32_t failure_delta;
        uint32_t current_session;

        /* A NIOS/FPGA session reset discards the accepted command and restarts
         * the completion counters; with a zero baseline nothing would ever
         * differ again. The command's outcome is unknown, so end the wait. */
        status = nios_command_session_generation_read(dev, &current_session);
        if (status != 0) {
            return status;
        }
        if (current_session != session_generation) {
            return BLADERF_ERR_UNEXPECTED;
        }

        status = nios_retune2_success_count_read(dev, module, &success_count);
        if (status == 0) {
            status = nios_retune2_failure_count_read(dev, module,
                                                      &failure_count);
        }
        if (status != 0) {
            return status;
        }

        success_delta = success_count - success_baseline;
        failure_delta = failure_count - failure_baseline;
        if (success_delta > NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH ||
            failure_delta > NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH) {
            return BLADERF_ERR_UNEXPECTED;
        }

        for (uint32_t offset = 0; offset < success_delta; ++offset) {
            uint32_t const sequence = success_baseline + 1u + offset;
            uint64_t frequency_hz;
            uint64_t timestamp;
            uint16_t completed_profile;
            uint16_t completed_token;
            uint32_t completed_session;

            status = nios_retune2_completion_read(
                dev, module, sequence, &frequency_hz, &timestamp,
                &completed_profile, &completed_session, &completed_token);
            if (status == BLADERF_ERR_WOULD_BLOCK) {
                continue;
            }
            if (status != 0) {
                return status;
            }
            if (completed_token == request_token &&
                completed_session == session_generation) {
                struct nios_retune2_device_timing device_timing = {0};

                (void)frequency_hz;
                if (timestamp == NIOS_PKT_RETUNE2_NOW &&
                    completed_profile == nios_profile &&
                    nios_retune2_completion_device_timing_read(
                        dev, module, sequence, &device_timing) == 0 &&
                    dev->nios_retune_trace.valid) {
                    dev->nios_retune_trace.device_profile_load_ticks =
                        device_timing.profile_load_ticks;
                    dev->nios_retune_trace.device_gain_table_ticks =
                        device_timing.gain_table_ticks;
                    dev->nios_retune_trace.device_pll_ticks =
                        device_timing.pll_ticks;
                    dev->nios_retune_trace.device_other_ticks =
                        device_timing.other_ticks;
                    dev->nios_retune_trace.device_gain_loader_active_ticks =
                        device_timing.gain_loader_active_ticks;
                    dev->nios_retune_trace.device_gain_loader_gap_ticks =
                        device_timing.gain_loader_gap_ticks;
                    dev->nios_retune_trace.device_gain_loader_spi_command_us =
                        device_timing.gain_loader_spi_command_us;
                    dev->nios_retune_trace.device_gain_loader_arbiter_us =
                        device_timing.gain_loader_arbiter_us;
                    dev->nios_retune_trace.device_timing_valid_mask =
                        device_timing.valid_mask;
                    if ((device_timing.valid_mask & 0x0fu) == 0x0fu) {
                        dev->nios_retune_trace.device_duration_ticks =
                            (uint64_t)device_timing.profile_load_ticks +
                            device_timing.gain_table_ticks +
                            device_timing.pll_ticks +
                            device_timing.other_ticks;
                        dev->nios_retune_trace.device_duration_valid = true;
                    }
                }
                return timestamp == NIOS_PKT_RETUNE2_NOW &&
                       completed_profile == nios_profile
                    ? 0 : BLADERF_ERR_UNEXPECTED;
            }
        }

        for (uint32_t offset = 0; offset < failure_delta; ++offset) {
            uint32_t const sequence = failure_baseline + 1u + offset;
            uint64_t timestamp;
            uint16_t failed_profile;
            uint16_t failed_token;
            uint32_t failed_session;
            uint8_t stage;

            status = nios_retune2_failure_completion_read(
                dev, module, sequence, &timestamp, &failed_profile, &stage,
                &failed_session, &failed_token);
            if (status == BLADERF_ERR_WOULD_BLOCK) {
                continue;
            }
            if (status != 0) {
                return status;
            }
            if (failed_token == request_token &&
                failed_session == session_generation) {
                if (timestamp != NIOS_PKT_RETUNE2_NOW ||
                    failed_profile != nios_profile ||
                    stage == NIOS_PKT_RETUNE2_FAILURE_NONE) {
                    return BLADERF_ERR_UNEXPECTED;
                }
                *failure_stage = stage;
                return BLADERF_ERR_FPGA_OP;
            }
        }

        /* Checked after the records were read, so a terminal record that
         * arrived before the deadline is never discarded. */
        status = bladerf_monotonic_now_ns(&now_ns);
        if (!nios_deadline_check(status, now_ns, deadline_ns, &expired)) {
            return BLADERF_ERR_UNEXPECTED;
        }
        if (expired) {
            log_debug("%s: no terminal record before the deadline.\n",
                      __FUNCTION__);
            return BLADERF_ERR_TIMEOUT;
        }
        usleep(120);
    }
}

int nios_retune2(struct bladerf *dev, bladerf_channel ch,
                 uint64_t timestamp, uint16_t nios_profile,
                 uint8_t rffe_profile, uint8_t port,
                 uint8_t spdt, uint16_t request_token)
{
    int status;
    uint8_t buf[NIOS_PKT_LEN];

    uint8_t resp_flags;
    uint8_t failure_stage;
    uint64_t duration;
    uint32_t success_baseline = 0;
    uint32_t failure_baseline = 0;
    bool tokened_async_now = timestamp == NIOS_PKT_RETUNE2_NOW &&
        request_token != 0 &&
        have_cap_dev(dev, BLADERF_CAP_RETUNE2_REQUEST_TOKEN);
    if (timestamp == NIOS_PKT_RETUNE2_CLEAR_QUEUE) {
        log_verbose("Clearing %s retune queue.\n", channel2str(ch));
    } else {
        log_verbose("%s: channel=%s timestamp=%"PRIu64" nios_profile=%u "
                    "rffe_profile=%u\n\t\t\t\tport=0x%02x spdt=0x%02x\n",
                    __FUNCTION__, channel2str(ch), timestamp, nios_profile,
                    rffe_profile, port, spdt);
    }

    if (have_cap_dev(dev, BLADERF_CAP_RETUNE2_REQUEST_TOKEN)) {
        nios_pkt_retune2_pack_token(buf, ch, timestamp, nios_profile,
                                    rffe_profile, port, spdt, request_token);
    } else {
        nios_pkt_retune2_pack(buf, ch, timestamp, nios_profile, rffe_profile,
                              port, spdt);
    }

    status = timestamp == NIOS_PKT_RETUNE2_CLEAR_QUEUE
        ? nios_retune_clear_wait(dev, buf, NIOS_PKT_RETUNE2_RESP_IDX_FLAGS,
                                 NIOS_PKT_RETUNE2_RESP_FLAG_CANCEL_PENDING)
        : (timestamp == NIOS_PKT_RETUNE2_NOW && !tokened_async_now)
              ? nios_access_with_response_timeout(
                    dev, buf,
                    BLADERF_CHANNEL_IS_TX(ch)
                        ? NIOS_RETUNE2_LEGACY_TX_RESPONSE_TIMEOUT_MS
                        : NIOS_RETUNE2_LEGACY_RX_RESPONSE_TIMEOUT_MS)
              : nios_access(dev, buf);
    if (status != 0) {
        return status;
    }

    nios_pkt_retune2_resp_unpack(buf, &duration, &resp_flags);
    if ((resp_flags & NIOS_PKT_RETUNE2_RESP_FLAG_BUSY) != 0) {
        return have_cap_dev(dev, BLADERF_CAP_RFIC_BUSY_RESPONSE)
                   ? BLADERF_ERR_WOULD_BLOCK
                   : BLADERF_ERR_FPGA_OP;
    }
    failure_stage = nios_pkt_retune2_resp_failure(buf);
    if (failure_stage != NIOS_PKT_RETUNE2_FAILURE_NONE) {
        duration = 0;
    }

    if (dev->nios_retune_trace.valid) {
        dev->nios_retune_trace.device_duration_ticks = duration;
        dev->nios_retune_trace.device_failure_stage = failure_stage;
        dev->nios_retune_trace.device_duration_valid =
            (resp_flags & NIOS_PKT_RETUNE2_RESP_FLAG_TSVTUNE_VALID) != 0;
    }

    if ((resp_flags & NIOS_PKT_RETUNE2_RESP_FLAG_ASYNC_PENDING) != 0) {
        uint32_t response_session_generation =
            (uint32_t)buf[NIOS_PKT_RETUNE2_RESP_IDX_SESSION_GENERATION] |
            ((uint32_t)buf[NIOS_PKT_RETUNE2_RESP_IDX_SESSION_GENERATION + 1]
             << 8) |
            ((uint32_t)buf[NIOS_PKT_RETUNE2_RESP_IDX_SESSION_GENERATION + 2]
             << 16) |
            ((uint32_t)buf[NIOS_PKT_RETUNE2_RESP_IDX_SESSION_GENERATION + 3]
             << 24);

        nios_pkt_retune2_resp_get_async_baseline(
            buf, &success_baseline, &failure_baseline);

        if (!tokened_async_now ||
            (resp_flags & NIOS_PKT_RETUNE2_RESP_FLAG_SUCCESS) == 0) {
            return BLADERF_ERR_UNEXPECTED;
        }
        status = nios_retune2_wait_now_terminal(
            dev, ch, nios_profile & 0xffu, request_token,
            response_session_generation, success_baseline,
            failure_baseline, &failure_stage);
        if (dev->nios_retune_trace.valid) {
            dev->nios_retune_trace.device_failure_stage = failure_stage;
            dev->nios_retune_trace.retune2_terminal_unknown =
                status != 0 && status != BLADERF_ERR_FPGA_OP;
        }
        return status;
    }

    if (resp_flags & NIOS_PKT_RETUNE2_RESP_FLAG_TSVTUNE_VALID) {
        log_debug("%s retune operation: duration=%"PRIu64"\n",
                    channel2str(ch), duration);
    } else {
        log_debug("%s operation duration: %"PRIu64"\n",
                    channel2str(ch), duration);
    }

    if ((resp_flags & NIOS_PKT_RETUNE2_RESP_FLAG_SUCCESS) == 0) {
        if (nios_retune_clear_is_pending(
                timestamp == NIOS_PKT_RETUNE2_CLEAR_QUEUE, resp_flags,
                NIOS_PKT_RETUNE2_RESP_FLAG_CANCEL_PENDING)) {
            /* nios_retune_clear_wait() owns retry and deadline policy. */
            status = 0;
        } else if (failure_stage != NIOS_PKT_RETUNE2_FAILURE_NONE) {
            log_error("NIOS RETUNE2 failed at device stage %u.\n",
                      failure_stage);
        }
        if (timestamp == BLADERF_RETUNE_NOW) {
            log_debug("FPGA tuning reported failure.\n");
            status = BLADERF_ERR_UNEXPECTED;
        } else if ((resp_flags &
                    NIOS_PKT_RETUNE2_RESP_FLAG_CANCEL_FAILED) != 0) {
            log_error("FPGA time-tamer failed to acknowledge retune cancel.\n");
            status = BLADERF_ERR_UNEXPECTED;
        } else if ((resp_flags &
                    NIOS_PKT_RETUNE2_RESP_FLAG_INVALID_TIMESTAMP) != 0) {
            log_debug("Scheduled retune timestamp is not strictly in the "
                      "future and after the last queued request.\n");
            status = BLADERF_ERR_INVAL;
        } else {
            log_debug("The FPGA's retune queue is full. Try again after "
                      "a previous request has completed.\n");
            status = BLADERF_ERR_QUEUE_FULL;
        }
    }

    return status;
}

int nios_read_trigger(struct bladerf *dev, bladerf_channel ch,
                      bladerf_trigger_signal trigger, uint8_t *value)
{
    int status;
    uint8_t nios_id;

    switch (ch) {
        case BLADERF_CHANNEL_TX(0):
            nios_id = NIOS_PKT_8x8_TX_TRIGGER_CTL;
            break;

        case BLADERF_CHANNEL_RX(0):
            nios_id = NIOS_PKT_8x8_RX_TRIGGER_CTL;
            break;

        default:
            log_debug("Invalid channel: 0x%x\n", ch);
            return BLADERF_ERR_INVAL;
    }

    /* Only 1 external trigger is currently supported */
    switch (trigger) {
        case BLADERF_TRIGGER_J71_4:
        case BLADERF_TRIGGER_J51_1:
        case BLADERF_TRIGGER_MINI_EXP_1:
            break;

        default:
            log_debug("Invalid trigger: %d\n", trigger);
            return BLADERF_ERR_INVAL;
    }

    status = nios_8x8_read(dev, nios_id, 0, value);
    if (status == 0) {
        log_verbose("%s trigger read value 0x%02x\n", channel2str(ch), *value);
    }

    return status;
}

int nios_write_trigger(struct bladerf *dev, bladerf_channel ch,
                       bladerf_trigger_signal trigger, uint8_t value)
{
    int status;
    uint8_t nios_id;

    switch (ch) {
        case BLADERF_CHANNEL_TX(0):
            nios_id = NIOS_PKT_8x8_TX_TRIGGER_CTL;
            break;

        case BLADERF_CHANNEL_RX(0):
            nios_id = NIOS_PKT_8x8_RX_TRIGGER_CTL;
            break;

        default:
            log_debug("Invalid channel: 0x%x\n", ch);
            return BLADERF_ERR_INVAL;
    }

    /* Only 1 external trigger is currently supported */
    switch (trigger) {
        case BLADERF_TRIGGER_J71_4:
        case BLADERF_TRIGGER_J51_1:
        case BLADERF_TRIGGER_MINI_EXP_1:
            break;

        default:
            log_debug("Invalid trigger: %d\n", trigger);
            return BLADERF_ERR_INVAL;
    }

    status = nios_8x8_write(dev, nios_id, 0, value);
    if (status == 0) {
        log_verbose("%s trigger write value 0x%02x\n", channel2str(ch), value);
    }

    return status;
}
