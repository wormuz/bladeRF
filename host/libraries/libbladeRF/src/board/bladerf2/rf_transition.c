/**
 * Copyright 2026 bladeRF project contributors
 *
 * This file is part of bladeRF.
 *
 * ADR-0207 BLADE_RF_EVENT_DRIVEN_RF_STATE_001: event-driven RX retune
 * transaction API. Replaces "set_frequency() then guess a sleep" with an
 * explicit, observable state machine: CONFIG_PENDING -> SPI_PROGRAMMING
 * -> PLL_ACQUIRING -> PLL_LOCKED -> ENSM_RX confirmed. Every transition is
 * backed by a real register read (REG_RX_CP_OVERRANGE_VCO_LOCK=0x247 for
 * PLL lock, REG_STATE=0x017 for ENSM state), not a fixed delay. A timeout
 * is a failure-detection signal only -- it never implies the data is
 * valid; bladerf_rx_transition_wait() returns BLADERF_ERR_TIMEOUT and the
 * caller must treat any samples from that transaction as invalid.
 *
 * This is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as
 * published by the Free Software Foundation, either version 2.1 of
 * the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this program.
 */
#include <errno.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>
#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

#include <libbladeRF.h>
#include "helpers/timeout.h"

static bool _test_rx_transition_stall(const char *stage)
{
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
    const char *requested = getenv("BLADERF_TEST_RX_TRANSITION_STALL");
    return requested != NULL && strcmp(requested, stage) == 0;
#else
    (void)stage;
    return false;
#endif
}

static void _test_rx_transition_late_observation(const char *stage)
{
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
    const char *requested =
        getenv("BLADERF_TEST_RX_TRANSITION_LATE_OBSERVATION");
    if (requested != NULL && strcmp(requested, stage) == 0) {
        /* Test-only: model a status transaction that starts before the
         * caller's deadline but returns after it. */
        usleep(150000);
    }
#else
    (void)stage;
#endif
}

#include "ad936x.h"
#include "backend/usb/nios_access.h"
#include "board/board.h"
#include "board/bladerf2/capabilities.h"
#include "bladerf2_common.h"
#include "common.h"
#include <ad9361.h>
#include "log.h"
#include "nios_pkt_8x32.h"
#include "nios_pkt_retune2.h"
#include "rf_transition_policy.h"
#include "rx_spatial_fir_policy.h"
#include "streaming/metadata.h"
#include "streaming/sync.h"
#include "rx_loss_counter_policy.h"

/* Byte-exact with sdrscanner/driver/tuner_fault.py::FAULT_REGS and
 * sdrscanner/hs_sweep/rf_transaction_trace.py -- same register map
 * verified from the Python side against this same AD9361 driver. */
#define REG_STATE_ADDR 0x017
#define REG_CALIBRATION_CTRL_ADDR 0x016
#define REG_RX_CP_VCO_LOCK_ADDR 0x247
#define REG_TX_CP_VCO_LOCK_ADDR 0x287
#define REG_BBPLL_LOCK_STATUS_ADDR 0x05e
#define VCO_LOCK_BIT BLADERF2_AD9361_VCO_LOCK_BIT
#define BBPLL_LOCK_BIT BLADERF2_AD9361_BBPLL_LOCK_BIT
#define RF_LINK_STATUS_TX_FAULT (1u << 15)
#define ENSM_STATE_MASK 0x0F
#define ENSM_STATE_RX 0x8
#define ENSM_STATE_FDD 0xA
#define RF_LINK_STATUS_RX_FAULT (1u << 14)

/* Test builds can exercise the sticky FPGA-fault handoff without relying on
 * a physical GPIF/FIFO failure. Production always uses the NIOS status word
 * as returned by the device. */
static uint32_t _rx_link_status_for_transition_test(uint32_t status)
{
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
    const char *requested = getenv("BLADERF_TEST_RX_TRANSITION_STALL");
    if (requested != NULL && strcmp(requested, "FPGA_FAULT") == 0) {
        status |= RF_LINK_STATUS_RX_FAULT;
    } else if (requested != NULL &&
               strcmp(requested, "FPGA_EPOCH_LOST") == 0) {
        status &= ~BLADERF2_RF_LINK_STATUS_RX_EPOCH_CURRENT;
    }
#endif
    return status;
}

static void _emit_event(struct bladerf *dev,
                        struct bladerf2_board_data *board_data,
                        bladerf_rf_event_type type,
                        bladerf_rf_state state,
                        uint64_t requested_hz,
                        uint64_t readback_hz,
                        uint32_t rfic_status,
                        int32_t error_code,
                        uint32_t epoch_id);

/* Poll interval while waiting for PLL lock / ENSM confirmation. Matches
 * the AD9361 driver's own ad9361_check_cal_done() cadence
 * (thirdparty/analogdevicesinc/no-OS/drivers/rf-transceiver/ad9361/
 * ad9361.c:1309, no_os_udelay(120) for non-REG_CALIBRATION_CTRL regs) --
 * not an arbitrary choice, matched to the hardware's own event-driven
 * polling granularity. */
#define POLL_INTERVAL_US 120

#define RX_FAULT_MONITOR_INTERVAL_MS 100

/* TX validity is certified by the fault monitor thread (one pass per
 * RX_FAULT_MONITOR_INTERVAL_MS); 20 missed passes = failure, not latency. */
#define BLADERF2_TX_VALIDITY_TIMEOUT_MS (20 * RX_FAULT_MONITOR_INTERVAL_MS)

static uint64_t _monotonic_ns(void)
{
    uint64_t now_ns = 0;
    (void)bladerf_monotonic_now_ns(&now_ns);
    return now_ns;
}

static void _rx_fault_monitor_stage(struct bladerf2_board_data *board_data,
                                   const char *stage)
{
    MUTEX_LOCK(&board_data->rx_fault_monitor_lock);
    snprintf(board_data->rx_fault_monitor_stage,
             sizeof(board_data->rx_fault_monitor_stage), "%s", stage);
    board_data->rx_fault_monitor_stage_started_ns = _monotonic_ns();
    MUTEX_UNLOCK(&board_data->rx_fault_monitor_lock);
}

/* Publish TX fault state to synchronous and asynchronous admission. The RX
 * epoch lock is callback-safe; USB callbacks must never wait for dev->lock. */
void bladerf2_tx_stream_set_faulted(
    struct bladerf2_board_data *board_data, bool faulted)
{
    if (board_data == NULL) {
        return;
    }

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    if (board_data->tx_stream_faulted_async != faulted) {
        board_data->tx_async_admission_generation++;
    }
    if (faulted || !board_data->tx_async_transport_faulted) {
        board_data->tx_stream_faulted_async = faulted;
        board_data->tx_async_link_certified =
            !faulted && !board_data->tx_async_fault_flush_required;
    }
    if (faulted || board_data->tx_async_fault_flush_required) {
        board_data->tx_async_rfic_state_certified = false;
    }
    COND_BROADCAST(&board_data->rx_async_epoch_cond);
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
}

uint64_t bladerf2_tx_transport_failure_generation(
    struct bladerf2_board_data *board_data)
{
    if (board_data == NULL) {
        return 0;
    }

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    const uint64_t generation =
        board_data->tx_async_transport_failure_generation;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    return generation;
}

void bladerf2_tx_stream_set_epoch_id(
    struct bladerf2_board_data *board_data, uint8_t epoch_id)
{
    if (board_data == NULL) {
        return;
    }

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    board_data->tx_async_link_epoch_id = epoch_id;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
}

int bladerf2_tx_wait_for_validity(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data;

    if (dev == NULL || dev->board_data == NULL) {
        return BLADERF_ERR_INVAL;
    }

    board_data = dev->board_data;
    if (!board_data->rx_async_epoch_cond_initialized) {
        return BLADERF_ERR_UNEXPECTED;
    }
    const uint64_t start_ns = _monotonic_ns();
    if (start_ns == 0) {
        return BLADERF_ERR_UNEXPECTED;
    }
    const uint64_t deadline_ns =
        start_ns + (uint64_t)BLADERF2_TX_VALIDITY_TIMEOUT_MS * 1000000ULL;
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    for (;;) {
        if (board_data->tx_async_fault_flush_required) {
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }
        const bool frequency_model_valid =
            bladerf2_rfic_frequency_model_valid(
                board_data->rfic_reference_clock_known,
                board_data->rfic_frequency_model_known);
        const bool admitted = bladerf2_tx_admission_allowed(
            board_data->tx_async_link_certified,
            board_data->tx_async_rfic_state_certified,
            board_data->tx_stream_faulted_async,
            board_data->tx_async_transport_faulted,
            board_data->tx_gate_abort_pending,
            board_data->tx_retune2_applied_waiting_rf_valid ||
                board_data->tx_retune_gate_release_requested,
            board_data->tx_retune2_pending_count,
            board_data->tx_retune2_completion_faulted,
            frequency_model_valid);
        if (admitted) {
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            return 0;
        }

        if (!bladerf2_tx_rfic_certificate_pending(
                board_data->tx_async_link_certified,
                board_data->tx_async_rfic_state_certified,
                board_data->tx_stream_faulted_async,
                board_data->tx_async_transport_faulted,
                board_data->tx_gate_abort_pending,
                board_data->tx_retune2_applied_waiting_rf_valid ||
                    board_data->tx_retune_gate_release_requested,
                board_data->tx_retune2_pending_count,
                board_data->tx_retune2_completion_faulted,
                frequency_model_valid)) {
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            return BLADERF_ERR_WOULD_BLOCK;
        }

        const uint64_t now_ns = _monotonic_ns();
        if (now_ns == 0) {
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            return BLADERF_ERR_UNEXPECTED;
        }
        if (now_ns >= deadline_ns) {
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            return BLADERF_ERR_TIMEOUT;
        }
        uint64_t remaining_ms = (deadline_ns - now_ns + 999999ULL) / 1000000ULL;
        const int wait_status = COND_TIMED_WAIT(
            &board_data->rx_async_epoch_cond,
            &board_data->rx_async_epoch_lock,
            (uint32_t)remaining_ms);
        if (wait_status != THREAD_SUCCESS &&
            wait_status != THREAD_TIMEOUT) {
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            return BLADERF_ERR_UNEXPECTED;
        }
    }
}

bool bladerf2_tx_stream_new_epoch(struct bladerf *dev,
                                  uint32_t link_status,
                                  uint64_t failure_generation_baseline)
{
    struct bladerf2_board_data *board_data;
    struct bladerf_rf_event event = {0};

    if (dev == NULL || dev->board_data == NULL) {
        return false;
    }

    board_data = dev->board_data;
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    board_data->tx_async_link_epoch_id = (uint8_t)(link_status >> 20);
    board_data->tx_async_rfic_state_certified = false;
    board_data->tx_first_data_admitted = false;
    board_data->tx_async_admission_generation++;
    if (!bladerf2_tx_epoch_generation_unchanged(
            board_data->tx_async_transport_failure_generation,
            failure_generation_baseline)) {
        /* A USB failure arrived while START was in flight. Its invalidation
         * event is already in history and must remain newer than any positive
         * claim for the generation being started. */
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        return false;
    }

    /* A transport/link START after a fault does not prove the FX3 endpoint
     * and FPGA sample/META queues were purged. Keep TX invalid and suppress
     * the positive event until the explicit recovery coordinator clears the
     * fault-flush latch after its complete hardware barrier. */
    if (board_data->tx_async_fault_flush_required) {
        board_data->tx_stream_faulted_async = true;
        board_data->tx_async_link_certified = false;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        return false;
    }

    board_data->tx_async_transport_faulted = false;
    board_data->tx_stream_faulted_async = false;
    board_data->tx_async_link_certified = true;
    event.host_monotonic_ns = _monotonic_ns();
    event.event_type = BLADERF_RF_EVT_TX_LINK_VALID;
    event.epoch_id = (uint8_t)(link_status >> 20);
    event.rfic_status = link_status;
    event.fpga_state = BLADERF_RF_STATE_IDLE;
    bladerf2_rf_event_append(board_data, &event);
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    return true;
}

static bool _deadline_expired(uint64_t deadline_ns)
{
    uint64_t now_ns = 0;
    const bool clock_valid = bladerf_monotonic_now_ns(&now_ns) == 0;
    return bladerf2_rf_transition_deadline_expired(
        clock_valid, now_ns, deadline_ns);
}

static int _read_rfic_reg(struct bladerf *dev, uint16_t addr, uint8_t *val)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    struct ad9361_rf_phy *phy              = board_data->phy;

    /* FPGA tuning has no host PHY. A raw status read through the NIOS AD9361
     * target is a single-register SPI read with no driver state; NIOS
     * defers it while one of its own RFIC jobs owns the bus. */
    if (board_data->tuning_mode == BLADERF_TUNING_MODE_FPGA) {
        uint64_t data = 0;
        bladerf_rfic_init_state nios_state = BLADERF_RFIC_INIT_STATE_OFF;
        int status = board_data->rfic != NULL &&
                             board_data->rfic->get_init_state != NULL
            ? board_data->rfic->get_init_state(dev, &nios_state)
            : BLADERF_ERR_UNEXPECTED;

        /* NIOS keeps serving raw reads after it latches an unknown RFIC
         * state, so the latch itself (init_state OFF) is the only evidence. */
        if (!bladerf2_rx_monitor_nios_state_readable(
                status, nios_state == BLADERF_RFIC_INIT_STATE_ON)) {
            return status != 0 ? status : BLADERF_ERR_UNEXPECTED;
        }
        status = dev->backend->ad9361_spi_read(
            dev, (uint16_t)(AD936X_READ | AD936X_CNT(1) | AD936X_ADDR(addr)),
            &data);

        if (status != 0) {
            return status;
        }
        *val = (uint8_t)((data >> 56) & 0xff);
        return 0;
    }

    int32_t ret = ad9361_spi_read(phy->spi, addr);

    if (ret < 0) {
        return BLADERF_ERR_UNEXPECTED;
    }

    *val = (uint8_t)ret;
    return 0;
}

/* A successful NIOS PIO write only confirms that the command reached the
 * control plane. Wait until the RX-clock-domain gate reports the matching
 * epoch in PENDING before changing the LO, so the data-plane fence is known
 * to be active before the RFIC starts moving. */
static int _wait_rx_epoch_fenced(struct bladerf *dev, uint8_t expected_epoch,
                                 uint64_t deadline_ns,
                                 uint32_t *status_word)
{
    uint32_t value = 0;

    if (_deadline_expired(deadline_ns)) {
        return BLADERF_ERR_TIMEOUT;
    }
    do {
        int status = nios_rx_epoch_status_read(dev, &value);
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
        _test_rx_transition_late_observation("EPOCH_FENCE_STATUS");
#endif
        if (status != 0) {
            return status;
        }
        if (_deadline_expired(deadline_ns)) {
            return BLADERF_ERR_TIMEOUT;
        }

        uint8_t state = (uint8_t)((value >>
            NIOS_PKT_8x32_RX_EPOCH_STATUS_STATE_SHIFT) &
            NIOS_PKT_8x32_RX_EPOCH_STATUS_STATE_MASK);
        uint8_t epoch = (uint8_t)((value >>
            NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_SHIFT) &
            NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_MASK);

        if (status_word != NULL) {
            *status_word = value;
        }
        if (state == NIOS_PKT_8x32_RX_EPOCH_STATE_ERROR) {
            return BLADERF_ERR_UNEXPECTED;
        }
        if (state == NIOS_PKT_8x32_RX_EPOCH_STATE_PENDING &&
            epoch == expected_epoch) {
            /* Bit 18 is the FPGA capability/arm acknowledgement for
             * sample-META epoch identity. Fail before LO programming on
             * older images that only provide the timestamp boundary. */
            if ((value & NIOS_PKT_8x32_RX_EPOCH_STATUS_META_ENABLED) == 0) {
                return BLADERF_ERR_UNSUPPORTED;
            }
            if (!nios_pkt_8x32_rx_epoch_status_is_fenced(
                    value, expected_epoch)) {
                return BLADERF_ERR_UNEXPECTED;
            }
            return 0;
        }

        usleep(POLL_INTERVAL_US);
    } while (!_deadline_expired(deadline_ns));

    return BLADERF_ERR_TIMEOUT;
}

/* FPGA epoch IDs are 8-bit state owned by the fabric and survive a host
 * close/reopen while the FPGA remains loaded.  They must not be derived from
 * rf_transition_current_id, whose lifetime is one libbladeRF handle. */
static int _read_rx_epoch_state(struct bladerf *dev, uint32_t *status_word,
                                uint8_t *state, uint8_t *epoch)
{
    uint32_t value;
    int status = nios_rx_epoch_status_read(dev, &value);
    if (status != 0) {
        return status;
    }

    *status_word = value;
    *state = (uint8_t)((value >>
        NIOS_PKT_8x32_RX_EPOCH_STATUS_STATE_SHIFT) &
        NIOS_PKT_8x32_RX_EPOCH_STATUS_STATE_MASK);
    *epoch = (uint8_t)((value >>
        NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_SHIFT) &
        NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_MASK);
    return 0;
}

/* Keep test-only NIOS ABORT failure injection on the shared command path
 * so both failed-transition cleanup and legacy-setter fencing exercise the
 * same failure boundary. Production builds always issue the real command. */
static int _rx_epoch_abort_command(struct bladerf *dev)
{
#ifdef BLADERF_ENABLE_TEST_RX_ABORT_FAULT_INJECTION
    const char *fail_setting = getenv("BLADERF_TEST_FAIL_RX_EPOCH_ABORT");
    if (fail_setting != NULL && fail_setting[0] != '\0') {
        return BLADERF_ERR_UNEXPECTED;
    }
#endif
    return nios_rx_epoch_ctrl_cmd(
        dev, NIOS_PKT_8x32_RX_EPOCH_CMD_ABORT, 0);
}

/* The FPGA transport-fault vector is sticky across RX epochs: only a link
 * START or CLEAR_FAULTS resets it, an epoch ARM does not. One host stall
 * (process stopped 0.3 s: GPIF timeout, causes 0x101ff184) therefore failed
 * every later in-stream transition with RX_HOST_STARVED until the stream was
 * restarted. That loss belongs to the previous epoch: publish it with its
 * causes, then clear, so the new epoch is certified on its own faults. A link
 * that is really wedged still fails the new certification (no host data).
 * CLEAR_FAULTS also clears the TX vector, so a TX fault is left latched. */
static int _clear_prior_epoch_rx_fault(struct bladerf *dev,
                                       struct bladerf2_board_data *board_data)
{
    uint32_t link_status = 0;
    uint32_t causes = 0;
    int status = nios_rf_link_status_read(dev, &link_status);

    if (status != 0) {
        return status;
    }
    if ((link_status & BLADERF2_RF_LINK_STATUS_VERSION_MASK) !=
            BLADERF2_RF_LINK_STATUS_VERSION_2 ||
        (link_status & RF_LINK_STATUS_RX_FAULT) == 0) {
        return 0;
    }
    if ((link_status & RF_LINK_STATUS_TX_FAULT) != 0) {
        log_warning("%s: RX and TX faults latched (status=0x%08x); not "
                    "clearing, the TX fault would be lost\n",
                    __FUNCTION__, link_status);
        return 0;
    }

    bool causes_valid = nios_rx_fault_causes_read(dev, &causes) == 0 &&
        (causes & NIOS_PKT_8x32_RX_FAULT_CAUSES_MASK) != 0;
    uint32_t snapshot = causes_valid
        ? (BLADERF_RF_FPGA_RX_FAULT_CAUSES_VALID |
           (causes & NIOS_PKT_8x32_RX_FAULT_CAUSES_MASK))
        : link_status;
    int fault_error = (causes_valid &&
                       (causes & BLADERF_RF_FPGA_RX_FAULT_GPIF_TIMEOUT) != 0)
        ? BLADERF_ERR_RX_HOST_STARVED : BLADERF_ERR_UNEXPECTED;

    log_warning("%s: clearing prior-epoch FPGA RX fault before ARM: "
                "status=0x%08x causes=0x%08x\n",
                __FUNCTION__, link_status, causes);
    _emit_event(dev, board_data, BLADERF_RF_EVT_RX_STREAM_OVERRUN,
                BLADERF_RF_STATE_RX_DATA_INVALID, 0, 0, snapshot,
                fault_error, board_data->rf_transition_certified_epoch_id);
    return nios_rf_link_cfg_cmd(
        dev, NIOS_PKT_8x32_RF_LINK_CMD_CLEAR_FAULTS, 0);
}

/* A previous handle may have closed while its FPGA gate was still fenced.
 * Invalidate that incomplete epoch, then allocate the next ID relative to
 * the persistent FPGA epoch rather than the new handle. The gate remains
 * fail-closed in ERROR until the next explicit ARM. */
static int _prepare_rx_epoch_id(struct bladerf *dev, uint64_t deadline_ns,
                                uint8_t *epoch_id, uint32_t *status_word)
{
    uint8_t state, current_epoch;
    if (_deadline_expired(deadline_ns)) {
        return BLADERF_ERR_TIMEOUT;
    }
    int status = _read_rx_epoch_state(dev, status_word, &state, &current_epoch);
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
    _test_rx_transition_late_observation("EPOCH_PREPARE_STATUS");
#endif
    if (status != 0) {
        return status;
    }
    if (_deadline_expired(deadline_ns)) {
        return BLADERF_ERR_TIMEOUT;
    }

    if (state != NIOS_PKT_8x32_RX_EPOCH_STATE_ACTIVE &&
        state != NIOS_PKT_8x32_RX_EPOCH_STATE_ERROR) {
        status = _rx_epoch_abort_command(dev);
        if (status != 0) {
            return status;
        }
        if (_deadline_expired(deadline_ns)) {
            return BLADERF_ERR_TIMEOUT;
        }

        do {
            status = _read_rx_epoch_state(dev, status_word, &state,
                                          &current_epoch);
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
            _test_rx_transition_late_observation("EPOCH_ABORT_STATUS");
#endif
            if (status != 0) {
                return status;
            }
            if (_deadline_expired(deadline_ns)) {
                return BLADERF_ERR_TIMEOUT;
            }
            if (state == NIOS_PKT_8x32_RX_EPOCH_STATE_ERROR) {
                break;
            }
            usleep(POLL_INTERVAL_US);
        } while (!_deadline_expired(deadline_ns));

        if (state != NIOS_PKT_8x32_RX_EPOCH_STATE_ERROR) {
            return BLADERF_ERR_TIMEOUT;
        }
    }

    if (_deadline_expired(deadline_ns)) {
        return BLADERF_ERR_TIMEOUT;
    }
    *epoch_id = bladerf2_rx_transition_next_epoch_id(current_epoch);
    return 0;
}

static void _abort_transition(struct bladerf *dev,
                              struct bladerf2_board_data *board_data,
                              int transition_status,
                              struct bladerf_rf_event *final_event)
{
    int abort_status = 0;
    int sync_status = bladerf2_rx_transition_host_revoke(
        dev, &board_data->sync[BLADERF_RX], transition_status);

    if (board_data->rf_transition_required_events_mask &
        BLADERF_RF_REQUIRE_EPOCH_VALID) {
        abort_status = _rx_epoch_abort_command(dev);
    }

    if (abort_status != 0 || sync_status != 0) {
        /* Preserve the primary transition error returned to the caller, but
         * make failed cleanup explicit. Host admission was revoked before
         * either cleanup operation, so this report does not guard IQ safety. */
        _emit_event(dev, board_data, BLADERF_RF_EVT_RX_EPOCH_ABORT_FAILED,
                    BLADERF_RF_STATE_ERROR, 0, 0, 0,
                    abort_status != 0 ? abort_status : sync_status,
                    board_data->rf_transition_epoch_id);
    }

    WITH_MUTEX(&dev->lock, {
        board_data->rf_transition_pending = false;
        board_data->rf_transition_waiting = false;
        board_data->rf_transition_setter_active = false;
        if (final_event != NULL) {
            MUTEX_LOCK(&board_data->rf_transition_event_lock);
            const bool found = bladerf2_rf_event_latest_transition_result_for_transaction(
                board_data->rf_transition_events,
                BLADERF2_RF_EVENT_HISTORY_SIZE,
                board_data->rf_transition_event_head,
                board_data->rf_transition_event_count,
                board_data->rf_transition_current_id, final_event);
            MUTEX_UNLOCK(&board_data->rf_transition_event_lock);
            if (!found) {
                memset(final_event, 0, sizeof(*final_event));
                final_event->transaction_id =
                    board_data->rf_transition_current_id;
                final_event->event_type = BLADERF_RF_EVT_ERROR;
                final_event->fpga_state = BLADERF_RF_STATE_ERROR;
                final_event->error_code = BLADERF_ERR_UNEXPECTED;
            }
        }
    });
}

static int _fail_transition(struct bladerf *dev,
                            struct bladerf2_board_data *board_data,
                            int status,
                            struct bladerf_rf_event *final_event)
{
    _abort_transition(dev, board_data, status, final_event);
    return status;
}

static int _fail_transition_for_close(
    struct bladerf *dev, struct bladerf2_board_data *board_data,
    struct bladerf_rf_event *final_event)
{
    _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                BLADERF_RF_STATE_ERROR, 0, 0, 0,
                BLADERF_ERR_ABORTED, board_data->rf_transition_epoch_id);
    return _fail_transition(dev, board_data, BLADERF_ERR_ABORTED,
                            final_event);
}

static void _emit_event_with_timestamp_for_transaction(struct bladerf *dev,
                        struct bladerf2_board_data *board_data,
                        bladerf_rf_event_type type,
                        bladerf_rf_state state,
                        uint64_t requested_hz,
                        uint64_t readback_hz,
                        uint32_t rfic_status,
                        int32_t error_code,
                        uint32_t epoch_id,
                        uint64_t host_monotonic_ns,
                        uint64_t fpga_timestamp,
                        uint32_t flags,
                        uint32_t transaction_id,
                        bool inherit_transaction_context)
{
    struct bladerf_rf_event event = {0};
    uint32_t invalidation_channel_flags = 0;

    /* Later events (PLL, ENSM, epoch-valid) are emitted by wait(), which
     * does not receive the original request again. Preserve the requested
     * frequency and the readback value known at this point in the
     * transaction; zero readback means verification has not happened yet. */
    event.fpga_timestamp    = fpga_timestamp;
    /* 0 unless the FPGA data-plane epoch gate actually reported one
     * (ADR-0207 §6, BLADERF_RF_EVT_RX_EPOCH_VALID) -- every other event
     * type passes 0 explicitly, which is honest: there is no epoch to
     * report before the gate confirms one opened. */
    event.epoch_id           = epoch_id;
    event.rfic_status        = rfic_status;
    event.fpga_state = state;
    event.event_type = type;
    event.flags = flags;
    event.error_code         = error_code;

    WITH_MUTEX(&dev->lock, {
        event.host_monotonic_ns = host_monotonic_ns != 0 ?
                                  host_monotonic_ns : _monotonic_ns();
        event.transaction_id = inherit_transaction_context ?
                               board_data->rf_transition_current_id :
                               transaction_id;
        if (inherit_transaction_context) {
            if (type == BLADERF_RF_EVT_RX_DATA_INVALIDATED) {
                /* Invalidation reason bits share the flags word with legacy
                 * channel metadata. Keep the reason byte-for-byte intact and
                 * publish channel provenance as an adjacent companion event. */
                invalidation_channel_flags =
                    bladerf2_rx_transition_channel_event_flags(
                        board_data->rf_transition_current_channel,
                        board_data->rf_transition_current_channel_valid);
            } else {
                event.flags |= BLADERF_RF_EVENT_F_TRANSITION_CHANNEL_VALID;
                if (board_data->rf_transition_current_channel ==
                    BLADERF_CHANNEL_RX(1)) {
                    event.flags |= BLADERF_RF_EVENT_F_TRANSITION_RX2;
                }
            }
        }
        if (inherit_transaction_context && requested_hz == 0) {
            requested_hz = board_data->rf_transition_requested_frequency_hz;
        }
        if (inherit_transaction_context && readback_hz == 0) {
            readback_hz = board_data->rf_transition_readback_frequency_hz;
        }
        event.requested_rx_lo_hz = requested_hz;
        event.readback_rx_lo_hz = readback_hz;

        if (inherit_transaction_context) {
            board_data->rf_transition_last_event = event;
        }
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        if (inherit_transaction_context &&
            type == BLADERF_RF_EVT_RX_EPOCH_VALID) {
            board_data->rf_transition_epoch_certified = false;
            board_data->rf_transition_first_host_data_reported = false;
            memset(&board_data->rf_transition_first_host_data_event, 0,
                   sizeof(board_data->rf_transition_first_host_data_event));
            board_data->rx_async_have_expected_timestamp = false;
        } else if (inherit_transaction_context &&
                   state != BLADERF_RF_STATE_RX_DATA_VALID) {
            board_data->rf_transition_epoch_certified = false;
            board_data->rf_transition_first_host_data_reported = false;
        }
        /* RX_EPOCH_VALID is durable before the host admission commit below.
         * Keep async admission uncertified until that commit so a late or
         * failed host activation cannot leak IQ after wait() reports error. */
        MUTEX_LOCK(&board_data->rf_transition_event_lock);
        if (type == BLADERF_RF_EVT_RX_DATA_INVALIDATED) {
            bladerf2_rf_event_append_rx_invalidation_locked(
                board_data, &event, invalidation_channel_flags);
        } else {
            bladerf2_rf_event_append_locked(board_data, &event);
        }
        MUTEX_UNLOCK(&board_data->rf_transition_event_lock);
        COND_BROADCAST(&board_data->rx_async_epoch_cond);
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        if (inherit_transaction_context) {
            board_data->rf_transition_state = state;
        }
    });
}

static void _emit_event_with_timestamp(struct bladerf *dev,
                        struct bladerf2_board_data *board_data,
                        bladerf_rf_event_type type,
                        bladerf_rf_state state,
                        uint64_t requested_hz,
                        uint64_t readback_hz,
                        uint32_t rfic_status,
                        int32_t error_code,
                        uint32_t epoch_id,
                        uint64_t host_monotonic_ns,
                        uint64_t fpga_timestamp,
                        uint32_t flags)
{
    _emit_event_with_timestamp_for_transaction(
        dev, board_data, type, state, requested_hz, readback_hz, rfic_status,
        error_code, epoch_id, host_monotonic_ns, fpga_timestamp, flags,
        0, true);
}

struct rx_epoch_admission_context {
    struct bladerf2_board_data *board_data;
    struct bladerf_rf_event event;
    bool admission_lock_held;
};

static int _prepare_async_rx_epoch_admission(void *context,
                                             uint64_t deadline_ns)
{
    struct rx_epoch_admission_context *admission = context;

    if (admission == NULL) {
        return BLADERF_ERR_INVAL;
    }
    return bladerf2_rx_epoch_admission_prepare(
        admission->board_data, &admission->event, deadline_ns,
        &admission->admission_lock_held);
}

static void _finish_async_rx_epoch_admission(void *context)
{
    struct rx_epoch_admission_context *admission = context;
    if (admission != NULL && admission->admission_lock_held) {
        bladerf2_rx_epoch_admission_finish(
            admission->board_data, &admission->admission_lock_held);
    }
}

static void _emit_event(struct bladerf *dev,
                        struct bladerf2_board_data *board_data,
                        bladerf_rf_event_type type,
                        bladerf_rf_state state,
                        uint64_t requested_hz,
                        uint64_t readback_hz,
                        uint32_t rfic_status,
                        int32_t error_code,
                        uint32_t epoch_id)
{
    _emit_event_with_timestamp(dev, board_data, type, state, requested_hz,
                               readback_hz, rfic_status, error_code,
                               epoch_id, 0, 0, 0);
}

#define RF_LINK_STATUS_VERSION_MASK BLADERF2_RF_LINK_STATUS_VERSION_MASK
#define RF_LINK_STATUS_VERSION_2 BLADERF2_RF_LINK_STATUS_VERSION_2

static bool _test_runtime_rx_fault(void)
{
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
    const char *requested = getenv("BLADERF_TEST_RX_TRANSITION_STALL");
    return requested != NULL && strcmp(requested, "RUNTIME_FPGA_FAULT") == 0;
#else
    return false;
#endif
}

static bool _test_runtime_rx_loss_counter(uint64_t *count)
{
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
    const char *requested = getenv("BLADERF_TEST_RX_TRANSITION_STALL");
    if (count != NULL && requested != NULL &&
        strcmp(requested, "RUNTIME_FPGA_RX_LOSS") == 0) {
        ++*count;
        return true;
    }
#else
    (void)count;
#endif
    return false;
}

static bool _test_runtime_rx_status_unavailable(void)
{
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
    const char *requested = getenv("BLADERF_TEST_RX_TRANSITION_STALL");
    return requested != NULL &&
        (strcmp(requested, "RUNTIME_FPGA_STATUS_READ_FAILURE") == 0 ||
         strcmp(requested, "RUNTIME_FPGA_STATUS_VERSION") == 0);
#else
    return false;
#endif
}

static const char *_runtime_rx_monitor_test_mode(void)
{
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
    return getenv("BLADERF_TEST_RX_TRANSITION_STALL");
#else
    return NULL;
#endif
}

struct rx_fault_event_publish_context {
    struct bladerf2_board_data *board_data;
    struct bladerf_rf_event event;
    uint32_t channel_flags;
};

/* The sync generation lock is held while this callback runs. Commit the
 * durable invalidation event before releasing that lock, so a sync reader
 * cannot observe revocation and return before the reason is visible in event
 * history. */
static void _revoke_rx_fault_and_publish_event(void *context)
{
    struct rx_fault_event_publish_context *publish = context;

    bladerf2_rx_epoch_revoke_admission(publish->board_data);
    bladerf2_rf_event_append_rx_invalidation(
        publish->board_data, &publish->event, publish->channel_flags);
}

/* Revoke exactly the epoch whose sticky hardware fault was observed. The
 * device lock serializes this reservation against setters and transitions;
 * the epoch lock is the async admission linearization point. */
static void _invalidate_faulted_rx_epoch(struct bladerf *dev,
                                         uint32_t observed_transaction_id,
                                         uint8_t observed_epoch_id,
                                         uint32_t rf_link_status,
                                         uint32_t reason,
                                         int monitor_error)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    struct bladerf_rf_event event = {0};
    struct rx_fault_event_publish_context publish = {0};
    bool invalidate = false;
    bool epoch_contract_enabled = false;
    int sync_status = 0;
    int abort_status = 0;

    WITH_MUTEX(&dev->lock, {
        if (!board_data->rf_transition_pending &&
            !board_data->rf_transition_setter_active &&
            board_data->rf_link_dir_on[0]) {
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            if (board_data->rf_transition_epoch_contract_enabled &&
                board_data->rf_transition_epoch_certified &&
                bladerf2_rx_fault_observation_is_current(
                    observed_transaction_id,
                    board_data->rf_transition_current_id,
                    observed_epoch_id,
                    board_data->rf_transition_certified_epoch_id)) {
                epoch_contract_enabled = true;
                invalidate = true;
            }
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            if (invalidate) {
                board_data->rf_transition_setter_active = true;
                event.host_monotonic_ns = _monotonic_ns();
                event.transaction_id = observed_transaction_id;
                event.epoch_id = observed_epoch_id;
                event.requested_rx_lo_hz =
                    board_data->rf_transition_requested_frequency_hz;
                event.readback_rx_lo_hz =
                    board_data->rf_transition_readback_frequency_hz;
                event.fpga_state = BLADERF_RF_STATE_RX_DATA_INVALID;
                event.event_type = BLADERF_RF_EVT_RX_DATA_INVALIDATED;
                event.flags = reason;
                event.rfic_status = rf_link_status;
                event.error_code = monitor_error;
                publish.board_data = board_data;
                publish.event = event;
                publish.channel_flags =
                    bladerf2_rx_transition_channel_event_flags(
                        board_data->rf_transition_current_channel,
                        board_data->rf_transition_epoch_contract_enabled &&
                            board_data->rf_transition_current_channel_valid);
                /* Revoke async/sync admission and publish its reason while
                 * the sync generation lock still excludes data readers. */
                sync_rx_epoch_revoke_delivery_with_callback(
                    &board_data->sync[BLADERF_RX],
                    _revoke_rx_fault_and_publish_event, &publish);
            }
        }
    });

    if (!invalidate) {
        return;
    }

    /* The sync generation fence and durable event are now committed. Reset
     * per-epoch notification state before issuing the NIOS ABORT request. */
    bladerf2_rx_data_withheld_reset(dev);

    if (epoch_contract_enabled) {
        abort_status = _rx_epoch_abort_command(dev);
    }
    if (abort_status != 0) {
        event.host_monotonic_ns = _monotonic_ns();
        event.event_type = BLADERF_RF_EVT_RX_EPOCH_ABORT_FAILED;
        event.fpga_state = BLADERF_RF_STATE_ERROR;
        event.error_code = abort_status;
        bladerf2_rf_event_append(board_data, &event);
    }

    /* Publish and close the FPGA gate before touching sync state. A reader
     * may hold sync->lock while waiting for a buffer; waiting for that lock
     * here would otherwise delay the first durable invalidation event until
     * the stream timeout. */
    sync_status = sync_rx_epoch_invalidate(&board_data->sync[BLADERF_RX]);
    if (sync_status != 0) {
        event.host_monotonic_ns = _monotonic_ns();
        event.event_type = BLADERF_RF_EVT_ERROR;
        event.fpga_state = BLADERF_RF_STATE_ERROR;
        event.error_code = sync_status;
        bladerf2_rf_event_append(board_data, &event);
    }

    event.host_monotonic_ns = _monotonic_ns();
    event.event_type = BLADERF_RF_EVT_RX_STREAM_OVERRUN;
    event.fpga_state = BLADERF_RF_STATE_RX_DATA_INVALID;
    event.flags = BLADERF_RF_STREAM_STATUS_OVERRUN |
                  BLADERF_RF_STREAM_STATUS_RUNTIME_STATE_FAULT |
                  bladerf2_rx_current_transition_channel_event_flags(
                      board_data);
    event.error_code = sync_status != 0 ? sync_status :
        (monitor_error != 0 ? monitor_error : BLADERF_ERR_UNEXPECTED);
    bladerf2_rf_event_append(board_data, &event);

    WITH_MUTEX(&dev->lock, {
        board_data->rf_transition_state = BLADERF_RF_STATE_RX_DATA_INVALID;
        board_data->rf_transition_last_event = event;
        board_data->rf_transition_setter_active = false;
    });
}

/* TX can finish a scheduled recall while its data link is disabled. Read-only
 * pairing here detects a completion with no accepted host request without
 * probing the inactive RFIC or consuming records needed by the active monitor.
 * Caller holds dev->lock so queue mutation and NIOS reads stay serialized. */
static bool tx_retune_completion_batch_matches_pending(
    struct bladerf *dev, struct bladerf2_board_data *board_data,
    uint32_t baseline, uint32_t observed, uint8_t pending_count,
    uint32_t *completed_out, int *read_status_out)
{
    bool matched[NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH] = { false };
    uint32_t completed = observed - baseline;
    uint32_t sequence = baseline;

    *completed_out = completed;
    *read_status_out = 0;
    if (completed == 0) {
        return true;
    }
    if (!bladerf2_retune_completion_batch_valid(
            completed, pending_count,
            NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH)) {
        return false;
    }

    for (uint32_t n = 0; n < completed; ++n) {
        uint64_t readback_frequency_hz = 0;
        uint64_t scheduled_timestamp = 0;
        uint16_t nios_profile = 0;
        uint32_t session_generation = 0;
        uint16_t request_token = 0;
        bool request_found = false;
        uint32_t i;
        int status = nios_retune2_completion_read(
            dev, BLADERF_MODULE_TX, ++sequence, &readback_frequency_hz,
            &scheduled_timestamp, &nios_profile, &session_generation,
            &request_token);
        if (status != 0) {
            *read_status_out = status;
            return false;
        }

        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        for (i = 0; i < NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
            if (!matched[i] && board_data->tx_retune2_pending[i].valid &&
                bladerf2_retune_completion_matches(
                    board_data->tx_retune2_pending[i].timestamp,
                    board_data->tx_retune2_pending[i].requested_frequency_hz,
                    board_data->tx_retune2_pending[i].nios_profile,
                    board_data->tx_retune2_pending[i].session_generation,
                    board_data->tx_retune2_pending[i].request_token,
                    scheduled_timestamp, readback_frequency_hz,
                    nios_profile, session_generation, request_token)) {
                matched[i] = true;
                request_found = true;
                break;
            }
        }
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        if (!request_found) {
            return false;
        }
    }

    return true;
}

/* Drain TX failure records while the device mutex serializes the NIOS
 * selector/read sequence against every other 8x32 transaction. A counter
 * delta is only a hint: every record must still match one pending request
 * across timestamp, profile, command session, and host token. */
static bool tx_retune_failure_batch_consume(
    struct bladerf *dev, struct bladerf2_board_data *board_data,
    uint32_t baseline, uint32_t observed, int32_t *error_out,
    bool *retryable_out)
{
    uint32_t delta = observed - baseline;
    bool matched[NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH] = { false };
    uint8_t pending_count;

    *retryable_out = false;
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    pending_count = board_data->tx_retune2_pending_count;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

    *error_out = BLADERF_ERR_UNEXPECTED;
    if (!have_cap(board_data->capabilities,
                  BLADERF_CAP_RETUNE2_REQUEST_TOKEN) ||
        !bladerf2_retune_completion_batch_valid(
            delta, pending_count, NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH)) {
        return false;
    }

    for (uint32_t offset = 0; offset < delta; ++offset) {
        const uint32_t sequence = baseline + offset + 1u;
        uint64_t timestamp = 0;
        uint16_t profile = 0;
        uint8_t stage = NIOS_PKT_RETUNE2_FAILURE_NONE;
        uint32_t session_generation = 0;
        uint16_t request_token = 0;
        uint64_t requested_frequency_hz = 0;
        bool found = false;
        int status = nios_retune2_failure_completion_read(
            dev, BLADERF_MODULE_TX, sequence, &timestamp, &profile, &stage,
            &session_generation, &request_token);
        if (status != 0) {
            *error_out = status;
            *retryable_out = bladerf2_retune_failure_read_retryable(
                status == BLADERF_ERR_WOULD_BLOCK, offset);
            return false;
        }

        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        for (uint32_t i = 0;
             i < NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
            if (!matched[i] && board_data->tx_retune2_pending[i].valid &&
                bladerf2_retune_failure_matches(
                    board_data->tx_retune2_pending[i].timestamp,
                    board_data->tx_retune2_pending[i].nios_profile,
                    board_data->tx_retune2_pending[i].session_generation,
                    board_data->tx_retune2_pending[i].request_token,
                    timestamp, profile, session_generation, request_token)) {
                matched[i] = true;
                requested_frequency_hz =
                    board_data->tx_retune2_pending[i].requested_frequency_hz;
                board_data->tx_retune2_pending[i].valid = false;
                if (board_data->tx_retune2_pending_count != 0) {
                    board_data->tx_retune2_pending_count--;
                }
                found = true;
                break;
            }
        }
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        if (!found) {
            return false;
        }

        bladerf2_tx_retune_failure_detail_event(
            dev, timestamp, requested_frequency_hz, stage,
            BLADERF_ERR_FPGA_OP);
    }

    *error_out = 0;
    return true;
}

static void *rx_fault_monitor_task(void *arg)
{
    struct bladerf *dev = arg;
    struct bladerf2_board_data *board_data = dev->board_data;
    bool rx_retune_failure_test_injected = false;
    uint32_t rx_retune_failure_test_count = 0;

    for (;;) {
        bool stop;
        MUTEX_LOCK(&board_data->rx_fault_monitor_lock);
        if (!board_data->rx_fault_monitor_stop) {
            (void)COND_TIMED_WAIT(&board_data->rx_fault_monitor_cond,
                                  &board_data->rx_fault_monitor_lock,
                                  RX_FAULT_MONITOR_INTERVAL_MS);
        }
        stop = board_data->rx_fault_monitor_stop;
        MUTEX_UNLOCK(&board_data->rx_fault_monitor_lock);
        if (stop) {
            break;
        }

        bool should_poll = false;
        bool should_poll_tx = false;
        bool should_poll_tx_retune = false;
        bool should_poll_rx_retune = false;
        bool should_poll_reference_clock = false;
        bool tx_fir_config_valid = false;
        bool tx_retune2_watch_active = false;
        bool rx_retune2_watch_active = false;
        uint8_t tx_retune2_pending_count = 0;
        uint8_t rx_retune2_pending_count = 0;
        bool rfic_status_poll_allowed = false;
        bool rx_sweep_active = false;
        uint64_t rx_retune2_watch_generation = 0;
        bool tx_rfic_status_observed = false;
        bool epoch_certified = false;
        uint32_t transaction_id = 0;
        uint32_t tx_channel_state_generation = 0;
        uint8_t epoch_id = 0;
        uint32_t rx_channel_event_flags = 0;
        bladerf_frequency observed_requested_rx_lo_hz = 0;
        bladerf_frequency observed_readback_rx_lo_hz = 0;
        uint32_t rf_link_status = 0;
        uint32_t rx_epoch_status_word = 0;
        uint32_t rx_fault_causes = 0;
        bool rx_fault_causes_valid = false;
        bool rx_fault_causes_read_attempted = false;
        uint8_t pll_status = 0;
        uint8_t tx_pll_status = 0;
        uint8_t ensm_status = 0;
        uint8_t bbpll_status = 0;
        uint8_t tx_calibration_status = 0;
        uint32_t rffe_status = 0;
        uint8_t expected_rx_channel_mask = 0;
        bool expected_rx_channel_mask_valid = false;
        int rx_channel_status = 0;
        int rx_epoch_status_status = 0;
        uint8_t rx_epoch_gate_state = 0;
        uint8_t rx_epoch_gate_id = 0;
        uint64_t rx_loss_count = 0;
        uint32_t rx_fence_ctx = 0;
        uint64_t tx_loss_count = 0;
        uint64_t tx_loss_count_observation_sequence = 0;
        uint32_t tx_retune2_failure_count = 0;
        uint32_t tx_retune2_success_count = 0;
        uint32_t rx_retune2_failure_count = 0;
        uint32_t rx_retune2_success_count = 0;
        int status = 0;
        int loss_count_status = 0;
        int tx_loss_count_status = 0;
        int tx_retune2_status = 0;
        int tx_retune2_success_status = 0;
        int rx_retune2_status = 0;
        int rx_retune2_success_status = 0;
        int rfic_status = 0;
        int tx_rfic_status = 0;
        int rx_fault_causes_status = 0;
        int reference_clock_status = 0;
        bool reference_clock_fault = false;
        bool frequency_model_fault = false;
        bool reference_clock_known = false;
        bool tx_rfic_fault_injected = false;

        /* NIOS bulk control and AD9361 SPI requests share serialization with
         * configuration traffic. Hold dev->lock only across these short
         * status reads, and never perform them from a libusb stream callback. */
        WITH_MUTEX(&dev->lock, {
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            epoch_certified =
                board_data->rf_transition_epoch_contract_enabled &&
                board_data->rf_transition_epoch_certified;
            epoch_id = board_data->rf_transition_certified_epoch_id;
            rx_channel_event_flags =
                bladerf2_rx_transition_channel_event_flags(
                    board_data->rf_transition_current_channel,
                    board_data->rf_transition_epoch_contract_enabled &&
                        board_data->rf_transition_current_channel_valid);
            expected_rx_channel_mask = board_data->rx_channel_enable_mask;
            expected_rx_channel_mask_valid =
                board_data->rx_channel_enable_mask_valid;
            reference_clock_known =
                board_data->rfic_reference_clock_known;
            frequency_model_fault = reference_clock_known &&
                !board_data->rfic_frequency_model_known;
            tx_retune2_pending_count = board_data->tx_retune2_pending_count;
            rx_retune2_pending_count = board_data->rx_retune2_pending_count;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            transaction_id = board_data->rf_transition_current_id;
            observed_requested_rx_lo_hz =
                board_data->rf_transition_requested_frequency_hz;
            observed_readback_rx_lo_hz =
                board_data->rf_transition_readback_frequency_hz;
            tx_retune2_watch_active =
                board_data->tx_retune2_failure_watch_active;
            rx_retune2_watch_active =
                board_data->rx_retune2_failure_watch_active;
            rx_retune2_watch_generation =
                board_data->rx_retune2_failure_watch_generation;
            tx_channel_state_generation =
                board_data->tx_channel_state_generation;
            should_poll = board_data->state == STATE_INITIALIZED &&
                board_data->rf_link_dir_on[0] && epoch_certified &&
                !board_data->rf_transition_pending &&
                !board_data->rf_transition_setter_active &&
                !board_data->tx_frequency_reconfigure_active &&
                !board_data->tx_rf_config_operation_active;
            should_poll_tx = board_data->state == STATE_INITIALIZED &&
                board_data->rf_link_dir_on[1] &&
                !board_data->rf_transition_pending &&
                !board_data->rf_transition_setter_active &&
                !board_data->tx_frequency_reconfigure_active &&
                !board_data->tx_rf_config_operation_active;
            tx_fir_config_valid = board_data->phy != NULL &&
                board_data->phy->fir_config_valid;
            should_poll_tx_retune = board_data->state == STATE_INITIALIZED &&
                tx_retune2_watch_active &&
                !board_data->rf_transition_pending &&
                !board_data->rf_transition_setter_active &&
                !board_data->tx_frequency_reconfigure_active &&
                !board_data->tx_rf_config_operation_active;
            should_poll_rx_retune = board_data->state == STATE_INITIALIZED &&
                rx_retune2_watch_active &&
                !board_data->rf_transition_setter_active &&
                /* A sweep session collects its own RX records. */
                !board_data->rx_sweep.active;
            should_poll_reference_clock = (should_poll || should_poll_tx) &&
                tx_retune2_pending_count == 0 &&
                rx_retune2_pending_count == 0;
            rfic_status_poll_allowed = tx_retune2_pending_count == 0 &&
                rx_retune2_pending_count == 0;
            rx_sweep_active = board_data->rx_sweep.active;
            if (should_poll || should_poll_tx || should_poll_tx_retune ||
                should_poll_rx_retune) {
                if (should_poll_reference_clock) {
                    _rx_fault_monitor_stage(board_data, "RFFE status");
                    rx_channel_status = dev->backend->rffe_control_read(
                        dev, &rffe_status);
                    uint32_t config_gpio = 0;
                    const int config_gpio_status =
                        dev->backend->config_gpio_read(dev, &config_gpio);
                    if (!reference_clock_known) {
                        reference_clock_status = BLADERF_ERR_WOULD_BLOCK;
                    }
                    if (reference_clock_status == 0 &&
                        config_gpio_status == 0 &&
                        (config_gpio & (1u << CFG_GPIO_CLOCK_SELECT)) == 0) {
                        if ((config_gpio & (1u << CFG_GPIO_PLL_EN)) != 0) {
                            /* A failed RFFE read makes this sample
                             * inconclusive; it is not evidence that the
                             * reference PLL itself is unlocked. */
                            if (rx_channel_status == 0 && (rffe_status &
                                        (1u << RFFE_CONTROL_ADF_MUXOUT)) == 0) {
                                reference_clock_status = BLADERF_ERR_FPGA_OP;
                            }
                        }
                    }
                    reference_clock_fault = reference_clock_status != 0;
                    if (reference_clock_fault) {
                        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                        board_data->rfic_reference_clock_known = false;
                        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                    }
                }
                _rx_fault_monitor_stage(board_data, "NIOS link status");
                status = nios_rf_link_status_read(dev, &rf_link_status);
                if (status != 0 && should_poll_rx_retune) {
                    rx_retune2_status = status;
                }
                if (status != 0 && should_poll_tx_retune) {
                    tx_retune2_status = status;
                }
                if (status == 0 && should_poll) {
                    _rx_fault_monitor_stage(board_data,
                                            "RX epoch gate status");
                    rx_epoch_status_status = _read_rx_epoch_state(
                        dev, &rx_epoch_status_word, &rx_epoch_gate_state,
                        &rx_epoch_gate_id);
                }
                if (status == 0 && should_poll &&
                    dev->board->get_loss_event_count != NULL) {
                    _rx_fault_monitor_stage(board_data, "NIOS loss count");
                    loss_count_status = dev->board->get_loss_event_count(
                        dev, BLADERF_RX, &rx_loss_count);
                    /* What the FPGA saw when this epoch's fence dropped
                     * (sample FIFO fill, writer and GPIF reader state; 0 when
                     * the image has no fence snapshot or a stall context
                     * replaced it). Read only when the counter moved: it goes
                     * into that loss report and costs a NIOS round trip. */
                    if (loss_count_status == 0 &&
                        rx_loss_count !=
                            board_data->rx_fpga_loss_count_last &&
                        nios_rx_fence_context_read(dev, &rx_fence_ctx) != 0) {
                        rx_fence_ctx = 0;
                    }
                } else if (status == 0 && should_poll) {
                    loss_count_status = BLADERF_ERR_UNSUPPORTED;
                }
                if (status == 0 && should_poll_tx &&
                    dev->board->get_loss_event_count != NULL) {
                    _rx_fault_monitor_stage(board_data, "NIOS TX loss count");
                    tx_loss_count_status =
                        bladerf2_get_loss_event_count_with_sequence(
                            dev, BLADERF_TX, &tx_loss_count,
                            &tx_loss_count_observation_sequence);
                } else if (status == 0 && should_poll_tx) {
                    tx_loss_count_status = BLADERF_ERR_UNSUPPORTED;
                }
                if (status == 0 && (should_poll_tx || should_poll_tx_retune) &&
                    tx_retune2_watch_active) {
                    _rx_fault_monitor_stage(board_data,
                                            "NIOS TX retune failures");
                    tx_retune2_status = nios_retune2_failure_count_read(
                        dev, BLADERF_MODULE_TX,
                        &tx_retune2_failure_count);
                    if (tx_retune2_status == 0) {
                        _rx_fault_monitor_stage(
                            board_data, "NIOS TX retune completions");
                        tx_retune2_success_status =
                            nios_retune2_success_count_read(
                                dev, BLADERF_MODULE_TX,
                                &tx_retune2_success_count);
                    }
                }
                if (status == 0 && should_poll_rx_retune) {
                    _rx_fault_monitor_stage(board_data,
                                            "NIOS RX retune failures");
                    rx_retune2_status = nios_retune2_failure_count_read(
                        dev, BLADERF_MODULE_RX,
                        &rx_retune2_failure_count);
                    if (rx_retune2_status == 0) {
                        _rx_fault_monitor_stage(
                            board_data, "NIOS RX retune completions");
                        rx_retune2_success_status =
                            nios_retune2_success_count_read(
                                dev, BLADERF_MODULE_RX,
                                &rx_retune2_success_count);
                        if (rx_retune2_success_status != 0) {
                            rx_retune2_status = rx_retune2_success_status;
                        }
                    }
                }
                if (status == 0 && should_poll &&
                    rfic_status_poll_allowed &&
                    (rf_link_status & RF_LINK_STATUS_VERSION_MASK) ==
                        RF_LINK_STATUS_VERSION_2 &&
                    (rf_link_status & RF_LINK_STATUS_RX_FAULT) == 0) {
                    _rx_fault_monitor_stage(board_data, "RFIC PLL status");
                    rfic_status = _read_rfic_reg(
                        dev, REG_RX_CP_VCO_LOCK_ADDR, &pll_status);
                    if (rfic_status == 0) {
                        _rx_fault_monitor_stage(board_data, "RFIC ENSM status");
                        rfic_status = _read_rfic_reg(
                            dev, REG_STATE_ADDR, &ensm_status);
                    }
                    if (rfic_status == 0) {
                        _rx_fault_monitor_stage(board_data, "RFIC BBPLL status");
                        rfic_status = _read_rfic_reg(
                            dev, REG_BBPLL_LOCK_STATUS_ADDR, &bbpll_status);
                    }
                } else if (status == 0 && should_poll &&
                           (rf_link_status & RF_LINK_STATUS_VERSION_MASK) ==
                               RF_LINK_STATUS_VERSION_2 &&
                           (rf_link_status & RF_LINK_STATUS_RX_FAULT) != 0) {
                    rx_fault_causes_read_attempted = true;
                    rx_fault_causes_status = nios_rx_fault_causes_read(
                        dev, &rx_fault_causes);
                    rx_fault_causes_valid = rx_fault_causes_status == 0 &&
                        (rx_fault_causes &
                         NIOS_PKT_8x32_RX_FAULT_CAUSES_MASK) != 0;
                }
                if (status == 0 && should_poll_tx &&
                    rfic_status_poll_allowed &&
                    (rf_link_status & RF_LINK_STATUS_VERSION_MASK) ==
                        RF_LINK_STATUS_VERSION_2 &&
                    (rf_link_status & RF_LINK_STATUS_TX_FAULT) == 0) {
                    _rx_fault_monitor_stage(board_data, "TX RFIC PLL status");
                    tx_rfic_status = _read_rfic_reg(
                        dev, REG_TX_CP_VCO_LOCK_ADDR, &tx_pll_status);
                    if (tx_rfic_status == 0) {
                        _rx_fault_monitor_stage(board_data, "TX ENSM status");
                        tx_rfic_status = _read_rfic_reg(
                            dev, REG_STATE_ADDR, &ensm_status);
                    }
                    if (tx_rfic_status == 0) {
                        _rx_fault_monitor_stage(board_data, "TX BBPLL status");
                        tx_rfic_status = _read_rfic_reg(
                            dev, REG_BBPLL_LOCK_STATUS_ADDR, &bbpll_status);
                    }
                    if (tx_rfic_status == 0) {
                        _rx_fault_monitor_stage(board_data,
                                                "TX calibration status");
                        tx_rfic_status = _read_rfic_reg(
                            dev, REG_CALIBRATION_CTRL_ADDR,
                            &tx_calibration_status);
                        tx_rfic_status_observed = tx_rfic_status == 0;
                    }
                }
            }
        });

        _rx_fault_monitor_stage(board_data, "idle");

        if (!should_poll && !should_poll_tx && !should_poll_tx_retune &&
            !should_poll_rx_retune) {
            continue;
        }
        const char *test_mode = _runtime_rx_monitor_test_mode();
        if (should_poll_rx_retune && test_mode != NULL &&
            strcmp(test_mode, "RUNTIME_RX_RETUNE_FAILURE") == 0) {
            if (!rx_retune_failure_test_injected) {
                rx_retune2_failure_count++;
                rx_retune_failure_test_count = rx_retune2_failure_count;
                rx_retune_failure_test_injected = true;
            } else {
                rx_retune2_failure_count = rx_retune_failure_test_count;
            }
        }
        if (should_poll_rx_retune && rx_retune2_status == 0 &&
            rx_retune2_success_status == 0) {
            bool completion_lost = false;
            uint32_t completed = 0;
            uint32_t verified_through = rx_retune2_success_count;
            uint8_t rx_pending_with_this = 0;
            uint8_t tx_pending = 0;
            uint32_t baseline = 0;
            bool baseline_valid = false;
            uint8_t pending_snapshot = 0;

            WITH_MUTEX(&dev->lock, {
                if (bladerf2_rx_retune_watch_generation_current(
                        board_data->rx_retune2_failure_watch_active,
                        rx_retune2_watch_generation,
                        board_data->rx_retune2_failure_watch_generation)) {
                    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                    baseline = board_data->rx_retune2_success_count_last;
                    baseline_valid = board_data->rx_retune2_success_count_valid;
                    pending_snapshot = board_data->rx_retune2_pending_count;
                    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

                    if (!baseline_valid) {
                        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                        board_data->rx_retune2_success_count_last =
                            rx_retune2_success_count;
                        board_data->rx_retune2_success_count_valid = true;
                        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                    } else {
                        completed = rx_retune2_success_count - baseline;
                        if (!bladerf2_retune_completion_batch_valid(
                                completed, pending_snapshot,
                                NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH)) {
                            completion_lost = completed != 0;
                        } else {
                            uint32_t sequence = baseline;
                            uint32_t completion_index;

                            for (completion_index = 0;
                                 completion_index < completed;
                                 ++completion_index) {
                                uint64_t readback_frequency_hz = 0;
                                uint64_t scheduled_timestamp = 0;
                                uint16_t nios_profile = 0;
                                uint32_t session_generation = 0;
                                uint16_t request_token = 0;
                                uint16_t rffe_profile = 0;
                                uint64_t requested_frequency_hz = 0;
                                uint32_t i;
                                bool request_found = false;
                                int completion_status;

                                sequence++;
                                _rx_fault_monitor_stage(
                                    board_data, "NIOS RX completion record");
                                completion_status =
                                    nios_retune2_completion_read(
                                        dev, BLADERF_MODULE_RX, sequence,
                                        &readback_frequency_hz,
                                        &scheduled_timestamp, &nios_profile,
                                        &session_generation, &request_token);
                                if (completion_status != 0) {
                                    completion_lost = true;
                                    break;
                                }

                                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                                for (i = 0; i <
                                     NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH;
                                     ++i) {
                                    if (board_data->rx_retune2_pending[i].valid &&
                                        board_data->rx_retune2_pending[i].timestamp ==
                                            scheduled_timestamp &&
                                        board_data->rx_retune2_pending[i].nios_profile ==
                                            nios_profile &&
                                        board_data->rx_retune2_pending[i].
                                            session_generation ==
                                                session_generation &&
                                        board_data->rx_retune2_pending[i].
                                            request_token == request_token) {
                                        request_found = true;
                                        if (!bladerf2_retune_completion_matches(
                                                board_data->rx_retune2_pending[i].
                                                    timestamp,
                                                board_data->rx_retune2_pending[i].
                                                    requested_frequency_hz,
                                                board_data->rx_retune2_pending[i].
                                                    nios_profile,
                                                board_data->rx_retune2_pending[i].
                                                    session_generation,
                                                board_data->rx_retune2_pending[i].
                                                    request_token,
                                                scheduled_timestamp,
                                                readback_frequency_hz,
                                                nios_profile,
                                                session_generation,
                                                request_token)) {
                                            completion_lost = true;
                                        } else {
                                            requested_frequency_hz =
                                                board_data->rx_retune2_pending[i].
                                                    requested_frequency_hz;
                                            rffe_profile =
                                                board_data->rx_retune2_pending[i].
                                                    rffe_profile;
                                        }
                                        break;
                                    }
                                }
                                rx_pending_with_this =
                                    board_data->rx_retune2_pending_count;
                                tx_pending =
                                    board_data->tx_retune2_pending_count;
                                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                                if (!request_found || completion_lost) {
                                    completion_lost = true;
                                    break;
                                }

                                uint64_t profile_frequency_hz = 0;
                                completion_status =
                                    bladerf2_quick_tune_readback(
                                        dev, BLADERF_CHANNEL_RX(0),
                                        nios_profile, rffe_profile,
                                        requested_frequency_hz,
                                        &profile_frequency_hz);
                                if (bladerf2_retune_completion_readback_retry(
                                        completion_status,
                                        rx_pending_with_this, tx_pending)) {
                                    /* Leave this record and its request for
                                     * the next poll. */
                                    verified_through = sequence - 1u;
                                    break;
                                }
                                if (completion_status == 0) {
                                    MUTEX_LOCK(
                                        &board_data->rx_async_epoch_lock);
                                    board_data->rx_retune2_pending[i].valid =
                                        false;
                                    board_data->rx_retune2_pending_count--;
                                    MUTEX_UNLOCK(
                                        &board_data->rx_async_epoch_lock);
                                }
                                if (completion_status != 0 ||
                                    !bladerf2_rfic_frequency_matches(
                                        profile_frequency_hz,
                                        readback_frequency_hz == 0
                                            ? requested_frequency_hz
                                            : readback_frequency_hz)) {
                                    completion_lost = true;
                                    break;
                                }
                            }
                        }
                        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                        board_data->rx_retune2_success_count_last =
                            verified_through;
                        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                    }

                    if (completion_lost) {
                        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                        board_data->rx_retune2_pending_count = 0;
                        board_data->rx_retune2_outcome_unknown = true;
                        for (unsigned int i = 0; i <
                             NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
                            board_data->rx_retune2_pending[i].valid = false;
                        }
                        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                        ad9361_fastlock_invalidate_current_lo(
                            board_data->phy, false);
                        struct bladerf_rf_event event = {0};
                        event.host_monotonic_ns = _monotonic_ns();
                        event.event_type = BLADERF_RF_EVT_RX_RETUNE_FAILED;
                        event.fpga_state = BLADERF_RF_STATE_ERROR;
                        event.flags = rx_retune2_success_count;
                        event.error_code = BLADERF_ERR_UNEXPECTED;
                        bladerf2_rf_event_append(board_data, &event);
                    }
                }
            });
        }
        if (should_poll_rx_retune) {
            bool report_rx_retune_failure = false;
            bool report_rx_retune_status_unavailable = false;
            uint32_t first_rx_retune_failure_sequence = 0;
            uint32_t rx_retune_failure_delta = 0;
            int32_t rx_retune_event_error = 0;

            WITH_MUTEX(&dev->lock, {
                if (bladerf2_rx_retune_watch_generation_current(
                        board_data->rx_retune2_failure_watch_active,
                        rx_retune2_watch_generation,
                        board_data->rx_retune2_failure_watch_generation)) {
                    if (rx_retune2_status != 0) {
                        if (!board_data->rx_retune2_status_unavailable_reported) {
                            board_data->rx_retune2_status_unavailable_reported =
                                true;
                            report_rx_retune_status_unavailable = true;
                            rx_retune_event_error = rx_retune2_status;
                        }
                    } else {
                        board_data->rx_retune2_status_unavailable_reported =
                            false;
                        if (!board_data->rx_retune2_failure_count_valid) {
                            board_data->rx_retune2_failure_count_last =
                                rx_retune2_failure_count;
                            board_data->rx_retune2_failure_count_valid = true;
                        } else if (rx_retune2_failure_count !=
                                   board_data->rx_retune2_failure_count_last) {
                            report_rx_retune_status_unavailable =
                                rx_retune2_failure_count <
                                board_data->rx_retune2_failure_count_last;
                            if (report_rx_retune_status_unavailable) {
                                rx_retune_event_error =
                                    BLADERF_ERR_UNEXPECTED;
                            } else {
                                report_rx_retune_failure = true;
                                rx_retune_failure_delta =
                                    rx_retune2_failure_count -
                                    board_data->rx_retune2_failure_count_last;
                                first_rx_retune_failure_sequence =
                                    board_data->rx_retune2_failure_count_last +
                                    1u;
                                rx_retune_event_error =
                                    BLADERF_ERR_FPGA_OP;
                            }
                            board_data->rx_retune2_failure_count_last =
                                rx_retune2_failure_count;
                        }
                    }
                    if (report_rx_retune_failure ||
                        report_rx_retune_status_unavailable) {
                        bool exact_failure_records =
                            have_cap(board_data->capabilities,
                                     BLADERF_CAP_RETUNE2_REQUEST_TOKEN);
                        bool exact_records_valid = exact_failure_records &&
                            report_rx_retune_failure &&
                            rx_retune_failure_delta <=
                                NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH;

                        if (exact_records_valid) {
                            uint32_t offset;
                            for (offset = 0;
                                 offset < rx_retune_failure_delta; ++offset) {
                                uint32_t sequence =
                                    first_rx_retune_failure_sequence + offset;
                                uint64_t scheduled_timestamp = 0;
                                uint16_t nios_profile = 0;
                                uint8_t failure_stage =
                                    NIOS_PKT_RETUNE2_FAILURE_NONE;
                                uint32_t session_generation = 0;
                                uint16_t request_token = 0;
                                int record_status =
                                    nios_retune2_failure_completion_read(
                                        dev, BLADERF_MODULE_RX, sequence,
                                        &scheduled_timestamp, &nios_profile,
                                        &failure_stage, &session_generation,
                                        &request_token);
                                uint64_t requested_frequency_hz = 0;
                                bool request_found = false;
                                unsigned int i;

                                if (record_status == 0) {
                                    MUTEX_LOCK(
                                        &board_data->rx_async_epoch_lock);
                                    for (i = 0; i <
                                         NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH;
                                         ++i) {
                                        if (board_data->
                                                rx_retune2_pending[i].valid &&
                                            bladerf2_retune_failure_matches(
                                                board_data->
                                                    rx_retune2_pending[i].
                                                        timestamp,
                                                board_data->
                                                    rx_retune2_pending[i].
                                                        nios_profile,
                                                board_data->
                                                    rx_retune2_pending[i].
                                                        session_generation,
                                                board_data->
                                                    rx_retune2_pending[i].
                                                        request_token,
                                                scheduled_timestamp,
                                                nios_profile,
                                                session_generation,
                                                request_token)) {
                                            request_found = true;
                                            requested_frequency_hz =
                                                board_data->
                                                    rx_retune2_pending[i].
                                                        requested_frequency_hz;
                                            board_data->
                                                rx_retune2_pending[i].valid =
                                                    false;
                                            if (board_data->
                                                    rx_retune2_pending_count != 0) {
                                                board_data->
                                                    rx_retune2_pending_count--;
                                            }
                                            break;
                                        }
                                    }
                                    MUTEX_UNLOCK(
                                        &board_data->rx_async_epoch_lock);
                                }

                                if (record_status != 0 || !request_found) {
                                    exact_records_valid = false;
                                    rx_retune_event_error = record_status != 0
                                        ? record_status
                                        : BLADERF_ERR_UNEXPECTED;
                                    break;
                                }

                                struct bladerf_rf_event event = {0};
                                event.host_monotonic_ns = _monotonic_ns();
                                event.fpga_timestamp = scheduled_timestamp;
                                event.requested_rx_lo_hz =
                                    requested_frequency_hz;
                                event.rfic_status = failure_stage;
                                event.fpga_state = BLADERF_RF_STATE_ERROR;
                                event.event_type =
                                    BLADERF_RF_EVT_RX_RETUNE_FAILED;
                                event.flags =
                                    BLADERF_RF_EVENT_F_NIOS_FAILURE_STAGE_VALID;
                                event.error_code = BLADERF_ERR_FPGA_OP;
                                bladerf2_rf_event_append(board_data, &event);
                            }
                        }

                        if (!exact_records_valid) {
                            struct bladerf_rf_event event = {0};
                            event.host_monotonic_ns = _monotonic_ns();
                            event.event_type =
                                report_rx_retune_failure &&
                                !exact_failure_records
                                    ? BLADERF_RF_EVT_RX_RETUNE_FAILED
                                    : BLADERF_RF_EVT_RX_RETUNE_STATUS_UNAVAILABLE;
                            event.fpga_state = BLADERF_RF_STATE_ERROR;
                            event.flags = rx_retune2_failure_count;
                            event.error_code = exact_failure_records
                                ? (rx_retune_event_error != 0
                                       ? rx_retune_event_error
                                       : BLADERF_ERR_UNEXPECTED)
                                : rx_retune_event_error;
                            bladerf2_rf_event_append(board_data, &event);
                        }

                        if (report_rx_retune_failure) {
                            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                            board_data->rx_retune2_pending_count = 0;
                            board_data->rx_retune2_outcome_unknown = true;
                            for (unsigned int i = 0; i <
                                 NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
                                board_data->rx_retune2_pending[i].valid = false;
                            }
                            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                            ad9361_fastlock_invalidate_current_lo(
                                board_data->phy, false);
                        }
                    }
                }
            });
        }
        if (test_mode != NULL &&
            strcmp(test_mode, "RUNTIME_REFERENCE_PLL_UNLOCKED") == 0) {
            reference_clock_status = BLADERF_ERR_FPGA_OP;
            reference_clock_fault = true;
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            board_data->rfic_reference_clock_known = false;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        }
        if (should_poll_tx && test_mode != NULL) {
            if (strcmp(test_mode,
                       "RUNTIME_TX_LINK_FAULT_NO_RFIC_READ") == 0) {
                rf_link_status |= RF_LINK_STATUS_TX_FAULT;
                tx_rfic_status = 0;
                tx_rfic_status_observed = false;
            } else if (strcmp(test_mode,
                              "RUNTIME_TX_RFIC_STATUS_READ_FAILURE") == 0) {
                tx_rfic_status = BLADERF_ERR_UNEXPECTED;
            } else if (strcmp(test_mode, "RUNTIME_TX_RFPLL_UNLOCKED") == 0) {
                tx_pll_status &= (uint8_t)
                    ~BLADERF2_AD9361_VCO_LOCK_BIT;
            } else if (strcmp(test_mode, "RUNTIME_TX_ENSM_NOT_TX") == 0) {
                ensm_status = 0x05;
            } else if (strcmp(test_mode, "RUNTIME_TX_BBPLL_UNLOCKED") == 0) {
                bbpll_status &= (uint8_t)
                    ~BLADERF2_AD9361_BBPLL_LOCK_BIT;
            } else if (strcmp(test_mode,
                              "RUNTIME_TX_CALIBRATION_ACTIVE") == 0) {
                tx_calibration_status |=
                    BLADERF2_AD9361_CALIBRATION_BUSY_MASK;
            }
            tx_rfic_fault_injected =
                strcmp(test_mode, "RUNTIME_TX_RFPLL_UNLOCKED") == 0 ||
                strcmp(test_mode, "RUNTIME_TX_ENSM_NOT_TX") == 0 ||
                strcmp(test_mode, "RUNTIME_TX_BBPLL_UNLOCKED") == 0 ||
                strcmp(test_mode, "RUNTIME_TX_CALIBRATION_ACTIVE") == 0;
        }
        if (should_poll_tx_retune && test_mode != NULL &&
            (strcmp(test_mode, "RUNTIME_TX_RETUNE_FAILURE") == 0 ||
             (!should_poll_tx && strcmp(
                 test_mode, "RUNTIME_TX_RETUNE_FAILURE_TX_DISABLED") == 0))) {
            tx_retune2_failure_count++;
            tx_retune2_watch_active = true;
        }
        if (should_poll_tx) {
            const enum bladerf2_tx_rfic_observation tx_rfic_observation =
                bladerf2_tx_rfic_observation(
                    tx_rfic_status_observed && tx_rfic_status == 0,
                    tx_fir_config_valid,
                    tx_pll_status, ensm_status, bbpll_status,
                    tx_calibration_status);
            bool report_status_unavailable = false;
            bool report_tx_fault = false;
            bool report_tx_epoch_invalid = false;
            bool report_tx_underrun = false;
            bool report_tx_rfic_valid = false;
            bool report_tx_rfic_invalid = false;
            bool report_tx_retune_failure = false;
            bool report_tx_retune_failure_detailed = false;
            bool report_tx_retune_failure_record_lost = false;
            bool tx_retune_failure_read_retryable = false;
            uint32_t tx_retune_failure_baseline = 0;
            int32_t tx_retune_failure_read_error = BLADERF_ERR_UNEXPECTED;
            bool report_tx_retune_counter_reset = false;
            bool abort_tx_retune_gate = false;
            bool abort_tx_gate_pending = false;
            bool report_reference_clock_invalid = false;
            uint64_t tx_transport_failure_generation = 0;
            bool counter_reset = false;
            bool tx_counter_baseline_was_valid = false;
            const int tx_link_status_error = status != 0 ? status :
                ((rf_link_status & RF_LINK_STATUS_VERSION_MASK) !=
                 RF_LINK_STATUS_VERSION_2 ? BLADERF_ERR_UNEXPECTED : 0);

            _rx_fault_monitor_stage(board_data, "TX state commit");
            WITH_MUTEX(&dev->lock, {
                _rx_fault_monitor_stage(board_data, "TX state commit locked");
                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                abort_tx_gate_pending = board_data->tx_gate_abort_pending;
                tx_transport_failure_generation =
                    board_data->tx_async_transport_failure_generation;
                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                if (abort_tx_gate_pending) {
                    abort_tx_retune_gate = true;
                }
                if (reference_clock_fault || frequency_model_fault) {
                    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                    if (!board_data->tx_rf_configuration_invalid_reported) {
                        board_data->tx_rf_configuration_invalid_reported = true;
                        board_data->tx_retune2_completion_faulted = true;
                        board_data->tx_retune2_applied_waiting_rf_valid = false;
                        board_data->tx_retune_recovery_pending = true;
                        board_data->tx_channel_state_generation++;
                        report_reference_clock_invalid = true;
                    }
                    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                    if (report_reference_clock_invalid) {
                        bladerf2_tx_stream_set_faulted(board_data, true);
                        abort_tx_retune_gate = true;
                        bladerf2_tx_stream_event(
                            dev, BLADERF_RF_EVT_TX_CONFIGURATION_INVALID,
                            0, (uint32_t)(reference_clock_fault
                                ? reference_clock_status
                                : BLADERF_ERR_WOULD_BLOCK),
                            reference_clock_fault
                                ? reference_clock_status
                                : BLADERF_ERR_WOULD_BLOCK);
                    }
                }
                if (board_data->rf_link_dir_on[1] &&
                    board_data->tx_channel_state_generation ==
                        tx_channel_state_generation) {
                    if (tx_link_status_error != 0 ||
                        tx_loss_count_status != 0 || tx_rfic_status != 0 ||
                        (tx_retune2_watch_active &&
                         (tx_retune2_status != 0 ||
                          tx_retune2_success_status != 0)) ||
                        (!tx_rfic_status_observed &&
                         rfic_status_poll_allowed)) {
                        if (!board_data->tx_status_unavailable_reported) {
                            board_data->tx_status_unavailable_reported = true;
                            bladerf2_tx_stream_set_faulted(board_data, true);
                            board_data->tx_recovery_blocked = true;
                            abort_tx_retune_gate = true;
                            report_status_unavailable = true;
                        }
                    }
                    if (tx_link_status_error == 0 &&
                        (rf_link_status & RF_LINK_STATUS_TX_FAULT) != 0 &&
                        !board_data->tx_link_fault_reported) {
                        board_data->tx_link_fault_reported = true;
                        bladerf2_tx_stream_set_faulted(board_data, true);
                        board_data->tx_recovery_blocked = true;
                        abort_tx_retune_gate = true;
                        report_tx_fault = true;
                    }
                    if (tx_link_status_error == 0 &&
                        !bladerf2_rf_link_tx_epoch_valid(
                            rf_link_status, board_data->tx_link_epoch_id) &&
                        !board_data->tx_epoch_invalid_reported) {
                        board_data->tx_epoch_invalid_reported = true;
                        bladerf2_tx_stream_set_faulted(board_data, true);
                        board_data->tx_recovery_blocked = true;
                        abort_tx_retune_gate = true;
                        report_tx_epoch_invalid = true;
                    }
                    if (tx_link_status_error == 0 &&
                        tx_loss_count_status == 0) {
                        bool mark_tx_loss_fault = false;
                        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                        tx_counter_baseline_was_valid =
                            board_data->tx_fpga_loss_count_valid;
                        if (tx_loss_count_observation_sequence >
                            board_data->
                                tx_fpga_loss_count_observation_sequence &&
                            !board_data->tx_first_data_admitted) {
                            /* TX is enabled before the first application
                             * buffer can be submitted. Empty-FIFO counts in
                             * this interval are startup, so keep advancing
                             * the baseline while admission remains closed. */
                            board_data->tx_fpga_loss_count_last = tx_loss_count;
                            board_data->tx_fpga_loss_count_valid = true;
                            board_data->
                                tx_fpga_loss_count_observation_sequence =
                                tx_loss_count_observation_sequence;
                        } else if (tx_loss_count_observation_sequence >
                                       board_data->
                                           tx_fpga_loss_count_observation_sequence &&
                                   !board_data->tx_fpga_loss_count_valid) {
                            board_data->tx_fpga_loss_count_last = tx_loss_count;
                            board_data->tx_fpga_loss_count_valid = true;
                            board_data->
                                tx_fpga_loss_count_observation_sequence =
                                tx_loss_count_observation_sequence;
                        } else if (tx_loss_count <
                                       board_data->tx_fpga_loss_count_last &&
                                   tx_loss_count_observation_sequence >
                                       board_data->
                                           tx_fpga_loss_count_observation_sequence) {
                            board_data->tx_fpga_loss_count_last = tx_loss_count;
                            board_data->
                                tx_fpga_loss_count_observation_sequence =
                                tx_loss_count_observation_sequence;
                            mark_tx_loss_fault = true;
                            counter_reset = true;
                        } else if (tx_loss_count >
                                       board_data->tx_fpga_loss_count_last &&
                                   tx_loss_count_observation_sequence >
                                       board_data->
                                           tx_fpga_loss_count_observation_sequence) {
                            board_data->tx_fpga_loss_count_last = tx_loss_count;
                            board_data->
                                tx_fpga_loss_count_observation_sequence =
                                tx_loss_count_observation_sequence;
                            mark_tx_loss_fault = true;
                            report_tx_underrun = true;
                        } else if (tx_loss_count_observation_sequence >
                                   board_data->
                                       tx_fpga_loss_count_observation_sequence) {
                            board_data->
                                tx_fpga_loss_count_observation_sequence =
                                tx_loss_count_observation_sequence;
                        }
                        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                        if (mark_tx_loss_fault) {
                            bladerf2_tx_stream_set_faulted(board_data, true);
                            board_data->tx_recovery_blocked = true;
                            abort_tx_retune_gate = true;
                        }
                    }
                    if (tx_retune2_watch_active &&
                        tx_link_status_error == 0 &&
                        tx_retune2_status == 0) {
                        tx_retune_failure_baseline =
                            board_data->tx_retune2_failure_count_last;
                        const enum
                            bladerf2_tx_retune_failure_counter_observation
                                failure_observation =
                            bladerf2_tx_retune_failure_counter_observation(
                                board_data->tx_retune2_failure_count_valid,
                                board_data->tx_retune2_failure_count_last,
                                tx_retune2_failure_count);
                        if (failure_observation ==
                                BLADERF2_TX_RETUNE_FAILURE_COUNTER_BASELINE ||
                            failure_observation ==
                                BLADERF2_TX_RETUNE_FAILURE_COUNTER_ADVANCED ||
                            failure_observation ==
                                BLADERF2_TX_RETUNE_FAILURE_COUNTER_RESET) {
                            report_tx_retune_failure = failure_observation ==
                                BLADERF2_TX_RETUNE_FAILURE_COUNTER_ADVANCED;
                            report_tx_retune_counter_reset =
                                failure_observation ==
                                BLADERF2_TX_RETUNE_FAILURE_COUNTER_RESET;
                            board_data->tx_retune2_failure_count_last =
                                tx_retune2_failure_count;
                            board_data->tx_retune2_failure_count_valid = true;
                        }
                        if (report_tx_retune_failure ||
                            report_tx_retune_counter_reset) {
                            if (report_tx_retune_failure) {
                                report_tx_retune_failure_detailed =
                                    tx_retune_failure_batch_consume(
                                        dev, board_data,
                                        tx_retune_failure_baseline,
                                        tx_retune2_failure_count,
                                        &tx_retune_failure_read_error,
                                        &tx_retune_failure_read_retryable);
                                if (tx_retune_failure_read_retryable) {
                                    /* Preserve the counter delta and request
                                     * identity. The failed retune still
                                     * fences TX below, while a later monitor
                                     * pass retries its diagnostic record. */
                                    board_data->tx_retune2_failure_count_last =
                                        tx_retune_failure_baseline;
                                    board_data->tx_retune2_failure_count_valid =
                                        true;
                                }
                                report_tx_retune_failure_record_lost =
                                    have_cap(board_data->capabilities,
                                             BLADERF_CAP_RETUNE2_REQUEST_TOKEN) &&
                                    !report_tx_retune_failure_detailed &&
                                    !tx_retune_failure_read_retryable;
                            }
                            bladerf2_tx_stream_set_faulted(board_data, true);
                            board_data->tx_recovery_blocked = true;
                            abort_tx_retune_gate = true;
                            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                            board_data->tx_retune2_completion_faulted = true;
                            board_data->tx_retune2_applied_waiting_rf_valid = false;
                            if (tx_retune2_success_status == 0) {
                                board_data->tx_retune2_success_count_last =
                                    tx_retune2_success_count;
                            }
                            if (!tx_retune_failure_read_retryable) {
                                board_data->tx_retune2_pending_count = 0;
                                for (unsigned int i = 0; i <
                                     NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
                                    board_data->tx_retune2_pending[i].valid = false;
                                }
                            }
                            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                        }
                        if (report_tx_retune_counter_reset &&
                            !board_data->tx_status_unavailable_reported) {
                            board_data->tx_status_unavailable_reported = true;
                            report_status_unavailable = true;
                        }
                    }
                    uint32_t tx_success_baseline;
                    uint8_t tx_pending_snapshot;
                    bool tx_success_baseline_valid;
                    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                    tx_success_baseline =
                        board_data->tx_retune2_success_count_last;
                    tx_success_baseline_valid =
                        board_data->tx_retune2_success_count_valid;
                    tx_pending_snapshot =
                        board_data->tx_retune2_pending_count;
                    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

                    if (tx_retune2_watch_active &&
                        tx_link_status_error == 0 &&
                        tx_retune2_success_status == 0 &&
                        !report_tx_retune_failure &&
                        !report_tx_retune_counter_reset &&
                        tx_success_baseline_valid) {
                        uint32_t completed = tx_retune2_success_count -
                            tx_success_baseline;
                        bool completion_lost = false;
                        uint32_t verified_through = tx_retune2_success_count;
                        uint8_t tx_pending_with_this = 0;
                        uint8_t rx_pending = 0;

                        if (!bladerf2_retune_completion_batch_valid(
                                completed,
                                tx_pending_snapshot,
                                NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH)) {
                            completion_lost = completed != 0;
                        } else {
                            uint32_t sequence = tx_success_baseline;
                            uint32_t completion_index;

                            for (completion_index = 0;
                                 completion_index < completed;
                                 ++completion_index) {
                                uint64_t readback_frequency_hz;
                                uint64_t scheduled_timestamp;
                                uint16_t nios_profile;
                                uint32_t session_generation;
                                uint16_t request_token;
                                uint32_t i;
                                bool request_found = false;
                                uint64_t requested_frequency_hz = 0;
                                uint16_t rffe_profile = 0;
                                uint8_t pending_after = 0;
                                int completion_read_status = 0;

                                sequence++;
                                _rx_fault_monitor_stage(
                                    board_data,
                                    "NIOS TX completion record");
                                /* This whole monitor state-commit block holds
                                 * dev->lock, so the NIOS selector and all field
                                 * reads stay atomic against other controls. */
                                completion_read_status =
                                    nios_retune2_completion_read(
                                        dev, BLADERF_MODULE_TX, sequence,
                                        &readback_frequency_hz,
                                        &scheduled_timestamp,
                                        &nios_profile,
                                        &session_generation,
                                        &request_token);
                                if (completion_read_status != 0) {
                                    completion_lost = true;
                                    break;
                                }
                                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                                for (i = 0; i <
                                     NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH;
                                     ++i) {
                                    if (board_data->tx_retune2_pending[i].valid &&
                                        board_data->tx_retune2_pending[i].timestamp ==
                                            scheduled_timestamp &&
                                        board_data->tx_retune2_pending[i].nios_profile ==
                                            nios_profile &&
                                        board_data->tx_retune2_pending[i].
                                            session_generation ==
                                                session_generation &&
                                        board_data->tx_retune2_pending[i].
                                            request_token == request_token) {
                                        request_found = true;
                                        if (!bladerf2_retune_completion_matches(
                                                board_data->tx_retune2_pending[i].
                                                    timestamp,
                                                board_data->tx_retune2_pending[i].
                                                    requested_frequency_hz,
                                                board_data->tx_retune2_pending[i].
                                                    nios_profile,
                                                board_data->tx_retune2_pending[i].
                                                    session_generation,
                                                board_data->tx_retune2_pending[i].
                                                    request_token,
                                                scheduled_timestamp,
                                                readback_frequency_hz,
                                                nios_profile,
                                                session_generation,
                                                request_token)) {
                                            completion_lost = true;
                                        } else {
                                            requested_frequency_hz =
                                                board_data->tx_retune2_pending[i].
                                                    requested_frequency_hz;
                                            rffe_profile =
                                                board_data->tx_retune2_pending[i].
                                                    rffe_profile;
                                        }
                                        break;
                                    }
                                }
                                tx_pending_with_this =
                                    board_data->tx_retune2_pending_count;
                                rx_pending =
                                    board_data->rx_retune2_pending_count;
                                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                                if (request_found && !completion_lost) {
                                    uint64_t profile_frequency_hz = 0;
                                    completion_read_status =
                                        bladerf2_quick_tune_lo_readback(
                                            dev, BLADERF_CHANNEL_TX(0),
                                            nios_profile, rffe_profile,
                                            requested_frequency_hz,
                                            &profile_frequency_hz);
                                    if (bladerf2_retune_completion_readback_retry(
                                            completion_read_status,
                                            tx_pending_with_this,
                                            rx_pending)) {
                                        /* Nothing of this completion is
                                         * committed yet: leave the record,
                                         * its request and the TX gate state
                                         * for the next poll. */
                                        verified_through = sequence - 1u;
                                        break;
                                    }
                                    /* TX QUAD finalize can disconnect TX on
                                     * failure, so it runs once, only after
                                     * the LO readback succeeded. */
                                    if (completion_read_status == 0 &&
                                        board_data->rfic->command_mode ==
                                            RFIC_COMMAND_HOST) {
                                        completion_read_status =
                                            bladerf2_tx_quad_calibration_finalize(
                                                dev);
                                    }
                                    if (completion_read_status != 0 ||
                                        !bladerf2_rfic_frequency_matches(
                                            profile_frequency_hz,
                                            readback_frequency_hz == 0
                                                ? requested_frequency_hz
                                                : readback_frequency_hz)) {
                                        completion_lost = true;
                                    } else {
                                        readback_frequency_hz =
                                            profile_frequency_hz;
                                        MUTEX_LOCK(
                                            &board_data->rx_async_epoch_lock);
                                        board_data->tx_retune2_pending[i].
                                            valid = false;
                                        board_data->tx_retune2_pending_count--;
                                        board_data->tx_retune2_completion_faulted =
                                            bladerf2_retune_completion_unresolved(
                                                board_data->tx_retune2_pending_count);
                                        board_data->tx_retune2_applied_frequency_hz =
                                            profile_frequency_hz;
                                        board_data->tx_retune2_applied_waiting_rf_valid =
                                            board_data->tx_retune2_pending_count == 0;
                                        pending_after =
                                            board_data->tx_retune2_pending_count;
                                        MUTEX_UNLOCK(
                                            &board_data->rx_async_epoch_lock);
                                        bladerf2_tx_retune_event(
                                            dev,
                                            BLADERF_RF_EVT_TX_RETUNE_APPLIED,
                                            requested_frequency_hz,
                                            readback_frequency_hz,
                                            pending_after, 0);
                                    }
                                }
                                if (!request_found) {
                                    completion_lost = true;
                                }
                                if (completion_lost) {
                                    break;
                                }
                            }
                        }
                        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                        board_data->tx_retune2_success_count_last =
                            verified_through;
                        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                        if (completion_lost) {
                            unsigned int i;
                            abort_tx_retune_gate = true;
                            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                            board_data->tx_retune2_completion_faulted = true;
                            board_data->tx_retune2_pending_count = 0;
                            board_data->tx_retune2_applied_waiting_rf_valid = false;
                            for (i = 0; i <
                                 NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
                                board_data->tx_retune2_pending[i].valid = false;
                            }
                            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                            bladerf2_tx_retune_event(
                                dev,
                                BLADERF_RF_EVT_TX_RETUNE_COMPLETION_LOST,
                                0, 0, 0, BLADERF_ERR_WOULD_BLOCK);
                        }
                    }
                    bool tx_waiting_rf_valid;
                    uint8_t tx_pending_after_completions;
                    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                    tx_waiting_rf_valid =
                        board_data->tx_retune2_applied_waiting_rf_valid;
                    tx_pending_after_completions =
                        board_data->tx_retune2_pending_count;
                    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                    if (tx_waiting_rf_valid) {
                        log_debug("TX gate release prerequisites: pending=%u "
                                  "link_status=%d loss_status=%d retune_status=%d "
                                  "success_status=%d counter_baseline=%u "
                                  "link_epoch=%u recovery_blocked=%u "
                                  "fault=%u epoch_invalid=%u underrun=%u "
                                  "retune_failure=%u counter_reset=%u "
                                  "rfic_observation=%u\n",
                                  tx_pending_after_completions,
                                  tx_link_status_error, tx_loss_count_status,
                                  tx_retune2_status,
                                  tx_retune2_success_status,
                                  tx_counter_baseline_was_valid,
                                  bladerf2_rf_link_tx_epoch_valid(
                                      rf_link_status,
                                      board_data->tx_link_epoch_id),
                                  board_data->tx_recovery_blocked,
                                  report_tx_fault, report_tx_epoch_invalid,
                                  report_tx_underrun,
                                  report_tx_retune_failure,
                                  counter_reset, tx_rfic_observation);
                    }
                    if (tx_waiting_rf_valid &&
                        tx_pending_after_completions == 0 &&
                        tx_link_status_error == 0 &&
                        tx_loss_count_status == 0 &&
                        tx_retune2_status == 0 &&
                        tx_retune2_success_status == 0 &&
                        tx_counter_baseline_was_valid &&
                        bladerf2_rf_link_tx_epoch_valid(
                            rf_link_status, board_data->tx_link_epoch_id) &&
                        !board_data->tx_recovery_blocked &&
                        !report_tx_fault && !report_tx_epoch_invalid &&
                        !report_tx_underrun && !report_tx_retune_failure &&
                        !report_tx_retune_counter_reset && !counter_reset &&
                        tx_rfic_observation ==
                            BLADERF2_TX_RFIC_OBSERVATION_VALID) {
                        /* The surrounding TX state-commit section already
                         * holds dev->lock. Keep it across this release check
                         * so a new schedule cannot land between the check
                         * and COMPLETE/RESUME processing. */
                        bool release_still_valid;
                        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                        release_still_valid =
                            board_data->tx_retune2_applied_waiting_rf_valid &&
                            board_data->tx_retune2_pending_count == 0 &&
                            !board_data->tx_retune2_completion_faulted &&
                            !board_data->tx_gate_abort_pending &&
                            !board_data->tx_async_transport_faulted;
                        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                        if (release_still_valid) {
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
                        const char *release_transport_fault = getenv(
                            "BLADERF_TEST_TX_TRANSPORT_FAILURE_ON_RELEASE");
                        if (release_transport_fault != NULL &&
                            strcmp(release_transport_fault, "1") == 0) {
                            unsetenv(
                                "BLADERF_TEST_TX_TRANSPORT_FAILURE_ON_RELEASE");
                            bladerf2_tx_async_transport_failure(
                                dev, BLADERF_ERR_IO);
                        }
#endif
                        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                        release_still_valid =
                            board_data->tx_retune2_applied_waiting_rf_valid &&
                            board_data->tx_retune2_pending_count == 0 &&
                            !board_data->tx_retune2_completion_faulted &&
                            !board_data->tx_gate_abort_pending &&
                            !board_data->tx_async_transport_faulted;
                        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                    }
                    if (release_still_valid) {
                        uint32_t gate_status = 0;
                        int gate_read_status = nios_tx_retune_gate_status_read(
                            dev, &gate_status);
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
                        const char *tx_gate_test =
                            getenv("BLADERF_TEST_TX_GATE_FAULT");
                        if (tx_gate_test != NULL &&
                            strcmp(tx_gate_test,
                                   "RUNTIME_TX_GATE_STATUS_READ_FAILURE") == 0) {
                            gate_read_status = BLADERF_ERR_IO;
                        }
#endif
                        uint32_t gate_state = gate_status &
                            NIOS_PKT_8x32_TX_RETUNE_STATUS_STATE_MASK;
                        bool gate_release_requested;
                        uint64_t applied_frequency_hz;
                        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                        gate_release_requested =
                            board_data->tx_retune_gate_release_requested;
                        applied_frequency_hz =
                            board_data->tx_retune2_applied_frequency_hz;
                        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                        log_debug("TX gate status observation: read=%d "
                                  "status=0x%08x release_requested=%u\n",
                                  gate_read_status, gate_status,
                                  gate_release_requested);
                        if (gate_read_status != 0 ||
                            gate_state == NIOS_PKT_8x32_TX_RETUNE_STATE_ERROR) {
                            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                            board_data->tx_retune2_applied_waiting_rf_valid = false;
                            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                            /* A failed read leaves the physical output state
                             * unknown. Reissue ABORT and require the FPGA's
                             * muted ERROR acknowledgement before stopping. */
                            abort_tx_retune_gate = true;
                            bladerf2_tx_retune_event(
                                dev, BLADERF_RF_EVT_TX_RETUNE_COMPLETION_LOST,
                                applied_frequency_hz,
                                0, 0, gate_read_status != 0 ? gate_read_status :
                                    BLADERF_ERR_UNEXPECTED);
                        } else if (gate_state ==
                                   NIOS_PKT_8x32_TX_RETUNE_STATE_MUTED) {
                            if (!gate_release_requested) {
                                int release_status;
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
                                if (tx_gate_test != NULL &&
                                    strcmp(tx_gate_test,
                                           "RUNTIME_TX_GATE_RELEASE_FAILURE") == 0) {
                                    release_status = BLADERF_ERR_IO;
                                } else if (tx_gate_test != NULL &&
                                    strcmp(tx_gate_test,
                                           "RUNTIME_TX_GATE_ABORT_FAILURE") == 0) {
                                    release_status = BLADERF_ERR_IO;
                                } else
#endif
                                {
                                    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                                    release_still_valid =
                                        board_data->tx_retune2_applied_waiting_rf_valid &&
                                        board_data->tx_retune2_pending_count == 0 &&
                                        !board_data->tx_retune2_completion_faulted &&
                                        !board_data->tx_gate_abort_pending &&
                                        !board_data->tx_async_transport_faulted;
                                    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                                    if (release_still_valid &&
                                        !gate_release_requested) {
                                        release_status = nios_tx_retune_gate_cmd(
                                            dev,
                                            NIOS_PKT_8x32_TX_RETUNE_CMD_COMPLETE);
                                        if (release_status == 0) {
                                            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                                            board_data->tx_retune_gate_release_requested = true;
                                            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                                        }
                                    } else {
                                        release_status = BLADERF_ERR_WOULD_BLOCK;
                                    }
                                }
                                if (release_status != 0 &&
                                    release_status != BLADERF_ERR_WOULD_BLOCK) {
                                    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                                    board_data->tx_retune2_applied_waiting_rf_valid = false;
                                    applied_frequency_hz =
                                        board_data->tx_retune2_applied_frequency_hz;
                                    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                                    /* COMPLETE has an ambiguous transport
                                     * outcome: it may have reached the FPGA.
                                     * Abort and verify mute before returning
                                     * to the application. */
                                    abort_tx_retune_gate = true;
                                    bladerf2_tx_retune_event(
                                        dev, BLADERF_RF_EVT_TX_RETUNE_COMPLETION_LOST,
                                        applied_frequency_hz,
                                        0, 0, release_status);
                                }
                            }
                        } else if (gate_state ==
                                       NIOS_PKT_8x32_TX_RETUNE_STATE_ACTIVE &&
                                   gate_release_requested &&
                                   (gate_status & NIOS_PKT_8x32_TX_RETUNE_STATUS_RESUME_EVENT) != 0) {
                            bool resume_is_valid;
                            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                            applied_frequency_hz =
                                board_data->tx_retune2_applied_frequency_hz;
                            /* A new schedule may have reserved a TX request
                             * after COMPLETE but before this RESUME poll.
                             * Its pending ledger invalidates this old resume
                             * observation even if the FPGA status is ACTIVE. */
                            resume_is_valid =
                                board_data->tx_retune2_pending_count == 0 &&
                                board_data->tx_retune2_applied_waiting_rf_valid &&
                                !board_data->tx_gate_abort_pending &&
                                !board_data->tx_async_transport_faulted &&
                                bladerf2_rfic_frequency_model_valid(
                                    board_data->rfic_reference_clock_known,
                                    board_data->rfic_frequency_model_known);
                            if (resume_is_valid) {
                                board_data->tx_retune2_applied_waiting_rf_valid = false;
                                board_data->tx_retune_gate_release_requested = false;
                                board_data->tx_retune2_completion_faulted = false;
                            } else if (board_data->tx_retune2_pending_count == 0) {
                                board_data->tx_retune2_applied_waiting_rf_valid = false;
                                board_data->tx_retune_gate_release_requested = false;
                            }
                            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                            /* A successful RF configuration change closes
                             * async TX admission while the RFIC and gate are
                             * being revalidated. Reopen it only after the
                             * gate's RESUME event; the helper keeps a
                             * concurrent transport fault sticky. */
                            if (resume_is_valid) {
                                bladerf2_tx_stream_set_faulted(board_data, false);
                                bladerf2_tx_retune_event(
                                    dev, BLADERF_RF_EVT_TX_RETUNE_VALID,
                                    applied_frequency_hz,
                                    applied_frequency_hz, 0, 0);
                            } else {
                                abort_tx_retune_gate = true;
                            }
                        }
                        }
                    }
                    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                    tx_pending_after_completions =
                        board_data->tx_retune2_pending_count;
                    bool tx_completion_faulted =
                        board_data->tx_retune2_completion_faulted;
                    bool tx_frequency_model_known =
                        bladerf2_rfic_frequency_model_valid(
                            board_data->rfic_reference_clock_known,
                            board_data->rfic_frequency_model_known);
                    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                    if (tx_link_status_error == 0 &&
                        tx_loss_count_status == 0 &&
                        tx_retune2_status == 0 &&
                        tx_retune2_success_status == 0 &&
                        tx_pending_after_completions == 0 &&
                        !tx_completion_faulted &&
                        tx_frequency_model_known &&
                        tx_rfic_observation ==
                            BLADERF2_TX_RFIC_OBSERVATION_VALID &&
                        bladerf2_rf_link_tx_epoch_valid(
                            rf_link_status, board_data->tx_link_epoch_id) &&
                        (board_data->tx_status_unavailable_reported ||
                         board_data->tx_retune_recovery_pending) &&
                        !board_data->tx_recovery_blocked &&
                        board_data->tx_fpga_loss_count_valid &&
                        tx_counter_baseline_was_valid &&
                        !report_tx_fault && !report_tx_underrun &&
                        !report_tx_retune_failure &&
                        !counter_reset && !abort_tx_gate_pending &&
                        !abort_tx_retune_gate) {
                        if (bladerf2_tx_status_recovery_event(
                                dev, rf_link_status)) {
                            board_data->tx_status_unavailable_reported = false;
                            board_data->tx_retune_recovery_pending = false;
                        }
                    }

                /* Keep the software TX validity state and its durable event
                 * sequence in one device-lock commit with respect to disable
                 * and a subsequent enable. */
                    if (report_status_unavailable) {
                        bladerf2_tx_stream_event(
                            dev, BLADERF_RF_EVT_TX_STATUS_UNAVAILABLE, 0,
                            rf_link_status, tx_link_status_error != 0
                                ? tx_link_status_error :
                                (tx_loss_count_status != 0
                                    ? tx_loss_count_status :
                                     (tx_rfic_status != 0 ? tx_rfic_status :
                                     (tx_retune2_status != 0 ?
                                      tx_retune2_status :
                                      (tx_retune2_success_status != 0 ?
                                       tx_retune2_success_status :
                                      (report_tx_retune_counter_reset ?
                                       BLADERF_ERR_UNEXPECTED :
                                       BLADERF_ERR_WOULD_BLOCK))))));
                    }
                    if (!tx_fir_config_valid &&
                        !board_data->tx_fir_configuration_invalid_reported) {
                        if (board_data->phy != NULL) {
                            log_warning("TX configuration fenced: FIR valid=%u "
                                        "RX masks=0x%x TX masks=0x%x "
                                        "RX bypass=%u TX bypass=%u "
                                        "RX dec=%u TX int=%u\n",
                                        board_data->phy->fir_config_valid,
                                        board_data->phy->rx_fir_coefficients_valid_mask,
                                        board_data->phy->tx_fir_coefficients_valid_mask,
                                        board_data->phy->bypass_rx_fir,
                                        board_data->phy->bypass_tx_fir,
                                        board_data->phy->rx_fir_dec,
                                        board_data->phy->tx_fir_int);
                        }
                        /* Keep TX fenced, but leave configuration recovery
                         * available: a complete FIR rewrite followed by the
                         * normal TX retune can re-establish the certificate. */
                        board_data->tx_fir_configuration_invalid_reported = true;
                        bladerf2_tx_stream_set_faulted(board_data, true);
                        abort_tx_retune_gate = true;
                        bladerf2_tx_stream_event(
                            dev, BLADERF_RF_EVT_TX_CONFIGURATION_INVALID,
                            0, rf_link_status, BLADERF_ERR_WOULD_BLOCK);
                    } else if (tx_fir_config_valid) {
                        board_data->tx_fir_configuration_invalid_reported =
                            false;
                    }
                    if (tx_link_status_error == 0 &&
                        bladerf2_tx_rfic_observation_requires_hard_block(
                            tx_rfic_observation,
                            board_data->tx_rfic_state_valid_reported ||
                                tx_rfic_fault_injected) &&
                        !board_data->tx_rfic_state_invalid_reported) {
                        board_data->tx_rfic_state_invalid_reported = true;
                        board_data->tx_recovery_blocked = true;
                        bladerf2_tx_stream_set_faulted(board_data, true);
                        abort_tx_retune_gate = true;
                        report_tx_rfic_invalid = true;
                    }
                    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                    tx_completion_faulted =
                        board_data->tx_retune2_completion_faulted;
                    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                    if (tx_link_status_error == 0 &&
                        tx_loss_count_status == 0 &&
                        tx_retune2_status == 0 && tx_rfic_status == 0 &&
                        tx_rfic_observation ==
                            BLADERF2_TX_RFIC_OBSERVATION_VALID &&
                        bladerf2_rf_link_tx_epoch_valid(
                            rf_link_status, board_data->tx_link_epoch_id) &&
                        !board_data->tx_rfic_state_invalid_reported &&
                        !board_data->tx_rfic_state_valid_reported &&
                        !tx_completion_faulted &&
                        tx_frequency_model_known &&
                        !board_data->tx_recovery_blocked &&
                        !report_tx_fault && !report_tx_epoch_invalid &&
                        !report_tx_underrun && !counter_reset) {
                        board_data->tx_rfic_state_valid_reported = true;
                        report_tx_rfic_valid = true;
                    }
                    if (report_tx_fault) {
                        bladerf2_tx_stream_event(
                            dev, BLADERF_RF_EVT_TX_LINK_FAULT, 0,
                            rf_link_status, BLADERF_ERR_FPGA_OP);
                    }
                    if (report_tx_rfic_invalid) {
                        bladerf2_tx_stream_event(
                            dev, BLADERF_RF_EVT_TX_RFIC_STATE_INVALID, 0,
                            ((uint32_t)tx_calibration_status << 24) |
                                ((uint32_t)ensm_status << 16) |
                                ((uint32_t)tx_pll_status << 8) | bbpll_status,
                            BLADERF_ERR_FPGA_OP);
                    }
                    if (report_tx_retune_failure) {
                        if (!report_tx_retune_failure_detailed) {
                            bladerf2_tx_stream_event(
                                dev, BLADERF_RF_EVT_TX_RETUNE_FAILED,
                                tx_retune2_failure_count, rf_link_status,
                                have_cap(board_data->capabilities,
                                         BLADERF_CAP_RETUNE2_REQUEST_TOKEN)
                                    ? tx_retune_failure_read_error
                                    : BLADERF_ERR_FPGA_OP);
                        }
                    }
                    if (report_tx_retune_failure_record_lost) {
                        bladerf2_tx_retune_event(
                            dev, BLADERF_RF_EVT_TX_RETUNE_COMPLETION_LOST,
                            0, 0, tx_retune2_failure_count,
                            tx_retune_failure_read_error);
                    }
                    if (report_tx_rfic_valid) {
                        bladerf2_tx_stream_event(
                            dev, BLADERF_RF_EVT_TX_RFIC_STATE_VALID, 0,
                            ((uint32_t)tx_calibration_status << 24) |
                                ((uint32_t)ensm_status << 16) |
                                ((uint32_t)tx_pll_status << 8) | bbpll_status,
                            0);
                    }
                    if (report_tx_epoch_invalid) {
                        bladerf2_tx_stream_event(
                            dev, BLADERF_RF_EVT_TX_EPOCH_INVALID, 0,
                            rf_link_status, BLADERF_ERR_FPGA_OP);
                    }
                    if (report_tx_underrun) {
                        bladerf2_tx_stream_event(
                            dev, BLADERF_RF_EVT_TX_UNDERRUN, tx_loss_count, 0,
                            BLADERF_ERR_FPGA_OP);
                    }
                    if (counter_reset) {
                        bladerf2_tx_stream_event(
                            dev, BLADERF_RF_EVT_TX_COUNTER_RESET,
                            tx_loss_count, rf_link_status,
                            BLADERF_ERR_UNEXPECTED);
                    }
                    if (abort_tx_retune_gate) {
                        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                        board_data->tx_gate_abort_pending = true;
                        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                    }
                }
            });

            if (abort_tx_retune_gate) {
                int gate_status;

                _rx_fault_monitor_stage(board_data, "TX gate abort");

                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                board_data->tx_retune2_completion_faulted = true;
                board_data->tx_retune2_applied_waiting_rf_valid = false;
                board_data->tx_retune_recovery_pending = true;
                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
                const char *tx_gate_fault =
                    getenv("BLADERF_TEST_TX_GATE_FAULT");
                if (tx_gate_fault != NULL &&
                    strcmp(tx_gate_fault,
                           "RUNTIME_TX_GATE_ABORT_FAILURE") == 0) {
                    gate_status = BLADERF_ERR_IO;
                } else
#endif
                {
                    WITH_MUTEX(&dev->lock, {
                        gate_status = nios_tx_retune_gate_abort(dev);
                    });
                }
                if (gate_status != 0) {
                    log_debug("Failed to abort TX retune gate after invalid RFIC/status: %s\n",
                              bladerf_strerror(gate_status));
                    bool report_abort_failure;
                    WITH_MUTEX(&dev->lock, {
                        board_data->tx_recovery_blocked = true;
                        board_data->tx_status_unavailable_reported = true;
                        bladerf2_tx_stream_set_faulted(board_data, true);
                    });
                    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                    report_abort_failure =
                        !board_data->tx_gate_abort_failure_reported;
                    board_data->tx_gate_abort_failure_reported = true;
                    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                    if (report_abort_failure) {
                        bladerf2_tx_stream_event(
                            dev, BLADERF_RF_EVT_TX_STATUS_UNAVAILABLE, 0,
                            rf_link_status, gate_status);
                    }
                } else {
                    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                    if (board_data->tx_async_transport_failure_generation ==
                        tx_transport_failure_generation) {
                        board_data->tx_gate_abort_pending = false;
                        board_data->tx_gate_abort_failure_reported = false;
                    }
                    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                }
            }
            _rx_fault_monitor_stage(board_data, "idle");
        }

        /* Scheduled TX retunes can execute while TX is disabled. Keep their
         * deferred-failure counter under observation independently of the
         * active-link RFIC monitor, which must not probe an inactive path. */
        if (should_poll_tx_retune && !should_poll_tx) {
            bool report_failure = false;
            bool report_counter_reset = false;
            bool report_unavailable = false;
            bool report_completion_lost = false;
            bool report_failure_record_lost = false;
            bool report_failure_detailed = false;
            bool failure_read_retryable = false;
            uint32_t failure_baseline = 0;
            int32_t failure_read_error = BLADERF_ERR_UNEXPECTED;
            uint32_t unpaired_completion_count = 0;
            int32_t completion_lost_error = BLADERF_ERR_UNEXPECTED;
            WITH_MUTEX(&dev->lock, {
                /* TX may have been enabled after the polling decision. Leave
                 * the counter baseline untouched so the active-link pass can
                 * process the same observation and abort the FPGA gate. */
                if (!board_data->rf_link_dir_on[1] &&
                    board_data->tx_channel_state_generation ==
                        tx_channel_state_generation) {
                    report_unavailable =
                        (tx_retune2_status != 0 ||
                         tx_retune2_success_status != 0) &&
                        !board_data->tx_status_unavailable_reported;
                    if (report_unavailable) {
                        board_data->tx_status_unavailable_reported = true;
                        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                        board_data->tx_retune2_completion_faulted = true;
                        board_data->tx_retune2_applied_waiting_rf_valid = false;
                        board_data->tx_retune2_pending_count = 0;
                        for (unsigned int i = 0; i <
                             NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
                            board_data->tx_retune2_pending[i].valid = false;
                        }
                        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                        board_data->tx_retune_recovery_pending = true;
                    } else if (tx_retune2_status == 0 &&
                               tx_retune2_success_status == 0) {
                        failure_baseline =
                            board_data->tx_retune2_failure_count_last;
                        const enum
                            bladerf2_tx_retune_failure_counter_observation
                                failure_observation =
                            bladerf2_tx_retune_failure_counter_observation(
                                board_data->tx_retune2_failure_count_valid,
                                board_data->tx_retune2_failure_count_last,
                                tx_retune2_failure_count);
                        if (failure_observation ==
                                BLADERF2_TX_RETUNE_FAILURE_COUNTER_BASELINE ||
                            failure_observation ==
                                BLADERF2_TX_RETUNE_FAILURE_COUNTER_ADVANCED ||
                            failure_observation ==
                                BLADERF2_TX_RETUNE_FAILURE_COUNTER_RESET) {
                            report_failure = failure_observation ==
                                BLADERF2_TX_RETUNE_FAILURE_COUNTER_ADVANCED;
                            report_counter_reset = failure_observation ==
                                BLADERF2_TX_RETUNE_FAILURE_COUNTER_RESET;
                            board_data->tx_retune2_failure_count_last =
                                tx_retune2_failure_count;
                            board_data->tx_retune2_failure_count_valid = true;
                        }
                        if (report_failure || report_counter_reset) {
                            if (report_failure) {
                                report_failure_detailed =
                                    tx_retune_failure_batch_consume(
                                        dev, board_data, failure_baseline,
                                        tx_retune2_failure_count,
                                        &failure_read_error,
                                        &failure_read_retryable);
                                if (failure_read_retryable) {
                                    /* Keep the failure sequence and pending
                                     * request so the diagnostic read can be
                                     * retried after the NIOS safe point. */
                                    board_data->tx_retune2_failure_count_last =
                                        failure_baseline;
                                    board_data->tx_retune2_failure_count_valid =
                                        true;
                                }
                                report_failure_record_lost =
                                    have_cap(board_data->capabilities,
                                             BLADERF_CAP_RETUNE2_REQUEST_TOKEN) &&
                                    !report_failure_detailed &&
                                    !failure_read_retryable;
                            }
                            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                            board_data->tx_retune2_completion_faulted = true;
                            board_data->tx_retune2_applied_waiting_rf_valid = false;
                            if (!failure_read_retryable) {
                                board_data->tx_retune2_pending_count = 0;
                                for (unsigned int i = 0; i <
                                     NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH; ++i) {
                                    board_data->tx_retune2_pending[i].valid = false;
                                }
                            }
                            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                            board_data->tx_retune_recovery_pending = true;
                        }
                        if (!report_failure && !report_counter_reset) {
                            uint32_t baseline;
                            uint8_t pending_count;
                            bool baseline_valid;
                            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                            baseline =
                                board_data->tx_retune2_success_count_last;
                            baseline_valid =
                                board_data->tx_retune2_success_count_valid;
                            pending_count =
                                board_data->tx_retune2_pending_count;
                            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);

                            if (baseline_valid) {
                                int completion_read_status = 0;
                                report_completion_lost =
                                    !tx_retune_completion_batch_matches_pending(
                                        dev, board_data, baseline,
                                        tx_retune2_success_count, pending_count,
                                        &unpaired_completion_count,
                                        &completion_read_status);
                                if (completion_read_status != 0) {
                                    completion_lost_error =
                                        completion_read_status;
                                }
                            } else if (pending_count == 0) {
                                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                                board_data->tx_retune2_success_count_last =
                                    tx_retune2_success_count;
                                board_data->tx_retune2_success_count_valid =
                                    true;
                                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                            } else {
                                /* An accepted request exists but its
                                 * completion baseline is unavailable. Keep
                                 * TX invalid and report the unpairable state. */
                                report_completion_lost = true;
                                unpaired_completion_count = 1;
                            }

                            if (report_completion_lost) {
                                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                                board_data->tx_retune2_success_count_last =
                                    tx_retune2_success_count;
                                board_data->tx_retune2_success_count_valid =
                                    true;
                                board_data->tx_retune2_completion_faulted =
                                    true;
                                board_data->tx_retune2_pending_count = 0;
                                board_data->tx_retune2_applied_waiting_rf_valid =
                                    false;
                                for (unsigned int i = 0; i <
                                     NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH;
                                     ++i) {
                                    board_data->tx_retune2_pending[i].valid =
                                        false;
                                }
                                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                                board_data->tx_retune_recovery_pending = true;
                            }
                        }
                    }
                }
            });
            if (report_unavailable) {
                bladerf2_tx_stream_event(
                    dev, BLADERF_RF_EVT_TX_STATUS_UNAVAILABLE, 0,
                    (uint32_t)(tx_retune2_status != 0
                        ? tx_retune2_status : tx_retune2_success_status),
                    tx_retune2_status != 0
                        ? tx_retune2_status : tx_retune2_success_status);
            }
            if (report_failure) {
                if (!report_failure_detailed) {
                    bladerf2_tx_stream_event(
                        dev, BLADERF_RF_EVT_TX_RETUNE_FAILED,
                        tx_retune2_failure_count, 0,
                        have_cap(board_data->capabilities,
                                 BLADERF_CAP_RETUNE2_REQUEST_TOKEN)
                            ? failure_read_error : BLADERF_ERR_FPGA_OP);
                }
            }
            if (report_failure_record_lost) {
                bladerf2_tx_retune_event(
                    dev, BLADERF_RF_EVT_TX_RETUNE_COMPLETION_LOST,
                    0, 0, tx_retune2_failure_count, failure_read_error);
            }
            if (report_counter_reset) {
                bladerf2_tx_retune_event(
                    dev, BLADERF_RF_EVT_TX_RETUNE_COMPLETION_LOST,
                    tx_retune2_failure_count, 0, 0,
                    BLADERF_ERR_UNEXPECTED);
            }
            if (report_completion_lost) {
                bladerf2_tx_retune_event(
                    dev, BLADERF_RF_EVT_TX_RETUNE_COMPLETION_LOST,
                    0, 0, unpaired_completion_count,
                    completion_lost_error);
            }
        }

        if (!should_poll) {
            continue;
        }
        if (reference_clock_fault || frequency_model_fault) {
            _invalidate_faulted_rx_epoch(
                dev, transaction_id, epoch_id,
                (uint32_t)(reference_clock_fault
                    ? reference_clock_status : BLADERF_ERR_WOULD_BLOCK),
                reference_clock_fault ? BLADERF_RF_INVALIDATE_CLOCK
                                      : BLADERF_RF_INVALIDATE_RFIC_REG,
                reference_clock_fault ? reference_clock_status
                                      : BLADERF_ERR_WOULD_BLOCK);
            continue;
        }
        if (should_poll_reference_clock) {
            if (test_mode != NULL && strcmp(
                    test_mode, "RUNTIME_RX_CHANNEL_STATUS_READ_FAILURE") == 0) {
                rx_channel_status = BLADERF_ERR_IO;
            } else if (test_mode != NULL && strcmp(
                           test_mode,
                           "RUNTIME_RX_CHANNEL_MASK_CHANGED") == 0) {
                rffe_status ^= (1u << RFFE_CONTROL_MIMO_RX_EN_0);
            }
            const uint8_t observed_rx_channel_mask = (uint8_t)(
                ((rffe_status >> RFFE_CONTROL_MIMO_RX_EN_0) & 1u) |
                (((rffe_status >> RFFE_CONTROL_MIMO_RX_EN_1) & 1u) << 1));
            const enum bladerf2_rx_channel_mask_observation channel_observation =
                bladerf2_rx_channel_mask_observation(
                    rx_channel_status == 0, expected_rx_channel_mask_valid,
                    expected_rx_channel_mask, observed_rx_channel_mask);
            if (channel_observation ==
                BLADERF2_RX_CHANNEL_MASK_UNAVAILABLE) {
                const int monitor_error = rx_channel_status != 0
                    ? rx_channel_status : BLADERF_ERR_UNEXPECTED;
                _invalidate_faulted_rx_epoch(
                    dev, transaction_id, epoch_id,
                    rx_channel_status != 0 ? (uint32_t)rx_channel_status
                                           : expected_rx_channel_mask,
                    BLADERF_RF_INVALIDATE_RX_CHANNEL_STATUS_UNAVAILABLE,
                    monitor_error);
                continue;
            }
            if (channel_observation == BLADERF2_RX_CHANNEL_MASK_CHANGED) {
                _invalidate_faulted_rx_epoch(
                    dev, transaction_id, epoch_id,
                    ((uint32_t)expected_rx_channel_mask << 8) |
                        observed_rx_channel_mask,
                    BLADERF_RF_INVALIDATE_RX_CHANNEL_STATE_CHANGED, 0);
                continue;
            }
        }
        if (_test_runtime_rx_status_unavailable()) {
            const char *requested =
                getenv("BLADERF_TEST_RX_TRANSITION_STALL");
            if (strcmp(requested, "RUNTIME_FPGA_STATUS_READ_FAILURE") == 0) {
                status = BLADERF_ERR_IO;
            } else {
                rf_link_status &= ~RF_LINK_STATUS_VERSION_MASK;
            }
        }
        if (test_mode != NULL &&
            strcmp(test_mode, "RUNTIME_FPGA_RX_EPOCH_LOST") == 0) {
            rf_link_status &= ~BLADERF2_RF_LINK_STATUS_RX_EPOCH_CURRENT;
        }
        if (status != 0 ||
            (rf_link_status & RF_LINK_STATUS_VERSION_MASK) !=
                RF_LINK_STATUS_VERSION_2) {
            const int monitor_error = status != 0 ? status : BLADERF_ERR_UNEXPECTED;
            _invalidate_faulted_rx_epoch(
                dev, transaction_id, epoch_id, rf_link_status,
                BLADERF_RF_INVALIDATE_FPGA_STATUS_UNAVAILABLE,
                monitor_error);
            continue;
        }
        /* Versioned status is not enough: reset, a lost START acknowledgement,
         * or an RX-link stop can invalidate the FPGA epoch without setting
         * the sticky data-path fault bit. Revoke host admission immediately. */
        if (!bladerf2_rf_link_rx_epoch_valid(rf_link_status)) {
            _invalidate_faulted_rx_epoch(
                dev, transaction_id, epoch_id, rf_link_status,
                BLADERF_RF_INVALIDATE_FPGA_RX_FAULT,
                BLADERF_ERR_UNEXPECTED);
            continue;
        }
        /* The RF-link epoch only proves that the USB/FIFO link consumed its
         * START toggle. It does not prove the separate RF sample gate still
         * owns the certified epoch. In particular, RX_X2 can fault after
         * opening if one enabled lane loses data_v; surface that state to
         * the same durable invalidation path used by transport/RFIC faults. */
        if (rx_epoch_status_status != 0) {
            _invalidate_faulted_rx_epoch(
                dev, transaction_id, epoch_id, rf_link_status,
                BLADERF_RF_INVALIDATE_FPGA_STATUS_UNAVAILABLE,
                rx_epoch_status_status);
            continue;
        }
#ifdef BLADERF_ENABLE_TEST_RX_TRANSITION_STALL_INJECTION
        if (test_mode != NULL &&
            strcmp(test_mode, "RUNTIME_RX_EPOCH_GATE_ERROR") == 0) {
            rx_epoch_gate_state = NIOS_PKT_8x32_RX_EPOCH_STATE_ERROR;
            rx_epoch_gate_id = epoch_id;
            rx_epoch_status_word =
                ((uint32_t)rx_epoch_gate_id <<
                 NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_SHIFT) |
                ((uint32_t)rx_epoch_gate_state <<
                 NIOS_PKT_8x32_RX_EPOCH_STATUS_STATE_SHIFT);
        }
#endif
        if (rx_epoch_gate_state != NIOS_PKT_8x32_RX_EPOCH_STATE_ACTIVE ||
            rx_epoch_gate_id != epoch_id) {
            _invalidate_faulted_rx_epoch(
                dev, transaction_id, epoch_id, rx_epoch_status_word,
                BLADERF_RF_INVALIDATE_FPGA_RX_FAULT,
                BLADERF_ERR_UNEXPECTED);
            continue;
        }
        if (loss_count_status == 0) {
            (void)_test_runtime_rx_loss_counter(&rx_loss_count);
            bool report_loss = false;
            bool counter_reset = false;
            bool loss_observation_current = false;
            uint64_t rx_loss_prev = 0;
            WITH_MUTEX(&dev->lock, {
                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                loss_observation_current =
                    !board_data->rf_transition_pending &&
                    !board_data->rf_transition_setter_active &&
                    board_data->rf_transition_epoch_contract_enabled &&
                    board_data->rf_transition_epoch_certified &&
                    bladerf2_rx_fault_observation_is_current(
                        transaction_id,
                        board_data->rf_transition_certified_epoch_event.
                            transaction_id,
                        epoch_id,
                        board_data->rf_transition_certified_epoch_id);
                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
                if (loss_observation_current) {
                    rx_loss_prev = board_data->rx_fpga_loss_count_last;
                    enum bladerf2_rx_loss_observation const obs =
                        bladerf2_rx_loss_observe(
                            &board_data->rx_fpga_loss_count_last,
                            &board_data->rx_fpga_loss_count_valid,
                            rx_loss_count);
                    counter_reset = obs == BLADERF2_RX_LOSS_COUNTER_RESET;
                    report_loss = obs == BLADERF2_RX_LOSS_REPORT;
                }
            });
            if (report_loss) {
                /* The counter is cumulative across sessions; log the value it
                 * grew from and the delta (discontinuous overflow conditions);
                 * without it a report could not be told from a stale count
                 * (sdr-scanner live417: 96804 with no baseline in the log). */
                log_warning("%s: FPGA RX loss counter %" PRIu64 " -> %" PRIu64
                            " (+%" PRIu64 ") transaction=%u epoch=%u"
                            " fence_ctx=0x%08x\n",
                            __FUNCTION__, rx_loss_prev, rx_loss_count,
                            rx_loss_count - rx_loss_prev, transaction_id,
                            (unsigned)epoch_id, rx_fence_ctx);
                bladerf2_rx_fpga_loss(
                    dev, transaction_id, epoch_id, rx_loss_count,
                    observed_requested_rx_lo_hz,
                    observed_readback_rx_lo_hz, rx_channel_event_flags);
            }
            if (counter_reset) {
                _invalidate_faulted_rx_epoch(
                    dev, transaction_id, epoch_id, (uint32_t)rx_loss_count,
                    BLADERF_RF_INVALIDATE_FPGA_RX_LOSS_STATUS_UNAVAILABLE,
                    BLADERF_ERR_UNEXPECTED);
                continue;
            }
        } else {
            _invalidate_faulted_rx_epoch(
                dev, transaction_id, epoch_id, (uint32_t)loss_count_status,
                BLADERF_RF_INVALIDATE_FPGA_RX_LOSS_STATUS_UNAVAILABLE,
                loss_count_status);
            continue;
        }
        if (test_mode != NULL &&
            strcmp(test_mode, "RUNTIME_RFIC_STATUS_READ_FAILURE") == 0) {
            rfic_status = BLADERF_ERR_UNEXPECTED;
        } else if (test_mode != NULL &&
                   strcmp(test_mode, "RUNTIME_RFIC_PLL_UNLOCKED") == 0) {
            pll_status &= (uint8_t)~VCO_LOCK_BIT;
        } else if (test_mode != NULL &&
                   strcmp(test_mode, "RUNTIME_RFIC_ENSM_NOT_RX") == 0) {
            ensm_status = 0x05;
        } else if (test_mode != NULL &&
                   strcmp(test_mode, "RUNTIME_RFIC_BBPLL_UNLOCKED") == 0) {
            bbpll_status &= (uint8_t)~BBPLL_LOCK_BIT;
        }
        if (_test_runtime_rx_fault()) {
            rf_link_status |= RF_LINK_STATUS_RX_FAULT;
        }
        if ((rf_link_status & RF_LINK_STATUS_RX_FAULT) != 0) {
            _invalidate_faulted_rx_epoch(
                dev, transaction_id, epoch_id,
                rx_fault_causes_valid
                    ? (BLADERF_RF_FPGA_RX_FAULT_CAUSES_VALID |
                       (rx_fault_causes &
                        NIOS_PKT_8x32_RX_FAULT_CAUSES_MASK))
                    : rf_link_status,
                BLADERF_RF_INVALIDATE_FPGA_RX_FAULT,
                bladerf2_rx_fault_causes_read_error(
                    rx_fault_causes_read_attempted,
                    rx_fault_causes_valid, rx_fault_causes_status));
            continue;
        }
        if (!bladerf2_rx_monitor_rfic_checked(rx_sweep_active,
                                              rfic_status_poll_allowed)) {
            continue;
        }
        if (rfic_status != 0) {
            _invalidate_faulted_rx_epoch(
                dev, transaction_id, epoch_id,
                ((uint32_t)ensm_status << 8) | pll_status,
                BLADERF_RF_INVALIDATE_RFIC_STATUS_UNAVAILABLE,
                rfic_status);
            continue;
        }
        if (bladerf2_rx_monitor_pll_checked(rx_sweep_active) &&
            (pll_status & VCO_LOCK_BIT) == 0) {
            _invalidate_faulted_rx_epoch(
                dev, transaction_id, epoch_id, pll_status,
                BLADERF_RF_INVALIDATE_RFIC_PLL_UNLOCKED, 0);
            continue;
        }
        uint8_t ensm_state = ensm_status & ENSM_STATE_MASK;
        if (ensm_state != ENSM_STATE_RX && ensm_state != ENSM_STATE_FDD) {
            _invalidate_faulted_rx_epoch(
                dev, transaction_id, epoch_id, ensm_status,
                BLADERF_RF_INVALIDATE_RFIC_ENSM_NOT_RX, 0);
            continue;
        }
        if ((bbpll_status & BBPLL_LOCK_BIT) == 0) {
            _invalidate_faulted_rx_epoch(
                dev, transaction_id, epoch_id, bbpll_status,
                BLADERF_RF_INVALIDATE_RFIC_BBPLL_UNLOCKED, 0);
        }
    }

    return NULL;
}

int bladerf2_rx_fault_monitor_start(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data;
    int status;

    if (dev == NULL || dev->board_data == NULL) {
        return BLADERF_ERR_INVAL;
    }
    board_data = dev->board_data;
    if (board_data->rx_fault_monitor_started) {
        /* FPGA reload/reinitialization may call this again on the same
         * handle. The existing monitor remains the single owner. */
        log_debug("rx_fault_monitor_start: already running; keeping existing thread\n");
        return 0;
    }
    status = MUTEX_INIT(&board_data->rx_fault_monitor_lock);
    if (status != THREAD_SUCCESS) {
        return BLADERF_ERR_UNEXPECTED;
    }
    status = COND_INIT(&board_data->rx_fault_monitor_cond);
    if (status != THREAD_SUCCESS) {
        MUTEX_DESTROY(&board_data->rx_fault_monitor_lock);
        return BLADERF_ERR_UNEXPECTED;
    }
    board_data->rx_fault_monitor_sync_initialized = true;
    board_data->rx_fault_monitor_stop = false;
    snprintf(board_data->rx_fault_monitor_stage,
             sizeof(board_data->rx_fault_monitor_stage), "starting");
    board_data->rx_fault_monitor_stage_started_ns = _monotonic_ns();
    status = THREAD_CREATE(&board_data->rx_fault_monitor_thread,
                           rx_fault_monitor_task, dev);
    if (status != THREAD_SUCCESS) {
        COND_DESTROY(&board_data->rx_fault_monitor_cond);
        MUTEX_DESTROY(&board_data->rx_fault_monitor_lock);
        board_data->rx_fault_monitor_sync_initialized = false;
        return BLADERF_ERR_UNEXPECTED;
    }
    board_data->rx_fault_monitor_started = true;
    return 0;
}

void bladerf2_rx_fault_monitor_stop(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data;
    uint64_t join_started_ns;

    if (dev == NULL || dev->board_data == NULL) {
        return;
    }
    board_data = dev->board_data;
    if (board_data->rx_fault_monitor_started) {
        MUTEX_LOCK(&board_data->rx_fault_monitor_lock);
        {
            const uint64_t now_ns = _monotonic_ns();
            const uint64_t stage_elapsed_ns =
                now_ns - board_data->rx_fault_monitor_stage_started_ns;
            log_debug("rx_fault_monitor_stop: stopping at stage=%s "
                      "stage_elapsed_us=%" PRIu64 "\n",
                      board_data->rx_fault_monitor_stage[0] != '\0' ?
                          board_data->rx_fault_monitor_stage : "not entered",
                      stage_elapsed_ns / 1000ULL);
        }
        board_data->rx_fault_monitor_stop = true;
        COND_SIGNAL(&board_data->rx_fault_monitor_cond);
        MUTEX_UNLOCK(&board_data->rx_fault_monitor_lock);
        join_started_ns = _monotonic_ns();
        THREAD_JOIN(board_data->rx_fault_monitor_thread, NULL);
        log_debug("rx_fault_monitor_stop: join_complete "
                  "elapsed_us=%" PRIu64 "\n",
                  (_monotonic_ns() - join_started_ns) / 1000ULL);
        board_data->rx_fault_monitor_started = false;
    }
    if (board_data->rx_fault_monitor_sync_initialized) {
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        board_data->rx_fault_monitor_sync_initialized = false;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        COND_DESTROY(&board_data->rx_fault_monitor_cond);
        MUTEX_DESTROY(&board_data->rx_fault_monitor_lock);
    }
}

static bool _rx_transition_close_requested(
    struct bladerf2_board_data *board_data)
{
    bool requested;

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    requested = board_data->rf_transition_close_requested;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    return requested;
}

int bladerf2_rx_data_invalidate(struct bladerf *dev, bladerf_channel ch,
                                uint32_t reason)
{
    struct bladerf2_board_data *board_data;
    struct bladerf_rf_event event = {0};
    bool data_epoch_enabled;
    bool rx_retune_outcome_unknown;
    struct bladerf2_rx_invalidation_policy invalidation_policy = {0};
    int status;

    if (dev == NULL || dev->board_data == NULL || reason == 0) {
        return BLADERF_ERR_INVAL;
    }
    board_data = dev->board_data;

    /* Serialize the entire public setter, not just this notification. A
     * transition begin must not slip between invalidation and the RFIC write. */
    WITH_MUTEX(&dev->lock, {
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        rx_retune_outcome_unknown = board_data->rx_retune2_outcome_unknown;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        if (bladerf2_rx_config_invalidation_blocked(
                board_data->rf_transition_pending,
                board_data->rf_transition_setter_active,
                rx_retune_outcome_unknown)) {
            log_debug("%s: invalidation blocked (transition_pending=%u "
                      "setter_active=%u rx_unknown=%u state=%u "
                      "transaction=%u)\n",
                      __FUNCTION__, board_data->rf_transition_pending,
                      board_data->rf_transition_setter_active,
                      rx_retune_outcome_unknown,
                      board_data->rf_transition_state,
                      board_data->rf_transition_current_id);
            status = BLADERF_ERR_WOULD_BLOCK;
        } else {
            invalidation_policy = bladerf2_rx_invalidation_policy(
                ch, board_data->rf_link_dir_on[0]);
            board_data->rf_transition_setter_active =
                invalidation_policy.reserve_setter;
            status = 0;
        }
    });
    if (status != 0) {
        return status;
    }
    /* Revoke async admission before any USB control transaction. The sync
     * parser has its own fence, but async RX does not necessarily have an
     * initialized sync stream; using sync_rx_epoch_filter_enabled() here
     * skipped the FPGA ABORT for async-only META consumers. This lock is the
     * linearization point shared with async buffer admission, so a buffer
     * parsed before this point is rejected at its commit check. The RX LO and
     * epoch are shared by RX1/RX2, so revoke the common certificate. */
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    data_epoch_enabled = board_data->rf_transition_epoch_contract_enabled;
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    bladerf2_rx_data_withheld_reset(dev);
    log_debug("%s: reserved RX reconfiguration (reason=0x%x)\n",
              __FUNCTION__, reason);

    /* Without an opted-in epoch contract no transition will ever re-certify
     * the parser: a stock client (set_gain/set_frequency around sync_rx)
     * keeps upstream semantics, so only async admission is revoked. */
    if (data_epoch_enabled) {
        status = sync_rx_epoch_invalidate_with_revoke(
            &board_data->sync[BLADERF_RX],
            bladerf2_rx_epoch_revoke_admission, board_data);
    } else {
        bladerf2_rx_epoch_revoke_admission(board_data);
        status = 0;
    }
    if (status != 0) {
        log_debug("%s: sync epoch invalidation failed: %s\n",
                  __FUNCTION__, bladerf_strerror(status));
    }

    event.host_monotonic_ns = _monotonic_ns();
    event.transaction_id = 0; /* invalidation is not a transition transaction */
    event.epoch_id = board_data->rf_transition_epoch_id;
    event.requested_rx_lo_hz = board_data->rf_transition_readback_frequency_hz;
    event.readback_rx_lo_hz = board_data->rf_transition_readback_frequency_hz;
    event.fpga_state = BLADERF_RF_STATE_RX_DATA_INVALID;
    event.event_type = BLADERF_RF_EVT_RX_DATA_INVALIDATED;
    event.flags = reason;
    event.error_code = status;

    WITH_MUTEX(&dev->lock, {
        board_data->rf_transition_state = BLADERF_RF_STATE_RX_DATA_INVALID;
        bladerf2_rf_event_append_rx_invalidation(
            board_data, &event,
            bladerf2_rx_invalidation_channel_event_flags(
                board_data, ch, reason));
        /* Keep the reservation through the actual legacy setter only when
         * the invalidation/fence succeeded. */
        if (status != 0) {
            board_data->rf_transition_setter_active = false;
        }
    });

    if (status == 0 && data_epoch_enabled &&
        invalidation_policy.abort_rx_epoch) {
#ifdef BLADERF_ENABLE_TEST_RX_ABORT_FAULT_INJECTION
        /* Hold the hardware fence open after host revocation so a live async
         * stream can verify that no stale IQ crosses this race window. */
        const char *delay_setting =
            getenv("BLADERF_TEST_DELAY_RX_EPOCH_ABORT_MS");
        if (delay_setting != NULL && delay_setting[0] != '\0') {
            char *end = NULL;
            unsigned long delay_ms = strtoul(delay_setting, &end, 10);
            if (end != delay_setting && *end == '\0' && delay_ms <= 5000) {
                usleep((useconds_t)(delay_ms * 1000UL));
            }
        }
#endif
        /* Close the FPGA gate for both sync and async epoch consumers before
         * the legacy setter mutates the RFIC. ABORT is fail-closed (ERROR). */
        status = _rx_epoch_abort_command(dev);
        if (status != 0) {
            event.host_monotonic_ns = _monotonic_ns();
            event.event_type = BLADERF_RF_EVT_RX_EPOCH_ABORT_FAILED;
            event.error_code = status;
            WITH_MUTEX(&dev->lock, {
                board_data->rf_transition_setter_active = false;
                bladerf2_rf_event_append(board_data, &event);
            });
            return status;
        }
    }

    /* RX spatial FIR: the reconfiguration about to happen invalidates W.
     * Identity is a level (no wait), so it is safe while a sample-rate
     * change stops l_clk; the handshake delivers it when the clock runs.
     * Fail the setter rather than let it run with a stale W. */
    if (status == 0 && bladerf2_sfir_reset_required(reason)) {
        status = bladerf2_rx_sfir_force_identity(dev);
        if (status != 0) {
            WITH_MUTEX(&dev->lock, {
                board_data->rf_transition_setter_active = false;
            });
        }
    }

    return status;
}

int bladerf_rx_capture_close(struct bladerf *dev, bladerf_channel ch)
{
    struct bladerf2_board_data *board_data;
    struct bladerf_rf_event event = {0};
    bool certified;
    int status;

    if (dev == NULL || dev->board != &bladerf2_board_fns ||
        dev->board_data == NULL || !bladerf2_rx_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    board_data = dev->board_data;

    WITH_MUTEX(&dev->lock, {
        if (board_data->rf_transition_pending ||
            board_data->rf_transition_setter_active) {
            status = BLADERF_ERR_WOULD_BLOCK;
        } else {
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            certified = board_data->rf_transition_epoch_contract_enabled &&
                        board_data->rf_transition_epoch_certified;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            if (!certified) {
                status = BLADERF_ERR_INVAL;
            } else {
                board_data->rf_transition_setter_active = true;
                status = 0;
            }
        }
    });
    if (status != 0) {
        return status;
    }

    /* Close host admission first, then fence the FPGA. This ordering makes
     * abort failure visible without allowing further IQ to be certified. */
    bladerf2_rx_data_withheld_reset(dev);
    status = sync_rx_epoch_invalidate_with_revoke(
        &board_data->sync[BLADERF_RX],
        bladerf2_rx_epoch_revoke_admission, board_data);
    if (status == 0) {
        status = _rx_epoch_abort_command(dev);
    }

    event.host_monotonic_ns = _monotonic_ns();
    event.transaction_id = board_data->rf_transition_current_id;
    event.epoch_id = board_data->rf_transition_epoch_id;
    event.requested_rx_lo_hz = board_data->rf_transition_readback_frequency_hz;
    event.readback_rx_lo_hz = board_data->rf_transition_readback_frequency_hz;
    event.fpga_state = status == 0 ? BLADERF_RF_STATE_RX_DATA_INVALID :
                                    BLADERF_RF_STATE_ERROR;
    event.event_type = status == 0 ? BLADERF_RF_EVT_RX_CAPTURE_CLOSED :
                                     BLADERF_RF_EVT_RX_EPOCH_ABORT_FAILED;
    event.error_code = status;

    WITH_MUTEX(&dev->lock, {
        board_data->rf_transition_state = event.fpga_state;
        board_data->rf_transition_setter_active = false;
        bladerf2_rf_event_append(board_data, &event);
    });
    return status;
}

void bladerf2_rx_reconfigure_complete(struct bladerf *dev,
                                      bladerf_channel ch)
{
    struct bladerf2_board_data *board_data;

    if (dev == NULL || dev->board_data == NULL) {
        return;
    }
    board_data = dev->board_data;
    WITH_MUTEX(&dev->lock, {
        board_data->rf_transition_setter_active = false;
        log_debug("%s: released RX reconfiguration reservation\n",
                  __FUNCTION__);
    });
}

struct rx_fpga_loss_event_context {
    struct bladerf2_board_data *board_data;
    struct bladerf_rf_event event;
    bool published;
};

static void _publish_rx_fpga_loss_event(struct bladerf_sync *sync,
                                        void *context)
{
    struct rx_fpga_loss_event_context *loss = context;
    struct bladerf2_board_data *board_data = loss->board_data;
    bool current;

    /* sync_rx_report_fpga_loss holds buf_mgmt.lock. Keep the established
     * sync → RX admission → event-history lock order, and do not let a loss
     * sampled from an older certificate affect a newly opened epoch. */
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    current = board_data->rf_transition_epoch_contract_enabled &&
        board_data->rf_transition_epoch_certified &&
        bladerf2_rx_fault_observation_is_current(
            loss->event.transaction_id,
            board_data->rf_transition_certified_epoch_event.transaction_id,
            loss->event.epoch_id,
            board_data->rf_transition_certified_epoch_id);
    if (current) {
        board_data->rx_async_data_withheld_active = true;
        bladerf2_rf_event_append(board_data, &loss->event);
        sync_rx_stage_fpga_loss_locked(sync);
        loss->published = true;
    }
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
}

void bladerf2_rx_fpga_loss(struct bladerf *dev, uint32_t transaction_id,
                           uint8_t epoch_id,
                           uint64_t loss_count,
                           bladerf_frequency requested_frequency_hz,
                           bladerf_frequency readback_frequency_hz,
                           uint32_t transition_channel_flags)
{
    struct bladerf2_board_data *board_data;
    struct rx_fpga_loss_event_context loss = {0};

    if (dev == NULL || dev->board_data == NULL) {
        return;
    }
    board_data = dev->board_data;

    loss.board_data = board_data;
    loss.event.host_monotonic_ns = _monotonic_ns();
    loss.event.transaction_id = transaction_id;
    loss.event.epoch_id = epoch_id;
    loss.event.rfic_status = (uint32_t)loss_count;
    loss.event.fpga_state = BLADERF_RF_STATE_RX_DATA_INVALID;
    loss.event.event_type = BLADERF_RF_EVT_RX_STREAM_OVERRUN;
    loss.event.flags = BLADERF_RF_STREAM_STATUS_OVERRUN |
                       BLADERF_RF_STREAM_STATUS_FPGA_RX_LOSS |
                       transition_channel_flags;
    loss.event.requested_rx_lo_hz = requested_frequency_hz;
    loss.event.readback_rx_lo_hz = readback_frequency_hz;

    /* Store the event while holding the sync queue lock: once a sync reader
     * can observe the pending overrun, its reason is already in RF history. */
    sync_rx_report_fpga_loss(&board_data->sync[BLADERF_RX],
                             _publish_rx_fpga_loss_event, &loss);

    if (loss.published) {
        WITH_MUTEX(&dev->lock, {
            if (!board_data->rf_transition_pending &&
                board_data->rf_transition_current_id == transaction_id) {
                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                if (board_data->rf_transition_epoch_certified &&
                    board_data->rf_transition_certified_epoch_id == epoch_id &&
                    board_data->rf_transition_certified_epoch_event.transaction_id ==
                        transaction_id) {
                    board_data->rf_transition_last_event = loss.event;
                }
                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            }
        });
    }
}

/* Called by the AD9361 SPI platform adapter while bladerf_set_frequency()
 * holds dev->lock. Timestamps surround actual backend SPI write calls; no
 * mutex is taken here to avoid recursively acquiring the device lock. */
void bladerf2_rx_transition_spi_observe(struct bladerf *dev, bool begin,
                                        int status)
{
    struct bladerf2_board_data *board_data;
    if (dev == NULL || dev->board_data == NULL) {
        return;
    }

    board_data = dev->board_data;
    if (!board_data->rf_transition_spi_trace_enabled ||
        !board_data->rf_transition_pending) {
        return;
    }

    if (begin) {
        if (board_data->rf_transition_spi_write_count == 0) {
            board_data->rf_transition_spi_first_write_ns = _monotonic_ns();
        }
        board_data->rf_transition_spi_write_count++;
    } else {
        board_data->rf_transition_spi_last_write_ns = _monotonic_ns();
        /* Keep the first write failure for the whole transaction. A later
         * successful rollback write must not turn SPI_DONE into a false
         * success event after the RFIC operation already failed. */
        if (status != 0 || board_data->rf_transition_spi_last_status == 0) {
            board_data->rf_transition_spi_last_status = status;
        }
    }
}

#ifdef BLADERF_ENABLE_TEST_SPI_FAULT_INJECTION
/* Deliberately absent from normal builds. Tests set the 1-based ordinal in
 * BLADERF_TEST_SPI_FAIL_RX_TRANSITION_WRITE; exactly one backend write in the
 * next active RX transition is then skipped and reported as -EIO. */
int bladerf2_rx_transition_spi_test_should_fail(struct bladerf *dev)
{
    const char *setting = getenv("BLADERF_TEST_SPI_FAIL_RX_TRANSITION_WRITE");
    struct bladerf2_board_data *board_data;
    char *end = NULL;
    unsigned long fail_ordinal;

    if (dev == NULL || dev->board_data == NULL || setting == NULL ||
        setting[0] == '\0') {
        return 0;
    }

    errno = 0;
    fail_ordinal = strtoul(setting, &end, 10);
    if (errno != 0 || end == setting || *end != '\0' || fail_ordinal == 0 ||
        fail_ordinal > UINT32_MAX) {
        return 0;
    }

    board_data = dev->board_data;
    if (!board_data->rf_transition_pending ||
        !board_data->rf_transition_spi_trace_enabled) {
        return 0;
    }

    if (board_data->rf_transition_test_fault_transaction_id !=
        board_data->rf_transition_current_id) {
        board_data->rf_transition_test_fault_transaction_id =
            board_data->rf_transition_current_id;
        board_data->rf_transition_test_fault_write_ordinal = 0;
        board_data->rf_transition_test_fault_consumed = false;
    }

    if (board_data->rf_transition_test_fault_consumed) {
        return 0;
    }

    board_data->rf_transition_test_fault_write_ordinal++;
    if (board_data->rf_transition_test_fault_write_ordinal == fail_ordinal) {
        board_data->rf_transition_test_fault_consumed = true;
        return 1;
    }

    return 0;
}
#endif

void bladerf2_rx_transition_spi_observe_rollback(struct bladerf *dev,
                                                 uint32_t write_count)
{
    struct bladerf2_board_data *board_data;

    if (dev == NULL || dev->board_data == NULL) {
        return;
    }
    board_data = dev->board_data;
    if (!board_data->rf_transition_spi_trace_enabled ||
        !board_data->rf_transition_pending) {
        return;
    }

    if (write_count >= board_data->rf_transition_spi_write_count) {
        board_data->rf_transition_spi_write_count = 0;
        board_data->rf_transition_spi_first_write_ns = 0;
        board_data->rf_transition_spi_last_write_ns = 0;
    } else {
        board_data->rf_transition_spi_write_count -= write_count;
    }
}

/* Failed FIR programming can leave either coefficient RAM partial; RFPLL and
 * ENSM status alone cannot certify it. The host PHY records this in its FIR
 * masks. NIOS keeps a per-direction latch instead, and its FILTER read fails
 * while that latch is set (_rfic_cmd_rd_filter), so a successful read is the
 * FPGA-tuning certificate. Called with dev->lock held. */
static bool _rx_fir_configuration_known(
    struct bladerf *dev, struct bladerf2_board_data *board_data)
{
    struct ad9361_rf_phy *phy = board_data->phy;

    if (board_data->tuning_mode == BLADERF_TUNING_MODE_FPGA) {
        bladerf_rfic_rxfir rxfir;

        return board_data->rfic->get_filter(
                   dev, BLADERF_CHANNEL_RX(0), &rxfir, NULL) == 0;
    }

    return bladerf2_rx_fir_configuration_valid(
        phy != NULL && phy->pdata != NULL,
        phy != NULL && phy->fir_config_valid,
        phy != NULL && phy->pdata != NULL && phy->pdata->rx2tx2,
        phy != NULL ? phy->rx_fir_coefficients_valid_mask : 0,
        phy != NULL ? phy->tx_fir_coefficients_valid_mask : 0);
}

/* NIOS keys RFDC to the AD9361 input it has selected, and its FREQUENCY
 * command moves the RX input selector only while an RX channel is enabled in
 * RFFE (_rfic_cmd_wr_frequency_internal -> set_ad9361_port_by_freq). The host
 * path selects the target input itself before its RFDC. Under FPGA tuning an
 * epoch-valid transition therefore needs RX enabled when the command is
 * issued, or NIOS would calibrate the previous input. Called with dev->lock
 * held, so enable_module cannot interleave with the FREQUENCY command. */
static int _nios_rfdc_input_selected(struct bladerf *dev,
                                     struct bladerf2_board_data *board_data,
                                     bladerf_channel ch,
                                     uint32_t required_events_mask)
{
    uint32_t reg = 0;
    int status;

    if (board_data->tuning_mode != BLADERF_TUNING_MODE_FPGA ||
        (required_events_mask & BLADERF_RF_REQUIRE_EPOCH_VALID) == 0) {
        return 0;
    }

    status = dev->backend->rffe_control_read(dev, &reg);
    if (status != 0) {
        return status;
    }
    if (!_rffe_ch_enabled(reg, BLADERF_CHANNEL_RX(0)) &&
        !_rffe_ch_enabled(reg, BLADERF_CHANNEL_RX(1))) {
        log_error("%s: FPGA tuning selects the RX input (and its RFDC) only "
                  "for an enabled RX channel; enable channel %u before an "
                  "epoch-valid transition\n", __FUNCTION__, (unsigned)ch);
        return BLADERF_ERR_INVAL;
    }
    return 0;
}

static int _bladerf_rx_transition_begin(
    struct bladerf *dev, bladerf_channel ch,
    const struct bladerf_rx_transition_request *request,
    const struct bladerf_quick_tune *quick_tune,
    const struct bladerf2_rx_epoch_apply *apply,
    uint32_t *transaction_id)
{
    struct bladerf2_board_data *board_data;
    int status;
    int rx_source_status = 0;
    uint32_t required_events_mask;
    bladerf_rx_mux rx_mux = BLADERF_RX_MUX_INVALID;
    const struct band_port_map *target_rx_port_map = NULL;
    bladerf_frequency readback_hz = 0;
    bool transition_busy = false;
    bool sweep_active = false;
    bool rx_source_unsupported = false;
    bool frequency_model_unknown = false;
    bool epochless_async_stream_active = false;
    bool sync_format_unsupported = false;
    bool rx_x2_layout_unsupported = false;
    bool tuning_mode_unsupported = false;
    bool rfic_fir_configuration_invalid = false;
    uint64_t stage_started_ns;
    uint64_t calibration_deadline_ns;
    uint8_t calibration_reg = 0;
    bool calibration_pending_seen = false;
    bool rfdc_pending_seen = false;
    uint64_t spi_first_write_ns = 0;
    uint64_t spi_last_write_ns = 0;
    uint32_t spi_write_count = 0;
    int spi_last_status = 0;
    uint64_t nios_begin_ns = 0;
    uint64_t nios_out_done_ns = 0;
    uint64_t nios_response_done_ns = 0;
    uint64_t nios_duration_ticks = 0;
    uint8_t nios_failure_stage = NIOS_PKT_RETUNE2_FAILURE_NONE;
    int nios_transport_status = 0;
    bool nios_trace_valid = false;
    bool nios_duration_valid = false;

    if (transaction_id != NULL) {
        *transaction_id = 0;
    }
    if (dev == NULL || request == NULL || transaction_id == NULL) {
        return BLADERF_ERR_INVAL;
    }
    if (!bladerf2_rx_channel_valid(ch)) {
        return BLADERF_ERR_INVAL;
    }
    if (quick_tune != NULL &&
        !nios_pkt_retune2_route_valid(BLADERF_MODULE_RX,
                                      quick_tune->port,
                                      quick_tune->spdt)) {
        return BLADERF_ERR_INVAL;
    }
    if (apply != NULL && (quick_tune != NULL || apply->fn == NULL)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_IS_BLADERF2(dev);

    board_data = dev->board_data;
    if (board_data == NULL) {
        return BLADERF_ERR_INVAL;
    }
    /* A sweep session owns the RX retune queue and certifies samples from
     * its completion records; a transition would clear that queue. */
    WITH_MUTEX(&dev->lock, { sweep_active = board_data->rx_sweep.active; });
    if (sweep_active) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    if (!bladerf2_rf_transition_normalize_requirements(
            request->required_events_mask,
            request->require_rx_data_valid,
            &required_events_mask)) {
        return BLADERF_ERR_INVAL;
    }
    log_debug("%s: RFDC request channel=%u target_hz=%" PRIu64
              " requested=0x%08" PRIx32 " require_rx_data_valid=%u"
              " normalized=0x%08" PRIx32 " target_port=%u\n",
              __FUNCTION__, (unsigned)ch,
              (uint64_t)request->target_frequency_hz,
              request->required_events_mask,
              (unsigned)request->require_rx_data_valid,
              required_events_mask,
              target_rx_port_map != NULL
                  ? (unsigned)target_rx_port_map->rfic_port
                  : UINT32_MAX);
    if (required_events_mask & BLADERF_RF_REQUIRE_EPOCH_VALID) {
        target_rx_port_map = _get_band_port_map_by_freq(
            ch, request->target_frequency_hz);
        if (target_rx_port_map == NULL ||
            target_rx_port_map->rfic_port >= BLADERF2_RX_RF_PORT_COUNT) {
            return BLADERF_ERR_RANGE;
        }
    }

    WITH_MUTEX(&dev->lock, {
        /* An epoch-valid request promises usable RX data. Derive the RFDC
         * requirement from the actual board-selected AD9361 input: an input
         * without a resident result is calibrated once, instead of relying on
         * each wrapper to remember the optional flag; the LO distance from
         * that calibration does not count (bladerf2_rx_rfdc_calibration_
         * required). Explicit RFDC requests still force a
         * fresh calibration below even when this history is current. Under
         * FPGA tuning this host history is not the owner's: NIOS applies the
         * same port-keyed policy inside its FREQUENCY command. */
        if ((required_events_mask & BLADERF_RF_REQUIRE_EPOCH_VALID) &&
            board_data->tuning_mode == BLADERF_TUNING_MODE_HOST) {
            const uint8_t target_port =
                (uint8_t)target_rx_port_map->rfic_port;
            const uint32_t requested_events_mask = required_events_mask;
            const bool calibration_required =
                bladerf2_rx_rfdc_calibration_required(
                    board_data->rx_rfdc_calibration_valid_mask, target_port);

            if (calibration_required) {
                required_events_mask |= BLADERF_RF_REQUIRE_RX_RFDC_CAL_DONE;
                (void)bladerf2_rf_transition_normalize_requirements(
                    required_events_mask, request->require_rx_data_valid,
                    &required_events_mask);
            }
            log_debug("%s: RFDC gate port=%u target_hz=%" PRIu64
                      " valid_mask=0x%02x history_hz=%" PRIu64
                      " required=%u requested=0x%08" PRIx32
                      " effective=0x%08" PRIx32 "\n",
                      __FUNCTION__, (unsigned)target_port,
                      (uint64_t)request->target_frequency_hz,
                      board_data->rx_rfdc_calibration_valid_mask,
                      (uint64_t)board_data->rx_rfdc_calibration_frequency_hz[
                          target_port], (unsigned)calibration_required,
                      requested_events_mask, required_events_mask);
        }
        if (required_events_mask & BLADERF_RF_REQUIRE_EPOCH_VALID) {
            rx_source_status = dev->board->get_rx_mux != NULL
                ? dev->board->get_rx_mux(dev, &rx_mux)
                : BLADERF_ERR_UNSUPPORTED;
            if (rx_source_status == 0 &&
                !bladerf2_rx_epoch_source_certifiable(true, rx_mux)) {
                rx_source_unsupported = true;
            }
        }
        if (rx_source_status == 0 && !rx_source_unsupported) {
            bool clock_tree_known;
            bool reference_known;
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            clock_tree_known = board_data->rfic_frequency_model_known;
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            /* Read the reference on every boundary, also when an earlier
             * unlock or read failure revoked it: only the setters used to
             * restore it, so a transient unlock blocked every later
             * transition (fault_live RUNTIME_REFERENCE_PLL_UNLOCKED). */
            reference_known = bladerf2_rfic_reference_known_at_boundary(
                clock_tree_known,
                clock_tree_known ? bladerf2_rfic_reference_clock_status(dev)
                                 : BLADERF_ERR_WOULD_BLOCK);
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            if (board_data->rfic_frequency_model_known == clock_tree_known) {
                board_data->rfic_reference_clock_known = reference_known;
            }
            frequency_model_unknown =
                !bladerf2_rfic_frequency_model_valid(
                    board_data->rfic_reference_clock_known,
                    board_data->rfic_frequency_model_known);
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        }
        if (rx_source_status != 0 || rx_source_unsupported) {
            /* Reported after leaving dev->lock; no RF or epoch state changed. */
        } else if (frequency_model_unknown) {
            /* Divider readback is not a frequency certificate when the
             * reference source or AD9361 clock-tree model was modified. */
            transition_busy = true;
        } else if (board_data->rf_transition_pending ||
            board_data->rf_transition_setter_active ||
            board_data->tx_frequency_reconfigure_active ||
            board_data->tx_rf_config_operation_active) {
            transition_busy = true;
        } else if (!bladerf2_rf_transition_mode_supported(
                       board_data->tuning_mode, quick_tune != NULL,
                       required_events_mask,
                       have_cap(board_data->capabilities,
                                BLADERF_CAP_NIOS_RFDC_SHARED_BANK))) {
            /* The owner cannot certify this request (see the policy); fail
             * before allocating a transaction or invalidating the RX epoch. */
            tuning_mode_unsupported = true;
        } else if (!_rx_fir_configuration_known(dev, board_data)) {
            rfic_fir_configuration_invalid = true;
        } else if (bladerf2_rx_epoch_transition_blocked_by_async_format(
                       (required_events_mask &
                        BLADERF_RF_REQUIRE_EPOCH_VALID) != 0,
                       board_data->rx_async_epochless_stream_count)) {
            /* An active legacy async consumer cannot identify the FPGA
             * boundary. Reject before allocating a transaction, enabling
             * the epoch contract, or touching the RFIC. */
            epochless_async_stream_active = true;
        } else if (bladerf2_rx_x1_consumer_blocks_x2_transition(
                       (required_events_mask &
                        BLADERF_RF_REQUIRE_RX_X2_HOST_DATA) != 0,
                       board_data->rx_async_x1_stream_count,
                       board_data->sync[BLADERF_RX].initialized &&
                       board_data->sync[BLADERF_RX].stream_config.layout ==
                           BLADERF_RX_X1)) {
            /* A paired-data requirement cannot be met by an active RX_X1
             * consumer. Reject before mutating RF state. */
            rx_x2_layout_unsupported = true;
        } else if ((required_events_mask &
                    BLADERF_RF_REQUIRE_EPOCH_VALID) &&
                   board_data->sync[BLADERF_RX].initialized &&
                   (board_data->sync[BLADERF_RX].stream_config.layout &
                    BLADERF_DIRECTION_MASK) == BLADERF_RX &&
                   board_data->sync[BLADERF_RX].stream_config.format !=
                       BLADERF_FORMAT_SC16_Q11_META &&
                   board_data->sync[BLADERF_RX].stream_config.format !=
                       BLADERF_FORMAT_SC8_Q7_META) {
            /* sync_config updates this immutable stream description under
             * dev->lock. Inspect it here instead of taking sync->lock: a
             * blocked sync_rx must first be cancelled by the transaction
             * invalidation below. */
            sync_format_unsupported = true;
        } else {
            board_data->rf_transition_next_id =
                bladerf2_rx_transition_next_transaction_id(
                    board_data->rf_transition_next_id);
            board_data->rf_transition_current_id = board_data->rf_transition_next_id;
            {
                const uint32_t timing_slot =
                    board_data->rf_transition_current_id %
                    BLADERF2_RF_EVENT_HISTORY_SIZE;
                board_data->rf_transition_nios_timing[timing_slot].transaction_id =
                    board_data->rf_transition_current_id;
                board_data->rf_transition_nios_timing[timing_slot].duration_ticks = 0;
                board_data->rf_transition_nios_timing[timing_slot].profile_load_ticks = 0;
                board_data->rf_transition_nios_timing[timing_slot].gain_table_ticks = 0;
                board_data->rf_transition_nios_timing[timing_slot].pll_ticks = 0;
                board_data->rf_transition_nios_timing[timing_slot].other_ticks = 0;
                board_data->rf_transition_nios_timing[timing_slot].timing_valid_mask = 0;
                board_data->rf_transition_nios_timing[timing_slot].nios_retune_observed = false;
                board_data->rf_transition_nios_timing[timing_slot].duration_valid = false;
            }
            board_data->rf_transition_required_events_mask = required_events_mask;
            MUTEX_LOCK(&board_data->rx_async_epoch_lock);
            board_data->rf_transition_current_channel = ch;
            board_data->rf_transition_current_channel_valid = true;
            board_data->rf_transition_rx_x2_host_data_required =
                (required_events_mask &
                 BLADERF_RF_REQUIRE_RX_X2_HOST_DATA) != 0;
            board_data->rf_transition_rx_x2_host_data_transaction_id =
                board_data->rf_transition_rx_x2_host_data_required
                    ? board_data->rf_transition_current_id : 0;
            if (required_events_mask & BLADERF_RF_REQUIRE_EPOCH_VALID) {
                board_data->rf_transition_epoch_contract_enabled = true;
                board_data->rf_transition_first_host_data_required =
                    (required_events_mask &
                     BLADERF_RF_REQUIRE_FIRST_HOST_DATA) != 0;
                board_data->rf_transition_first_host_data_deadline_ns = 0;
                board_data->rf_transition_first_host_data_reported = false;
                board_data->rf_transition_first_host_data_failure = 0;
                memset(&board_data->rf_transition_first_host_data_event, 0,
                       sizeof(board_data->rf_transition_first_host_data_event));
            }
            MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            board_data->rf_transition_requested_frequency_hz =
                request->target_frequency_hz;
            board_data->rf_transition_readback_frequency_hz = 0;
            board_data->rf_transition_pending    = true;
            board_data->rf_transition_waiting    = false;
            *transaction_id = board_data->rf_transition_current_id;

        }
    });

    if (rx_source_status != 0) {
        return rx_source_status;
    }
    if (rx_source_unsupported) {
        return BLADERF_ERR_UNSUPPORTED;
    }
    if (transition_busy) {
        return BLADERF_ERR_WOULD_BLOCK;
    }
    if (tuning_mode_unsupported) {
        return BLADERF_ERR_UNSUPPORTED;
    }
    if (rfic_fir_configuration_invalid) {
        _emit_event_with_timestamp_for_transaction(
            dev, board_data, BLADERF_RF_EVT_ERROR, BLADERF_RF_STATE_ERROR,
            request->target_frequency_hz, 0, 0, BLADERF_ERR_WOULD_BLOCK,
            0, 0, 0, 0, 0, false);
        return BLADERF_ERR_WOULD_BLOCK;
    }
    if (epochless_async_stream_active) {
        return BLADERF_ERR_UNSUPPORTED;
    }
    if (rx_x2_layout_unsupported) {
        bladerf2_rx_layout_unsupported(dev, BLADERF_RX_X1, false);
        return BLADERF_ERR_UNSUPPORTED;
    }
    if (sync_format_unsupported) {
        return BLADERF_ERR_UNSUPPORTED;
    }
    if (_rx_transition_close_requested(board_data)) {
        return _fail_transition_for_close(dev, board_data, NULL);
    }

    /* Retire any previously certified sync-RX data before changing RF state.
     * For epoch requests expect_id below also poisons all messages until the
     * FPGA boundary is confirmed. On every failure this invalidation stays
     * latched; only sync_rx_epoch_set_min_timestamp() can clear it. */
    status = sync_rx_epoch_invalidate_with_revoke(
        &board_data->sync[BLADERF_RX],
        bladerf2_rx_epoch_revoke_admission, board_data);
    bladerf2_rx_data_withheld_reset(dev);
    if (status != 0) {
        _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                    BLADERF_RF_STATE_ERROR,
                    request->target_frequency_hz, 0, 0, status, 0);
        return _fail_transition(dev, board_data, status, NULL);
    }

    /* A legacy scheduled RX recall can outlive this handle-side transaction
     * and move the LO after the newly certified epoch opens. Retire all
     * previously queued RX recalls before arming the next epoch. Older FPGA
     * images without the queue capability have nothing to cancel. */
    if (dev->board->cancel_scheduled_retunes != NULL) {
        WITH_MUTEX(&dev->lock, {
            board_data->rf_transition_cancelling_scheduled_retunes = true;
            status = dev->board->cancel_scheduled_retunes(dev, ch);
            board_data->rf_transition_cancelling_scheduled_retunes = false;
        });
        if (status != 0 && status != BLADERF_ERR_UNSUPPORTED) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR,
                        request->target_frequency_hz, 0, 0, status, 0);
            return _fail_transition(dev, board_data, status, NULL);
        }
    }

    _emit_event(dev, board_data, BLADERF_RF_EVT_CONFIG_ACCEPTED,
                BLADERF_RF_STATE_CONFIG_PENDING,
                request->target_frequency_hz, 0, 0, 0, 0);

    /* ADR-0207 §6: arm the FPGA data-plane epoch gate BEFORE the retune so
     * pre-retune samples already in flight through the FIFO writer are
     * suppressed from the moment the SPI write lands. FPGA epoch state
     * survives host close/reopen, so allocate its 8-bit ID from the current
     * FPGA status; transaction_id remains the separate host-side identity.
     *
     * Only armed when the caller actually requires epoch confirmation --
     * BLADERF_RF_REQUIRE_EPOCH_VALID unset means the caller only wants
     * control-plane (PLL+ENSM) confirmation, same opt-in discipline as
     * PLL_LOCKED/ENSM_RX below. If arming or configuring the requested
     * fence fails, abort before the RFIC retune; never downgrade the
     * caller's requested data-plane guarantee. */
    if (required_events_mask & BLADERF_RF_REQUIRE_EPOCH_VALID) {
        uint32_t epoch_status_word = 0;
        uint8_t epoch_id = 0;

        const uint64_t epoch_deadline_ns =
            bladerf2_rf_transition_wait_deadline_ns(
                _monotonic_ns(), request->timeout_ms);
        stage_started_ns = _monotonic_ns();
        int epoch_status = _prepare_rx_epoch_id(
            dev, epoch_deadline_ns, &epoch_id, &epoch_status_word);
        if (epoch_status == 0) {
            WITH_MUTEX(&dev->lock, {
                board_data->rf_transition_epoch_id = epoch_id;
            });
        }
        /* Fence the host-side parser before changing the FPGA gate. Old USB
         * buffers may already be queued, and the first-valid timestamp is
         * only available after successful RFIC/FPGA completion. Keep the
         * filter installed on every failure path: an uncompleted epoch must
         * never make old IQ visible as current data. */
        if (epoch_status == 0 && board_data->sync[BLADERF_RX].initialized) {
            epoch_status = sync_rx_epoch_expect_id(
                &board_data->sync[BLADERF_RX], epoch_id);
        }
        if (epoch_status == 0 && _deadline_expired(epoch_deadline_ns)) {
            epoch_status = BLADERF_ERR_TIMEOUT;
        }
        if (epoch_status == 0) {
#ifdef BLADERF_ENABLE_TEST_RX_ABORT_FAULT_INJECTION
            /* Test-only failure at the FPGA fence boundary. This exercises
             * the fail-closed path before any RFIC write; production builds
             * compile out the environment-variable check entirely. */
            const char *fail_arm = getenv("BLADERF_TEST_FAIL_RX_EPOCH_ARM");
            if (fail_arm != NULL && fail_arm[0] != '\0') {
                epoch_status = BLADERF_ERR_UNEXPECTED;
            } else
#endif
            {
                epoch_status = _clear_prior_epoch_rx_fault(dev, board_data);
                if (epoch_status == 0) {
                    epoch_status = nios_rx_epoch_ctrl_cmd(
                        dev, NIOS_PKT_8x32_RX_EPOCH_CMD_ARM, epoch_id);
                }
            }
        }
        if (epoch_status == 0 && _deadline_expired(epoch_deadline_ns)) {
            epoch_status = BLADERF_ERR_TIMEOUT;
        }
        if (epoch_status == 0) {
            epoch_status = _wait_rx_epoch_fenced(
                dev, epoch_id, epoch_deadline_ns, &epoch_status_word);
        }
        if (epoch_status != 0) {
            log_error("%s: epoch ARM/fence failed: transaction=%u epoch=%u "
                      "status=%d FPGA status=0x%08x\n",
                      __FUNCTION__, board_data->rf_transition_current_id,
                      epoch_id, epoch_status, epoch_status_word);
            /* EPOCH_VALID is a requested completion condition. Do not
             * silently downgrade it to control-plane success: the caller
             * asked for a data-plane fence, so failure to arm that fence
             * must fail the transaction before touching the RFIC. */
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR,
                        request->target_frequency_hz, 0, 0,
                        epoch_status, 0);
            return _fail_transition(dev, board_data, epoch_status, NULL);
        }
        log_debug("%s: epoch ARM/fence transaction=%u took %" PRIu64 " us\n",
                  __FUNCTION__, board_data->rf_transition_current_id,
                  (_monotonic_ns() - stage_started_ns) / 1000ULL);

        _emit_event(dev, board_data, BLADERF_RF_EVT_RX_EPOCH_INVALID,
                    BLADERF_RF_STATE_CONFIG_PENDING,
                    request->target_frequency_hz, 0,
                    epoch_status_word, 0, epoch_id);
    }

    /* RX spatial FIR: W is estimated for one LO/gain state, so a retune
     * returns the block to identity here, inside the ARM fence and before
     * the RFIC write. The level needs no l_clk acknowledgement; it crosses
     * in well under one USB round trip, and COMPLETE follows the RFIC
     * programming and PLL polling below. */
    if (apply == NULL) {
        status = bladerf2_rx_sfir_force_identity(dev);
        if (status != 0) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR,
                        request->target_frequency_hz, 0, 0, status, 0);
            return _fail_transition(dev, board_data, status, NULL);
        }
    }

    /* Do not retune while a calibration from an earlier timed-out operation
     * is still active. The FPGA fence is already closed, so waiting here
     * cannot leak samples; a deadline remains a failure, never a validity
     * signal. */
    {
        calibration_deadline_ns = bladerf2_rf_transition_wait_deadline_ns(
            _monotonic_ns(), request->timeout_ms);
    }
    for (;;) {
        if (_rx_transition_close_requested(board_data)) {
            return _fail_transition_for_close(dev, board_data, NULL);
        }
        if (_deadline_expired(calibration_deadline_ns)) {
            break;
        }
        status = _read_rfic_reg(dev, REG_CALIBRATION_CTRL_ADDR,
                                &calibration_reg);
        if (status != 0) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR,
                        request->target_frequency_hz, 0, 0, status, 0);
            return _fail_transition(dev, board_data, status, NULL);
        }
        if ((calibration_reg &
             BLADERF2_AD9361_CALIBRATION_BUSY_MASK) == 0) {
            break;
        }
        calibration_pending_seen = true;
        rfdc_pending_seen |= (calibration_reg & RFDC_CAL) != 0;
        usleep(POLL_INTERVAL_US);
    }
    if ((calibration_reg &
         BLADERF2_AD9361_CALIBRATION_BUSY_MASK) != 0 ||
        _deadline_expired(calibration_deadline_ns)) {
        _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                    BLADERF_RF_STATE_ERROR,
                    request->target_frequency_hz, 0, calibration_reg,
                    BLADERF_ERR_TIMEOUT, 0);
        return _fail_transition(dev, board_data, BLADERF_ERR_TIMEOUT, NULL);
    }
    if (calibration_pending_seen && rfdc_pending_seen) {
        _emit_event(dev, board_data, BLADERF_RF_EVT_RX_RFDC_CAL_DONE,
                    BLADERF_RF_STATE_CALIBRATING,
                    request->target_frequency_hz, 0, calibration_reg, 0, 0);
    }

    _emit_event(dev, board_data, BLADERF_RF_EVT_CONFIG_ACCEPTED,
               BLADERF_RF_STATE_SPI_PROGRAMMING,
               request->target_frequency_hz, 0, 0, 0, 0);

    /* Keep both established RF tuning mechanisms under the same FPGA
     * epoch transaction. Fastlock is executed by NIOS and its response
     * reports whether the profile recall succeeded; the existing board
     * path also performs ad9361_fastlock_exit_foreign() before returning
     * ownership to host-side status/readback. */
    stage_started_ns = _monotonic_ns();
    if (apply != NULL) {
        /* No LO change: the transaction's data-plane change is apply(),
         * made while the FPGA fence is closed. */
        _emit_event_with_timestamp(dev, board_data,
                                   BLADERF_RF_EVT_CONFIG_ACCEPTED,
                                   BLADERF_RF_STATE_SPI_PROGRAMMING,
                                   request->target_frequency_hz, 0, 0, 0, 0,
                                   0, 0, apply->event_flags);
        status = apply->fn(dev, apply->ctx);
    } else if (quick_tune != NULL) {
        struct bladerf_quick_tune qt = *quick_tune;
        /* Snapshot the NIOS transport stage timestamps before releasing the
         * device lock, so another control operation cannot overwrite them. */
        WITH_MUTEX(&dev->lock, {
            memset(&dev->nios_retune_trace, 0,
                   sizeof(dev->nios_retune_trace));
            board_data->rf_transition_scheduling_quick_tune = true;
            status = dev->board->schedule_retune(
                dev, ch, BLADERF_RETUNE_NOW,
                request->target_frequency_hz, &qt);
            board_data->rf_transition_scheduling_quick_tune = false;
            nios_begin_ns = dev->nios_retune_trace.request_begin_ns;
            nios_out_done_ns = dev->nios_retune_trace.usb_out_done_ns;
            nios_response_done_ns = dev->nios_retune_trace.response_done_ns;
            nios_duration_ticks = dev->nios_retune_trace.device_duration_ticks;
            nios_failure_stage =
                dev->nios_retune_trace.device_failure_stage;
            nios_transport_status = dev->nios_retune_trace.status;
            nios_trace_valid = dev->nios_retune_trace.valid;
            nios_duration_valid = dev->nios_retune_trace.device_duration_valid;
            if (nios_trace_valid) {
                const uint32_t timing_slot =
                    board_data->rf_transition_current_id %
                    BLADERF2_RF_EVENT_HISTORY_SIZE;
                board_data->rf_transition_nios_timing[timing_slot].transaction_id =
                    board_data->rf_transition_current_id;
                board_data->rf_transition_nios_timing[timing_slot].duration_ticks =
                    nios_duration_ticks;
                board_data->rf_transition_nios_timing[timing_slot].profile_load_ticks =
                    dev->nios_retune_trace.device_profile_load_ticks;
                board_data->rf_transition_nios_timing[timing_slot].gain_table_ticks =
                    dev->nios_retune_trace.device_gain_table_ticks;
                board_data->rf_transition_nios_timing[timing_slot].pll_ticks =
                    dev->nios_retune_trace.device_pll_ticks;
                board_data->rf_transition_nios_timing[timing_slot].other_ticks =
                    dev->nios_retune_trace.device_other_ticks;
                board_data->rf_transition_nios_timing[timing_slot].gain_loader_active_ticks =
                    dev->nios_retune_trace.device_gain_loader_active_ticks;
                board_data->rf_transition_nios_timing[timing_slot].gain_loader_gap_ticks =
                    dev->nios_retune_trace.device_gain_loader_gap_ticks;
                board_data->rf_transition_nios_timing[timing_slot].gain_loader_spi_command_us =
                    dev->nios_retune_trace.device_gain_loader_spi_command_us;
                board_data->rf_transition_nios_timing[timing_slot].gain_loader_arbiter_us =
                    dev->nios_retune_trace.device_gain_loader_arbiter_us;
                board_data->rf_transition_nios_timing[timing_slot].timing_valid_mask =
                    dev->nios_retune_trace.device_timing_valid_mask;
                board_data->rf_transition_nios_timing[timing_slot].nios_retune_observed = true;
                board_data->rf_transition_nios_timing[timing_slot].duration_valid =
                    nios_duration_valid;
            }
        });
        if (nios_trace_valid && nios_begin_ns != 0) {
            _emit_event_with_timestamp(dev, board_data,
                BLADERF_RF_EVT_NIOS_RETUNE_BEGIN,
                BLADERF_RF_STATE_SPI_PROGRAMMING,
                request->target_frequency_hz, 0, 0, 0, 0,
                nios_begin_ns, 0, 0);
            if (nios_out_done_ns != 0) {
                _emit_event_with_timestamp(dev, board_data,
                    BLADERF_RF_EVT_NIOS_RETUNE_USB_OUT_DONE,
                    BLADERF_RF_STATE_SPI_PROGRAMMING,
                    request->target_frequency_hz, 0, 0, 0, 0,
                    nios_out_done_ns, 0, 0);
            }
            if (nios_response_done_ns != 0) {
                _emit_event_with_timestamp(dev, board_data,
                    BLADERF_RF_EVT_NIOS_RETUNE_RESPONSE,
                    BLADERF_RF_STATE_SPI_PROGRAMMING,
                    request->target_frequency_hz, 0,
                    nios_failure_stage != NIOS_PKT_RETUNE2_FAILURE_NONE
                        ? nios_failure_stage
                        : (uint32_t)nios_transport_status,
                    status, 0, nios_response_done_ns, 0,
                    nios_failure_stage != NIOS_PKT_RETUNE2_FAILURE_NONE
                        ? BLADERF_RF_EVENT_F_NIOS_FAILURE_STAGE_VALID : 0);
            }
        }
        if (status != 0) {
            log_error("%s: Nios fastlock recall failed: transaction=%u "
                      "target=%" PRIu64 " nios_profile=%u rffe_profile=%u "
                      "status=%d\n",
                      __FUNCTION__, board_data->rf_transition_current_id,
                      (uint64_t)request->target_frequency_hz,
                      qt.nios_profile, qt.rffe_profile, status);
        }
    }
    if (quick_tune != NULL && status == BLADERF_ERR_WOULD_BLOCK) {
        /* NIOS reported the RFIC busy (or no completion record for this
         * recall). Fastlock is only a faster way to the same LO: program it
         * on the host path inside this same fenced transaction instead of
         * failing the retune. The host path also exits fastlock. */
        log_warning("%s: fastlock recall busy, host tune: transaction=%u "
                    "target=%" PRIu64 "\n", __FUNCTION__,
                    board_data->rf_transition_current_id,
                    (uint64_t)request->target_frequency_hz);
        quick_tune = NULL;
        status = 0;
    }
    if (quick_tune == NULL && status == 0) {
        /* Hold device configuration ownership from the transition-specific
         * setter entry through LO programming. Ordinary RX retunes are
         * rejected until wait/abort clears rf_transition_pending. */
        WITH_MUTEX(&dev->lock, {
            /* Observe the complete host retune, including fastlock exit and
             * RF band selection writes that happen before the LO setter. */
            board_data->rf_transition_spi_write_count = 0;
            board_data->rf_transition_spi_first_write_ns = 0;
            board_data->rf_transition_spi_last_write_ns = 0;
            board_data->rf_transition_spi_last_status = 0;
            board_data->rf_transition_spi_trace_enabled = true;
            board_data->rf_transition_setter_active = true;
            status = _nios_rfdc_input_selected(
                dev, board_data, ch, required_events_mask);
            if (status == 0) {
                status = bladerf_set_frequency_locked(
                    dev, ch, request->target_frequency_hz);
            }
            board_data->rf_transition_setter_active = false;
            board_data->rf_transition_scheduling_quick_tune = false;
            board_data->rf_transition_spi_trace_enabled = false;
        });
    }

    WITH_MUTEX(&dev->lock, {
        spi_first_write_ns = board_data->rf_transition_spi_first_write_ns;
        spi_last_write_ns = board_data->rf_transition_spi_last_write_ns;
        spi_write_count = board_data->rf_transition_spi_write_count;
        spi_last_status = board_data->rf_transition_spi_last_status;
        board_data->rf_transition_spi_first_write_ns = 0;
        board_data->rf_transition_spi_last_write_ns = 0;
        board_data->rf_transition_spi_write_count = 0;
        board_data->rf_transition_spi_last_status = 0;
    });
    if (spi_write_count != 0 && spi_first_write_ns != 0) {
        _emit_event_with_timestamp(dev, board_data,
            BLADERF_RF_EVT_SPI_WRITE_BEGIN, BLADERF_RF_STATE_SPI_PROGRAMMING,
            request->target_frequency_hz, 0, 0, 0, 0,
            spi_first_write_ns, 0, spi_write_count);
        if (spi_last_write_ns != 0) {
            _emit_event_with_timestamp(dev, board_data,
                BLADERF_RF_EVT_SPI_DONE, BLADERF_RF_STATE_SPI_PROGRAMMING,
                request->target_frequency_hz, 0, (uint32_t)spi_last_status,
                spi_last_status == 0 ? 0 : BLADERF_ERR_UNEXPECTED, 0,
                spi_last_write_ns, 0, spi_write_count);
        }
    }
    if (status != 0) {
        _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR, BLADERF_RF_STATE_ERROR,
                   request->target_frequency_hz, 0, 0, status, 0);
        return _fail_transition(dev, board_data, status, NULL);
    }
    if (_rx_transition_close_requested(board_data)) {
        return _fail_transition_for_close(dev, board_data, NULL);
    }

    /* This timestamp is the return of the selected host/NIOS tune path.
     * It deliberately does not claim raw SPI completion or PLL lock. */
    if (apply == NULL) {
        _emit_event(dev, board_data, BLADERF_RF_EVT_LO_SET_RETURNED,
                    BLADERF_RF_STATE_PLL_ACQUIRING,
                    request->target_frequency_hz, 0, 0, 0, 0);
    }
    log_debug("%s: %s transaction=%u took %" PRIu64 " us\n",
              __FUNCTION__, apply != NULL ? "apply" :
                            quick_tune != NULL ? "fastlock RFIC tune" :
                                                 "host RFIC tune",
              board_data->rf_transition_current_id,
              (_monotonic_ns() - stage_started_ns) / 1000ULL);

    /* Real readback, not an assumption that the write succeeded silently
     * (ADR-0207 event contract requires readback_rx_lo_hz to be the
     * observed value). */
    stage_started_ns = _monotonic_ns();
    if (quick_tune != NULL) {
        /* Nios performs the RFIC fastlock recall without updating ADI's
         * host clock-tree cache. Read back the selected RFIC profile's
         * PLL words directly instead of accepting the previous cached LO. */
        status = ad9361_fastlock_sync_current_lo(
            board_data->phy, false, quick_tune->rffe_profile,
            request->target_frequency_hz, &readback_hz);
        if (status != 0) {
            status = BLADERF_ERR_UNEXPECTED;
        }
    } else {
        status = bladerf_get_frequency(dev, ch, &readback_hz);
    }
    log_debug("%s: LO readback transaction=%u took %" PRIu64 " us\n",
              __FUNCTION__, board_data->rf_transition_current_id,
              (_monotonic_ns() - stage_started_ns) / 1000ULL);
    if (status != 0) {
        log_error("%s: LO readback failed: transaction=%u target=%" PRIu64
                  " status=%d\n", __FUNCTION__,
                  board_data->rf_transition_current_id,
                  (uint64_t)request->target_frequency_hz, status);
        _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR, BLADERF_RF_STATE_ERROR,
                   request->target_frequency_hz, 0, 0, status, 0);
        return _fail_transition(dev, board_data, status, NULL);
    }

    /* Frequency readback is part of the transaction contract. AD9361
     * synthesizer quantization can differ slightly from the requested
     * integer-Hz value; use the same 1 kHz tolerance as the scanner's
     * quick-profile validation. */
    if (!bladerf2_rfic_frequency_matches(request->target_frequency_hz,
                                         readback_hz)) {
        log_error("%s: LO readback mismatch: transaction=%u target=%" PRIu64
                  " readback=%" PRIu64 " quick_tune=%s\n", __FUNCTION__,
                  board_data->rf_transition_current_id,
                  (uint64_t)request->target_frequency_hz,
                  (uint64_t)readback_hz,
                  quick_tune != NULL ? "yes" : "no");
        _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                    BLADERF_RF_STATE_ERROR,
                    request->target_frequency_hz, readback_hz, 0,
                    BLADERF_ERR_UNEXPECTED, 0);
        return _fail_transition(dev, board_data,
                                BLADERF_ERR_UNEXPECTED, NULL);
    }

    WITH_MUTEX(&dev->lock, {
        board_data->rf_transition_readback_frequency_hz = readback_hz;
    });

    _emit_event(dev, board_data, BLADERF_RF_EVT_LO_READBACK_MATCH,
                BLADERF_RF_STATE_PLL_ACQUIRING,
                request->target_frequency_hz, readback_hz, 0, 0, 0);

    /* This is the begin call's success linearization point. If close won the
     * RX-state lock first, abort the transaction instead of handing its ID
     * back to a caller while teardown is already in progress. */
    if (_rx_transition_close_requested(board_data)) {
        return _fail_transition_for_close(dev, board_data, NULL);
    }

    return 0;
}

int bladerf_rx_transition_begin(struct bladerf *dev, bladerf_channel ch,
                                const struct bladerf_rx_transition_request *request,
                                uint32_t *transaction_id)
{
    if (!bladerf2_rx_channel_valid(ch)) {
        if (transaction_id != NULL) {
            *transaction_id = 0;
        }
        return BLADERF_ERR_INVAL;
    }
    struct bladerf2_board_data *board_data;
    int status = bladerf2_rx_transition_call_enter(dev, &board_data);
    if (status != 0) {
        if (transaction_id != NULL) {
            *transaction_id = 0;
        }
        return status;
    }
    status = _bladerf_rx_transition_begin(dev, ch, request, NULL, NULL,
                                          transaction_id);
    bladerf2_rx_transition_call_leave(board_data);
    return status;
}

int bladerf_rx_transition_begin_quick_tune(
    struct bladerf *dev, bladerf_channel ch,
    const struct bladerf_rx_transition_request *request,
    const struct bladerf_quick_tune *quick_tune,
    uint32_t *transaction_id)
{
    if (!bladerf2_rx_channel_valid(ch)) {
        if (transaction_id != NULL) {
            *transaction_id = 0;
        }
        return BLADERF_ERR_INVAL;
    }
    struct bladerf2_board_data *board_data;
    int status;

    if (quick_tune == NULL) {
        if (transaction_id != NULL) {
            *transaction_id = 0;
        }
        return BLADERF_ERR_INVAL;
    }
    status = bladerf2_rx_transition_call_enter(dev, &board_data);
    if (status != 0) {
        if (transaction_id != NULL) {
            *transaction_id = 0;
        }
        return status;
    }
    status = _bladerf_rx_transition_begin(dev, ch, request, quick_tune, NULL,
                                          transaction_id);
    bladerf2_rx_transition_call_leave(board_data);
    return status;
}

static int _wait_for_first_host_data(
    struct bladerf2_board_data *board_data, uint32_t transaction_id,
    uint64_t deadline_ns, struct bladerf_rf_event *host_data_event)
{
    int status = 0;

    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    for (;;) {
        if (board_data->rf_transition_close_requested) {
            status = BLADERF_ERR_ABORTED;
            break;
        }
        if (board_data->rf_transition_first_host_data_failure != 0) {
            status = board_data->rf_transition_first_host_data_failure;
            break;
        }
        if (board_data->rf_transition_first_host_data_reported &&
            board_data->rf_transition_first_host_data_event.transaction_id ==
                transaction_id &&
            board_data->rf_transition_first_host_data_event.event_type ==
                BLADERF_RF_EVT_RX_FIRST_VALID_HOST_DATA) {
            const struct bladerf_rf_event *candidate =
                &board_data->rf_transition_first_host_data_event;
            if (!bladerf2_rx_first_host_data_before_deadline(
                    candidate->host_monotonic_ns, deadline_ns)) {
                status = BLADERF_ERR_TIMEOUT;
            } else {
                *host_data_event = *candidate;
            }
            break;
        }

        if (!board_data->rf_transition_epoch_certified ||
            board_data->rf_transition_certified_epoch_event.transaction_id !=
                transaction_id) {
            status = BLADERF_ERR_UNEXPECTED;
            break;
        }

        const uint64_t now_ns = _monotonic_ns();
        if (now_ns == 0) {
            status = BLADERF_ERR_UNEXPECTED;
            break;
        }
        if (_deadline_expired(deadline_ns)) {
            status = BLADERF_ERR_TIMEOUT;
            break;
        }

        uint64_t remaining_ns = deadline_ns - now_ns;
        uint64_t remaining_ms = (remaining_ns + 999999ULL) / 1000000ULL;
        if (remaining_ms == 0) {
            remaining_ms = 1;
        } else if (remaining_ms > UINT32_MAX) {
            remaining_ms = UINT32_MAX;
        }
        const int wait_status = deadline_ns == UINT64_MAX
            ? COND_WAIT(&board_data->rx_async_epoch_cond,
                        &board_data->rx_async_epoch_lock)
            : COND_TIMED_WAIT(&board_data->rx_async_epoch_cond,
                              &board_data->rx_async_epoch_lock,
                              (uint32_t)remaining_ms);
        if (wait_status != THREAD_SUCCESS &&
            wait_status != THREAD_TIMEOUT) {
            status = BLADERF_ERR_UNEXPECTED;
            break;
        }
    }
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    return status;
}

static int _bladerf_rx_transition_wait(struct bladerf *dev,
                                      uint32_t transaction_id,
                                      struct bladerf_rf_event *final_event,
                                      uint32_t timeout_ms)
{
    struct bladerf2_board_data *board_data;
    uint64_t deadline_ns;
    uint8_t pll_reg, ensm_reg;
    uint8_t calibration_reg = 0;
    bool pll_locked = false;
    bool ensm_rx    = false;
    bool stale_calibration_observed = false;
    bool stale_rfdc_calibration_observed = false;
    bool transition_busy = false;
    bool transaction_valid = false;
    bool first_host_data_required = false;
    bool close_before_commit = false;
    uint8_t expected_epoch_id = 0;
    struct bladerf_rf_event first_host_data_event = {0};
    int status;
    uint64_t wait_started_ns;

    if (dev == NULL) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_IS_BLADERF2(dev);

    board_data = dev->board_data;
    if (board_data == NULL) {
        return BLADERF_ERR_INVAL;
    }

    WITH_MUTEX(&dev->lock, {
        if (board_data->rf_transition_pending &&
            board_data->rf_transition_current_id == transaction_id) {
            transaction_valid = true;
            expected_epoch_id = board_data->rf_transition_epoch_id;
            first_host_data_required =
                (board_data->rf_transition_required_events_mask &
                 BLADERF_RF_REQUIRE_FIRST_HOST_DATA) != 0;
            if (board_data->rf_transition_waiting) {
                transition_busy = true;
            } else {
                board_data->rf_transition_waiting = true;
            }
        }
    });

    if (!transaction_valid) {
        log_error("%s: transaction_id %u does not match current %u\n",
                 __FUNCTION__, transaction_id, board_data->rf_transition_current_id);
        return BLADERF_ERR_INVAL;
    }
    if (transition_busy) {
        return BLADERF_ERR_WOULD_BLOCK;
    }

    if (_rx_transition_close_requested(board_data)) {
        return _fail_transition_for_close(dev, board_data, final_event);
    }

    deadline_ns = bladerf2_rf_transition_wait_deadline_ns(
        _monotonic_ns(), timeout_ms);
    wait_started_ns = _monotonic_ns();
    if (board_data->rf_transition_required_events_mask &
        BLADERF_RF_REQUIRE_FIRST_HOST_DATA) {
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        board_data->rf_transition_first_host_data_deadline_ns = deadline_ns;
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
    }
    pll_reg = 0;
    ensm_reg = 0;

    /* A calibration can time out at the host while its AD9361 command is
     * still running. A failed transaction keeps its FPGA epoch closed, but
     * that alone does not stop a later request from reaching the RFIC.
     * Confirm every calibration start bit is clear before this request can
     * certify a new epoch. A deadline is failure detection only. */
    for (;;) {
        if (_rx_transition_close_requested(board_data)) {
            return _fail_transition_for_close(dev, board_data, final_event);
        }
        if (_deadline_expired(deadline_ns)) {
            break;
        }
        status = _read_rfic_reg(dev, REG_CALIBRATION_CTRL_ADDR,
                                &calibration_reg);
        if (status != 0) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0, 0, status, 0);
            return _fail_transition(dev, board_data, status, final_event);
        }
        _test_rx_transition_late_observation("LATE_RFDC_CAL_STATUS");
        if (_deadline_expired(deadline_ns)) {
            break;
        }
        if (_test_rx_transition_stall("RFDC_CAL")) {
            calibration_reg |= RFDC_CAL;
        }
        if ((calibration_reg &
             BLADERF2_AD9361_CALIBRATION_BUSY_MASK) == 0) {
            break;
        }
        stale_calibration_observed = true;
        if ((calibration_reg & RFDC_CAL) != 0) {
            stale_rfdc_calibration_observed = true;
        }
        usleep(POLL_INTERVAL_US);
    }
    if ((calibration_reg &
         BLADERF2_AD9361_CALIBRATION_BUSY_MASK) != 0 ||
        _deadline_expired(deadline_ns)) {
        _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                    BLADERF_RF_STATE_ERROR, 0, 0, calibration_reg,
                    BLADERF_ERR_TIMEOUT, expected_epoch_id);
        return _fail_transition(dev, board_data, BLADERF_ERR_TIMEOUT,
                                final_event);
    }
    if (stale_calibration_observed && stale_rfdc_calibration_observed) {
        _emit_event(dev, board_data, BLADERF_RF_EVT_RX_RFDC_CAL_DONE,
                    BLADERF_RF_STATE_CALIBRATING, 0, 0, calibration_reg,
                    0, expected_epoch_id);
    }

    /* Poll the real PLL lock bit (REG_RX_CP_OVERRANGE_VCO_LOCK, bit
     * VCO_LOCK_BIT) at the same cadence the AD9361 driver itself polls
     * calibration-done bits (ad9361_check_cal_done). This is NOT a sleep
     * guessing settle time -- it is observing the real hardware state
     * at the hardware's own event granularity (ADR-0207 §"Чим заміняти
     * фіксований settle time", Варіант A). Only polled if the caller
     * actually required it -- BLADERF_RF_REQUIRE_PLL_LOCKED unset means
     * the caller only wants SPI_DONE confirmation. */
    if (board_data->rf_transition_required_events_mask & BLADERF_RF_REQUIRE_PLL_LOCKED) {
        while (!_deadline_expired(deadline_ns)) {
            if (_rx_transition_close_requested(board_data)) {
                return _fail_transition_for_close(dev, board_data, final_event);
            }
            status = _read_rfic_reg(dev, REG_RX_CP_VCO_LOCK_ADDR, &pll_reg);
            if (status != 0) {
                _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR, BLADERF_RF_STATE_ERROR,
                           0, 0, 0, status, 0);
                return _fail_transition(dev, board_data, status, final_event);
            }
            _test_rx_transition_late_observation("LATE_PLL");
            /* The RFIC register transaction can itself block on SPI/USB.
             * Its observation is not timely merely because polling began
             * before the deadline. */
            if (_deadline_expired(deadline_ns)) {
                break;
            }
            if (_test_rx_transition_stall("PLL")) {
                pll_reg &= (uint8_t)~VCO_LOCK_BIT;
            }
            if (pll_reg & VCO_LOCK_BIT) {
                pll_locked = true;
                _emit_event(dev, board_data, BLADERF_RF_EVT_RX_PLL_LOCKED,
                           BLADERF_RF_STATE_PLL_LOCKED, 0, 0, pll_reg, 0, 0);
                break;
            }
            usleep(POLL_INTERVAL_US);
        }

        if (!pll_locked) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR, BLADERF_RF_STATE_ERROR,
                       0, 0, pll_reg, BLADERF_ERR_TIMEOUT, 0);
            /* Failure detection only -- never report this as valid data. */
            return _fail_transition(dev, board_data, BLADERF_ERR_TIMEOUT,
                                    final_event);
        }
        log_debug("%s: PLL-lock transaction=%u cumulative %" PRIu64 " us\n",
                  __FUNCTION__, transaction_id,
                  (_monotonic_ns() - wait_started_ns) / 1000ULL);
    }

    /* Required ADI calibration contract. Epoch-valid transitions derive this
     * automatically for an uncalibrated input or large LO move; callers may
     * also request an unconditional refresh. The ADI API returns only after
     * its calibration-done bit clears and restores the prior ENSM state. Keep
     * the FPGA epoch fenced across this operation and reject a late result. */
    if (board_data->rf_transition_required_events_mask &
        BLADERF_RF_REQUIRE_RX_RFDC_CAL_DONE) {
        int adi_status;
        int adi_cleanup_status = 0;
        uint32_t rx_port;
        const uint64_t target_hz =
            board_data->rf_transition_readback_frequency_hz;
        const bladerf_channel transition_channel =
            board_data->rf_transition_current_channel;
        const struct band_port_map *target_port_map =
            _get_band_port_map_by_freq(transition_channel, target_hz);
        const uint64_t calibration_begin_ns = _monotonic_ns();
        if (target_port_map == NULL || target_hz == 0 ||
            target_port_map->rfic_port >= BLADERF2_RX_RF_PORT_COUNT) {
            return _fail_transition(dev, board_data,
                                    BLADERF_ERR_RANGE, final_event);
        }
        /* Begin admits this host-ADI calibration only in HOST mode; the PHY
         * below is NULL if ownership moved to NIOS since then. */
        if (board_data->tuning_mode != BLADERF_TUNING_MODE_HOST ||
            board_data->phy == NULL) {
            return _fail_transition(dev, board_data,
                                    BLADERF_ERR_UNSUPPORTED, final_event);
        }
        adi_status = ad9361_get_rx_rf_port_input(board_data->phy, &rx_port);
        if (adi_status < 0) {
            const int status = errno_ad9361_to_bladerf(adi_status);
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0, 0, status,
                        expected_epoch_id);
            bladerf2_rfic_host_fail_closed(dev);
            return _fail_transition(dev, board_data, status, final_event);
        }
        if (rx_port != target_port_map->rfic_port) {
            /* The host tune path intentionally defers input selection while
             * RX is disabled. This event-backed calibration must nevertheless
             * cover the input that the requested frequency maps to. */
            adi_status = ad9361_set_rx_rf_port_input(
                board_data->phy, target_port_map->rfic_port);
            if (adi_status < 0) {
                const int status = errno_ad9361_to_bladerf(adi_status);
                _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                            BLADERF_RF_STATE_ERROR, 0, 0, 0, status,
                            expected_epoch_id);
                bladerf2_rfic_host_fail_closed(dev);
                return _fail_transition(dev, board_data, status, final_event);
            }
        }
        if (calibration_begin_ns == 0) {
            return _fail_transition(dev, board_data,
                                    BLADERF_ERR_UNEXPECTED, final_event);
        }
        const uint64_t now_ns = calibration_begin_ns;
        const uint64_t remaining_us = now_ns < deadline_ns
            ? (deadline_ns - now_ns) / 1000ULL : 0;
        log_debug("%s: RFDC calibration begin transaction=%u frequency=%" PRIu64
                  " remaining=%" PRIu64 " us\n", __FUNCTION__,
                  transaction_id,
                  board_data->rf_transition_readback_frequency_hz,
                  remaining_us);
        WITH_MUTEX(&dev->lock, {
            bladerf2_rfic_host_log_rx_metrics(
                dev, "before-rfdc", target_hz);
        });
        if (remaining_us == 0) {
            return _fail_transition(dev, board_data, BLADERF_ERR_TIMEOUT,
                                    final_event);
        }
        adi_status = ad9361_do_calib_timeout_with_cleanup(
            board_data->phy, RFDC_CAL, 0,
            remaining_us > UINT32_MAX ? UINT32_MAX : (uint32_t)remaining_us,
            &adi_cleanup_status);
        log_debug("%s: RFDC calibration result transaction=%u status=%d "
                  "cleanup=%d elapsed=%" PRIu64 " us\n", __FUNCTION__,
                  transaction_id, adi_status, adi_cleanup_status,
                  (_monotonic_ns() - calibration_begin_ns) / 1000ULL);
        if (adi_status < 0 || adi_cleanup_status < 0) {
            const int status = errno_ad9361_to_bladerf(
                adi_status < 0 ? adi_status : adi_cleanup_status);
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0,
                        (uint32_t)(adi_status < 0 ? adi_status
                                                 : adi_cleanup_status),
                        status, expected_epoch_id);
            bladerf2_rfic_host_fail_closed(dev);
            return _fail_transition(dev, board_data, status, final_event);
        }
        WITH_MUTEX(&dev->lock, {
            bladerf2_rfic_host_log_rx_metrics(
                dev, "after-rfdc", target_hz);
        });
        if (_deadline_expired(deadline_ns)) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0,
                        (uint32_t)((_monotonic_ns() - calibration_begin_ns) /
                                   1000ULL),
                        BLADERF_ERR_TIMEOUT, expected_epoch_id);
            return _fail_transition(dev, board_data, BLADERF_ERR_TIMEOUT,
                                    final_event);
        }
        if (_rx_transition_close_requested(board_data)) {
            return _fail_transition_for_close(dev, board_data, final_event);
        }
        WITH_MUTEX(&dev->lock, {
            bladerf2_rx_rfdc_calibration_record(
                board_data->rx_rfdc_calibration_frequency_hz,
                &board_data->rx_rfdc_calibration_valid_mask,
                (uint8_t)target_port_map->rfic_port, target_hz);
            log_debug("%s: RFDC history recorded port=%u frequency_hz=%" PRIu64
                      " valid_mask=0x%02x\n", __FUNCTION__,
                      (unsigned)target_port_map->rfic_port,
                      (uint64_t)target_hz,
                      board_data->rx_rfdc_calibration_valid_mask);
        });
        _emit_event(dev, board_data, BLADERF_RF_EVT_RX_RFDC_CAL_DONE,
                    BLADERF_RF_STATE_CALIBRATING, 0, 0, 0, 0,
                    expected_epoch_id);
        /* RFDC calibration moved ENSM through ALERT. Re-confirm RFPLL lock
         * after calibration rather than carrying forward the pre-calibration
         * observation as if it proved the restored state. */
        pll_locked = false;
        while (!_deadline_expired(deadline_ns)) {
            if (_rx_transition_close_requested(board_data)) {
                return _fail_transition_for_close(dev, board_data, final_event);
            }
            status = _read_rfic_reg(dev, REG_RX_CP_VCO_LOCK_ADDR, &pll_reg);
            if (status != 0) {
                _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                            BLADERF_RF_STATE_ERROR, 0, 0,
                            pll_reg, status, expected_epoch_id);
                return _fail_transition(dev, board_data, status, final_event);
            }
            if (_deadline_expired(deadline_ns)) {
                break;
            }
            if ((pll_reg & VCO_LOCK_BIT) != 0) {
                pll_locked = true;
                _emit_event(dev, board_data, BLADERF_RF_EVT_RX_PLL_LOCKED,
                            BLADERF_RF_STATE_PLL_LOCKED, 0, 0,
                            pll_reg, 0, expected_epoch_id);
                break;
            }
            usleep(POLL_INTERVAL_US);
        }
        if (!pll_locked) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0, pll_reg,
                        BLADERF_ERR_TIMEOUT, expected_epoch_id);
            return _fail_transition(dev, board_data, BLADERF_ERR_TIMEOUT,
                                    final_event);
        }
    }

    if (board_data->rf_transition_required_events_mask & BLADERF_RF_REQUIRE_ENSM_RX) {
        uint8_t last_ensm_reg = 0xff;
        while (!_deadline_expired(deadline_ns)) {
            if (_rx_transition_close_requested(board_data)) {
                return _fail_transition_for_close(dev, board_data, final_event);
            }
            status = _read_rfic_reg(dev, REG_STATE_ADDR, &ensm_reg);
            if (status != 0) {
                _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR, BLADERF_RF_STATE_ERROR,
                           0, 0, 0, status, 0);
                return _fail_transition(dev, board_data, status, final_event);
            }
            if (ensm_reg != last_ensm_reg) {
                log_debug("%s: ENSM state observation transaction=%u "
                          "reg=0x%02x state=0x%x elapsed=%" PRIu64 " us\n",
                          __FUNCTION__, transaction_id, ensm_reg,
                          ensm_reg & ENSM_STATE_MASK,
                          (_monotonic_ns() - wait_started_ns) / 1000ULL);
                last_ensm_reg = ensm_reg;
            }
            _test_rx_transition_late_observation("LATE_ENSM");
            if (_deadline_expired(deadline_ns)) {
                break;
            }
            if (_test_rx_transition_stall("ENSM")) {
                ensm_reg &= (uint8_t)~ENSM_STATE_MASK;
            }
            uint8_t ensm_state = ensm_reg & ENSM_STATE_MASK;
            if (ensm_state == ENSM_STATE_RX || ensm_state == ENSM_STATE_FDD) {
                ensm_rx = true;
                _emit_event(dev, board_data, BLADERF_RF_EVT_ENSM_RX,
                           BLADERF_RF_STATE_RX_PATH_ARMING, 0, 0, ensm_reg, 0, 0);
                break;
            }
            usleep(POLL_INTERVAL_US);
        }

        if (!ensm_rx) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR, BLADERF_RF_STATE_ERROR,
                       0, 0, ensm_reg, BLADERF_ERR_TIMEOUT, 0);
            return _fail_transition(dev, board_data, BLADERF_ERR_TIMEOUT,
                                    final_event);
        }
        log_debug("%s: ENSM-RX transaction=%u cumulative %" PRIu64 " us\n",
                  __FUNCTION__, transaction_id,
                  (_monotonic_ns() - wait_started_ns) / 1000ULL);
    }

    if (board_data->rf_transition_required_events_mask &
        BLADERF_RF_REQUIRE_BBPLL_LOCKED) {
        uint8_t bbpll_status = 0;
        bool bbpll_locked = false;
        while (!_deadline_expired(deadline_ns)) {
            if (_rx_transition_close_requested(board_data)) {
                return _fail_transition_for_close(dev, board_data, final_event);
            }
            status = _read_rfic_reg(dev, REG_BBPLL_LOCK_STATUS_ADDR,
                                    &bbpll_status);
            if (status != 0) {
                _emit_event_with_timestamp(
                    dev, board_data, BLADERF_RF_EVT_RX_DATA_INVALIDATED,
                    BLADERF_RF_STATE_RX_DATA_INVALID, 0, 0, bbpll_status,
                    status, expected_epoch_id, 0, 0,
                    BLADERF_RF_INVALIDATE_RFIC_STATUS_UNAVAILABLE);
                _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                            BLADERF_RF_STATE_ERROR, 0, 0,
                            bbpll_status, status, expected_epoch_id);
                return _fail_transition(dev, board_data, status, final_event);
            }
            _test_rx_transition_late_observation("LATE_BBPLL");
            if (_deadline_expired(deadline_ns)) {
                break;
            }
            if (_test_rx_transition_stall("BBPLL")) {
                bbpll_status &= (uint8_t)~BBPLL_LOCK_BIT;
            }
            if ((bbpll_status & BBPLL_LOCK_BIT) != 0) {
                bbpll_locked = true;
                _emit_event(dev, board_data,
                            BLADERF_RF_EVT_RX_BBPLL_LOCKED,
                            BLADERF_RF_STATE_RX_PATH_ARMING, 0, 0,
                            bbpll_status, 0, expected_epoch_id);
                break;
            }
            usleep(POLL_INTERVAL_US);
        }
        if (!bbpll_locked) {
            _emit_event_with_timestamp(
                dev, board_data, BLADERF_RF_EVT_RX_DATA_INVALIDATED,
                BLADERF_RF_STATE_RX_DATA_INVALID, 0, 0, bbpll_status,
                BLADERF_ERR_TIMEOUT, expected_epoch_id, 0, 0,
                BLADERF_RF_INVALIDATE_RFIC_BBPLL_UNLOCKED);
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0,
                        bbpll_status, BLADERF_ERR_TIMEOUT,
                        expected_epoch_id);
            return _fail_transition(dev, board_data, BLADERF_ERR_TIMEOUT,
                                    final_event);
        }
    }

    /* ADR-0207 §6: the FPGA data-plane epoch gate is now wired up --
     * RX_EPOCH_VALID means the fabric opened admission on a sample edge
     * after the control plane reported transition completion. COMPLETE
     * tells the gate the RFIC transition landed (the gate was armed before
     * retuning); the next admitted sample defines the new epoch boundary.
     * No sample-count discard is used as a correctness condition.
     *
     * Only polled if the caller actually requires it, same opt-in
     * discipline as PLL_LOCKED/ENSM_RX above -- a caller that only wants
     * control-plane confirmation does not pay for this poll, and gets
     * exactly the control-plane-only guarantee it asked for. */
    if (board_data->rf_transition_required_events_mask & BLADERF_RF_REQUIRE_EPOCH_VALID) {
        uint32_t epoch_status_word = 0;
        uint32_t timestamp_lo = 0;
        uint32_t timestamp_hi = 0;
        uint32_t status_reads = 0;
        uint32_t status_poll_sleeps = 0;
        uint64_t status_read_total_ns = 0;
        uint64_t status_read_max_ns = 0;
        bool epoch_opened = false;

        uint64_t complete_elapsed_ns;
        uint64_t timestamp_lo_elapsed_ns = 0;
        uint64_t timestamp_hi_elapsed_ns;
        uint64_t fence_elapsed_ns;
        uint64_t stage_begin_ns = _monotonic_ns();
        if (_test_rx_transition_stall("EPOCH")) {
            /* Keep the real FPGA gate fenced for the positive-timeout test. */
            status = 0;
        } else {
            status = nios_rx_epoch_ctrl_cmd(
                dev, NIOS_PKT_8x32_RX_EPOCH_CMD_COMPLETE, 0);
        }
        complete_elapsed_ns = _monotonic_ns() - stage_begin_ns;
        if (status != 0) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR, BLADERF_RF_STATE_ERROR,
                       0, 0, 0, status, 0);
            return _fail_transition(dev, board_data, status, final_event);
        }
        _test_rx_transition_late_observation("LATE_COMPLETE");
        if (_deadline_expired(deadline_ns)) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0, 0,
                        BLADERF_ERR_TIMEOUT, expected_epoch_id);
            return _fail_transition(dev, board_data, BLADERF_ERR_TIMEOUT,
                                    final_event);
        }

        while (!_deadline_expired(deadline_ns)) {
            if (_rx_transition_close_requested(board_data)) {
                return _fail_transition_for_close(dev, board_data, final_event);
            }
            const uint64_t read_begin_ns = _monotonic_ns();
            if (!board_data->rx_epoch_snapshot_capability_checked &&
                getenv("BLADERF_TEST_RX_EPOCH_FORCE_LEGACY_SNAPSHOT") != NULL) {
                board_data->rx_epoch_snapshot_capability_checked = true;
                board_data->rx_epoch_snapshot_supported = false;
                log_debug("%s: forcing legacy epoch status/timestamp reads "
                          "for qualification\n", __FUNCTION__);
            }
            if (!board_data->rx_epoch_snapshot_capability_checked ||
                board_data->rx_epoch_snapshot_supported) {
                status = nios_rx_epoch_status_snapshot_read(
                    dev, &epoch_status_word, &timestamp_lo);
                status_reads++;
                if (status == BLADERF_ERR_UNSUPPORTED) {
                    board_data->rx_epoch_snapshot_capability_checked = true;
                    board_data->rx_epoch_snapshot_supported = false;
                    status = nios_rx_epoch_status_read(
                        dev, &epoch_status_word);
                    status_reads++;
                } else if (status == 0) {
                    board_data->rx_epoch_snapshot_capability_checked = true;
                    board_data->rx_epoch_snapshot_supported = true;
                }
            } else {
                status = nios_rx_epoch_status_read(dev, &epoch_status_word);
                status_reads++;
            }
            const uint64_t read_elapsed_ns = _monotonic_ns() - read_begin_ns;
            status_read_total_ns += read_elapsed_ns;
            if (read_elapsed_ns > status_read_max_ns) {
                status_read_max_ns = read_elapsed_ns;
            }
            if (status != 0) {
                _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR, BLADERF_RF_STATE_ERROR,
                           0, 0, 0, status, 0);
                return _fail_transition(dev, board_data, status, final_event);
            }
            _test_rx_transition_late_observation("LATE_EPOCH");
            /* A slow NIOS status query may finish after the deadline. Never
             * accept ACTIVE_NEW based on that late snapshot. */
            if (_deadline_expired(deadline_ns)) {
                break;
            }

            uint8_t epoch_state = (uint8_t)((epoch_status_word >> NIOS_PKT_8x32_RX_EPOCH_STATUS_STATE_SHIFT)
                                            & NIOS_PKT_8x32_RX_EPOCH_STATUS_STATE_MASK);
            if (epoch_state == NIOS_PKT_8x32_RX_EPOCH_STATE_ACTIVE_NEW ||
                epoch_state == NIOS_PKT_8x32_RX_EPOCH_STATE_ACTIVE) {
                uint8_t reported_epoch_id = (uint8_t)((epoch_status_word >>
                    NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_SHIFT) &
                    NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_MASK);
                if (!nios_pkt_8x32_rx_epoch_status_is_active(
                        epoch_status_word, expected_epoch_id)) {
                    log_error("%s: FPGA reported active stale epoch: "
                              "transaction=%u expected=%u reported=%u "
                              "state=%u status=0x%08x\n",
                              __FUNCTION__, transaction_id,
                              expected_epoch_id, reported_epoch_id,
                              epoch_state, epoch_status_word);
                    _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                                BLADERF_RF_STATE_ERROR, 0, 0,
                                epoch_status_word, BLADERF_ERR_UNEXPECTED, 0);
                    return _fail_transition(dev, board_data,
                                            BLADERF_ERR_UNEXPECTED,
                                            final_event);
                }
                epoch_opened = true;
                break;
            }
            if (epoch_state == NIOS_PKT_8x32_RX_EPOCH_STATE_ERROR) {
                _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR, BLADERF_RF_STATE_ERROR,
                           0, 0, epoch_status_word, BLADERF_ERR_UNEXPECTED, 0);
                return _fail_transition(dev, board_data,
                                        BLADERF_ERR_UNEXPECTED, final_event);
            }
            status_poll_sleeps++;
            usleep(POLL_INTERVAL_US);
        }

        log_debug("%s: FPGA epoch status transaction=%u reads=%u sleeps=%u "
                  "read_total_us=%.3f read_max_us=%.3f opened=%u status=0x%08x\n",
                  __FUNCTION__, transaction_id, status_reads,
                  status_poll_sleeps, status_read_total_ns / 1000.0,
                  status_read_max_ns / 1000.0, epoch_opened,
                  epoch_status_word);

        if (!epoch_opened) {
            log_error("%s: epoch-valid timeout transaction=%u status=0x%08x "
                      "state=%u epoch=%u\n", __FUNCTION__, transaction_id,
                      epoch_status_word,
                      (unsigned)((epoch_status_word >>
                          NIOS_PKT_8x32_RX_EPOCH_STATUS_STATE_SHIFT) &
                          NIOS_PKT_8x32_RX_EPOCH_STATUS_STATE_MASK),
                      (unsigned)((epoch_status_word >>
                          NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_SHIFT) &
                          NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_MASK));
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR, BLADERF_RF_STATE_ERROR,
                       0, 0, epoch_status_word, BLADERF_ERR_TIMEOUT, 0);
            /* Failure detection only -- never report this as valid data. */
            return _fail_transition(dev, board_data, BLADERF_ERR_TIMEOUT,
                                    final_event);
        }
        log_debug("%s: epoch-valid transaction=%u cumulative %" PRIu64 " us\n",
                  __FUNCTION__, transaction_id,
                  (_monotonic_ns() - wait_started_ns) / 1000ULL);

        /* The FPGA latches first_valid_timestamp at the exact sample
         * boundary. Read both halves only after ACTIVE_NEW/ACTIVE is
         * observed; the latched value remains stable until the next ARM. */
        if (!board_data->rx_epoch_snapshot_supported) {
            stage_begin_ns = _monotonic_ns();
            status = nios_rx_epoch_ts_read(dev, false, &timestamp_lo);
            timestamp_lo_elapsed_ns = _monotonic_ns() - stage_begin_ns;
        }
        stage_begin_ns = _monotonic_ns();
        if (status == 0) {
            status = nios_rx_epoch_ts_read(dev, true, &timestamp_hi);
        }
        timestamp_hi_elapsed_ns = _monotonic_ns() - stage_begin_ns;
        if (status != 0) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0,
                        epoch_status_word, status, 0);
            return _fail_transition(dev, board_data, status, final_event);
        }
        _test_rx_transition_late_observation("LATE_TIMESTAMP");
        if (_deadline_expired(deadline_ns)) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0, epoch_status_word,
                        BLADERF_ERR_TIMEOUT, expected_epoch_id);
            return _fail_transition(dev, board_data, BLADERF_ERR_TIMEOUT,
                                    final_event);
        }

        /* The fabric maintains a sticky, direction-specific RX fault
         * aggregate for watchdog, GPIF, protocol, speed, and FIFO-abort
         * failures. Do not publish EPOCH_VALID from the gate alone if the
         * transport/data writer faulted while the epoch was opening. Check
         * after the timestamp snapshot and before installing the host-side
         * certificate. */
        uint32_t rf_link_status = 0;
        status = nios_rf_link_status_read(dev, &rf_link_status);
        if (status != 0) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0,
                        epoch_status_word, status, expected_epoch_id);
            return _fail_transition(dev, board_data, status, final_event);
        }
        _test_rx_transition_late_observation("LATE_LINK_STATUS");
        if (_deadline_expired(deadline_ns)) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0, rf_link_status,
                        BLADERF_ERR_TIMEOUT, expected_epoch_id);
            return _fail_transition(dev, board_data, BLADERF_ERR_TIMEOUT,
                                    final_event);
        }
        rf_link_status = _rx_link_status_for_transition_test(rf_link_status);
        if (!bladerf2_rf_link_rx_epoch_valid(rf_link_status)) {
            log_error("%s: FPGA RX epoch not current at host certification: "
                      "transaction=%u link_status=0x%08x epoch=%u\n",
                      __FUNCTION__, transaction_id, rf_link_status,
                      expected_epoch_id);
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0,
                        rf_link_status, BLADERF_ERR_UNEXPECTED,
                        expected_epoch_id);
            return _fail_transition(dev, board_data,
                                    BLADERF_ERR_UNEXPECTED, final_event);
        }
        if ((rf_link_status & RF_LINK_STATUS_RX_FAULT) != 0) {
            uint32_t rx_fault_causes = 0;
            int rx_fault_causes_status = nios_rx_fault_causes_read(
                dev, &rx_fault_causes);
            bool rx_fault_causes_valid = rx_fault_causes_status == 0 &&
                (rx_fault_causes &
                 NIOS_PKT_8x32_RX_FAULT_CAUSES_MASK) != 0;
            uint32_t fault_snapshot = rx_fault_causes_valid
                ? (BLADERF_RF_FPGA_RX_FAULT_CAUSES_VALID |
                   (rx_fault_causes &
                    NIOS_PKT_8x32_RX_FAULT_CAUSES_MASK))
                : rf_link_status;
            /* GPIF timeout with valid causes means the host stopped draining
             * USB (sync ring full, sample FIFO full): data were lost, the
             * device is healthy and the next transition recovers. Report it
             * as its own code so callers can tell it from a device fault. */
            int fault_error = (rx_fault_causes_valid &&
                               (rx_fault_causes &
                                BLADERF_RF_FPGA_RX_FAULT_GPIF_TIMEOUT) != 0)
                ? BLADERF_ERR_RX_HOST_STARVED : BLADERF_ERR_UNEXPECTED;

            log_error("%s: FPGA RX fault before epoch certification: "
                      "transaction=%u status=0x%08x causes=0x%08x "
                      "causes_status=%d epoch=%u%s\n",
                      __FUNCTION__, transaction_id, rf_link_status,
                      rx_fault_causes, rx_fault_causes_status,
                      expected_epoch_id,
                      fault_error == BLADERF_ERR_RX_HOST_STARVED
                          ? " (host starved: GPIF timeout)" : "");
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0,
                        fault_snapshot, fault_error,
                        expected_epoch_id);
            return _fail_transition(dev, board_data,
                                    fault_error, final_event);
        }

        /* Stage the exact FPGA boundary while keeping sync RX invalidated.
         * Publish RX_EPOCH_VALID before committing host admission so a
         * concurrent reader cannot return first-host-data ahead of the epoch
         * event. Activation checks the deadline under sync->lock and holds
         * the async admission lock through sync-latch release; failure leaves
         * both IQ paths fenced. */
        _test_rx_transition_late_observation("LATE_HOST_FENCE");
        stage_begin_ns = _monotonic_ns();
        status = sync_rx_epoch_stage_min_timestamp_before_deadline(
            &board_data->sync[BLADERF_RX],
            ((uint64_t)timestamp_hi << 32) | timestamp_lo,
            (uint8_t)((epoch_status_word >>
                NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_SHIFT) &
                NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_MASK),
            deadline_ns);
        fence_elapsed_ns = _monotonic_ns() - stage_begin_ns;
        if (status != 0) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0,
                        epoch_status_word, status, 0);
            return _fail_transition(dev, board_data, status, final_event);
        }
        struct rx_epoch_admission_context admission = {0};
        admission.board_data = board_data;
        admission.event.host_monotonic_ns = _monotonic_ns();
        admission.event.transaction_id = transaction_id;
        admission.event.fpga_timestamp =
            ((uint64_t)timestamp_hi << 32) | timestamp_lo;
        admission.event.epoch_id = expected_epoch_id;
        admission.event.requested_rx_lo_hz =
            board_data->rf_transition_requested_frequency_hz;
        admission.event.readback_rx_lo_hz =
            board_data->rf_transition_readback_frequency_hz;
        admission.event.rfic_status = epoch_status_word;
        admission.event.fpga_state = BLADERF_RF_STATE_RX_DATA_VALID;
        admission.event.event_type = BLADERF_RF_EVT_RX_EPOCH_VALID;
        admission.event.flags =
            bladerf2_rx_epoch_admission_event_flags(
                board_data->rf_transition_current_channel,
                board_data->rf_transition_current_channel_valid);
        _test_rx_transition_late_observation("LATE_HOST_ACTIVATE");
        status = sync_rx_epoch_activate_with_admission_before_deadline(
            &board_data->sync[BLADERF_RX], deadline_ns,
            _prepare_async_rx_epoch_admission,
            _finish_async_rx_epoch_admission, &admission);
        fence_elapsed_ns = _monotonic_ns() - stage_begin_ns;
        if (status != 0) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0,
                        epoch_status_word, status, expected_epoch_id);
            return _fail_transition(dev, board_data, status, final_event);
        }
        /* Admission prepare appended RX_EPOCH_VALID while the async
         * admission lock was held and, for sync RX, before releasing the
         * parser latch. Keep the legacy state query in step after that
         * atomic commit without emitting a second event. */
        WITH_MUTEX(&dev->lock, {
            if (board_data->rf_transition_current_id == transaction_id) {
                MUTEX_LOCK(&board_data->rx_async_epoch_lock);
                board_data->rf_transition_state =
                    BLADERF_RF_STATE_RX_DATA_VALID;
                board_data->rf_transition_last_event =
                    board_data->rf_transition_certified_epoch_event;
                MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
            }
        });
        log_debug("%s: epoch handoff transaction=%u complete_us=%.3f "
                  "status_reads=%u status_total_us=%.3f timestamp_lo_us=%.3f "
                  "timestamp_hi_us=%.3f sync_fence_us=%.3f\n",
                  __FUNCTION__, transaction_id,
                  complete_elapsed_ns / 1000.0, status_reads,
                  status_read_total_ns / 1000.0,
                  timestamp_lo_elapsed_ns / 1000.0,
                  timestamp_hi_elapsed_ns / 1000.0,
                  fence_elapsed_ns / 1000.0);
    } else {
        /* This caller requested control-plane completion only. There was no
         * FPGA sample-boundary proof, so keep the state explicitly invalid. */
        if (_deadline_expired(deadline_ns)) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0, 0,
                        BLADERF_ERR_TIMEOUT, expected_epoch_id);
            return _fail_transition(dev, board_data, BLADERF_ERR_TIMEOUT,
                                    final_event);
        }
        _emit_event(dev, board_data,
                    BLADERF_RF_EVT_CONTROL_PLANE_CONFIRMED,
                    BLADERF_RF_STATE_RX_DATA_INVALID, 0, 0, 0, 0, 0);
    }

    if (first_host_data_required) {
        status = _wait_for_first_host_data(
            board_data, transaction_id, deadline_ns,
            &first_host_data_event);
        if (status != 0) {
            _emit_event(dev, board_data, BLADERF_RF_EVT_ERROR,
                        BLADERF_RF_STATE_ERROR, 0, 0, 0, status,
                        expected_epoch_id);
            return _fail_transition(dev, board_data, status, final_event);
        }
    }

    WITH_MUTEX(&dev->lock, {
        MUTEX_LOCK(&board_data->rx_async_epoch_lock);
        close_before_commit = board_data->rf_transition_close_requested;
        if (!close_before_commit) {
            board_data->rf_transition_pending = false;
            board_data->rf_transition_waiting = false;
            board_data->rf_transition_setter_active = false;
        }
        MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
        if (!close_before_commit && final_event != NULL) {
            bool found;
            if (first_host_data_required) {
                *final_event = first_host_data_event;
                found = first_host_data_event.transaction_id == transaction_id &&
                    first_host_data_event.event_type ==
                        BLADERF_RF_EVT_RX_FIRST_VALID_HOST_DATA;
            } else {
                MUTEX_LOCK(&board_data->rf_transition_event_lock);
                found = bladerf2_rf_event_latest_transition_result_for_transaction(
                    board_data->rf_transition_events,
                    BLADERF2_RF_EVENT_HISTORY_SIZE,
                    board_data->rf_transition_event_head,
                    board_data->rf_transition_event_count,
                    transaction_id, final_event);
                MUTEX_UNLOCK(&board_data->rf_transition_event_lock);
            }
            if (!found) {
                memset(final_event, 0, sizeof(*final_event));
                final_event->transaction_id = transaction_id;
                final_event->event_type = BLADERF_RF_EVT_ERROR;
                final_event->fpga_state = BLADERF_RF_STATE_ERROR;
                final_event->error_code = BLADERF_ERR_UNEXPECTED;
            }
        }
    });

    if (close_before_commit) {
        return _fail_transition_for_close(dev, board_data, final_event);
    }

    return final_event != NULL && final_event->error_code ==
           BLADERF_ERR_UNEXPECTED &&
           final_event->event_type == BLADERF_RF_EVT_ERROR
        ? BLADERF_ERR_UNEXPECTED : 0;
}

int bladerf_rx_transition_wait(struct bladerf *dev,
                               uint32_t transaction_id,
                               struct bladerf_rf_event *final_event,
                               uint32_t timeout_ms)
{
    struct bladerf2_board_data *board_data;
    int status;

    if (transaction_id == 0) {
        return BLADERF_ERR_INVAL;
    }
    status = bladerf2_rx_transition_call_enter(dev, &board_data);
    if (status != 0) {
        return status;
    }

    status = _bladerf_rx_transition_wait(dev, transaction_id, final_event,
                                         timeout_ms);

    bladerf2_rx_transition_call_leave(board_data);
    return status;
}

int bladerf2_rx_epoch_reconfigure(struct bladerf *dev,
                                  const struct bladerf2_rx_epoch_apply *apply,
                                  uint32_t timeout_ms, uint8_t *epoch_id,
                                  uint32_t *transaction_id)
{
    struct bladerf2_board_data *board_data;
    struct bladerf_rx_transition_request request;
    struct bladerf_rf_event final_event;
    bladerf_frequency current_hz = 0;
    uint32_t txn = 0;
    int status;

    if (transaction_id != NULL) {
        *transaction_id = 0;
    }
    if (epoch_id != NULL) {
        *epoch_id = 0;
    }
    if (apply == NULL || apply->fn == NULL) {
        return BLADERF_ERR_INVAL;
    }
    status = bladerf2_rx_transition_call_enter(dev, &board_data);
    if (status != 0) {
        return status;
    }

    /* The RX LO is shared by RX1/RX2; RX1 carries the transaction. The
     * begin call re-reads the LO after apply() and requires it unchanged. */
    status = bladerf_get_frequency(dev, BLADERF_CHANNEL_RX(0), &current_hz);
    if (status == 0) {
        memset(&request, 0, sizeof(request));
        request.target_frequency_hz = current_hz;
        uint32_t inherited = 0;
        /* The new epoch replaces the current one for the same stream, so it
         * keeps that epoch's host-data requirement: a client that certifies
         * buffers by first valid host data (RX_X2 pairs) gets the same proof
         * for the reconfigured epoch. Needs a running RX consumer, as the
         * original transition did. */
        WITH_MUTEX(&dev->lock, {
            inherited = board_data->rf_transition_required_events_mask &
                        (BLADERF_RF_REQUIRE_FIRST_HOST_DATA |
                         BLADERF_RF_REQUIRE_RX_X2_HOST_DATA);
        });
        request.required_events_mask =
            BLADERF_RF_REQUIRE_EPOCH_VALID | inherited;
        request.timeout_ms = timeout_ms;
        status = _bladerf_rx_transition_begin(dev, BLADERF_CHANNEL_RX(0),
                                              &request, NULL, apply,
                                              &txn);
    }
    if (status == 0) {
        memset(&final_event, 0, sizeof(final_event));
        status = _bladerf_rx_transition_wait(dev, txn,
                                             &final_event, timeout_ms);
    }
    if (status == 0 && epoch_id != NULL) {
        WITH_MUTEX(&dev->lock, {
            *epoch_id = board_data->rf_transition_epoch_id;
        });
    }
    if (status == 0 && transaction_id != NULL) {
        *transaction_id = txn;
    }

    bladerf2_rx_transition_call_leave(board_data);
    return status;
}

void bladerf2_rx_transition_note_first_packet_epoch_locked(
    struct bladerf *dev, const struct bladerf_metadata *metadata,
    bladerf_channel_layout layout)
{
    if (dev != NULL && dev->board_data != NULL) {
        /* Caller holds rx_async_epoch_lock. The durable epoch snapshot, not
         * the bounded event ring, links this packet to its transition. */
        bladerf2_rx_data_note_first_packet_locked(dev->board_data, metadata,
                                                  layout);
    }
}

void bladerf2_rx_transition_note_first_packet(
    struct bladerf *dev, const struct bladerf_metadata *metadata,
    bladerf_channel_layout layout)
{
    struct bladerf2_board_data *board_data;

    if (dev == NULL || dev->board_data == NULL || metadata == NULL) {
        return;
    }
    board_data = dev->board_data;

    /* Sync RX calls this only after returning from its parser. Async RX uses
     * the epoch-locked helper at the admission commit point. */
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    bladerf2_rx_transition_note_first_packet_epoch_locked(dev, metadata,
                                                         layout);
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
}

void bladerf2_rx_transition_note_first_packet_at(
    struct bladerf *dev, const struct bladerf_metadata *metadata,
    bladerf_channel_layout layout, uint64_t admission_monotonic_ns)
{
    struct bladerf2_board_data *board_data;

    if (dev == NULL || dev->board_data == NULL || metadata == NULL ||
        admission_monotonic_ns == 0) {
        return;
    }
    board_data = dev->board_data;
    MUTEX_LOCK(&board_data->rx_async_epoch_lock);
    /* Sync RX commits host-data evidence only after its final delivery check;
     * the timestamp itself is captured before the payload copy. */
    if (board_data->rf_transition_epoch_certified &&
        metadata->rx_epoch_id_valid &&
        metadata->rx_epoch_id == board_data->rf_transition_certified_epoch_id &&
        metadata_timestamp_at_or_after(
            metadata->timestamp,
            board_data->rf_transition_first_valid_timestamp)) {
        bladerf2_rx_data_note_first_packet_at_locked(
            board_data, metadata, layout, admission_monotonic_ns);
    }
    MUTEX_UNLOCK(&board_data->rx_async_epoch_lock);
}

int bladerf_rx_transition_get_events(struct bladerf *dev,
                                     uint32_t transaction_id,
                                     struct bladerf_rf_event *events,
                                     uint32_t capacity,
                                     uint32_t *event_count,
                                     bool *history_complete)
{
    struct bladerf2_board_data *board_data;
    struct bladerf_rf_event first_event = {0};
    uint32_t found = 0;
    bool complete = false;
    bool transition_terminal_event_found = false;

    if (dev == NULL || transaction_id == 0 || event_count == NULL ||
        history_complete == NULL || (capacity != 0 && events == NULL)) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_IS_BLADERF2(dev);

    board_data = dev->board_data;
    if (board_data == NULL) {
        return BLADERF_ERR_INVAL;
    }

    WITH_MUTEX(&dev->lock, {
        MUTEX_LOCK(&board_data->rf_transition_event_lock);
        uint32_t retained = board_data->rf_transition_event_count;
        uint32_t oldest = (board_data->rf_transition_event_head +
                           BLADERF2_RF_EVENT_HISTORY_SIZE - retained) %
                          BLADERF2_RF_EVENT_HISTORY_SIZE;

        for (uint32_t i = 0; i < retained; ++i) {
            uint32_t slot = (oldest + i) % BLADERF2_RF_EVENT_HISTORY_SIZE;
            const struct bladerf_rf_event *event =
                &board_data->rf_transition_events[slot];
            if (event->transaction_id != transaction_id) {
                continue;
            }

            if (found == 0) {
                first_event = *event;
            }
            if (found < capacity) {
                events[found] = *event;
            }
            if (bladerf2_rf_event_is_transition_terminal(
                    event->event_type)) {
                transition_terminal_event_found = true;
            }
            found++;
        }

        complete = found != 0 &&
                   first_event.event_type == BLADERF_RF_EVT_CONFIG_ACCEPTED &&
                   first_event.fpga_state == BLADERF_RF_STATE_CONFIG_PENDING &&
                   transition_terminal_event_found &&
                   !(board_data->rf_transition_pending &&
                     board_data->rf_transition_current_id == transaction_id);
        MUTEX_UNLOCK(&board_data->rf_transition_event_lock);
    });

    *event_count = found;
    *history_complete = complete;

    if (events == NULL && capacity == 0) {
        return 0;
    }
    return found > capacity ? BLADERF_ERR_MEM : 0;
}

int bladerf_rx_transition_get_nios_timing(
    struct bladerf *dev, uint32_t transaction_id,
    struct bladerf_rx_transition_nios_timing *timing)
{
    struct bladerf2_board_data *board_data;
    uint32_t slot;

    if (dev == NULL || transaction_id == 0 || timing == NULL) {
        return BLADERF_ERR_INVAL;
    }
    CHECK_BOARD_IS_BLADERF2(dev);
    board_data = dev->board_data;
    if (board_data == NULL) {
        return BLADERF_ERR_INVAL;
    }

    memset(timing, 0, sizeof(*timing));
    slot = transaction_id % BLADERF2_RF_EVENT_HISTORY_SIZE;
    WITH_MUTEX(&dev->lock, {
        if (board_data->rf_transition_nios_timing[slot].transaction_id ==
            transaction_id) {
            timing->transaction_retained = true;
            timing->nios_retune_observed =
                board_data->rf_transition_nios_timing[slot].nios_retune_observed;
            timing->device_duration_valid =
                board_data->rf_transition_nios_timing[slot].duration_valid;
            timing->device_duration_ticks =
                board_data->rf_transition_nios_timing[slot].duration_ticks;
            timing->profile_load_ticks =
                board_data->rf_transition_nios_timing[slot].profile_load_ticks;
            timing->gain_table_ticks =
                board_data->rf_transition_nios_timing[slot].gain_table_ticks;
            timing->pll_ticks =
                board_data->rf_transition_nios_timing[slot].pll_ticks;
            timing->other_ticks =
                board_data->rf_transition_nios_timing[slot].other_ticks;
            timing->gain_loader_active_ticks =
                board_data->rf_transition_nios_timing[slot].gain_loader_active_ticks;
            timing->gain_loader_gap_ticks =
                board_data->rf_transition_nios_timing[slot].gain_loader_gap_ticks;
            timing->gain_loader_spi_command_us =
                board_data->rf_transition_nios_timing[slot].gain_loader_spi_command_us;
            timing->gain_loader_arbiter_us =
                board_data->rf_transition_nios_timing[slot].gain_loader_arbiter_us;
            timing->timing_valid_mask =
                board_data->rf_transition_nios_timing[slot].timing_valid_mask;
        }
    });
    return 0;
}
