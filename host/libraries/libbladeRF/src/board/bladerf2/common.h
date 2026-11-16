/*
 * This file is part of the bladeRF project:
 *   http://www.github.com/nuand/bladeRF
 *
 * Copyright (C) 2018 Nuand LLC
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

#ifndef BLADERF2_COMMON_H_
#define BLADERF2_COMMON_H_

#if !defined(BLADERF_NIOS_BUILD) && !defined(BLADERF_NIOS_PC_SIMULATION)
#include "log.h"
#endif

#include "bladerf2_common.h"
#include "nios_pkt_8x32.h"
#include "nios_pkt_retune2.h"
#include "helpers/version.h"
#include "streaming/sync.h"
#include "thread.h"
#include "fastlock_cache_policy.h"

/* Sweep records kept for bladerf_rx_sweep_completions(); a power of two. */
#define BLADERF2_RX_SWEEP_RING_SIZE 256u


/******************************************************************************/
/* Types */
/******************************************************************************/

enum bladerf2_vctcxo_trim_source {
    TRIM_SOURCE_NONE,
    TRIM_SOURCE_TRIM_DAC,
    TRIM_SOURCE_PLL,
    TRIM_SOURCE_AUXDAC
};

enum bladerf2_rfic_command_mode {
    RFIC_COMMAND_HOST, /**< Host-based control */
    RFIC_COMMAND_FPGA, /**< FPGA-based control */
};

struct controller_fns {
    bool (*is_present)(struct bladerf *dev);
    bool (*is_initialized)(struct bladerf *dev);
    bool (*is_standby)(struct bladerf *dev);
    int (*get_init_state)(struct bladerf *dev, bladerf_rfic_init_state *state);

    int (*initialize)(struct bladerf *dev);
    int (*standby)(struct bladerf *dev);
    int (*deinitialize)(struct bladerf *dev);

    int (*enable_module)(struct bladerf *dev, bladerf_channel ch, bool enable);

    int (*get_sample_rate)(struct bladerf *dev,
                           bladerf_channel ch,
                           bladerf_sample_rate *rate);
    int (*set_sample_rate)(struct bladerf *dev,
                           bladerf_channel ch,
                           bladerf_sample_rate rate);

    int (*get_frequency)(struct bladerf *dev,
                         bladerf_channel ch,
                         bladerf_frequency *frequency);
    int (*set_frequency)(struct bladerf *dev,
                         bladerf_channel ch,
                         bladerf_frequency frequency);
    int (*select_band)(struct bladerf *dev,
                       bladerf_channel ch,
                       bladerf_frequency frequency);

    int (*get_bandwidth)(struct bladerf *dev,
                         bladerf_channel ch,
                         bladerf_bandwidth *bandwidth);
    int (*set_bandwidth)(struct bladerf *dev,
                         bladerf_channel ch,
                         bladerf_bandwidth bandwidth,
                         bladerf_bandwidth *actual);

    int (*get_gain_mode)(struct bladerf *dev,
                         bladerf_channel ch,
                         bladerf_gain_mode *mode);
    int (*set_gain_mode)(struct bladerf *dev,
                         bladerf_channel ch,
                         bladerf_gain_mode mode);

    int (*get_gain)(struct bladerf *dev, bladerf_channel ch, int *gain);
    int (*set_gain)(struct bladerf *dev, bladerf_channel ch, int gain);

    int (*get_gain_stage)(struct bladerf *dev,
                          bladerf_channel ch,
                          char const *stage,
                          int *gain);
    int (*set_gain_stage)(struct bladerf *dev,
                          bladerf_channel ch,
                          char const *stage,
                          int gain);

    int (*get_rssi)(struct bladerf *dev,
                    bladerf_channel ch,
                    int *pre_rssi,
                    int *sym_rssi);

    int (*get_filter)(struct bladerf *dev,
                      bladerf_channel ch,
                      bladerf_rfic_rxfir *rxfir,
                      bladerf_rfic_txfir *txfir);
    int (*set_filter)(struct bladerf *dev,
                      bladerf_channel ch,
                      bladerf_rfic_rxfir rxfir,
                      bladerf_rfic_txfir txfir);

    int (*get_txmute)(struct bladerf *dev, bladerf_channel ch, bool *state);
    int (*set_txmute)(struct bladerf *dev, bladerf_channel ch, bool state);

    int (*store_fastlock_profile)(struct bladerf *dev,
                                  bladerf_channel ch,
                                  uint32_t profile);

    int (*save_fastlock_profile)(struct bladerf *dev,
                                 bladerf_channel ch,
                                 uint32_t profile,
                                 uint8_t *values);

    enum bladerf2_rfic_command_mode const command_mode;
};

struct bladerf2_board_data {
    /* RF link epoch bookkeeping. The START/STOP toggles are shared by both
     * directions, so STOP may only be sent when the LAST enabled direction
     * goes down -- disabling TX while RX streams must not end RX's epoch.
     * Index 0 = RX, 1 = TX. */
    bool rf_link_dir_on[2];

    /* Board state */
    enum {
        STATE_UNINITIALIZED,
        STATE_FIRMWARE_LOADED,
        STATE_FPGA_LOADED,
        STATE_INITIALIZED,
    } state;

    /* Set while an FPGA reload owns RFIC teardown/reinitialization. Guards
     * TX-only controls that bypass RX data invalidation's setter reservation. */
    bool rfic_lifecycle_active;

    /* Set under dev->lock while bladerf_pll_configure() writes the ADF400x
     * R/N/function latches; the writes release the lock between registers,
     * so a refclk read in that window would mix old and new dividers. */
    bool pll_refclk_write_active;

    /* AD9361 PHY Handle */
    struct ad9361_rf_phy *phy;
    /* Snapshot used by the reversible RX correction-bypass diagnostic API.
     * Contains AD9361 QEC, RF-DC and BB-DC words plus their enable state. */
    bool rx_corrections_bypass_saved;
    bool rx_corrections_saved_bbdc;
    bool rx_corrections_saved_rfdc;
    uint8_t rx_corrections_saved_qec_mask;
    uint8_t rx_corrections_saved_force_bits;
    uint8_t rx_corrections_saved_regs[31];
    /* Survives PHY removal after a calibration timeout so reinitialization
     * still knows a RESETB pulse is required before touching the AD9361. */
    bool calibration_faulted;
    /* One TX invalidation event per latched AD9361 poison episode. Guarded
     * by rx_async_epoch_lock so an async producer sees revocation first. */
    bool tx_rfic_fault_event_reported;
    /* Shared-AD9361 poison also invalidates both RX channels. Guarded by
     * rx_async_epoch_lock and reset only after successful full init. */
    bool rx_rfic_fault_event_reported;

    /* RFIC configuration parameters */
    void *rfic_init_params;

    /* AD9361 LO readback is calculated from synthesizer divider registers
     * and the configured reference clock. Raw ADF400x/clock-source changes
     * make that rate unknown until set_pll_refclk re-establishes it. Raw
     * AD9361 writes can also invalidate the cached divider model; that state
     * is restored only by a full RFIC reinitialization. Guarded by
     * rx_async_epoch_lock. */
    bool rfic_reference_clock_known;
    bool rfic_frequency_model_known;

    /* Last RX gain (dB, API scale) requested through bladerf_set_gain() per
     * RFIC lane. A raw write to the manual-gain registers bypasses the
     * band-dependent gain table; bladerf_set_rfic_register() compares the
     * resulting gain with this value and warns when they differ. */
    bool rx_gain_api_known[2];
    int rx_gain_api_db[2];
    /* Gain-table indices NIOS holds per region (target 0x95), valid once
     * all three were written on this handle. */
    bool rx_gain_table_index_sent_valid;
    uint32_t rx_gain_table_index_sent[3];
    /* Region of the RX gain table the last queued RETUNE2 request leaves
     * (NIOS_PKT_RETUNE2_GT_UNKNOWN when its acceptance is unknown): the
     * source table of the next request queued behind it. */
    uint8_t rx_gain_table_planned;

    /* Bitmask of capabilities determined by version numbers */
    uint64_t capabilities;

    /* One RFIC command may outlive its host wait timeout. Preserve its token
     * and payload so a retry can be safely deduplicated by NIOS. */
    bool rfic_wq_pending;
    /* True when this host adopted an active tagged command after device or
     * process reopen and therefore does not know its original payload. */
    bool rfic_wq_pending_adopted;
    bool rfic_wq_pending_result_valid;
    int rfic_wq_pending_result_status;
    uint16_t rfic_wq_pending_id;
    uint16_t rfic_wq_pending_addr;
    uint64_t rfic_wq_pending_data;
    uint32_t rfic_wq_pending_sequence;
    /* NIOS boot nonce observed before the pending command was issued
     * (BLADERF_CAP_NIOS_BOOT_NONCE). A different value while the command is
     * pending means NIOS rebooted under it. */
    bool rfic_boot_nonce_valid;
    uint32_t rfic_boot_nonce;

    /* Format currently being used with a module, or -1 if module is not used */
    bladerf_format module_format[NUM_MODULES];

    /* Which mode of operation we use for tuning */
    bladerf_tuning_mode tuning_mode;

    /* Board properties */
    bladerf_fpga_size fpga_size;
    /* Data message size */
    size_t msg_size;

    /* Version information */
    struct bladerf_version fpga_version;
    struct bladerf_version fw_version;
    char fpga_version_str[BLADERF_VERSION_STR_MAX + 1];
    char fw_version_str[BLADERF_VERSION_STR_MAX + 1];

    /* Synchronous interface handles */
    struct bladerf_sync sync[2];

    /* Number of running RX async streams whose format cannot carry an FPGA
     * epoch tag. Guarded by dev->lock. Epoch-required transitions must not
     * retune underneath one of these legacy consumers. */
    unsigned int rx_async_epochless_stream_count;
    /* Number of active RX_X1 async streams; guarded by dev->lock. */
    unsigned int rx_async_x1_stream_count;

    /* VCTCXO trim state */
    enum bladerf2_vctcxo_trim_source trim_source;
    uint16_t trimdac_last_value;   /**< saved running value */
    uint16_t trimdac_stored_value; /**< cached value read from SPI flash */

    /* Quick Tune Profile Status */
    uint8_t quick_tune_tx_used[(NUM_BBP_FASTLOCK_PROFILES + 7) / 8];
    uint8_t quick_tune_rx_used[(NUM_BBP_FASTLOCK_PROFILES + 7) / 8];
    /* Words of each NIOS fastlock slot as stored by get_quick_tune or
     * load_quick_tune_profile, [tx][nios_profile]. */
    struct bladerf2_nios_fastlock_words
        nios_fastlock_words[2][NUM_BBP_FASTLOCK_PROFILES];

    /* RFIC backend command handling */
    struct controller_fns const *rfic;

    /* RFIC FIR Filter status */
    bladerf_rfic_rxfir rxfir;
    bladerf_rfic_txfir txfir;
    bool rxfir_known;
    bool txfir_known;

    /* If true, RFIC control will be fully de-initialized on close, instead of
     * just put into a standby state. */
    bool rfic_reset_on_close;

    /* Poll the sticky FPGA RX-fault aggregate outside libusb completion
     * callbacks so an active certified stream can be invalidated with its
     * hardware cause before endpoint timeout delivery. */
    THREAD rx_fault_monitor_thread;
    MUTEX rx_fault_monitor_lock;
    COND rx_fault_monitor_cond;
    bool rx_fault_monitor_sync_initialized;
    bool rx_fault_monitor_started;
    bool rx_fault_monitor_stop;
    /* Current blocking point, sampled by pre_close before joining the
     * monitor. Protected by rx_fault_monitor_lock. */
    char rx_fault_monitor_stage[32];
    uint64_t rx_fault_monitor_stage_started_ns;
    uint64_t rx_fpga_loss_count_last;
    bool rx_fpga_loss_count_valid;
    uint64_t tx_fpga_loss_count_last;
    bool tx_fpga_loss_count_valid;
    uint64_t tx_fpga_loss_count_observation_sequence;
    uint64_t tx_loss_counter_sequence;
    MUTEX tx_loss_counter_lock;
    bool tx_loss_counter_lock_initialized;
    /* Empty TX FIFO before the first certified host buffer is startup, not
     * loss of an application waveform. Once first data is admitted, all
     * subsequent loss-counter increments are faults. */
    bool tx_first_data_admitted;
    uint32_t tx_retune2_failure_count_last;
    bool tx_retune2_failure_count_valid;
    bool tx_retune2_failure_watch_active;
    uint32_t rx_retune2_failure_count_last;
    bool rx_retune2_failure_count_valid;
    bool rx_retune2_failure_watch_active;
    uint64_t rx_retune2_failure_watch_generation;
    bool rx_retune2_status_unavailable_reported;
    uint32_t rx_retune2_success_count_last;
    bool rx_retune2_success_count_valid;
    uint8_t rx_retune2_pending_count;
    bool rx_retune2_outcome_unknown;
    uint16_t retune2_request_token_next;
    struct {
        uint64_t timestamp;
        uint64_t requested_frequency_hz;
        uint16_t nios_profile;
        uint16_t rffe_profile;
        uint16_t request_token;
        uint32_t session_generation;
        bool valid;
        /* Sweep only: NIOS_PKT_RETUNE2_SYNTH_* bytes expected from the
         * profile words the host uploaded, when it knows them. */
        uint8_t synth_expected[NIOS_PKT_RETUNE2_SYNTH_LEN];
        bool synth_expected_valid;
        /* RX gain-table byte sent with the request (nios_pkt_retune2.h
         * Note 3), 0 when none. */
        uint8_t gain_table;
        /* Sequence of the owning sweep record, 0 outside a sweep. */
        uint32_t sweep_sequence;
    } rx_retune2_pending[NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH];
    /* RX sweep session (bladerf_rx_sweep_begin). Guarded by dev->lock;
     * the ledger entries above carry each request's sweep sequence. */
    struct {
        bool active;
        bladerf_channel ch;
        uint64_t settle_samples;
        /* bladerf_rx_gain_table_region() of the table loaded at begin. */
        unsigned int gain_table_region;
        /* Region of the table the next scheduled retune starts from, as
         * the requests scheduled so far leave it. */
        uint8_t gain_table_planned;
        /* Region of the table loaded after the records collected so far;
         * NIOS_PKT_RETUNE2_GT_UNKNOWN after a crossing whose outcome is not
         * a success. At session end it becomes the AD9361 driver's table. */
        uint8_t gain_table_known;
        /* RX LO the records collected so far leave, in sequence order: the
         * last executed success (AD9361 slot, requested LO); false after any
         * outcome that may have left the synthesizer elsewhere. At session
         * end it becomes the AD9361 driver's LO (bladerf2_rx_sweep_end). */
        bool lo_known;
        uint32_t lo_sequence;
        uint8_t lo_rffe_profile;
        uint16_t lo_nios_profile;
        bladerf_frequency lo_frequency;
        /* RX RFPLL reference rate read at begin; 0 when unknown (FPGA
         * tuning mode: no host AD9361 driver). */
        uint32_t refclk_hz;
        uint32_t next_sequence;
        uint32_t ring_head;
        uint32_t ring_count;
        struct bladerf_rx_sweep_record ring[BLADERF2_RX_SWEEP_RING_SIZE];
    } rx_sweep;
    uint32_t tx_retune2_success_count_last;
    bool tx_retune2_success_count_valid;
    uint8_t tx_retune2_pending_count;
    bool tx_retune2_completion_faulted;
    bool tx_retune2_applied_waiting_rf_valid;
    bool tx_retune_gate_release_requested;
    bool tx_retune_recovery_pending;
    /* Serializes the unlocked gap between the public TX LO setter's begin,
     * RFIC write, and completion callbacks. */
    bool tx_frequency_reconfigure_active;
    /* Holds compound PLL/reference-clock writes against concurrent retunes. */
    bool tx_rf_config_operation_active;
    bool tx_gate_abort_pending;
    bool tx_gate_abort_failure_reported;
    uint64_t tx_retune2_applied_frequency_hz;
    struct {
        uint64_t timestamp;
        uint64_t requested_frequency_hz;
        uint16_t nios_profile;
        uint16_t rffe_profile;
        uint16_t request_token;
        uint32_t session_generation;
        bool valid;
    } tx_retune2_pending[NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH];
    uint8_t tx_link_epoch_id;
    bool tx_link_fault_reported;
    bool tx_epoch_invalid_reported;
    bool tx_rfic_state_valid_reported;
    /* Callback-safe mirror of the positive TX RFIC-state certificate. */
    bool tx_async_rfic_state_certified;
    bool tx_rfic_state_invalid_reported;
    bool tx_rf_configuration_invalid_reported;
    bool tx_fir_configuration_invalid_reported;
    bool tx_stream_faulted_async;
    /* Admission requires a confirmed FPGA TX-link generation. */
    bool tx_async_link_certified;
    bool tx_async_transport_faulted;
    uint64_t tx_async_transport_failure_generation;
    /* Invalidates TX buffers that crossed a RF/link transition in flight. */
    uint64_t tx_async_admission_generation;
    /* Counts TX submissions plus their backend completion callbacks. Guarded
     * by rx_async_epoch_lock; zero is required before FX3/FPGA fault flush. */
    unsigned int tx_async_submit_leases;
    /* Latched after an acknowledged/attempted TX gate ABORT. A new link ACK
     * alone cannot reopen TX until the end-to-end DMA/FIFO flush completes. */
    bool tx_async_fault_flush_required;
    /* Advanced with every latch request so bladerf_tx_fault_recover() does
     * not retire a fault that arrived after its FIFO flush began. */
    uint64_t tx_async_fault_flush_generation;
    uint8_t tx_async_link_epoch_id;
    bool tx_recovery_blocked;
    bool tx_status_unavailable_reported;

    /* ADR-0207: bounded chronological history of host-observed RX
     * transition events. Event readers must not take dev->lock because the
     * async USB callback dispatches events while setters may hold that lock. */
#define BLADERF2_RF_EVENT_HISTORY_SIZE BLADERF_RF_EVENT_HISTORY_SIZE
    MUTEX rf_transition_event_lock;
    bool rf_transition_event_lock_initialized;
    struct bladerf_rf_event rf_transition_events[
        BLADERF2_RF_EVENT_HISTORY_SIZE];
    uint64_t rf_transition_event_sequences[
        BLADERF2_RF_EVENT_HISTORY_SIZE];
    uint32_t rf_transition_event_head;
    uint32_t rf_transition_event_count;
    uint64_t rf_transition_event_sequence;

    /* NIOS time-tamer duration is separate from host monotonic event times.
     * Keep it by transaction without changing the public event struct ABI. */
    struct {
        uint32_t transaction_id;
        uint64_t duration_ticks;
        uint32_t profile_load_ticks;
        uint32_t gain_table_ticks;
        uint32_t pll_ticks;
        uint32_t other_ticks;
        uint32_t gain_loader_active_ticks;
        uint32_t gain_loader_gap_ticks;
        uint32_t gain_loader_spi_command_us;
        uint32_t gain_loader_arbiter_us;
        uint8_t timing_valid_mask;
        bool nios_retune_observed;
        bool duration_valid;
    } rf_transition_nios_timing[BLADERF2_RF_EVENT_HISTORY_SIZE];

    /* Latest event is retained for the synchronous wait API. */
    uint32_t rf_transition_next_id;
    uint32_t rf_transition_current_id;
    bladerf_channel rf_transition_current_channel;
    bool rf_transition_current_channel_valid;
    /* Per-lane RFFE state; a direction remains active while either lane is
     * enabled, regardless of which channel the caller just changed. */
    uint8_t rx_channel_enable_mask;
    uint8_t tx_channel_enable_mask;
    bool rx_channel_enable_mask_valid;
    bool tx_channel_enable_mask_valid;
    uint32_t tx_channel_state_generation;
    uint32_t rf_transition_required_events_mask;
    uint8_t rf_transition_epoch_id;
    /* AD9361 RFDC history is retained only after calibration plus
     * ENSM/tracking cleanup. Policy invalidates the peer selector because
     * UG-570 says RX inputs B and C share one RFDC result LUT. */
    uint64_t rx_rfdc_calibration_frequency_hz[3];
    uint8_t rx_rfdc_calibration_valid_mask;
    bool rx_epoch_snapshot_capability_checked;
    bool rx_epoch_snapshot_supported;
    /* Async USB callback threads must snapshot epoch policy without taking
     * dev->lock: host setters hold dev->lock while waiting on USB control I/O. */
    MUTEX rx_async_epoch_lock;
    bool rx_async_epoch_lock_initialized;
    COND rx_async_epoch_cond;
    bool rx_async_epoch_cond_initialized;
    uint64_t rf_transition_requested_frequency_hz;
    uint64_t rf_transition_readback_frequency_hz;
    bladerf_rf_state rf_transition_state;
    struct bladerf_rf_event rf_transition_last_event;
    bool rf_transition_epoch_contract_enabled;
    /* RX spatial FIR (rx_spatial_fir_policy.h). Protected by dev->lock.
     * rx_sfir_may_be_active is cleared only by an acknowledged identity
     * write or a fabric reset; while set, the identity hooks in RX
     * invalidation and transition begin write identity. The device is
     * claimed by one handle, so this handle is the only writer. */
    bool rx_sfir_supported;
    bool rx_sfir_may_be_active;
    uint32_t rx_sfir_host_generation;
    uint8_t rx_sfir_tag;
    uint8_t rx_sfir_epoch_id;
    uint32_t rx_sfir_transaction_id;
    bool rf_transition_first_host_data_required;
    bool rf_transition_rx_x2_host_data_required;
    uint32_t rf_transition_rx_x2_host_data_transaction_id;
    uint64_t rf_transition_first_host_data_deadline_ns;
    int rf_transition_first_host_data_failure;
    bool rf_transition_epoch_certified;
    /* Per-lane ADC clipping was already published for the current epoch. */
    uint8_t rf_transition_rx_clipping_reported;
#ifdef BLADERF_ENABLE_TEST_RX_EPOCH_METADATA_FAULT_INJECTION
    bool test_rx_epoch_metadata_fault_injected;
#endif
#ifdef BLADERF_ENABLE_TEST_FPGA_LOAD_FAILURE_INJECTION
    bool test_fpga_load_failure_injected;
#endif
    bool rx_format_unsupported_reported;
    uint32_t rx_format_unsupported_transaction_id;
    uint8_t rx_format_unsupported_epoch_id;
    bool rx_format_unsupported_identity_valid;
    /* Distinct withholding causes each get one event per active interval. */
    uint32_t rx_async_data_withheld_reported_reasons;
    uint32_t rx_async_data_withheld_transaction_id;
    uint8_t rx_async_data_withheld_epoch_id;
    bool rx_async_data_withheld_identity_valid;
    /* Set while the current epoch has an unannounced/active invalid data
     * interval. Cleared only after a host-validated packet is published. */
    bool rx_async_data_withheld_active;
    bool rx_async_timestamp_discontinuity_reported;
    bool rx_async_have_expected_timestamp;
    uint8_t rx_async_timestamp_epoch_id;
    uint64_t rx_async_expected_timestamp;
    uint8_t rf_transition_certified_epoch_id;
    uint64_t rf_transition_first_valid_timestamp;
    struct bladerf_rf_event rf_transition_certified_epoch_event;
    struct bladerf_rf_event rf_transition_first_host_data_event;
    bool rf_transition_first_host_data_reported;
    bool rf_transition_pending;
    bool rf_transition_waiting;
    /* Prevent close from destroying board state while an RX transition API
     * call still uses it. Protected by rx_async_epoch_lock. */
    bool rf_transition_close_requested;
    unsigned int rf_transition_call_count;
    bool rf_transition_spi_trace_enabled;
    bool rf_transition_setter_active;
    bool rf_transition_scheduling_quick_tune;
    bool rf_transition_cancelling_scheduled_retunes;
    uint64_t rf_transition_spi_first_write_ns;
    uint64_t rf_transition_spi_last_write_ns;
    uint32_t rf_transition_spi_write_count;
    int rf_transition_spi_last_status;
#ifdef BLADERF_ENABLE_TEST_SPI_FAULT_INJECTION
    uint32_t rf_transition_test_fault_transaction_id;
    uint32_t rf_transition_test_fault_write_ordinal;
    bool rf_transition_test_fault_consumed;
#endif
};

/* Shared host/transition containment for an AD9361 calibration fault. */
void bladerf2_rfic_host_fail_closed(struct bladerf *dev);
/* Debug-only, read-only paired RX1/RX2 AD9361 state snapshot. */
void bladerf2_rfic_host_log_rx_metrics(struct bladerf *dev,
                                       const char *stage,
                                       uint64_t target_frequency_hz);

/* Internal sync-RX hook: record when the first post-epoch META samples pass
 * host validation. Optional RF transition waits may require this event before
 * reporting success; the event itself never certifies the FPGA epoch. */
void bladerf2_rx_transition_note_first_packet(
    struct bladerf *dev, const struct bladerf_metadata *metadata,
    bladerf_channel_layout layout);
void bladerf2_rx_transition_note_first_packet_at(
    struct bladerf *dev, const struct bladerf_metadata *metadata,
    bladerf_channel_layout layout, uint64_t admission_monotonic_ns);
/* Caller holds rx_async_epoch_lock; lets async admission and host-data event
 * publication share one linearization point without taking dev->lock. */
void bladerf2_rx_transition_note_first_packet_epoch_locked(
    struct bladerf *dev, const struct bladerf_metadata *metadata,
    bladerf_channel_layout layout);
void bladerf2_rx_transition_note_first_packet_epoch_locked_at(
    struct bladerf *dev, const struct bladerf_metadata *metadata,
    bladerf_channel_layout layout, uint64_t admission_monotonic_ns);
/* Caller holds rx_async_epoch_lock. Terminal stream incompatibilities must
 * wake a transition waiting for required first host data immediately. */
void bladerf2_rx_transition_fail_first_host_data_locked(
    struct bladerf2_board_data *board_data, int status);
void bladerf2_rx_report_clipping(struct bladerf *dev,
                                 const struct bladerf_metadata *metadata);
int bladerf2_rx_transition_host_revoke(struct bladerf *dev,
                                      struct bladerf_sync *sync,
                                      int transition_status);
void bladerf2_rx_epoch_revoke_admission(void *context);
/* Lock-safe shared-RFIC poison notification; may be called from a board
 * callback while dev->lock is already held. Revokes sync/async RX admission
 * and records one durable invalidation event per poison episode. */
void bladerf2_rx_rfic_state_invalid(struct bladerf *dev, int error_code);
int bladerf2_rx_data_invalidate(struct bladerf *dev, bladerf_channel ch,
                                uint32_t reason);
/* RX epoch transaction without an LO change: prepare/ARM/fence as
 * bladerf_rx_transition_begin, then apply() in place of the RFIC retune,
 * then the full bladerf_rx_transition_wait (COMPLETE, EPOCH_VALID, host
 * certification) at the current RX LO. apply() runs with no lock held.
 * On failure the epoch is aborted (fail closed) as for any transition. */
struct bladerf2_rx_epoch_apply {
    int (*fn)(struct bladerf *dev, void *ctx);
    void *ctx;
    uint32_t event_flags;
};
int bladerf2_rx_epoch_reconfigure(struct bladerf *dev,
                                  const struct bladerf2_rx_epoch_apply *apply,
                                  uint32_t timeout_ms, uint8_t *epoch_id,
                                  uint32_t *transaction_id);
/* RX spatial FIR identity hook (bladerf2.c). Writes the identity level when
 * the FIR may be active; no-op on gateware without the block. */
int bladerf2_rx_sfir_force_identity(struct bladerf *dev);
void bladerf2_rx_reconfigure_complete(struct bladerf *dev,
                                      bladerf_channel ch);

/* Schedule a retune2 request. A nonzero sweep_sequence tags the RX ledger
 * entry with its sweep record; 0 outside a sweep session. */
int bladerf2_schedule_retune_sequenced(
    struct bladerf *dev,
    bladerf_channel ch,
    bladerf_timestamp timestamp,
    bladerf_frequency frequency,
    const struct bladerf_quick_tune *quick_tune,
    uint32_t sweep_sequence);

/* RX sweep session (rx_sweep.c). Callers hold dev->lock. */
bool bladerf2_rx_sweep_active(struct bladerf *dev, bladerf_channel ch);
int bladerf2_rx_sweep_begin(struct bladerf *dev, bladerf_channel ch,
                            uint64_t settle_samples);
int bladerf2_rx_sweep_schedule(struct bladerf *dev, bladerf_channel ch,
                               bladerf_timestamp timestamp,
                               bladerf_frequency frequency,
                               const struct bladerf_quick_tune *quick_tune,
                               uint32_t *sequence);
int bladerf2_rx_sweep_completions(struct bladerf *dev, bladerf_channel ch,
                                  struct bladerf_rx_sweep_record *records,
                                  unsigned int max_records,
                                  unsigned int *count);
int bladerf2_rx_sweep_end(struct bladerf *dev, bladerf_channel ch);

/* RX gain-table byte of an RX retune2 to `frequency` (nios_pkt_retune2.h
 * Note 3), 0 without BLADERF_CAP_RETUNE2_GAIN_TABLE. Inside a sweep session
 * (`sweep`) the source table is the one the session's requests leave,
 * otherwise, while every queued RX retune was accepted (`queue_known`), the
 * AD9361 driver's when none is pending (`queue_idle`) and the one the last
 * queued request leaves when some are. A request that may load a table
 * makes the driver's table unknown until its outcome is known. */
uint8_t bladerf2_rx_retune_gain_table(struct bladerf *dev,
                                      bladerf_frequency frequency, bool sweep,
                                      bool queue_idle, bool queue_known);
/* Hand NIOS the manual gain indices bladerf_set_gain() would write for the
 * last API RX gain at each gain-table region (KEEP where unknown or not
 * MGC), for RETUNE2 gain-table loads. Needs an idle RETUNE2 queue. */
int bladerf2_rx_gain_table_index_upload(struct bladerf *dev);
/* Record the RX gain table of `region` as the AD9361 driver's loaded one
 * (NIOS_PKT_RETUNE2_GT_UNKNOWN: none known). */
void bladerf2_rx_gain_table_loaded(struct bladerf2_board_data *board_data,
                                   unsigned int region);
void bladerf2_rx_stream_overrun(struct bladerf *dev, uint32_t source_flags,
                                uint8_t epoch_id, uint64_t fpga_timestamp,
                                bool fpga_timestamp_valid);
/* Lock-safe publication for the sync worker callback context. */
void bladerf2_rx_worker_stream_overrun(struct bladerf *dev,
                                       uint32_t source_flags);
void bladerf2_rx_fpga_loss(struct bladerf *dev, uint32_t transaction_id,
                           uint8_t epoch_id,
                           uint64_t loss_count,
                           bladerf_frequency requested_frequency_hz,
                           bladerf_frequency readback_frequency_hz,
                           uint32_t transition_channel_flags);
void bladerf2_rx_async_stream_overrun(struct bladerf *dev);
int bladerf2_rx_fault_monitor_start(struct bladerf *dev);
void bladerf2_rx_fault_monitor_stop(struct bladerf *dev);
void bladerf2_rx_transition_waiters_close(struct bladerf *dev);
int bladerf2_rx_transition_call_enter(
    struct bladerf *dev, struct bladerf2_board_data **board_data);
void bladerf2_rx_transition_call_leave(
    struct bladerf2_board_data *board_data);
void bladerf2_rf_event_append(struct bladerf2_board_data *board_data,
                              const struct bladerf_rf_event *event);
void bladerf2_tx_stream_event(struct bladerf *dev,
                              bladerf_rf_event_type event_type,
                              uint64_t loss_count, uint32_t link_status,
                              int32_t error_code);
void bladerf2_tx_retune_failure_detail_event(
    struct bladerf *dev, uint64_t scheduled_timestamp,
    uint64_t requested_frequency_hz, uint8_t failure_stage,
    int32_t error_code);
void bladerf2_tx_retune_event(struct bladerf *dev,
                              bladerf_rf_event_type event_type,
                              uint64_t requested_frequency_hz,
                              uint64_t readback_frequency_hz,
                              uint32_t flags,
                              int32_t error_code);
void bladerf2_tx_stream_set_faulted(
    struct bladerf2_board_data *board_data, bool faulted);
/* Caller holds dev->lock; revoke TX validity and confirm FPGA TX gate abort. */
int bladerf2_tx_gate_abort_fail_closed(
    struct bladerf *dev, struct bladerf2_board_data *board_data,
    uint32_t link_status);
int bladerf2_rfic_reference_clock_status(struct bladerf *dev);
void bladerf2_tx_stream_set_epoch_id(
    struct bladerf2_board_data *board_data, uint8_t epoch_id);
uint64_t bladerf2_tx_transport_failure_generation(
    struct bladerf2_board_data *board_data);
bool bladerf2_tx_stream_new_epoch(struct bladerf *dev,
                                  uint32_t link_status,
                                  uint64_t failure_generation_baseline);
void bladerf2_tx_async_transport_failure(struct bladerf *dev,
                                         int error_code);
int bladerf2_get_loss_event_count_with_sequence(
    struct bladerf *dev, bladerf_direction dir, uint64_t *count,
    uint64_t *observation_sequence);
bool bladerf2_tx_status_recovery_event(struct bladerf *dev,
                                       uint32_t link_status);
int bladerf2_tx_wait_for_validity(struct bladerf *dev);
void bladerf2_rx_previous_link_fault_event(struct bladerf *dev,
                                           uint32_t link_status);
void bladerf2_rf_event_append_locked(
    struct bladerf2_board_data *board_data,
    const struct bladerf_rf_event *event);
void bladerf2_rf_event_append_rx_invalidation(
    struct bladerf2_board_data *board_data,
    const struct bladerf_rf_event *event, uint32_t channel_flags);
/* Caller holds rf_transition_event_lock. */
void bladerf2_rf_event_append_rx_invalidation_locked(
    struct bladerf2_board_data *board_data,
    const struct bladerf_rf_event *event, uint32_t channel_flags);
void bladerf2_rx_format_unsupported(struct bladerf *dev,
                                    bladerf_format format,
                                    bool deduplicate);
void bladerf2_rx_layout_unsupported(struct bladerf *dev,
                                    bladerf_channel_layout layout,
                                    bool active_requirement_context);
void bladerf2_rx_data_withheld(struct bladerf *dev, uint32_t reason);
uint32_t bladerf2_rx_current_transition_channel_event_flags(
    struct bladerf2_board_data *board_data);
uint32_t bladerf2_rx_invalidation_channel_event_flags(
    struct bladerf2_board_data *board_data, bladerf_channel channel,
    uint32_t reason);
void bladerf2_rx_data_withheld_at(struct bladerf *dev, uint32_t reason,
                                  uint8_t epoch_id,
                                  uint64_t fpga_timestamp,
                                  bool fpga_timestamp_valid);
void bladerf2_rx_data_withheld_reset(struct bladerf *dev);
/* Caller holds rx_async_epoch_lock; a certified data packet ended a withheld
 * interval, so subsequent faults must be published as a new interval. */
void bladerf2_rx_data_rearm_notifications_locked(
    struct bladerf2_board_data *board_data);
/* Caller holds rx_async_epoch_lock. Snapshot-backed event publication must
 * not depend on the bounded history ring retaining RX_EPOCH_VALID. */
void bladerf2_rx_data_note_first_packet_locked(
    struct bladerf2_board_data *board_data,
    const struct bladerf_metadata *metadata,
    bladerf_channel_layout layout);
void bladerf2_rx_data_note_first_packet_at_locked(
    struct bladerf2_board_data *board_data,
    const struct bladerf_metadata *metadata,
    bladerf_channel_layout layout, uint64_t admission_monotonic_ns);
uint32_t bladerf2_rx_sync_data_admission_reason_locked(
    struct bladerf2_board_data *board_data,
    const struct bladerf_metadata *metadata,
    bladerf_channel_layout layout, uint64_t *admission_monotonic_ns);
void bladerf2_rx_async_timestamp_discontinuity(
    struct bladerf *dev, uint8_t expected_epoch_id,
    uint64_t first_unvalidated_timestamp);
void bladerf2_rx_transition_spi_observe(struct bladerf *dev, bool begin,
                                        int status);
void bladerf2_rx_transition_spi_observe_rollback(struct bladerf *dev,
                                                 uint32_t write_count);
#ifdef BLADERF_ENABLE_TEST_SPI_FAULT_INJECTION
int bladerf2_rx_transition_spi_test_should_fail(struct bladerf *dev);
#endif

struct bladerf_rfic_status_register {
    bool rfic_initialized;
    size_t write_queue_length;
    /* Last _rfic_initialize progress marker reported by NIOS. This is useful
     * when INIT retires but fails; it cannot be read if NIOS stops servicing
     * control requests entirely. */
    uint8_t init_stage;
    /* Distinguishes a retired command result from the queue-reset sentinel. */
    bool last_write_result_valid;
    uint32_t last_write_sequence;
    /* Result of the last command the NIOS write queue retired. The firmware
     * reports it in WQSUCCESS; result_valid proves at least one command
     * retired since reset, so the 0xFF reset sentinel cannot look successful. */
    bool last_write_success;
    bool active_command_valid;
    uint8_t active_command;
    uint8_t active_channel;
    uint8_t active_state;
};


/******************************************************************************/
/* Externs */
/******************************************************************************/

extern AD9361_InitParam bladerf2_rfic_init_params;
extern AD9361_InitParam bladerf2_rfic_init_params_fastagc_burst;
extern AD9361_RXFIRConfig bladerf2_rfic_rx_fir_config;
extern AD9361_TXFIRConfig bladerf2_rfic_tx_fir_config;
extern AD9361_RXFIRConfig bladerf2_rfic_rx_fir_config_dec2;
extern AD9361_TXFIRConfig bladerf2_rfic_tx_fir_config_int2;
extern AD9361_RXFIRConfig bladerf2_rfic_rx_fir_config_dec4;
extern AD9361_TXFIRConfig bladerf2_rfic_tx_fir_config_int4;
extern const float ina219_r_shunt;


/******************************************************************************/
/* Constants */
/******************************************************************************/

extern char const *bladerf2_state_to_string[4];


/******************************************************************************/
/* Macros */
/******************************************************************************/

/* Macro for logging and returning an error status. This should be used for
 * errors defined in the \ref RETCODES list. */
#define RETURN_ERROR_STATUS(_what, _status)                   \
    do {                                                      \
        log_error("%s: %s failed: %s\n", __FUNCTION__, _what, \
                  bladerf_strerror(_status));                 \
        return _status;                                       \
    } while (0)

/* Macro for converting, logging, and returning libad9361 error codes. */
#define RETURN_ERROR_AD9361(_what, _status)                           \
    do {                                                              \
        RETURN_ERROR_STATUS(_what, errno_ad9361_to_bladerf(_status)); \
    } while (0)

/* Macro for logging and returning ::BLADERF_ERR_INVAL */
#define RETURN_INVAL_ARG(_what, _arg, _why)                               \
    do {                                                                  \
        log_error("%s: %s '%s' invalid: %s\n", __FUNCTION__, _what, #_arg, \
                  _why);                                                  \
        return BLADERF_ERR_INVAL;                                         \
    } while (0)

#define RETURN_INVAL(_what, _why)                                     \
    do {                                                              \
        log_error("%s: %s invalid: %s\n", __FUNCTION__, _what, _why); \
        return BLADERF_ERR_INVAL;                                     \
    } while (0)

/**
 * @brief   Null test for multiple variables
 *
 * @param   ...  The variables to check
 *
 * @return  RETURN_INVAL if any var is null, continues otherwise
 */
#define NULL_CHECK(...) \
    do { \
        void *_ptrs[] = { (void*)__VA_ARGS__ }; \
        const char *_names[] = { #__VA_ARGS__ }; \
        for (size_t _i = 0; _i < sizeof(_ptrs)/sizeof(_ptrs[0]); _i++) { \
            if (NULL == _ptrs[_i]) { \
                RETURN_INVAL(_names[_i], "is null"); \
            } \
        } \
    } while (0)

/**
 * @brief   Null test, with mutex unlock on failure
 *
 * @param   _var  The variable to check
 *
 * @return  RETURN_INVAL if _var is null, continues otherwise
 */
#define NULL_CHECK_LOCKED(_var)             \
    do {                                    \
        NULL_CHECK(dev);                    \
                                            \
        if (NULL == _var) {                 \
            MUTEX_UNLOCK(__lock);           \
            RETURN_INVAL(#_var, "is null"); \
        }                                   \
    } while (0)

/**
 * @brief   Board state check
 *
 * @param   _state  Minimum sufficient board state
 *
 * @return  BLADERF_ERR_NOT_INIT if board's state is less than _state, continues
 *          otherwise
 */
#define CHECK_BOARD_STATE(_state)                                         \
    do {                                                                  \
        NULL_CHECK(dev);                                                  \
        NULL_CHECK(dev->board);                                           \
                                                                          \
        struct bladerf2_board_data *_bd = dev->board_data;                \
                                                                          \
        if (_bd->state < _state) {                                        \
            log_error("%s: Board state insufficient for operation "       \
                      "(current \"%s\", requires \"%s\").\n",             \
                      __FUNCTION__, bladerf2_state_to_string[_bd->state], \
                      bladerf2_state_to_string[_state]);                  \
                                                                          \
            return BLADERF_ERR_NOT_INIT;                                  \
        }                                                                 \
    } while (0)

/**
 * @brief   Test if board is a bladeRF 2
 *
 * @param   _dev  Device handle
 *
 * @return  BLADERF_ERR_UNSUPPORTED if board is not a bladeRF 2, continues
 *          otherwise
 */
#define CHECK_BOARD_IS_BLADERF2(_dev)                                        \
    do {                                                                     \
        NULL_CHECK(_dev);                                                    \
        NULL_CHECK(_dev->board);                                             \
                                                                             \
        if (_dev->board != &bladerf2_board_fns) {                            \
            log_error("%s: Board type \"%s\" not supported\n", __FUNCTION__, \
                      _dev->board->name);                                    \
            return BLADERF_ERR_UNSUPPORTED;                                  \
        }                                                                    \
    } while (0)

/**
 * @brief   Call a function and return early if it fails
 *
 * @param   _fn   The function
 *
 * @return  function return value if less than zero; continues otherwise
 */
#define CHECK_STATUS(_fn)                  \
    do {                                   \
        int _s = _fn;                      \
        if (_s < 0) {                      \
            RETURN_ERROR_STATUS(#_fn, _s); \
        }                                  \
    } while (0)

/**
 * @brief   Call a function and goto error if it fails
 *
 * @param   _fn   The function
 *
 * @note    `int status` must be declared in the including scope
 */
#define CHECK_STATUS_GOTO(_fn)                             \
    do {                                                   \
        status = _fn;                                      \
        if (status < 0) {                                  \
            log_error("%s: %i failed: %s\n", #_fn, status, \
                      bladerf_strerror(status));           \
            goto error;                                    \
        }                                                  \
    } while (0)

/**
 * @brief   Call a function and, if it fails, unlock the mutex and return
 *
 * @param   _fn   The function
 *
 * @return  function return value if less than zero; continues otherwise
 */
#define CHECK_STATUS_LOCKED(_fn)           \
    do {                                   \
        int _s = _fn;                      \
        if (_s < 0) {                      \
            MUTEX_UNLOCK(__lock);          \
            RETURN_ERROR_STATUS(#_fn, _s); \
        }                                  \
    } while (0)

/**
 * @brief   Call a function and return early if it fails, with error translation
 *          from AD936x to bladeRF return codes
 *
 * @param   _fn   The function
 *
 * @return  function return value if less than zero; continues otherwise
 */
#define CHECK_AD936X(_fn)                  \
    do {                                   \
        int _s = _fn;                      \
        if (_s < 0) {                      \
            RETURN_ERROR_AD9361(#_fn, _s); \
        }                                  \
    } while (0)

/**
 * @brief   Call a function and, if it fails, unlock the mutex and return, with
 *          error translation from AD936x to bladeRF return codes
 *
 * @param   _fn   The function
 *
 * @return  function return value if less than zero; continues otherwise
 */
#define CHECK_AD936X_LOCKED(_fn)           \
    do {                                   \
        int _s = _fn;                      \
        if (_s < 0) {                      \
            MUTEX_UNLOCK(__lock);          \
            RETURN_ERROR_AD9361(#_fn, _s); \
        }                                  \
    } while (0)

/**
 * @brief   Execute command block, conditional to _mode
 *
 * @param   _dev     Device handle
 * @param   _mode    Command mode
 * @param   _thing   Block to do if it happens
 */
#define IF_COMMAND_MODE(_dev, _mode, _thing)               \
    do {                                                   \
        NULL_CHECK(_dev);                                  \
        NULL_CHECK(_dev->board_data);                      \
                                                           \
        struct bladerf2_board_data *bd = _dev->board_data; \
                                                           \
        if (bd->rfic->command_mode == _mode) {             \
            _thing;                                        \
        };                                                 \
    } while (0)


/******************************************************************************/
/* Functions */
/******************************************************************************/

/**
 * Perform the neccessary device configuration for the specified format
 * (e.g., enabling/disabling timestamp support), first checking that the
 * requested format would not conflict with the other stream direction.
 *
 * @param           dev     Device handle
 * @param[in]       dir     Direction that is currently being configured
 * @param[in]       format  Format the channel is being configured for
 *
 * @return 0 on success, BLADERF_ERR_* on failure
 */
int perform_format_config(struct bladerf *dev,
                          bladerf_direction dir,
                          bladerf_format format);

/**
 * Deconfigure and update any state pertaining what a format that a stream
 * direction is no longer using.
 *
 * @param       dev     Device handle
 * @param[in]   dir     Direction that is currently being deconfigured
 *
 * @return 0 on success, BLADERF_ERR_* on failure
 */
int perform_format_deconfig(struct bladerf *dev, bladerf_direction dir);

bool is_valid_fpga_size(struct bladerf *dev,
                        bladerf_fpga_size fpga,
                        size_t len);

bool is_valid_fw_size(size_t len);

bladerf_tuning_mode default_tuning_mode(struct bladerf *dev);

bool check_total_sample_rate(struct bladerf *dev);

bool does_rffe_dir_have_enabled_ch(uint32_t reg, bladerf_direction dir);

int get_gain_offset(struct bladerf *dev, bladerf_channel ch, float *offset);

int bladerf2_rx_epoch_admission_prepare(
    struct bladerf2_board_data *board_data,
    const struct bladerf_rf_event *epoch_event, uint64_t deadline_ns,
    bool *admission_lock_held);
void bladerf2_rx_epoch_admission_finish(
    struct bladerf2_board_data *board_data, bool *admission_lock_held);

/* Finalize TX quadrature calibration and disconnect the TX RFFE path if the
 * calibration fails, preserving the failure instead of exposing stale TX. */
int bladerf2_tx_quad_calibration_finalize(struct bladerf *dev);
/* The LO part of bladerf2_quick_tune_readback(): reads only, so a failure
 * leaves no RF state behind and the same readback may be repeated. */
int bladerf2_quick_tune_lo_readback(
    struct bladerf *dev, bladerf_channel ch, uint16_t nios_profile,
    uint8_t profile,
    bladerf_frequency expected_frequency,
    bladerf_frequency *readback_frequency);
int bladerf2_quick_tune_readback(
    struct bladerf *dev, bladerf_channel ch, uint16_t nios_profile,
    uint8_t profile,
    bladerf_frequency expected_frequency,
    bladerf_frequency *readback_frequency);

#endif  // BLADERF2_COMMON_H_
