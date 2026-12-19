/*
 * This file is part of the bladeRF project:
 *   http://www.github.com/nuand/bladeRF
 *
 * Copyright (C) 2017 Nuand LLC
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

#ifndef BOARD_BOARD_H_
#define BOARD_BOARD_H_

#include <stdint.h>

#include <libbladeRF.h>

#include "host_config.h"
#include "thread.h"

#include "backend/backend.h"

/* Device capabilities are stored in a 64-bit mask.
 *
 * FPGA-oriented capabilities start at bit 0.
 * FX3-oriented capabilities start at bit 24.
 * Other/mixed capabilities start at bit 48.
 */

/**
 * Prior to FPGA 0.0.4, the DAC register were located at a different address
 */
#define BLADERF_CAP_UPDATED_DAC_ADDR (1 << 0)

/**
 * FPGA version 0.0.5 introduced XB-200 support
 */
#define BLADERF_CAP_XB200 (1 << 1)

/**
 * FPGA version 0.1.0 introduced timestamp support
 */
#define BLADERF_CAP_TIMESTAMPS (1 << 2)

/**
 * FPGA v0.2.0 introduced scheduled retune support on the bladeRF 1, and FPGA
 * v0.10.0 introduced it on the bladeRF 2.
 */
#define BLADERF_CAP_SCHEDULED_RETUNE (1 << 3)

/**
 * FPGA version 0.3.0 introduced new packet handler formats that pack
 * operations into a single requests.
 */
#define BLADERF_CAP_PKT_HANDLER_FMT (1 << 4)

/**
 * A bug fix in FPGA version 0.3.2 allowed support for reading back
 * the current VCTCXO trim dac value.
 */
#define BLADERF_CAP_VCTCXO_TRIMDAC_READ (1 << 5)

/**
 * FPGA v0.4.0 introduced the ability to write LMS6002D TX/RX PLL
 * NINT & NFRAC regiters atomically.
 */
#define BLADERF_CAP_ATOMIC_NINT_NFRAC_WRITE (1 << 6)

/**
 * FPGA v0.4.1 fixed an issue with masked writes to the expansion GPIO
 * and expansion GPIO direction registers.
 *
 * To help users avoid getting bitten by this bug, we'll mark this
 * as a capability and disallow masked writes unless an FPGA with the
 * fix is being used.
 */
#define BLADERF_CAP_MASKED_XBIO_WRITE (1 << 7)

/**
 * FPGA v0.5.0 introduces the ability to tame the VCTCXO via a 1 pps or 10 MHz
 * input source on the mini expansion header.
 */
#define BLADERF_CAP_VCTCXO_TAMING_MODE (1 << 8)

/**
 * FPGA v0.6.0 introduced trx synchronization trigger via J71-4
 */
#define BLADERF_CAP_TRX_SYNC_TRIG (1 << 9)

/**
 * FPGA v0.7.0 introduced AGC DC correction Look-Up-Table
 */
#define BLADERF_CAP_AGC_DC_LUT (1 << 10)

/**
 * FPGA v0.2.0 introduced NIOS-based tuning support on the bladeRF 1, and FPGA
 * v0.10.1 introduced it on the bladeRF 2.
 */
#define BLADERF_CAP_FPGA_TUNING (1 << 11)

/**
 * FPGA v0.12.0 introduces the packet meta format, allowing for variable length
 * packets, with core target IDs.
 */
#define BLADERF_CAP_FPGA_PACKET_META (1 << 12)

/**
 * Firmware 1.7.1 introduced firmware-based loopback
 */
#define BLADERF_CAP_FW_LOOPBACK (((uint64_t)1) << 32)

/**
 * FX3 firmware version 1.8.0 introduced the ability to query when the
 * device has become ready for use by the host.  This was done to avoid
 * opening and attempting to use the device while flash-based FPGA autoloading
 * was occurring.
 */
#define BLADERF_CAP_QUERY_DEVICE_READY (((uint64_t)1) << 33)

/**
 * FX3 firmware v1.9.0 introduced a vendor request by which firmware log
 * events could be retrieved.
 */
#define BLADERF_CAP_READ_FW_LOG_ENTRY (((uint64_t)1) << 34)

/**
 * FX3 firmware v2.1.0 introduced support for bladeRF 2
 */
#define BLADERF_CAP_FW_SUPPORTS_BLADERF2 (((uint64_t)1) << 35)

/**
 * FX3 firmware v2.3.0 introduced support for reporting the SPI Flash
 * manufacturer ID and device ID.
 */
#define BLADERF_CAP_FW_FLASH_ID (((uint64_t)1) << 36)

/**
 * FX3 firmware v2.3.1 introduced support for querying the source of the
 * currently-configured FPGA (e.g. flash autoload, host, etc)
 */
#define BLADERF_CAP_FW_FPGA_SOURCE (((uint64_t)1) << 37)

/**
 * FX3 firmware v2.4.0 introduced support for short packets.
 */
#define BLADERF_CAP_FW_SHORT_PACKET (((uint64_t)1) << 38)

/**
 * FPGA v0.15.0 introduces support for 8bit mode.
 */
#define BLADERF_CAP_FPGA_8BIT_SAMPLES (((uint64_t)1) << 39)

/**
 * FPGA v0.17.0 reports whether an RFIC write-queue result belongs to a
 * command retired since the queue was reset.
 */
#define BLADERF_CAP_RFIC_WQ_RESULT_VALID (((uint64_t)1) << 40)

/** FPGA v0.18.0 reports the active RFIC queue-head command. */
#define BLADERF_CAP_RFIC_WQ_ACTIVE (((uint64_t)1) << 41)

/** FPGA v0.19.0 reports cooperative RFIC callback progress. */
#define BLADERF_CAP_RFIC_PROGRESS (((uint64_t)1) << 42)
#define BLADERF_CAP_RFIC_RESULT_ACK (((uint64_t)1) << 43)
#define BLADERF_CAP_RFIC_BUSY_RESPONSE (((uint64_t)1) << 44)
#define BLADERF_CAP_RETUNE2_FAILURE_RECORDS (((uint64_t)1) << 45)
#define BLADERF_CAP_RETUNE2_REQUEST_TOKEN   (((uint64_t)1) << 46)
#define BLADERF_CAP_RFIC_RESULT_DETAIL      (((uint64_t)1) << 47)
/** FPGA v0.31.0 reads and writes NIOS fastlock profile cache slots. */
#define BLADERF_CAP_FASTLOCK_PROFILE_UPLOAD (((uint64_t)1) << 48)
/** FPGA v0.32.0 retune2 success records carry the post-recall timestamp
 * and RFPLL lock bit. */
#define BLADERF_CAP_RETUNE2_EXECUTION_RECORD (((uint64_t)1) << 49)
/** FPGA v0.33.0 retune2 success records carry the synthesizer bytes of the
 * recalled AD9361 fastlock slot (16x64 record word 3). */
#define BLADERF_CAP_RETUNE2_SYNTH_RECORD (((uint64_t)1) << 50)
/** FPGA v0.34.0 NIOS RFDC history treats AD9361 inputs B and C as one
 * shared result bank, so a successful NIOS FREQUENCY/ENABLE certifies RFDC
 * residency for the selected input (FPGA-tuning RX transitions). */
#define BLADERF_CAP_NIOS_RFDC_SHARED_BANK (((uint64_t)1) << 51)
/** FPGA v0.35.0 NIOS boot nonce (8x32 BOOT_NONCE): detects a NIOS reboot,
 * including FPGA reconfiguration, under a pending tagged RFIC command. */
#define BLADERF_CAP_NIOS_BOOT_NONCE (((uint64_t)1) << 52)
/** FPGA v0.36.0 RX retune2 requests carry a gain-table byte: NIOS loads the
 * AD9361 RX gain table of the LO region before the recall and reports the
 * loaded region in the success record. */
#define BLADERF_CAP_RETUNE2_GAIN_TABLE (((uint64_t)1) << 53)

/**
 * Max number of gain calibration tables associated to max number of channels
 */
#define NUM_GAIN_CAL_TBLS 4

struct bladerf {
    /* Handle lock - to ensure atomic access to control and configuration
     * operations */
    MUTEX lock;

    /* Identifying information */
    struct bladerf_devinfo ident;

    /* Backend-specific implementations */
    const struct backend_fns *backend;

    /* Backend's private data */
    void *backend_data;

    /* Board-specific implementations */
    const struct board_fns *board;

    /* Flash architecture */
    struct bladerf_flash_arch *flash_arch;

    /* Board's private data */
    void *board_data;

    /* Host-observed timing for the most recent NIOS RETUNE2 transaction.
     * Written by nios_access() and snapshotted by the serialized RX
     * transition path; timestamps are CLOCK_MONOTONIC nanoseconds. */
    struct {
        uint64_t request_begin_ns;
        uint64_t usb_out_done_ns;
        uint64_t response_done_ns;
        uint64_t device_duration_ticks;
        uint32_t device_profile_load_ticks;
        uint32_t device_gain_table_ticks;
        uint32_t device_pll_ticks;
        uint32_t device_other_ticks;
        uint32_t device_gain_loader_active_ticks;
        uint32_t device_gain_loader_gap_ticks;
        uint32_t device_gain_loader_spi_command_us;
        uint32_t device_gain_loader_arbiter_us;
        uint8_t device_timing_valid_mask;
        uint8_t device_failure_stage;
        int status;
        bool valid;
        bool device_duration_valid;
        bool retune2_terminal_unknown;
    } nios_retune_trace;

    /* XB attached */
    bladerf_xb xb;

    /* XB's private data */
    void *xb_data;

    /* Enabled feature */
    bladerf_feature feature;

    /* Calibration */
    struct bladerf_gain_cal_tbl gain_tbls[NUM_GAIN_CAL_TBLS];
};

struct board_fns {
    /* Board is compatible with backend */
    bool (*matches)(struct bladerf *dev);

    /* Open/close */
    int (*open)(struct bladerf *dev, struct bladerf_devinfo *devinfo);
    /* Stop background workers that may need dev->lock before close takes it. */
    void (*pre_close)(struct bladerf *dev);
    void (*close)(struct bladerf *dev);

    /* Properties */
    bladerf_dev_speed (*device_speed)(struct bladerf *dev);
    int (*get_serial)(struct bladerf *dev, char *serial);
    int (*get_fpga_size)(struct bladerf *dev, bladerf_fpga_size *size);
    int (*get_fpga_bytes)(struct bladerf *dev, size_t *size);
    int (*get_flash_size)(struct bladerf *dev, uint32_t *size, bool *is_guess);
    int (*is_fpga_configured)(struct bladerf *dev);
    int (*get_fpga_source)(struct bladerf *dev, bladerf_fpga_source *source);
    uint64_t (*get_capabilities)(struct bladerf *dev);
    size_t (*get_channel_count)(struct bladerf *dev, bladerf_direction dir);

    /* Versions */
    int (*get_fpga_version)(struct bladerf *dev,
                            struct bladerf_version *version);
    int (*get_fw_version)(struct bladerf *dev, struct bladerf_version *version);

    /* Gain */
    int (*set_gain)(struct bladerf *dev, bladerf_channel ch, bladerf_gain gain);
    int (*get_gain)(struct bladerf *dev,
                    bladerf_channel ch,
                    bladerf_gain *gain);
    int (*set_gain_mode)(struct bladerf *dev,
                         bladerf_channel ch,
                         bladerf_gain_mode mode);
    int (*get_gain_mode)(struct bladerf *dev,
                         bladerf_channel ch,
                         bladerf_gain_mode *mode);
    int (*get_gain_modes)(struct bladerf *dev,
                          bladerf_channel ch,
                          const struct bladerf_gain_modes **modes);
    int (*get_gain_range)(struct bladerf *dev,
                          bladerf_channel ch,
                          const struct bladerf_range **range);
    int (*set_gain_stage)(struct bladerf *dev,
                          bladerf_channel ch,
                          const char *stage,
                          bladerf_gain gain);
    int (*get_gain_stage)(struct bladerf *dev,
                          bladerf_channel ch,
                          const char *stage,
                          bladerf_gain *gain);
    int (*get_gain_stage_range)(struct bladerf *dev,
                                bladerf_channel ch,
                                const char *stage,
                                const struct bladerf_range **range);
    int (*get_gain_stages)(struct bladerf *dev,
                           bladerf_channel ch,
                           const char **stages,
                           size_t count);

    /* Sample Rate */
    int (*set_sample_rate)(struct bladerf *dev,
                           bladerf_channel ch,
                           bladerf_sample_rate rate,
                           bladerf_sample_rate *actual);
    int (*set_rational_sample_rate)(struct bladerf *dev,
                                    bladerf_channel ch,
                                    struct bladerf_rational_rate *rate,
                                    struct bladerf_rational_rate *actual);
    int (*get_sample_rate)(struct bladerf *dev,
                           bladerf_channel ch,
                           bladerf_sample_rate *rate);
    int (*get_sample_rate_range)(struct bladerf *dev,
                                 bladerf_channel ch,
                                 const struct bladerf_range **range);
    int (*get_rational_sample_rate)(struct bladerf *dev,
                                    bladerf_channel ch,
                                    struct bladerf_rational_rate *rate);

    /* Bandwidth */
    int (*set_bandwidth)(struct bladerf *dev,
                         bladerf_channel ch,
                         bladerf_bandwidth bandwidth,
                         bladerf_bandwidth *actual);
    int (*get_bandwidth)(struct bladerf *dev,
                         bladerf_channel ch,
                         bladerf_bandwidth *bandwidth);
    int (*get_bandwidth_range)(struct bladerf *dev,
                               bladerf_channel ch,
                               const struct bladerf_range **range);

    /* Frequency */
    int (*get_frequency)(struct bladerf *dev,
                         bladerf_channel ch,
                         bladerf_frequency *frequency);
    int (*set_frequency)(struct bladerf *dev,
                         bladerf_channel ch,
                         bladerf_frequency frequency);
    /* Low-level RFIC register write for a caller that already owns the RF
     * configuration reservation and device mutex. */
    int (*set_rfic_register_reserved)(struct bladerf *dev,
                                      uint16_t address, uint8_t value);
    /* Revoke certified RX data before legacy RF reconfiguration and report
     * the exact public BLADERF_RF_INVALIDATE_* reason to observers. */
    int (*invalidate_rx_data)(struct bladerf *dev, bladerf_channel ch,
                              uint32_t reason);
    /* Revoke TX RF validity before a legacy control changes the TX RF path. */
    int (*tx_config_change_begin)(struct bladerf *dev);
    /* Unconditionally revoke TX admission before reset/bootloader teardown.
     * Unlike a normal config fence, this must remain usable while TX recovery
     * is blocked so destructive recovery controls cannot deadlock. */
    int (*tx_device_shutdown_begin)(struct bladerf *dev);
    /* Release the RF-configuration reservation acquired by
     * invalidate_rx_data after the legacy setter has fully returned. */
    void (*rx_reconfigure_complete)(struct bladerf *dev,
                                    bladerf_channel ch);
    /* Revoke TX frequency validity around an ordinary host LO write and
     * publish a candidate readback for the RFIC monitor to certify. */
    int (*tx_frequency_reconfigure_begin)(struct bladerf *dev,
                                          bladerf_channel ch,
                                          bladerf_frequency target_hz);
    void (*tx_frequency_reconfigure_complete)(struct bladerf *dev,
                                             bladerf_channel ch,
                                             bladerf_frequency target_hz,
                                             int tune_status);
    /* Block until the monitor has certified the TX stream for the current
     * link epoch, the certificate is known lost, or the wait times out. Must
     * be called without dev->lock: the monitor takes it to certify. */
    int (*tx_wait_for_validity)(struct bladerf *dev);
    /* Report an RX discontinuity surfaced by sync metadata or an async USB
     * transfer (short transfer / overflow). */
    void (*rx_stream_overrun)(struct bladerf *dev, uint32_t source_flags,
                              uint8_t epoch_id, uint64_t fpga_timestamp,
                              bool fpga_timestamp_valid);
    /* Async USB callbacks cannot acquire dev->lock: RF setters may hold it
     * while awaiting USB progress. Boards may provide a lock-safe writer. */
    void (*rx_async_stream_overrun)(struct bladerf *dev);
    /* Sync RX worker callbacks also cannot acquire dev->lock. Publish a
     * coalesced worker queue/reorder fault immediately with its source bits. */
    void (*rx_worker_stream_overrun)(struct bladerf *dev,
                                     uint32_t source_flags);
    /* Report RX IQ deliberately withheld by either the asynchronous transfer
     * validator or the synchronous META epoch parser. */
    void (*rx_data_withheld)(struct bladerf *dev, uint32_t reason);
    /* Sync META parsing knows the FPGA timestamp where rejected data begins.
     * It may publish immediately while sync/ring locks are held when no valid
     * prefix is pending, so implementations must not acquire dev/sync locks. */
    void (*rx_data_withheld_at)(struct bladerf *dev, uint32_t reason,
                                uint8_t epoch_id, uint64_t fpga_timestamp,
                                bool fpga_timestamp_valid);
    /* A successful sync META read may contain host-visible epoch samples
     * before a later discontinuity in the same request. Report those samples
     * before dispatching the discontinuity notifications. */
    void (*rx_sync_data_valid)(struct bladerf *dev,
                               const struct bladerf_metadata *metadata,
                               bladerf_channel_layout layout,
                               uint64_t admission_monotonic_ns);
    /* Called before sync META samples are copied to the application. Returns
     * zero to admit, or a BLADERF_RF_WITHHELD_* reason to reject. */
    uint32_t (*rx_sync_data_admission_reason)(
        struct bladerf *dev, bladerf_channel_layout layout,
        uint8_t epoch_id, uint64_t timestamp, unsigned int samples,
        uint64_t *admission_monotonic_ns);
    /* Return whether an asynchronous RX META buffer belongs to the current
     * certified epoch. On success, populate callback metadata with the
     * validated first timestamp and epoch ID. NULL preserves legacy,
     * unfiltered behavior. */
    bool (*rx_async_buffer_valid)(struct bladerf *dev,
                                  bladerf_channel_layout layout,
                                  bladerf_format format,
                                  const void *buffer, size_t length,
                                  struct bladerf_metadata *metadata);
    /* Return false after native TX validity has been revoked so async TX
     * callbacks cannot continue re-queuing caller buffers. */
    bool (*tx_async_buffer_valid)(struct bladerf *dev);
    /* Non-blocking TX certificate query used by non-blocking host submits. */
    bool (*tx_async_buffer_valid_now)(struct bladerf *dev);
    /* Validate scheduled timestamps after a blocking RFIC/gate-validity wait.
     * Called with stream->lock released. */
    int (*tx_async_buffer_timestamp_check)(
        struct bladerf *dev, bladerf_format format,
        const struct bladerf_metadata *metadata,
        const void *buffer, size_t length);
    /* Snapshot the TX admission generation for revalidation after a backend
     * waits for transfer capacity. */
    uint64_t (*tx_async_buffer_generation)(struct bladerf *dev);
    /* Linearize TX transfer admission against RF fault revocation. A lease is
     * held from the backend's final pre-submit point through completion
     * callback retirement; wait_tx_async_idle drains those leases without
     * canceling partial transfers. */
    int (*tx_async_submit_lease_acquire)(struct bladerf *dev,
                                         uint64_t admission_generation);
    void (*tx_async_submit_lease_release)(struct bladerf *dev);
    int (*wait_tx_async_idle)(struct bladerf *dev, unsigned int timeout_ms);
    /* Called only after the backend accepted a TX buffer for submission. */
    void (*tx_async_buffer_submitted)(struct bladerf *dev,
                                      uint64_t admission_generation);
    /* Revoke TX transport validity after a terminal asynchronous stream error.
     * Called without dev->lock, including from USB callbacks. */
    void (*tx_async_transport_failure)(struct bladerf *dev, int error_code);
    int (*get_frequency_range)(struct bladerf *dev,
                               bladerf_channel ch,
                               const struct bladerf_range **range);
    int (*select_band)(struct bladerf *dev,
                       bladerf_channel ch,
                       bladerf_frequency frequency);

    /* RF Ports */
    int (*set_rf_port)(struct bladerf *dev,
                       bladerf_channel ch,
                       const char *port);
    int (*get_rf_port)(struct bladerf *dev,
                       bladerf_channel ch,
                       const char **port);
    int (*get_rf_ports)(struct bladerf *dev,
                        bladerf_channel ch,
                        const char **ports,
                        unsigned int count);

    /* Scheduled Tuning */
    int (*get_quick_tune)(struct bladerf *dev,
                          bladerf_channel ch,
                          struct bladerf_quick_tune *quick_tune);
    int (*free_quick_tune)(struct bladerf *dev,
                           bladerf_channel ch,
                           const struct bladerf_quick_tune *quick_tune);
    int (*reset_quick_tunes)(struct bladerf *dev, bladerf_channel ch);
    int (*schedule_retune)(struct bladerf *dev,
                           bladerf_channel ch,
                           bladerf_timestamp timestamp,
                           bladerf_frequency frequency,
                           struct bladerf_quick_tune *quick_tune);
    int (*cancel_scheduled_retunes)(struct bladerf *dev, bladerf_channel ch);
    int (*get_quick_tune_profile)(struct bladerf *dev,
                                  bladerf_channel ch,
                                  const struct bladerf_quick_tune *quick_tune,
                                  uint8_t *profile);
    int (*load_quick_tune_profile)(struct bladerf *dev,
                                   bladerf_channel ch,
                                   const uint8_t *profile,
                                   uint16_t nios_slot,
                                   struct bladerf_quick_tune *quick_tune);
    bool (*rx_sweep_active)(struct bladerf *dev, bladerf_channel ch);
    int (*rx_sweep_begin)(struct bladerf *dev, bladerf_channel ch,
                          uint64_t settle_samples);
    int (*rx_sweep_schedule)(struct bladerf *dev, bladerf_channel ch,
                             bladerf_timestamp timestamp,
                             bladerf_frequency frequency,
                             const struct bladerf_quick_tune *quick_tune,
                             uint32_t *sequence);
    int (*rx_sweep_completions)(struct bladerf *dev, bladerf_channel ch,
                                struct bladerf_rx_sweep_record *records,
                                unsigned int max_records,
                                unsigned int *count);
    int (*rx_sweep_end)(struct bladerf *dev, bladerf_channel ch);

    /* DC/Phase/Gain Correction */
    int (*get_correction)(struct bladerf *dev,
                          bladerf_channel ch,
                          bladerf_correction corr,
                          int16_t *value);
    int (*set_correction)(struct bladerf *dev,
                          bladerf_channel ch,
                          bladerf_correction corr,
                          int16_t value);

    /* Trigger */
    int (*trigger_init)(struct bladerf *dev,
                        bladerf_channel ch,
                        bladerf_trigger_signal signal,
                        struct bladerf_trigger *trigger);
    int (*trigger_arm)(struct bladerf *dev,
                       const struct bladerf_trigger *trigger,
                       bool arm,
                       uint64_t resv1,
                       uint64_t resv2);
    int (*trigger_fire)(struct bladerf *dev,
                        const struct bladerf_trigger *trigger);
    int (*trigger_state)(struct bladerf *dev,
                         const struct bladerf_trigger *trigger,
                         bool *is_armed,
                         bool *has_fired,
                         bool *fire_requested,
                         uint64_t *resv1,
                         uint64_t *resv2);

    /* Streaming */
    int (*enable_module)(struct bladerf *dev, bladerf_channel ch, bool enable);
    int (*init_stream)(struct bladerf_stream **stream,
                       struct bladerf *dev,
                       bladerf_stream_cb callback,
                       void ***buffers,
                       size_t num_buffers,
                       bladerf_format format,
                       size_t samples_per_buffer,
                       size_t num_transfers,
                       void *user_data);
    int (*stream)(struct bladerf_stream *stream, bladerf_channel_layout layout);
    int (*submit_stream_buffer)(struct bladerf_stream *stream,
                                void *buffer,
                                unsigned int timeout_ms,
                                bool nonblock);
    void (*deinit_stream)(struct bladerf_stream *stream);
    int (*set_stream_timeout)(struct bladerf *dev,
                              bladerf_direction dir,
                              unsigned int timeout);
    int (*get_stream_timeout)(struct bladerf *dev,
                              bladerf_direction dir,
                              unsigned int *timeout);
    /* Reject invalid sync layouts before generic reconfiguration invalidates
     * a currently certified RX data epoch. */
    int (*sync_config_validate)(struct bladerf *dev,
                                bladerf_channel_layout layout,
                                bladerf_format format);
    int (*sync_config)(struct bladerf *dev,
                       bladerf_channel_layout layout,
                       bladerf_format format,
                       unsigned int num_buffers,
                       unsigned int buffer_size,
                       unsigned int num_transfers,
                       unsigned int stream_timeout);
    int (*sync_tx)(struct bladerf *dev,
                   const void *samples,
                   unsigned int num_samples,
                   struct bladerf_metadata *metadata,
                   unsigned int timeout_ms);
    int (*sync_rx)(struct bladerf *dev,
                   void *samples,
                   unsigned int num_samples,
                   struct bladerf_metadata *metadata,
                   unsigned int timeout_ms);
    int (*sync_rx_discard)(struct bladerf *dev,
                           unsigned int num_samples,
                           struct bladerf_metadata *metadata,
                           unsigned int timeout_ms);
    int (*get_timestamp)(struct bladerf *dev,
                         bladerf_direction dir,
                         bladerf_timestamp *timestamp);
    /* Samples the fabric itself dropped. Distinct from
     * BLADERF_META_STATUS_OVERRUN, which is computed on the host from USB
     * queue state and cannot see a loss the fabric absorbed alone. */
    int (*get_loss_event_count)(struct bladerf *dev,
                                 bladerf_direction dir,
                                 uint64_t *count);

    /* FPGA/Firmware Loading/Flashing */
    int (*load_fpga)(struct bladerf *dev, const uint8_t *buf, size_t length);
    int (*flash_fpga)(struct bladerf *dev, const uint8_t *buf, size_t length);
    int (*erase_stored_fpga)(struct bladerf *dev);
    int (*flash_firmware)(struct bladerf *dev,
                          const uint8_t *buf,
                          size_t length);
    int (*device_reset)(struct bladerf *dev);

    /* Tuning mode */
    int (*set_tuning_mode)(struct bladerf *dev, bladerf_tuning_mode mode);
    int (*get_tuning_mode)(struct bladerf *dev, bladerf_tuning_mode *mode);

    /* Loopback */
    int (*get_loopback_modes)(struct bladerf *dev,
                              const struct bladerf_loopback_modes **modes);
    int (*set_loopback)(struct bladerf *dev, bladerf_loopback l);
    int (*get_loopback)(struct bladerf *dev, bladerf_loopback *l);

    /* Sample RX FPGA Mux */
    int (*get_rx_mux)(struct bladerf *dev, bladerf_rx_mux *mode);
    int (*set_rx_mux)(struct bladerf *dev, bladerf_rx_mux mode);

    /* Low-level VCTCXO Tamer Mode */
    int (*set_vctcxo_tamer_mode)(struct bladerf *dev,
                                 bladerf_vctcxo_tamer_mode mode);
    int (*get_vctcxo_tamer_mode)(struct bladerf *dev,
                                 bladerf_vctcxo_tamer_mode *mode);

    /* Low-level VCTCXO Trim DAC access */
    int (*get_vctcxo_trim)(struct bladerf *dev, uint16_t *trim);
    int (*trim_dac_read)(struct bladerf *dev, uint16_t *trim);
    int (*trim_dac_write)(struct bladerf *dev, uint16_t trim);

    /* Low-level Trigger control access */
    int (*read_trigger)(struct bladerf *dev,
                        bladerf_channel ch,
                        bladerf_trigger_signal trigger,
                        uint8_t *val);
    int (*write_trigger)(struct bladerf *dev,
                         bladerf_channel ch,
                         bladerf_trigger_signal trigger,
                         uint8_t val);

    /* Low-level Wishbone Master access */
    int (*wishbone_master_read)(struct bladerf *dev, uint32_t addr, uint32_t *data);
    int (*wishbone_master_write)(struct bladerf *dev, uint32_t addr, uint32_t data);

    /* Low-level Configuration GPIO access */
    int (*config_gpio_read)(struct bladerf *dev, uint32_t *val);
    int (*config_gpio_write)(struct bladerf *dev, uint32_t val);

    /* Low-level SPI flash access */
    int (*erase_flash)(struct bladerf *dev,
                       uint32_t erase_block,
                       uint32_t count);
    int (*read_flash)(struct bladerf *dev,
                      uint8_t *buf,
                      uint32_t page,
                      uint32_t count);
    int (*write_flash)(struct bladerf *dev,
                       const uint8_t *buf,
                       uint32_t page,
                       uint32_t count);

    /* Expansion support */
    int (*expansion_attach)(struct bladerf *dev, bladerf_xb xb);
    int (*expansion_get_attached)(struct bladerf *dev, bladerf_xb *xb);

    /* Board name */
    const char *name;
};

/* Execute the board frequency setter and gain correction with dev->lock
 * already held. Used by the RX transition transaction to make its owned LO
 * programming atomic with the transition ownership flag. */
int bladerf_set_frequency_locked(struct bladerf *dev, bladerf_channel ch,
                                bladerf_frequency frequency);

/* Information about the (SPI) flash architecture */
struct bladerf_flash_arch {
    enum { STATUS_FLASH_UNINITIALIZED, STATUS_SUCCESS, STATUS_ASSUMED } status;

    uint8_t manufacturer_id; /**< Raw manufacturer ID */
    uint8_t device_id;       /**< Raw device ID */
    uint32_t tsize_bytes;    /**< Total size of flash, in bytes */
    uint32_t psize_bytes;    /**< Flash page size, in bytes */
    uint32_t ebsize_bytes;   /**< Flash erase block size, in bytes */
    uint32_t num_pages;      /**< Size of flash, in pages */
    uint32_t num_ebs;        /**< Size of flash, in erase blocks */
};

/* Boards */
extern const struct board_fns *bladerf_boards[];
extern const struct board_fns bladerf2_board_fns;

/* Cleanup for bladeRF2 open failures that occur before board_data exists. */
void bladerf2_close_partial_open(struct bladerf *dev);
extern const unsigned int bladerf_boards_len;

#endif
