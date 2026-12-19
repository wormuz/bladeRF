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

/* This file defines functionality used to communicate with the NIOS II
 * soft-core processor running on the FPGA versions >= v0.3.0
 *
 * The host communicates with the NIOS II via USB transfers to the Cypress FX3,
 * which then communicates with the FPGA via a UART. This module packs and
 * submits the requests, and receives and unpacks the responses.
 *
 * See the files in the top-level fpga_common/ directory for description
 * and macros pertaining to the legacy packet format.
 */

#ifndef BACKEND_USB_NIOS_ACCESS_H_
#define BACKEND_USB_NIOS_ACCESS_H_

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#include "board/board.h"
#include "usb.h"

/**
 * Read from the FPGA's config register
 *
 * @param       dev     Device handle
 * @param[out]  val     On success, updated with config register value
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_config_read(struct bladerf *dev, uint32_t *val);

/**
 * Write to FPGA's config register
 *
 * @param       dev     Device handle
 * @param[in]   val     Register value to write
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_config_write(struct bladerf *dev, uint32_t val);

/**
 * Read the FPGA version into the provided version structure
 *
 * @param       dev     Device handle
 * @param[out]  ver     Updated with FPGA version (upon success)
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_get_fpga_version(struct bladerf *dev, struct bladerf_version *ver);

/**
 * Read a timestamp counter value
 *
 * @param       dev         Device handle
 * @param[in]   dir         Stream direction
 * @param[out]  timestamp   On success, updated with the timestamp value
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_get_timestamp(struct bladerf *dev,
                       bladerf_direction dir,
                       uint64_t *timestamp);

/**
 * Read from an Si5338 register
 *
 * @param       dev         Device handle
 * @param[in]   addr        Register address
 * @param[out]  data        On success, updated with read data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_si5338_read(struct bladerf *dev, uint8_t addr, uint8_t *data);

/**
 * Write to an Si5338 register
 *
 * @param       dev         Device handle
 * @param[in]   addr        Register address
 * @param[in]   data        Data to write
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_si5338_write(struct bladerf *dev, uint8_t addr, uint8_t data);

/**
 * Read from an LMS6002D register
 *
 * @param       dev         Device handle
 * @param[in]   addr        Register address
 * @param[out]  data        On success, updated with data read from the device
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_lms6_read(struct bladerf *dev, uint8_t addr, uint8_t *data);

/**
 * Write to an LMS6002D register
 *
 * @param       dev         Device handle
 * @param[in]   addr        Register address
 * @param[out]  data        Register data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_lms6_write(struct bladerf *dev, uint8_t addr, uint8_t data);

/**
 * Read from an INA219 register
 *
 * @param       dev         Device handle
 * @param[in]   addr        Register address
 * @param[out]  data        Data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_ina219_read(struct bladerf *dev, uint8_t addr, uint16_t *data);

/**
 * Write to an INA219 register
 *
 * @param       dev         Device handle
 * @param[in]   addr        Register address
 * @param[in]   data        Data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_ina219_write(struct bladerf *dev, uint8_t addr, uint16_t data);

/**
 * Read the AD9361 over SPI.
 *
 * @param           dev         Device handle
 * @param[in]       cmd         Command
 * @param[out]      data        Data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_ad9361_spi_read(struct bladerf *dev, uint16_t cmd, uint64_t *data);

/**
 * Write to the AD9361 over SPI.
 *
 * @param           dev         Device handle
 * @param[in]       cmd         Command
 * @param[in]       data        Data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_ad9361_spi_write(struct bladerf *dev, uint16_t cmd, uint64_t data);
int nios_ad9361_spi_write_batch(struct bladerf *dev,
                                const uint16_t *regs,
                                const uint8_t *values, uint8_t count);
int nios_ad9361_spi_update_bits(struct bladerf *dev, uint16_t reg,
                                uint8_t mask, uint8_t value);

/* Execute the five ordered SPI writes that commit one AD9361 gain-table row
 * in one host/NIOS transaction. Firmware preserves the required delay after
 * the row commit and returns a completion status for the sequence. */
int nios_ad9361_gain_table_row(struct bladerf *dev, uint16_t row,
                               uint8_t data1, uint8_t data2, uint8_t data3,
                               uint8_t config, uint32_t delay_us);

/* NIOS_PKT_16x64_TARGET_GAIN_TABLE_REGION (nios_pkt_16x64.h): whether the
 * NIOS copy of one RX gain table (region, split, rows) equals `tab` (by
 * digest), and the whole-table write from that copy. A digest read
 * rejected by an image without the target returns BLADERF_ERR_FPGA_OP. */
int nios_ad9361_gain_table_region_matches(struct bladerf *dev, uint8_t region,
                                          bool split, uint8_t rows,
                                          uint8_t (*tab)[3], bool *match);
int nios_ad9361_gain_table_region_write(struct bladerf *dev, uint8_t region,
                                        bool split, uint8_t rows,
                                        uint8_t lna, uint8_t config);

/**
 * Read the ADI AXI memory mapped region.
 *
 * @param           dev         Device handle
 * @param[in]       addr        Address
 * @param[out]      data        Data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_adi_axi_read(struct bladerf *dev, uint32_t cmd, uint32_t *data);

/**
 * Write to the ADI AXI memory mapped region.
 *
 * @param           dev         Device handle
 * @param[in]       addr        Address
 * @param[in]       data        Data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_adi_axi_write(struct bladerf *dev, uint32_t cmd, uint32_t data);

/**
 * Read the Wishbone Master memory mapped region.
 *
 * @param           dev         Device handle
 * @param[in]       addr        Address
 * @param[out]      data        Data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_wishbone_master_read(struct bladerf *dev, uint32_t addr, uint32_t *data);

/**
 * Write to the Wishbone Master memory mapped region.
 *
 * @param           dev         Device handle
 * @param[in]       addr        Address
 * @param[in]       data        Data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_wishbone_master_write(struct bladerf *dev, uint32_t addr, uint32_t data);

/**
 * Read RFIC command
 * 
 * @param       dev     Device handle
 * @param[in]   cmd     Command: `(command & 0xFF) + ((channel & 0xF) << 8)`
 * @param[out]  data    Data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_rfic_command_read(struct bladerf *dev, uint16_t cmd, uint64_t *data);

/**
 * Write RFIC command
 *
 * @param       dev     Device handle
 * @param[in]   cmd     Command: `(command & 0xFF) + ((channel & 0xF) << 8)`
 * @param[in]   data    Data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_rfic_command_write(struct bladerf *dev, uint16_t cmd, uint64_t data,
                            uint16_t transaction_id);

/**
 * Read RFFE control register.
 *
 * @param           dev         Device handle
 * @param[in]       len         Data buffer length
 * @param[out]      value       Value
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_rffe_control_read(struct bladerf *dev, uint32_t *value);

/**
 * Write RFFE control register.
 *
 * @param           dev         Device handle
 * @param[in]       len         Data buffer length
 * @param[in]       value       Value
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_rffe_control_write(struct bladerf *dev, uint32_t value);

/**
 * Read the RF link status word.
 *
 * Bit layout and its reasoning are in nios_pkt_8x32.h. The bit to wait on
 * before trusting a stream is 10, epoch applied: both directions have
 * confirmed the link generation the host asked for.
 *
 * @param       dev     Device handle
 * @param[out]  value   Status word
 *
 * @return 0 on success, BLADERF_ERR_* on failure
 */
int nios_rf_link_status_read(struct bladerf *dev, uint32_t *value);

/** Read coherent sticky RX FIFO-writer cause bits (0..4). */
int nios_rx_fault_causes_read(struct bladerf *dev, uint32_t *value);

/**
 * Read the RX reader snapshot the FPGA took when the epoch fence dropped.
 *
 * @param[out]  value   The causes word with the snapshot mark set, or 0 when
 *                      the context field holds a stall context or nothing.
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_rx_fence_context_read(struct bladerf *dev, uint32_t *value);

/* Pre-trigger ring depth in samples, fixed by the gateware (DEPTH_LOG2 = 12
 * in bladerf_core.vhd). Here so callers can size a buffer without guessing;
 * a mismatch would silently truncate or over-read a drain. */
#define BLADERF_PRETRIG_DEPTH 4096u

/**
 * Read the dwell status word: pre-trigger ring state and the verdict on the
 * dwell that just ended. Sweep revision only -- the hosted image reads 0,
 * which is the truth there: nothing frozen, nothing triggered.
 *
 * Bit layout is documented at NIOS_PKT_8x32_TARGET_DWELL_STATUS.
 */
int nios_dwell_status_read(struct bladerf *dev, uint32_t *value);

/**
 * Read one 32-bit half of a fabric sample-loss counter.
 *
 * @param       dev     Device handle
 * @param[in]   half    0 = RX overflow low, 1 = RX overflow high,
 *                      2 = TX underflow low, 3 = TX underflow high
 * @param[out]  value   Counter half
 *
 * @return 0 on success, BLADERF_ERR_* value on failure
 */
int nios_loss_counter_read(struct bladerf *dev, uint8_t half, uint32_t *value);

/**
 * Read one NIOS stack/heap high-water field (bladeRF 2 xA4).
 *
 * @param       dev     Device handle
 * @param[in]   field   NIOS_PKT_8x32_NIOS_RAM_* selector
 * @param[out]  value   Byte count
 *
 * @return 0 on success, BLADERF_ERR_* value on failure
 */
int nios_ram_usage_read(struct bladerf *dev, uint8_t field, uint32_t *value);

/**
 * Read one NIOS I2C controller diagnostic word (bladeRF 2 xA4).
 *
 * @param       dev     Device handle
 * @param[in]   field   NIOS_PKT_8x32_I2C_DIAG_* selector
 * @param[out]  value   Word, layout in nios_pkt_8x32.h
 *
 * @return 0 on success, BLADERF_ERR_* value on failure
 */
int nios_i2c_diag_read(struct bladerf *dev, uint8_t field, uint32_t *value);

/** Read the cumulative deferred NIOS retune2 execution-failure counter. */
int nios_retune2_failure_count_read(struct bladerf *dev,
                                    bladerf_module module,
                                    uint32_t *value);
int nios_command_session_generation_read(struct bladerf *dev,
                                         uint32_t *generation);
/** NIOS boot nonce (BLADERF_CAP_NIOS_BOOT_NONCE). The write succeeds only if
 * NIOS now holds exactly that non-zero value; see nios_pkt_8x32.h. */
int nios_boot_nonce_read(struct bladerf *dev, uint32_t *nonce);
int nios_boot_nonce_write(struct bladerf *dev, uint32_t nonce);
/** RX manual gain indices for RETUNE2 gain-table loads of `region`
 * (NIOS_PKT_8x32_TARGET_RX_GAIN_TABLE_INDEX, BLADERF_CAP_RETUNE2_GAIN_TABLE). */
int nios_rx_gain_table_index_write(struct bladerf *dev, uint8_t region,
                                   uint32_t indices);
/** Read the cumulative successful NIOS retune2 activation counter. */
int nios_retune2_success_count_read(struct bladerf *dev,
                                    bladerf_module module,
                                    uint32_t *value);
int nios_retune2_completion_read(struct bladerf *dev,
                                 bladerf_module module,
                                 uint32_t sequence,
                                 uint64_t *frequency_hz,
                                 uint64_t *scheduled_timestamp,
                                 uint16_t *nios_profile,
                                 uint32_t *session_generation,
                                 uint16_t *request_token);
int nios_retune2_failure_completion_read(struct bladerf *dev,
                                         bladerf_module module,
                                         uint32_t sequence,
                                         uint64_t *scheduled_timestamp,
                                         uint16_t *nios_profile,
                                         uint8_t *failure_stage,
                                         uint32_t *session_generation,
                                         uint16_t *request_token);
struct nios_retune2_device_timing {
    uint32_t profile_load_ticks;
    uint32_t gain_table_ticks;
    uint32_t pll_ticks;
    uint32_t other_ticks;
    uint32_t gain_loader_active_ticks;
    uint32_t gain_loader_gap_ticks;
    /* SPI command time is microseconds; other durations are RX tamer ticks. */
    uint32_t gain_loader_spi_command_us;
    uint32_t gain_loader_arbiter_us;
    uint8_t valid_mask;
};

#define NIOS_RETUNE2_TIMING_PROFILE_VALID (1u << 0)
#define NIOS_RETUNE2_TIMING_GAIN_VALID    (1u << 1)
#define NIOS_RETUNE2_TIMING_PLL_VALID     (1u << 2)
#define NIOS_RETUNE2_TIMING_OTHER_VALID   (1u << 3)
#define NIOS_RETUNE2_TIMING_GAIN_DETAIL_VALID (1u << 4)

int nios_retune2_completion_device_timing_read(
    struct bladerf *dev, bladerf_module module, uint32_t sequence,
    struct nios_retune2_device_timing *timing);

/* Word indices within the latched dwell summary. Wide fields are split low
 * word first; see NIOS_PKT_8x32_TARGET_DWELL_READOUT for the full table. */
#define BLADERF_DWELL_WORD_ENERGY_LO    0
#define BLADERF_DWELL_WORD_ENERGY_HI    1
#define BLADERF_DWELL_WORD_PEAK         2
#define BLADERF_DWELL_WORD_CLIP_COUNT   3
#define BLADERF_DWELL_WORD_SAMPLE_COUNT 4
#define BLADERF_DWELL_WORD_TS_LO        5
#define BLADERF_DWELL_WORD_TS_HI        6
#define BLADERF_DWELL_WORD_MEAN_POWER   7
#define BLADERF_DWELL_WORD_FLOOR_LO     8
#define BLADERF_DWELL_WORD_FLOOR_HI     9
#define BLADERF_DWELL_WORD_PEAKWIN_LO   10
#define BLADERF_DWELL_WORD_PEAKWIN_HI   11
#define BLADERF_DWELL_WORD_FIRST_WINDOW 12
#define BLADERF_DWELL_WORD_VERDICT      13
#define BLADERF_DWELL_WORD_COUNT        14
#define BLADERF_DWELL_WORD_GENERATION   15

/**
 * Read the whole latched dwell summary, consistently.
 *
 * Reads the generation before and after the record and retries if a dwell
 * boundary landed in between. Without that the words can come from two
 * different dwells -- an energy from one band with a peak from another,
 * which looks like a measurement and is not.
 *
 * @param   words   Array of at least BLADERF_DWELL_WORD_COUNT entries.
 * @param   gen     Receives the generation the record belongs to. May be
 *                  NULL. Zero is a valid generation: a device that has just
 *                  reset has not completed a dwell yet.
 *
 * @return 0 on success, BLADERF_ERR_UNEXPECTED if the record could not be
 *         read consistently in four attempts, or a transport error.
 */
int nios_dwell_summary_read(struct bladerf *dev, uint32_t *words,
                            uint32_t *gen);

/**
 * Set the advisory trigger threshold and the settling interval.
 *
 * @param   threshold   Window energy sum to trigger on, in raw summed ADC
 *                      units. Zero disables the trigger; measurement
 *                      continues either way, so this only decides which
 *                      dwells are flagged, never which are reported.
 *                      Encoded as mantissa and shift, so large values are
 *                      rounded to about 0.2% -- fine for a detection
 *                      threshold, not a calibrated level.
 * @param   settle_sel  Settling interval as a shift below the maximum:
 *                      0 = 8192 samples, 1 = 4096, 2 = 2048, 3 = 1024.
 *                      At 61.44 MHz that spans 133 us down to 17 us.
 *
 * @return 0 on success, BLADERF_ERR_* on error.
 */
int nios_dwell_cfg_write(struct bladerf *dev, uint64_t threshold,
                         uint8_t settle_sel);

/**
 * Read one entry of the pre-trigger ring.
 *
 * @param   index   Raw ring index, NOT an offset from the oldest sample.
 *                  The ring wraps, so a capture read from index 0 is
 *                  rotated -- start from the oldest_index in the dwell
 *                  status word.
 *
 * Costs two transactions (page write, then read). To drain more than a few
 * entries use nios_pretrig_read_block().
 */
int nios_pretrig_read(struct bladerf *dev, uint16_t index, uint32_t *value);

/**
 * Read `count` consecutive ring entries starting at `start`, wrapping at
 * the end of the ring. Writes the page base only when it changes, so a full
 * drain costs count reads plus seventeen writes rather than 2*count.
 *
 * Only meaningful while the status word reports frozen; otherwise the
 * fabric is still overwriting entries as they are read.
 */
int nios_pretrig_read_block(struct bladerf *dev, uint16_t start,
                            uint32_t *buf, size_t count);

/**
 * Issue an RF link control command.
 *
 * Exists because FX3 samples the USB speed exactly once per link start and
 * never rebuilds its DMA geometry afterwards, while the FPGA re-reads it
 * continuously. On a renegotiation the two sides of one GPIF disagree and
 * nothing reports it. We cannot rebuild the FX3 firmware, so the fabric has
 * to be told explicitly when a new link generation begins.
 *
 * @param   dev     Device handle
 * @param   cmd     NIOS_PKT_8x32_RF_LINK_CMD_*
 * @param   data    Command argument; ignored by START, STOP, CLEAR_FAULTS
 *
 * @return 0 on success, BLADERF_ERR_* on failure
 */
int nios_rf_link_cfg_cmd(struct bladerf *dev, uint8_t cmd, uint32_t data);

/**
 * Issue an RX data-plane epoch gate control command (ADR-0207 §6).
 *
 * @param   dev     Device handle
 * @param   cmd     NIOS_PKT_8x32_RX_EPOCH_CMD_*
 * @param   data    8-bit epoch_id for ARM; ignored by COMPLETE, ABORT
 *
 * @return 0 on success, BLADERF_ERR_* on failure
 */
int nios_rx_epoch_ctrl_cmd(struct bladerf *dev, uint8_t cmd, uint32_t data);

/**
 * Read the RX data-plane epoch gate status word.
 *
 * Bit layout at NIOS_PKT_8x32_TARGET_RX_EPOCH_STATUS.
 *
 * @param   dev     Device handle
 * @param   value   Status word
 *
 * @return 0 on success, BLADERF_ERR_* on failure
 */
int nios_rx_epoch_status_read(struct bladerf *dev, uint32_t *value);

/**
 * RX spatial FIR (NIOS_PKT_8x32_TARGET_RX_SPATIAL_FIR).
 *
 * write: one shadow word, NIOS waits for the fabric echo.
 * commit: shadow -> active with an 8-bit tag, clears forced identity; NIOS
 *         waits for the commit echo.
 * identity: sets the forced-identity level, no wait.
 * status_read: status word; BLADERF_ERR_UNSUPPORTED when NIOS rejects the
 *         target (firmware without it). The block version field is decoded
 *         by the caller.
 * mirror_read: NIOS copy of the active bank word idx (0..19).
 *
 * @return 0 on success, BLADERF_ERR_* on failure
 */
int nios_rx_sfir_write(struct bladerf *dev, uint8_t idx, uint32_t word);
int nios_rx_sfir_commit(struct bladerf *dev, uint8_t tag);
int nios_rx_sfir_identity(struct bladerf *dev);
int nios_rx_sfir_status_read(struct bladerf *dev, uint32_t *value);
int nios_rx_sfir_mirror_read(struct bladerf *dev, uint8_t idx,
                             uint32_t *word);

/** Read epoch status and the latched first-valid timestamp low word in one
 * NIOS transaction. Returns BLADERF_ERR_UNSUPPORTED on older FPGA images. */
int nios_rx_epoch_status_snapshot_read(struct bladerf *dev,
                                       uint32_t *status_word,
                                       uint32_t *timestamp_lo);

/**
 * Read one 32-bit half of the RX data-plane epoch gate first-valid
 * timestamp. Each half crosses through its own handshake -- see
 * NIOS_PKT_8x32_TARGET_RX_EPOCH_TS_LO/_HI.
 *
 * @param   dev     Device handle
 * @param   is_high True for the high word, false for the low word
 * @param   value   Timestamp half
 *
 * @return 0 on success, BLADERF_ERR_* on failure
 */
int nios_rx_epoch_ts_read(struct bladerf *dev, bool is_high, uint32_t *value);

/** Configure and arm the timestamped FPGA TX baseband retune fence. */
int nios_tx_retune_gate_arm(struct bladerf *dev, uint64_t timestamp,
                            bool immediate);
int nios_tx_retune_gate_cmd(struct bladerf *dev, uint8_t cmd);
/* Return success only after FPGA reports ERROR and MUTED for ABORT. */
int nios_tx_retune_gate_abort(struct bladerf *dev);
int nios_tx_retune_gate_status_read(struct bladerf *dev, uint32_t *value);
/* Fault-only barrier protocol. start/wait establish the PCLK write block and
 * TX-parser idle state while FIFO clear stays asserted. The host then resets/
 * rearms FX3 DMA and restores AD9361; release requires fresh TX-clock edges
 * and both FIFO domains to confirm empty before returning success. */
int nios_tx_fifo_fault_flush_start(struct bladerf *dev);
int nios_tx_fifo_fault_flush_wait(struct bladerf *dev, unsigned int timeout_ms);
int nios_tx_fifo_fault_flush_release(struct bladerf *dev,
                                     unsigned int timeout_ms);

/**
 * Save an RFFE fast lock profile to the Nios.
 *
 * @param           dev          Device handle
 * @param[in]       is_tx        True if TX profile, false if RX profile
 * @param[in]       rffe_profile RFFE profile to save
 * @param[in]       nios_profile Where to save the profile in the Nios
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_rffe_fastlock_save(struct bladerf *dev, bool is_tx,
                            uint8_t rffe_profile, uint16_t nios_profile);

/**
 * Write 16 AD9361 fastlock program words into a NIOS profile cache slot.
 *
 * Sends the bounded STAGE half 0, STAGE half 1, COMMIT sequence. NIOS
 * leaves the slot in state BBP, so the next retune2 using it uploads the
 * words to its RFFE slot before recall.
 *
 * @return 0 on success, BLADERF_ERR_WOULD_BLOCK while a retune2 entry or
 *         RFIC owner holds the slot, BLADERF_ERR_UNSUPPORTED on firmware
 *         without the command, other BLADERF_ERR_* on error.
 */
int nios_fastlock_profile_write(struct bladerf *dev, bool is_tx,
                                uint8_t nios_profile, const uint8_t *words);

/**
 * Read the 16 fastlock program words stored in a NIOS profile cache slot.
 */
int nios_fastlock_profile_read(struct bladerf *dev, bool is_tx,
                               uint8_t nios_profile, uint8_t *words);

/**
 * Read a NIOS profile cache slot's state (enum fastlock_state) and the RFFE
 * slot its residency claim refers to.
 */
int nios_fastlock_profile_state(struct bladerf *dev, bool is_tx,
                                uint8_t nios_profile, uint8_t *state,
                                uint8_t *rffe_profile);

/* One RETUNE2 outcome record from NIOS_PKT_16x64_TARGET_RETUNE2_RECORD
 * (FPGA >= 0.32.0): one read for a failure record, two for a success, three
 * with the synthesizer word (FPGA >= 0.33.0). */
struct nios_retune2_record {
    uint16_t request_token;
    uint8_t nios_profile;
    uint8_t execution_flags;        /* NIOS_PKT_RETUNE2_EXEC_* */
    uint8_t session_generation_low;
    uint8_t failure_stage;
    uint32_t executed_delta;        /* scheduled delta, or NOW duration */
    uint64_t readback_frequency_hz; /* 2 Hz resolution, 0 when not read */
    /* NIOS_PKT_RETUNE2_SYNTH_* bytes, valid with `synth_read`; the length
     * is NIOS_PKT_RETUNE2_SYNTH_LEN (checked in nios_access.c). */
    uint8_t synth[7];
    bool synth_read;
};

/* RETUNE2 success and failure counters of one direction, one read. */
int nios_retune2_record_counts(struct bladerf *dev, bladerf_module module,
                               uint32_t *success_count,
                               uint32_t *failure_count);

/* Read outcome record `sequence` of the success or failure ring; for a
 * success record with `read_synth` also its synthesizer word.
 * BLADERF_ERR_WOULD_BLOCK: the slot does not (or no longer) hold it. */
int nios_retune2_record_read(struct bladerf *dev, bladerf_module module,
                             bool failure, uint32_t sequence,
                             bool read_synth,
                             struct nios_retune2_record *record);

/**
 * Write to the AD56X1 VCTCXO trim DAC.
 *
 * @param       dev         Device handle
 * @param[in]   value       Value
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_ad56x1_vctcxo_trim_dac_write(struct bladerf *dev, uint16_t value);

/**
 * Read the AD56X1 VCTCXO trim DAC.
 *
 * @param       dev         Device handle
 * @param[out]  value       Data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_ad56x1_vctcxo_trim_dac_read(struct bladerf *dev, uint16_t *value);

/**
 * Write to the ADF400X.
 *
 * @param       dev         Device handle
 * @param[in]   addr        Address
 * @param[in]   data        Data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_adf400x_write(struct bladerf *dev, uint8_t addr, uint32_t data);

/**
 * Read from the ADF400X.
 *
 * @param       dev         Device handle
 * @param[in]   addr        Address
 * @param[out]  data        Data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_adf400x_read(struct bladerf *dev, uint8_t addr, uint32_t *data);

/**
 * Write to a VCTCXO trim DAC register.
 *
 * @param       dev         Device handle
 * @param[in]   addr        Register
 * @param[in]   value       Value
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_vctcxo_trim_dac_write(struct bladerf *dev,
                               uint8_t addr,
                               uint16_t value);

/**
 * Read from a VCTCXO trim DAC register.
 *
 * @param       dev         Device handle
 * @param[in]   addr        Register
 * @param[out]  value       Data
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_vctcxo_trim_dac_read(struct bladerf *dev,
                              uint8_t addr,
                              uint16_t *value);

/**
 * Write VCTCXO tamer mode selection
 *
 * @param       dev         Device handle
 * @param[in]   mode        Tamer mode to use, or BLADERF_VCTCXO_TAMER_DISABLED
 *                          to disable the tamer.
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_set_vctcxo_tamer_mode(struct bladerf *dev,
                               bladerf_vctcxo_tamer_mode mode);

/**
 * Read the current VCTCXO mode selection
 *
 * @param       dev         Device handle
 * @param[out]  mode        Current tamer mode in use.
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_get_vctcxo_tamer_mode(struct bladerf *dev,
                               bladerf_vctcxo_tamer_mode *mode);

/**
 * Read a IQ gain correction value
 *
 * @param       dev         Device handle
 * @param[in]   ch          Channel
 * @param[out]  value       On success, updated with phase correction value
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_get_iq_gain_correction(struct bladerf *dev,
                                bladerf_channel ch,
                                int16_t *value);

/**
 * Read a IQ phase correction value
 *
 * @param       dev         Device handle
 * @param[in]   ch          Channel
 * @param[out]  value       On success, updated with phase correction value
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_get_iq_phase_correction(struct bladerf *dev,
                                 bladerf_channel ch,
                                 int16_t *value);

/**
 * Write an IQ gain correction value
 *
 * @param       dev         Device handle
 * @param[in]   ch          Channel
 * @param[in]   value       Correction value to write
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_set_iq_gain_correction(struct bladerf *dev,
                                bladerf_channel ch,
                                int16_t value);

/**
 * Write an IQ phase correction value
 *
 * @param       dev         Device handle
 * @param[in]   ch          Channel
 * @param[in]   value       Correction value to write
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_set_iq_phase_correction(struct bladerf *dev,
                                 bladerf_channel ch,
                                 int16_t value);

/**
 * Write AGC DC LUT values
 *
 * @param[in]   dev         Device handle
 * @param[in]   q_max       Q DC offset at Max gain
 * @param[in]   i_max       I DC offset at Max gain
 * @param[in]   q_mid       Q DC offset at Mid gain
 * @param[in]   i_mid       I DC offset at Mid gain
 * @param[in]   q_low       Q DC offset at Low gain
 * @param[in]   i_low       I DC offset at Low gain
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_set_agc_dc_correction(struct bladerf *dev,
                               int16_t q_max,
                               int16_t i_max,
                               int16_t q_mid,
                               int16_t i_mid,
                               int16_t q_low,
                               int16_t i_low);
/**
 * Write a value to the XB-200's ADF4351 synthesizer
 *
 * @param       dev         Device handle
 * @param[in]   value       Write value
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_xb200_synth_write(struct bladerf *dev, uint32_t value);

/**
 * Read from expanion GPIO
 *
 * @param       dev         Device handle
 * @param[out]  value       On success, updated with read value
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_expansion_gpio_read(struct bladerf *dev, uint32_t *val);

/**
 * Write to expansion GPIO
 *
 * @param       dev         Device handle
 * @param[in]   mask        Mask denoting bits to write
 * @param[in]   value       Write value
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_expansion_gpio_write(struct bladerf *dev, uint32_t mask, uint32_t val);

/**
 * Read from expansion GPIO direction register
 *
 * @param       dev         Device handle
 * @param[out]  value       On success, updated with read value
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_expansion_gpio_dir_read(struct bladerf *dev, uint32_t *val);

/**
 * Write to expansion GPIO direction register
 *
 * @param       dev         Device handle
 * @param[in]   mask        Mask denoting bits to configure
 * @param[in]   output      '1' bit denotes output, '0' bit denotes input
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_expansion_gpio_dir_write(struct bladerf *dev,
                                  uint32_t mask,
                                  uint32_t outputs);

/**
 * Dummy handler for a retune request, which is not supported on
 * earlier FPGA versions.
 *
 * All of the following parameters are ignored.
 *
 * @param       dev         Device handle
 * @param[in]   ch          Channel
 * @param[in]   timestamp   Time to schedule retune at
 * @param[in]   nint        Integer portion of frequency multiplier
 * @param[in]   nfrac       Fractional portion of frequency multiplier
 * @param[in]   freqsel     VCO and divider selection
 * @param[in]   low_band    High vs low band selection
 * @param[in]   xb_gpio     XB configuration bits
 * @param[in]   quick_tune  Denotes quick tune should be used instead of
 *                          tuning algorithm
 *
 * @return BLADERF_ERR_UNSUPPORTED
 */
int nios_retune(struct bladerf *dev,
                bladerf_channel ch,
                uint64_t timestamp,
                uint16_t nint,
                uint32_t nfrac,
                uint8_t freqsel,
                uint8_t vcocap,
                bool low_band,
                uint8_t xb_gpio,
                bool quick_tune);

/**
 * Handler for a retune request on bladeRF2 devices. The RFFEs used in these
 * devices have a concept called fast lock profiles that store all the VCO
 * information needed to quickly retune to a different frequency. The RFFE
 * can store up to 8 profiles for RX, and a separate 8 for TX. To use more
 * profiles, they must be stored in the baseband processor (e.g. the FPGA
 * or Nios) and loaded into one of the 8 slots as needed.
 *
 * Each of these profiles consumes 16 bytes not including the timestamp and
 * RF port/switch information. This is too large to fit into a single Nios
 * packet at this time, so to improve retune time, the profiles are stored
 * in the Nios and the Host will schedule retunes by specifying the Nios
 * profile to load into the specified RFFE profile slot.
 *
 * @param       dev          Device handle
 * @param[in]   ch           Channel
 * @param[in]   timestamp    Time to schedule retune at
 * @param[in]   nios_profile Nios profile number (0-N) to load into the RFFE;
 *                           bits 15:8 carry the RX gain-table byte
 *                           (nios_pkt_retune2.h, Note 3), zero otherwise
 * @param[in]   rffe_profile RFFE fast lock profile number (0-7) into which
 *                           the Nios profile will be loaded.
 * @param[in]   port         RFFE port settings
 * @param[in]   spdt         RF SPDT switch settings
 *
 * @return 0 on success, BLADERF_ERR_* code on error.
 */
int nios_retune2(struct bladerf *dev, bladerf_channel ch,
                 uint64_t timestamp, uint16_t nios_profile,
                 uint8_t rffe_profile, uint8_t port, uint8_t spdt,
                 uint16_t request_token);

/**
 * Read trigger register value
 *
 * @param       dev        Device handle
 * @param[in]   ch         Channel
 * @param[in]   trigger    Trigger to read from
 * @param[out]  value      On success, updated with register value
 *
 *
 * @return 0 on success, BLADERF_ERR_* code on error
 */
int nios_read_trigger(struct bladerf *dev,
                      bladerf_channel ch,
                      bladerf_trigger_signal trigger,
                      uint8_t *value);

/**
 * Write trigger register value
 *
 * @param       dev        Device handle
 * @param[in]   ch         Channel
 * @param[in]   trigger    Trigger to read
 * @param[in]   value      Value to write
 *
 * @return 0 on success, BLADERF_ERR_* code on error
 */
int nios_write_trigger(struct bladerf *dev,
                       bladerf_channel ch,
                       bladerf_trigger_signal trigger,
                       uint8_t value);

#endif
