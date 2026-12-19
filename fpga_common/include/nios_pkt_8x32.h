/*
 * Copyright (c) 2015 Nuand LLC
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#ifndef BLADERF_NIOS_PKT_8x32_H_
#define BLADERF_NIOS_PKT_8x32_H_

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/*
 * This file defines the Host <-> FPGA (NIOS II) packet formats for accesses
 * to devices/blocks with 8-bit addresses and 32-bit data
 *
 *
 *                              Request
 *                      ----------------------
 *
 * +================+=========================================================+
 * |  Byte offset   |                       Description                       |
 * +================+=========================================================+
 * |        0       | Magic Value                                             |
 * +----------------+---------------------------------------------------------+
 * |        1       | Target ID (Note 1)                                      |
 * +----------------+---------------------------------------------------------+
 * |        2       | Flags (Note 2)                                          |
 * +----------------+---------------------------------------------------------+
 * |        3       | Reserved. Set to 0x00.                                  |
 * +----------------+---------------------------------------------------------+
 * |        4       | 8-bit address                                           |
 * +----------------+---------------------------------------------------------+
 * |       8:5      | 32-bit data, little-endian                              |
 * +----------------+---------------------------------------------------------+
 * |      15:9      | Reserved. Set to 0.                                     |
 * +----------------+---------------------------------------------------------+
 *
 *
 *                              Response
 *                      ----------------------
 *
 * The response packet contains the same information as the request.
 * A status flag will be set if the operation completed successfully.
 *
 * In the case of a read request, the data field will contain the read data, if
 * the read succeeded.
 *
 * (Note 1)
 *  The "Target ID" refers to the peripheral, device, or block to access.
 *  See the NIOS_PKT_8x32_TARGET_* values.
 *
 * (Note 2)
 *  The flags are defined as follows:
 *
 *    +================+========================+
 *    |      Bit(s)    |         Value          |
 *    +================+========================+
 *    |       7:2      | Reserved. Set to 0.    |
 *    +----------------+------------------------+
 *    |                | Status. Only used in   |
 *    |                | response packet.       |
 *    |                | Ignored in request.    |
 *    |        1       |                        |
 *    |                |   1 = Success          |
 *    |                |   0 = Failure          |
 *    +----------------+------------------------+
 *    |        0       |   0 = Read operation   |
 *    |                |   1 = Write operation  |
 *    +----------------+------------------------+
 *
 */

#define NIOS_PKT_8x32_MAGIC           ((uint8_t) 'C')

/* Request packet indices */
#define NIOS_PKT_8x32_IDX_MAGIC       0
#define NIOS_PKT_8x32_IDX_TARGET_ID   1
#define NIOS_PKT_8x32_IDX_FLAGS       2
#define NIOS_PKT_8x32_IDX_RESV1       3
#define NIOS_PKT_8x32_IDX_ADDR        4
#define NIOS_PKT_8x32_IDX_DATA        5
#define NIOS_PKT_8x32_IDX_RESV2       9

/* Target IDs */
#define NIOS_PKT_8x32_TARGET_VERSION  0x00   /* FPGA version (read only) */
#define NIOS_PKT_8x32_TARGET_CONTROL  0x01   /* FPGA control/config register */
#define NIOS_PKT_8x32_TARGET_ADF4351  0x02   /* XB-200 ADF4351 register access
                                              * (write-only) */
#define NIOS_PKT_8x32_TARGET_RFFE_CSR 0x03   /* RFFE control & status GPIO */
#define NIOS_PKT_8x32_TARGET_ADF400X  0x04   /* ADF400x config */
#define NIOS_PKT_8x32_TARGET_FASTLOCK 0x05   /* Save AD9361 fast lock profile
                                              * to Nios */

/* IDs 0x80 through 0xff will not be assigned by Nuand. These are reserved
 * for user customizations */
#define NIOS_PKT_8x32_TARGET_USR1     0x80
#define NIOS_PKT_8x32_TARGET_USR128   0xff

/* RF link status word (read-only): assembled from tx.vhd/rx.vhd fifo_reader/
 * fifo_writer status ports in bladerf-hosted.vhd (signal rf_link_status),
 * carried to the Nios by the rf_link_status input PIO in nios_system.tcl.
 *
 * All tx_clock and rx_clock domain bits below are synchronized into sys_clock
 * by the U_sync_tx_ and U_sync_rx_ instances in bladerf-hosted.vhd before
 * reaching this PIO. No raw tx or rx signal crosses a domain uncrossed.
 *
 *   bit  0      TX link active
 *   bit  1      TX usb speed latched
 *   bit  2      usb speed as the host last set it
 *   bit  3      RX sticky-fault aggregate from the epoch immediately before
 *               the latest START. Captured in rx_clock before START clears
 *               the live RX sticky vector; held until next START/reset.
 *   bit  4      speed mismatch, RX
 *   bit  5      speed mismatch, TX
 *   bit  6      TX sticky-fault aggregate from the epoch immediately before
 *               the latest START. Captured in tx_clock before START clears
 *               the live TX sticky vector; held until next START/reset.
 *   bit  7      protocol start violation, RX
 *   bit  8      RX epoch current: RX mirrored back the epoch toggle the host
 *               issued, so RX consumed THIS epoch
 *   bit  9      TX epoch current, same meaning for the other direction
 *   bit  10     epoch applied: both directions current AND both valid. This
 *               is the bit the host waits on before trusting a stream.
 *   bit  11     RX epoch valid: RX has consumed at least one epoch since
 *               reset
 *   bit  12     TX epoch valid, same for TX
 *
 *               Bits 8 and 9 already include the validity term: after reset
 *               the issued toggle and a zeroed acknowledgement compare equal,
 *               so the comparison alone would report "current" for a
 *               direction that had never consumed an epoch. Bits 11 and 12
 *               are exposed separately so the host can tell "never started"
 *               apart from "started, but not this epoch".
 *
 *               "Current" is deliberately not "link active": link_active
 *               drops on stop or abort while the epoch toggle stands still,
 *               so it means "still running", not "took this epoch".
 *   bit  13     start refused: requested speed disagreed with the live
 *               GPIO speed bit at the moment START was issued
 *   bit  14     live RX sticky-fault aggregate for the current epoch
 *   bit  15     live TX sticky-fault aggregate for the current epoch
 *   bit  16     RX link active
 *   bit  17     RX usb speed latched
 *   bit  18     protocol start violation, TX
 *   bit  19     RX abort active
 *   bits 27:20  link epoch count, 8 bits, advances once per accepted START,
 *               shared by both directions. Diagnostic only -- what the host
 *               waits on is bit 10, not this number. Eight bits rather than
 *               four because it is read while retrying a start, and four
 *               would wrap inside a single bad recovery session.
 *   bits 31:28  RF_LINK_STATUS protocol version, currently 0x2
 *
 * A mismatch means FX3 latched one USB speed for the epoch and the link is
 * now running at another, so the DMA buffer geometry no longer matches the
 * transfers. A start violation means the datapath was enabled without the
 * host first signalling a new epoch. Live faults are sticky within an epoch;
 * bits 3 and 6 preserve the just-ended epoch's aggregate across START so the
 * host can report a fault that raced its final pre-START status read. */
#define NIOS_PKT_8x32_TARGET_RF_LINK_STATUS  0x81

/* RF link control (write-only). The write half of the mechanism above: the
 * host declares a link generation, the fabric latches USB speed at that
 * moment and reports back through RF_LINK_STATUS.
 *
 * It exists because FX3 samples the USB speed exactly once per RF link start
 * and never rebuilds pcktSize/burstLen/dmaCfg.size afterwards, while the FPGA
 * re-reads it continuously. On a renegotiation the two sides of one GPIF end
 * up with different DMA geometry and nothing reports it -- the control path
 * still answers. We cannot rebuild the FX3 firmware, so the fabric has to be
 * told explicitly when a new generation begins rather than inferring it from
 * the long-lived enable level, which can stay high across an FX3 restart.
 *
 * The 8-bit address field carries the command rather than a register offset.
 * The underlying hardware bits are toggles, so "start" is a transition, not a
 * value; keeping that in the firmware means the host cannot desynchronise a
 * shadow copy of them.
 *
 * Host ordering, as measured on stock FX3 firmware (not as first designed):
 *   enable the datapath (BLADE_USB_CMD_RF_RX/RF_TX to FX3) FIRST
 *   -> determine actual USB speed -> SET_SPEED -> START
 *   -> poll RF_LINK_STATUS until bit 10 (both directions applied the epoch)
 *   ... stream ...
 *   -> disable the datapath -> STOP.
 *
 * Enable comes first because FX3 pulses GPIO_SYS_RST inside the RF_RX/RF_TX
 * vendor command whenever both RX_EN and TX_EN are low, and raises the
 * enable line in the same handler (fx3_firmware/src/bladeRF.c). Anything
 * declared before that command is erased by it, and there is no window
 * between the reset and the enable edge. The writer therefore treats enable
 * without an epoch as ARMED -- FIFO held in clear, samples discarded, no
 * fault -- and streams from the START.
 *
 * The START toggle is shared by both directions. A direction whose enable
 * is low ignores it (no link, no ack, no fault), so an RX-only session does
 * not fault TX; when that direction is enabled later the host announces
 * again and that START is a fresh edge for it. A START on an already
 * streaming direction is harmless: it re-latches speed and restarts the
 * progress watchdogs, and does not touch the FIFO. Bits 7 and 18 (protocol
 * start violation) therefore always read zero. The host waits on the bit of
 * the direction it enabled (8 for RX, 9 for TX), not on bit 10.
 *
 * Cycling the USB alternate setting does NOT restart the FX3 RF link (epoch
 * counter continuous across it) and is not part of the sequence.
 *
 * START asserts that the FX3 link start succeeded. It is not evidence about
 * FX3 by itself; only observed data progress is that. If the requested speed
 * disagrees with the live GPIO speed bit at that instant, the fabric fails
 * closed and refuses the epoch rather than guessing which one is right. */
#define NIOS_PKT_8x32_TARGET_RF_LINK_CFG     0x82

/* Dwell status (read-only), sweep revision.
 *
 * One word describing the dwell that just ended and the state of the
 * pre-trigger ring. Read as a unit: these bits are only meaningful together,
 * and separate reads would show them from different instants.
 *
 *   bit  0      frozen         the ring holds a trigger's history and has
 *                              stopped recording
 *   bit  1      wrapped        the ring filled at least once, so all
 *                              PRETRIG_DEPTH entries are history. When
 *                              clear, only entries 0..oldest-1 are valid
 *   bit  2      triggered      the dwell crossed the energy threshold for
 *                              long enough. Advisory: the host decides what
 *                              to do, the fabric never discards a dwell
 *   bit  3      measure_valid  the receiver had settled. Low means the
 *                              samples describe a gain transient rather
 *                              than the band
 *   bit  4      gain_too_high  the dwell clipped past 100 ppm, so its
 *                              amplitude figures are bounded by the ADC
 *                              rail, not by the signal
 *   bits 15:5   reserved, read as zero
 *   bits 27:16  oldest_index, where the ring's oldest sample lives. Only
 *               meaningful with bit 1 set
 *   bits 31:28  protocol version, currently 0x1
 *
 * Reads 0 on the hosted revision, which instantiates none of this: 0 means
 * "nothing frozen, nothing triggered", which is the truth there. */
#define NIOS_PKT_8x32_TARGET_DWELL_STATUS    0x83

/* Pre-trigger ring read (read-only), sweep revision.
 *
 * The returned word is one IQ sample, Q in bits 31:16 and I in bits 15:0,
 * both signed 16-bit in the same SC16 Q11 format the sample path uses --
 * full scale 2048, not 32768.
 *
 * Paged, because the packet's addr field is 8 bits and the ring is 4096
 * deep. WRITE this target to set the page base (low 12 bits of data), then
 * READ with addr as the offset within the page; the entry returned is
 * base + addr. The host writes a base every 256 entries.
 *
 * The field was not widened on purpose: this is the vendor packet format
 * and it stays compatible.
 *
 * ⛔ addr is a RAW ring index, not an offset from the oldest sample. The
 * ring wrapped, so reading 0..N-1 in order yields a rotated capture: correct
 * samples in the wrong order, which looks like a signal that begins
 * mid-burst. Start from the oldest_index reported by DWELL_STATUS and wrap.
 *
 * Only meaningful while DWELL_STATUS reports frozen; otherwise the write
 * side is still overwriting entries as they are read. */
#define NIOS_PKT_8x32_TARGET_PRETRIG_READ    0x84

/* Dwell summary readout (read-only), sweep revision.
 *
 * addr selects a word of the latched summary:
 *
 *    0,1   energy_sum, low word first
 *    2     peak
 *    3     clip_count
 *    4     sample_count
 *    5,6   first_timestamp, low word first
 *    7     mean_power        energy per window, dwell_energy >> WINDOW_LOG2
 *    8,9   noise_floor       quietest window of the dwell
 *   10,11  peak_window       loudest window
 *   12     first_window      window index where the trigger first crossed
 *   15     generation        advances once per completed dwell
 *
 * All values are in raw ADC units squared, summed -- no scaling, no dB. The
 * fabric does not divide except by powers of two, so nothing here has been
 * rounded on the way out.
 *
 * ⛔ Read word by word, this cannot be trusted on its own. The fabric
 * latches the whole summary at each dwell boundary, so a read that
 * straddles one returns an energy from one band with a peak from another --
 * a record that describes no dwell and looks entirely plausible. Read the
 * generation before and after and keep the record only if they match; that
 * is what nios_dwell_summary_read() does.
 *
 * Generation 0 is legitimate: it is what a device reads after reset, before
 * the first dwell completes. */
#define NIOS_PKT_8x32_TARGET_DWELL_READOUT   0x85

/* Sample-loss counters (read-only).
 *
 * addr selects one 32-bit half of one 64-bit counter:
 *
 *   0   RX overflow, low word    samples the writer had to discard
 *   1   RX overflow, high word
 *   2   TX underflow, low word   reads that found the FIFO empty
 *   3   TX underflow, high word
 *
 * Why this target exists: the fabric counted both of these all along and
 * the numbers never left the chip (rx.vhd/tx.vhd wired the counters to
 * `open`, leaving an LED as the only evidence). BLADERF_META_STATUS_OVERRUN
 * does NOT cover it -- that flag is computed on the host from USB transfer
 * queue state and never reads the fabric, so a drop the fabric absorbed on
 * its own is invisible to it.
 *
 * The two halves cannot tear against each other: both PIOs are driven from
 * ONE 64-bit capture register in the system domain, refreshed as a whole by
 * a handshake crossing from the sample domain (bladerf_core.vhd,
 * U_handshake_rx_overflow / U_handshake_tx_underflow). Either half may be
 * one snapshot stale relative to the counter, never half of one value and
 * half of another. Read order therefore does not matter.
 *
 * Counters are free-running and monotonic; they clear only on fabric reset.
 * The host takes differences between reads rather than expecting zero. */
#define NIOS_PKT_8x32_TARGET_LOSS_COUNTERS   0x86

/* RX data-plane epoch gate control (write-only). ADR-0207 §6: a retune
 * leaves stale pre-retune samples in flight through the FIFO writer; this
 * gate suppresses sample admission from epoch_arm until the host confirms
 * RFIC completion and the first subsequent ADC sample defines the boundary.
 *
 * The addr field carries the command, same discipline as RF_LINK_CFG above
 * and for the same reason: bits 0..2 of the underlying PIO word are
 * toggles, not levels, so the firmware (not a host-side shadow copy) is the
 * only thing allowed to decide what changed since the last write.
 *
 * ARM carries the new epoch_id in `data` bits 7..0; the fabric mirrors it
 * back in RX_EPOCH_STATUS once the gate opens, so the host can tell this
 * epoch's open event apart from an earlier one it never saw close.
 *
 * Host ordering: ARM before the retune's bladerf_set_frequency() call ->
 * COMPLETE once the required RFIC events confirm the retune landed -> poll
 * RX_EPOCH_STATUS until ACTIVE_NEW/ACTIVE or ERROR. ABORT always fails
 * closed in ERROR: after a partial/failed LO operation the old epoch cannot
 * safely be assumed valid. A later explicit ARM starts recovery directly
 * from ERROR; it never reopens the failed epoch. */
#define NIOS_PKT_8x32_TARGET_RX_EPOCH_CTRL   0x87
#define NIOS_PKT_8x32_RX_EPOCH_CMD_ARM       0x00 /* data: 8-bit epoch_id */
#define NIOS_PKT_8x32_RX_EPOCH_CMD_COMPLETE  0x01
#define NIOS_PKT_8x32_RX_EPOCH_CMD_ABORT     0x02

/* Deprecated legacy target retained for old host packets. NIOS accepts but
 * ignores writes; epoch validity never uses fixed sample discard. */
#define NIOS_PKT_8x32_TARGET_RX_EPOCH_SETTLE 0x88

/* RX data-plane epoch gate status (read-only). One word:
 *
 *   bits 31:24  epoch_id        mirrors the ARM that opened this epoch
 *   bits 23:20  state           0=ACTIVE 1=PENDING
 *                                2=WAIT_FIRST_SAMPLE 3=ACTIVE_NEW 4=ERROR
 *   bit  19     discard_active  samples are being suppressed right now
 *   bits 18:0   reserved, read as zero
 *
 * Crosses rx_clock -> sys_clock through its own work.handshake instance
 * (bladerf_core.vhd, U_rx_epoch_status_handshake), same single-register
 * snapshot guarantee as RF_LINK_STATUS above. */
#define NIOS_PKT_8x32_TARGET_RX_EPOCH_STATUS 0x89

/* RX data-plane epoch gate first-valid timestamp (read-only), 64 bits
 * across two targets -- same "a half may be one snapshot stale, never half
 * of one value and half of another" guarantee as LOSS_COUNTERS above, each
 * half behind its own handshake rather than one 64-bit crossing. */
#define NIOS_PKT_8x32_TARGET_RX_EPOCH_TS_LO   0x8a
#define NIOS_PKT_8x32_TARGET_RX_EPOCH_TS_HI   0x8b

/* RX FIFO-writer causes/context, captured from rx_clock into sys_clock as one
 * coherent word. Bits 0..5 are sticky causes; bits 6..30 are GPIF-timeout
 * context. Bit 31 is reserved for the host-side snapshot-valid marker. */
#define NIOS_PKT_8x32_TARGET_RX_FAULT_CAUSES  0x8c
#define NIOS_PKT_8x32_TARGET_TX_RETUNE_GATE   0x91

#define NIOS_PKT_8x32_TX_RETUNE_CMD_TARGET_LO 0u
#define NIOS_PKT_8x32_TX_RETUNE_CMD_TARGET_HI 1u
#define NIOS_PKT_8x32_TX_RETUNE_CMD_ARM       2u
#define NIOS_PKT_8x32_TX_RETUNE_CMD_COMPLETE  3u
#define NIOS_PKT_8x32_TX_RETUNE_CMD_ABORT     4u
#define NIOS_PKT_8x32_TX_RETUNE_CMD_STATUS    5u
#define NIOS_PKT_8x32_TX_RETUNE_CMD_FIFO_FLUSH 6u
#define NIOS_PKT_8x32_TX_RETUNE_CMD_FIFO_RELEASE 7u
#define NIOS_PKT_8x32_TX_RETUNE_STATUS_STATE_MASK 0x3u
#define NIOS_PKT_8x32_TX_RETUNE_STATUS_MUTED (1u << 2)
#define NIOS_PKT_8x32_TX_RETUNE_STATUS_MUTE_EVENT (1u << 3)
#define NIOS_PKT_8x32_TX_RETUNE_STATUS_RESUME_EVENT (1u << 4)
#define NIOS_PKT_8x32_TX_RETUNE_STATUS_ARM_ACK_TOGGLE (1u << 5)
#define NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_FLUSH_BUSY (1u << 6)
/* Fault barrier is armed after sys_clock ACLR and PCLK writer-block ack;
 * read-side clear completion is not implied. */
#define NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_DRAIN_ARMED (1u << 7)
#define NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_FLUSH_ERROR (1u << 8)
#define NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFOS_EMPTY (1u << 9)
#define NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_RELEASED (1u << 10)
#define NIOS_PKT_8x32_TX_RETUNE_STATUS_FIFO_DRAIN_READY (1u << 11)
#define NIOS_PKT_8x32_TX_RETUNE_STATE_ACTIVE 0u
#define NIOS_PKT_8x32_TX_RETUNE_STATE_ARMED 1u
#define NIOS_PKT_8x32_TX_RETUNE_STATE_MUTED 2u
#define NIOS_PKT_8x32_TX_RETUNE_STATE_ERROR 3u
#define NIOS_PKT_8x32_RX_FAULT_SPEED_MISMATCH    (1u << 0)
#define NIOS_PKT_8x32_RX_FAULT_START_NO_PROGRESS (1u << 1)
#define NIOS_PKT_8x32_RX_FAULT_GPIF_TIMEOUT      (1u << 2)
#define NIOS_PKT_8x32_RX_FAULT_PROTOCOL_ERROR    (1u << 3)
#define NIOS_PKT_8x32_RX_FAULT_FIFO_ABORT        (1u << 4)
/* RX writer's progress watchdog expired while the FPGA sample FIFO was full. */
#define NIOS_PKT_8x32_RX_FAULT_FIFO_FULL_AT_STALL (1u << 5)
#define NIOS_PKT_8x32_RX_CTX_META_FIFO_FULL       (1u << 6)
#define NIOS_PKT_8x32_RX_CTX_SAMPLE_VALID         (1u << 7)
#define NIOS_PKT_8x32_RX_CTX_WRITER_HOLDOFF       (1u << 8)
#define NIOS_PKT_8x32_RX_CTX_META_WRITTEN         (1u << 9)
#define NIOS_PKT_8x32_RX_CTX_FIFO_ENOUGH          (1u << 10)
#define NIOS_PKT_8x32_RX_CTX_SAMPLE_FIFO_USEDW_SHIFT 11
/* Fill in 1/512 of the sample FIFO depth (top nine bits of its count). */
#define NIOS_PKT_8x32_RX_CTX_SAMPLE_FIFO_USEDW_MASK  0x000ff800u
#define NIOS_PKT_8x32_RX_CTX_META_FIFO_USEDW_SHIFT   20
#define NIOS_PKT_8x32_RX_CTX_META_FIFO_USEDW_MASK    0x7ff00000u /* exact entries */
#define NIOS_PKT_8x32_RX_FAULT_CAUSES_MASK           0x7fffffffu
/* Set when the context bits are not a stall context but the same snapshot
 * taken on the clock the RX epoch fence dropped with no stall published
 * (sample FIFO fill, writer and GPIF reader state the epoch opened with). */
#define NIOS_PKT_8x32_RX_CTX_FENCE_SNAPSHOT          (1u << 31)
#define NIOS_PKT_8x32_RX_FAULT_STICKY_MASK           0x0000003fu

/* Cumulative deferred NIOS fastlock execution failures. addr 0 is RX, addr 1
 * is TX. Unlike the request ACK, these counters change only after a queued
 * retune's profile load or activation actually fails. */
#define NIOS_PKT_8x32_TARGET_RETUNE2_FAILURES 0x8d
#define NIOS_PKT_8x32_RETUNE2_FAILURES_RX_ADDR 0u
#define NIOS_PKT_8x32_RETUNE2_FAILURES_TX_ADDR 1u

/* Cumulative scheduled NIOS fastlock activations completed successfully.
 * addr 0 is RX, addr 1 is TX. */
#define NIOS_PKT_8x32_TARGET_RETUNE2_SUCCESSES 0x8e
#define NIOS_PKT_8x32_RETUNE2_SUCCESSES_RX_ADDR 0u
#define NIOS_PKT_8x32_RETUNE2_SUCCESSES_TX_ADDR 1u

/* Read a durable scheduled-retune outcome record. Write target 0x8f with
 * addr=success direction RX/TX (0/1) or failure direction RX/TX (2/3),
 * data=outcome sequence, then read fields. Success records use words
 * 0 sequence, 1/2 frequency, 3 NIOS profile, 4/5 scheduled timestamp,
 * 6 command session generation, 7 host request token.
 * Failure records use words 0 sequence, 1/2 scheduled timestamp,
 * 3 NIOS profile, 4 failure stage, 5 command session generation,
 * 6 host request token. Each ring has RETUNE2_QUEUE_MAX entries;
 * a sequence mismatch means the requested record was overwritten. */
#define NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION 0x8f
#define NIOS_PKT_8x32_RETUNE2_COMPLETION_SELECT_RX 0u
#define NIOS_PKT_8x32_RETUNE2_COMPLETION_SELECT_TX 1u
#define NIOS_PKT_8x32_RETUNE2_FAILURE_SELECT_RX 2u
#define NIOS_PKT_8x32_RETUNE2_FAILURE_SELECT_TX 3u
#define NIOS_PKT_8x32_RETUNE2_COMPLETION_SEQUENCE 0u
#define NIOS_PKT_8x32_RETUNE2_COMPLETION_FREQ_LO 1u
#define NIOS_PKT_8x32_RETUNE2_COMPLETION_FREQ_HI 2u
#define NIOS_PKT_8x32_RETUNE2_COMPLETION_PROFILE 3u
#define NIOS_PKT_8x32_RETUNE2_COMPLETION_TS_LO 4u
#define NIOS_PKT_8x32_RETUNE2_COMPLETION_TS_HI 5u
#define NIOS_PKT_8x32_RETUNE2_FAILURE_STAGE 4u
#define NIOS_PKT_8x32_RETUNE2_FAILURE_SESSION_GENERATION 5u
#define NIOS_PKT_8x32_RETUNE2_FAILURE_REQUEST_TOKEN 6u
#define NIOS_PKT_8x32_RETUNE2_COMPLETION_SESSION_GENERATION 6u
#define NIOS_PKT_8x32_RETUNE2_COMPLETION_REQUEST_TOKEN 7u
#define NIOS_PKT_8x32_RETUNE2_COMPLETION_DEPTH 16u

/* Current command-link session generation captured for each NIOS packet.
 * Used to distinguish deferred outcomes retained across USB sessions. */
#define NIOS_PKT_8x32_TARGET_COMMAND_SESSION_GENERATION 0x90

/* NIOS stack/heap high-water mark (read-only, bladeRF 2 xA4 NIOS RAM).
 * At boot the firmware fills the gap between the heap end and the stack
 * pointer with a pattern; addr selects one byte count:
 *   UNTOUCHED  pattern words still intact above the current heap end: the
 *              smallest stack/heap gap seen since boot
 *   HEAP       heap end minus heap start (the allocator never shrinks it,
 *              so this is the heap peak)
 *   STACK      stack top minus the lowest overwritten word above the gap:
 *              the deepest stack seen since boot
 *   REGION     stack top minus heap start, the RAM both share
 * UNTOUCHED + HEAP + STACK == REGION. A stack frame that reserves words it
 * never writes is not seen; the static bound comes from
 * host/misc/nios_stack_budget.py. */
#define NIOS_PKT_8x32_TARGET_NIOS_RAM        0x92
#define NIOS_PKT_8x32_NIOS_RAM_UNTOUCHED     0u
#define NIOS_PKT_8x32_NIOS_RAM_HEAP          1u
#define NIOS_PKT_8x32_NIOS_RAM_STACK         2u
#define NIOS_PKT_8x32_NIOS_RAM_REGION        3u

/* RX spatial whitening FIR, 2x2 complex, 5 taps
 * (doc/development/rx-spatial-mimo-fir-design.md section 2).
 *
 * Write:
 *   addr 0..19  coefficient word into the shadow bank. data [15:0] real,
 *               [31:16] imag, Q2.14. Index (i*2 + j)*5 + k: output lane i,
 *               input lane j, tap k (center tap 2). NIOS waits (bounded)
 *               for the fabric echo; fails at once if the AD9361 data
 *               clock is not running.
 *   COMMIT      data = 8-bit tag. Shadow -> active in one rx_clock edge
 *               and force_identity cleared in the same control word; waits
 *               (bounded) for the commit echo carrying the tag.
 *   IDENTITY    data 0. Sets the force_identity level; returns without
 *               waiting, so it works while the data clock is stopped.
 * Read:
 *   addr 0..19  NIOS mirror of the active (committed) bank
 *   addr 0x20+i NIOS mirror of the shadow bank
 *   STATUS      status word, rx_clock -> sys_clock snapshot:
 *     [4:0] last written index   [5] write echo   [6] commit echo
 *     [7] force_identity applied [15:8] active tag [16] bypass now
 *     [17] active bank identity  [18] both lanes enabled
 *     [19] saturation sticky RX1 [20] saturation sticky RX2 (cleared by
 *     commit)  [31:28] block version: 1 = present, 0 = gateware without it
 * The mirrors are NIOS RAM: a fabric reset (SYS_RST) returns the FPGA bank
 * to identity with tag 0 and does not clear them. Trust a mirror only while
 * STATUS reports the tag of the commit that wrote it. */
#define NIOS_PKT_8x32_TARGET_RX_SPATIAL_FIR    0x93
#define NIOS_PKT_8x32_SFIR_NUM_COEF            20u
#define NIOS_PKT_8x32_SFIR_SHADOW_BASE         0x20u
#define NIOS_PKT_8x32_SFIR_CMD_COMMIT          0x80u
#define NIOS_PKT_8x32_SFIR_CMD_IDENTITY        0x81u
#define NIOS_PKT_8x32_SFIR_ADDR_STATUS         0x80u

#define NIOS_PKT_8x32_SFIR_STATUS_IDX_MASK      0x1Fu
#define NIOS_PKT_8x32_SFIR_STATUS_WR_ECHO       (1u << 5)
#define NIOS_PKT_8x32_SFIR_STATUS_COMMIT_ECHO   (1u << 6)
#define NIOS_PKT_8x32_SFIR_STATUS_FORCE         (1u << 7)
#define NIOS_PKT_8x32_SFIR_STATUS_TAG_SHIFT     8
#define NIOS_PKT_8x32_SFIR_STATUS_TAG_MASK      0xFFu
#define NIOS_PKT_8x32_SFIR_STATUS_BYPASS        (1u << 16)
#define NIOS_PKT_8x32_SFIR_STATUS_IDENTITY      (1u << 17)
#define NIOS_PKT_8x32_SFIR_STATUS_BOTH_LANES    (1u << 18)
#define NIOS_PKT_8x32_SFIR_STATUS_SAT_RX1       (1u << 19)
#define NIOS_PKT_8x32_SFIR_STATUS_SAT_RX2       (1u << 20)
#define NIOS_PKT_8x32_SFIR_STATUS_VERSION_SHIFT 28
#define NIOS_PKT_8x32_SFIR_STATUS_VERSION_MASK  0xFu
#define NIOS_PKT_8x32_SFIR_VERSION              1u

/* NIOS boot nonce (FPGA >= v0.34.0), addr 0. NIOS RAM only.
 *
 * The value is 0 after every NIOS boot, including a full FPGA
 * reconfiguration. A write with non-zero data stores it only while the
 * current value is 0, and succeeds only if the value afterwards equals the
 * written data; a write of 0 fails. Read returns the current value.
 *
 * libbladeRF stamps a host-chosen value before a tagged RFIC command and
 * compares it while that command is pending. A changed value means NIOS
 * rebooted under the pending command: the retirement sequence and
 * transaction IDs restarted, and the command result is gone. The RTL
 * command-session generation cannot show this, because it restarts at 0 on
 * reconfiguration and may count back to the old value. */
#define NIOS_PKT_8x32_TARGET_BOOT_NONCE         0x94

/* RX manual gain indices for RETUNE2 gain-table loads (FPGA >= v0.36.0).
 * Write only, NIOS RAM. addr: gain-table region 0..2
 * (nios_pkt_retune2_gain_table_region()). data[6:0] RX1, data[14:8] RX2
 * full-table index; NIOS_PKT_8x32_RX_GT_INDEX_KEEP for a lane: no index
 * known, keep the driver's dB-preserving re-map; other bits zero.
 *
 * After it loads the table of a region, NIOS writes these indices. They are
 * what bladerf_set_gain() would write for the last requested gain at that
 * region, as libbladeRF re-applies it after a host table reload; the AD9361
 * driver's own re-map keeps the table dB, not the bladeRF gain, whose
 * per-region offset differs. */
#define NIOS_PKT_8x32_TARGET_RX_GAIN_TABLE_INDEX 0x95
#define NIOS_PKT_8x32_RX_GT_INDEX_KEEP           0x7fu

/* OpenCores I2C controller state (read only, bladeRF 2 xA4 power-monitor
 * bus). addr selects one word:
 *   REGS      live core registers: [7:0] PRER lo, [15:8] PRER hi,
 *             [23:16] CTRL, [31:24] SR (RXACK 7, BUSY 6, AL 5, TIP 1)
 *   CORE      [7:0] CR readback (pending STA 7, STO 6, RD 5, WR 4),
 *             [15:8] gateware diagnostic byte: [7] SDA and [6] SCL as the
 *             core samples them, [5] slave_wait (SCL released but low),
 *             [4:0] byte controller state, one-hot, 0 = idle
 *             (START 0, READ 1, WRITE 2, ACK 3, STOP 4)
 *   FAILURE   last failed transfer since boot: [7:0] NIOS_I2C_OP_*,
 *             [15:8] 1-based byte step within the operation,
 *             [23:16] NIOS_I2C_FAIL_*, [31:24] SR when it failed
 *   FAILURES  failed transfers since boot
 *   RECOVERY  [15:0] controller re-initialisations since boot (boot and
 *             first I2C request of each host command session),
 *             [23:16] NIOS_I2C_RECOVERY_* flags of the last one,
 *             [31:24] diagnostic byte after it
 * Reads do not touch the bus. */
#define NIOS_PKT_8x32_TARGET_I2C_DIAG           0x96
#define NIOS_PKT_8x32_I2C_DIAG_REGS             0u
#define NIOS_PKT_8x32_I2C_DIAG_CORE             1u
#define NIOS_PKT_8x32_I2C_DIAG_FAILURE          2u
#define NIOS_PKT_8x32_I2C_DIAG_FAILURES         3u
#define NIOS_PKT_8x32_I2C_DIAG_RECOVERY         4u

#define NIOS_I2C_OP_SI5338_READ                 1u
#define NIOS_I2C_OP_SI5338_WRITE                2u
#define NIOS_I2C_OP_INA219_READ                 3u
#define NIOS_I2C_OP_INA219_WRITE                4u
#define NIOS_I2C_OP_RECOVERY                    5u

#define NIOS_I2C_FAIL_TIP_ASSERT                1u  /* TIP never rose */
#define NIOS_I2C_FAIL_TIP_CLEAR                 2u  /* TIP never fell */
#define NIOS_I2C_FAIL_NACK                      3u
#define NIOS_I2C_FAIL_ARBITRATION               4u  /* AL: SDA low when
                                                       released, or a STOP
                                                       not requested */

#define NIOS_I2C_RECOVERY_SOFT_RESET            (1u << 0)
#define NIOS_I2C_RECOVERY_SDA_LOW               (1u << 1)
#define NIOS_I2C_RECOVERY_CLOCKED               (1u << 2)
#define NIOS_I2C_RECOVERY_STOP                  (1u << 3)
#define NIOS_I2C_RECOVERY_FAILED                (1u << 4)

static inline bool nios_pkt_8x32_rx_gt_index_valid(uint8_t addr,
                                                   uint32_t data)
{
    return addr <= 2 && (data & ~UINT32_C(0x7f7f)) == 0;
}

/* Write-once store rule shared by NIOS and the host tests. */
static inline bool nios_pkt_8x32_boot_nonce_store(uint32_t *current,
                                                  uint32_t requested)
{
    if (requested == 0) {
        return false;
    }
    if (*current == 0) {
        *current = requested;
    }
    return *current == requested;
}

/* FPGA status PIOs are independent of the RFIC and remain safe while a
 * retained RETUNE2 operation owns it. Completion-record writes only select
 * which NIOS-owned RAM record subsequent reads observe. Gate COMPLETE and
 * ABORT only control the FPGA TX mute state; ARM and target writes stay
 * blocked until RFIC ownership is released. */
static inline bool nios_pkt_8x32_rfic_owner_access_safe(uint8_t target,
                                                         bool write,
                                                         uint8_t addr,
                                                         uint32_t data)
{
    if (target == NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION) {
        return true;
    }
    /* A host resolving a pending RFIC command checks the nonce while that
     * command's callback still owns the RFIC. */
    if (target == NIOS_PKT_8x32_TARGET_BOOT_NONCE) {
        return addr == 0;
    }
    /* NIOS RAM only; a gain-table load already in flight copied its index
     * at start, so the write affects the next load. */
    if (target == NIOS_PKT_8x32_TARGET_RX_GAIN_TABLE_INDEX && write) {
        return true;
    }
    /* RX epoch ABORT only toggles the fail-closed gate PIO, as the TX gate
     * ABORT below; a queued retune's RFIC work must not refuse it. */
    if (target == NIOS_PKT_8x32_TARGET_RX_EPOCH_CTRL && write) {
        return addr == NIOS_PKT_8x32_RX_EPOCH_CMD_ABORT && data == 0;
    }
    if (target == NIOS_PKT_8x32_TARGET_TX_RETUNE_GATE && write) {
        return data == 0 &&
            (addr == NIOS_PKT_8x32_TX_RETUNE_CMD_COMPLETE ||
             addr == NIOS_PKT_8x32_TX_RETUNE_CMD_ABORT);
    }
    /* RX spatial FIR: FPGA PIOs only. The fail-safe IDENTITY level and all
     * reads stay available; coefficient writes and COMMIT wait for the
     * owner like any other write. */
    if (target == NIOS_PKT_8x32_TARGET_RX_SPATIAL_FIR) {
        return !write ||
            (addr == NIOS_PKT_8x32_SFIR_CMD_IDENTITY && data == 0);
    }
    if (write) {
        return false;
    }
    if (target == NIOS_PKT_8x32_TARGET_RETUNE2_SUCCESSES ||
        target == NIOS_PKT_8x32_TARGET_RETUNE2_FAILURES ||
        target == NIOS_PKT_8x32_TARGET_RF_LINK_STATUS ||
        target == NIOS_PKT_8x32_TARGET_LOSS_COUNTERS ||
        target == NIOS_PKT_8x32_TARGET_RX_EPOCH_STATUS ||
        target == NIOS_PKT_8x32_TARGET_NIOS_RAM ||
        target == NIOS_PKT_8x32_TARGET_I2C_DIAG ||
        /* NIOS RAM and the RFFE PIO: bladerf_schedule_retune reads both
         * while an earlier scheduled request still uploads or recalls. */
        target == NIOS_PKT_8x32_TARGET_COMMAND_SESSION_GENERATION ||
        target == NIOS_PKT_8x32_TARGET_RFFE_CSR) {
        return true;
    }
    return target == NIOS_PKT_8x32_TARGET_TX_RETUNE_GATE &&
           addr == NIOS_PKT_8x32_TX_RETUNE_CMD_STATUS;
}



/* RX_EPOCH_STATUS word layout, shared between the Nios firmware that
 * composes it (rx_epoch_gate.vhd via bladerf_core.vhd) and the host that
 * decodes it (rf_transition.c) -- one definition, not two copies that can
 * drift apart. See NIOS_PKT_8x32_TARGET_RX_EPOCH_STATUS above for the bit
 * table. */
#define NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_SHIFT 24
#define NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_MASK  0xFFu
#define NIOS_PKT_8x32_RX_EPOCH_STATUS_STATE_SHIFT    20
#define NIOS_PKT_8x32_RX_EPOCH_STATUS_STATE_MASK     0xFu
#define NIOS_PKT_8x32_RX_EPOCH_STATUS_META_ENABLED   (1u << 18)
#define NIOS_PKT_8x32_RX_EPOCH_STATUS_DISCARD_ACTIVE (1u << 19)

#define NIOS_PKT_8x32_RX_EPOCH_STATE_ACTIVE      0x0u
#define NIOS_PKT_8x32_RX_EPOCH_STATE_PENDING     0x1u
#define NIOS_PKT_8x32_RX_EPOCH_STATE_WAIT_FIRST_SAMPLE 0x2u
/* Source compatibility only: state 2 waits for an ADC valid event; it does
 * not count or discard a fixed number of samples. */
#define NIOS_PKT_8x32_RX_EPOCH_STATE_SETTLING \
    NIOS_PKT_8x32_RX_EPOCH_STATE_WAIT_FIRST_SAMPLE
#define NIOS_PKT_8x32_RX_EPOCH_STATE_ACTIVE_NEW  0x3u
#define NIOS_PKT_8x32_RX_EPOCH_STATE_ERROR       0x4u

/* RFIC writes may start only after the matching epoch is actually fenced.
 * PENDING reports controller state; DISCARD_ACTIVE is the independent
 * data-path acknowledgement that the gate is suppressing ADC IQ. */
static inline bool nios_pkt_8x32_rx_epoch_status_is_fenced(
    uint32_t status, uint8_t expected_epoch_id)
{
    const uint8_t state = (uint8_t)((status >>
        NIOS_PKT_8x32_RX_EPOCH_STATUS_STATE_SHIFT) &
        NIOS_PKT_8x32_RX_EPOCH_STATUS_STATE_MASK);
    const uint8_t epoch_id = (uint8_t)((status >>
        NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_SHIFT) &
        NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_MASK);

    return state == NIOS_PKT_8x32_RX_EPOCH_STATE_PENDING &&
        epoch_id == expected_epoch_id &&
        (status & NIOS_PKT_8x32_RX_EPOCH_STATUS_DISCARD_ACTIVE) != 0;
}

/* A transition is complete only when the gate is open for the exact epoch
 * armed by the host. ACTIVE alone is insufficient: it can describe a prior
 * epoch if status is stale or a control command was lost. DISCARD_ACTIVE is
 * checked separately because ARM/ABORT fences the sample path immediately,
 * while the registered state field can still report ACTIVE for one cycle. */
static inline bool nios_pkt_8x32_rx_epoch_status_is_active(
    uint32_t status, uint8_t expected_epoch_id)
{
    const uint8_t state = (uint8_t)((status >>
        NIOS_PKT_8x32_RX_EPOCH_STATUS_STATE_SHIFT) &
        NIOS_PKT_8x32_RX_EPOCH_STATUS_STATE_MASK);
    const uint8_t epoch_id = (uint8_t)((status >>
        NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_SHIFT) &
        NIOS_PKT_8x32_RX_EPOCH_STATUS_EPOCH_ID_MASK);

    return (status & NIOS_PKT_8x32_RX_EPOCH_STATUS_DISCARD_ACTIVE) == 0 &&
        epoch_id == expected_epoch_id &&
        (state == NIOS_PKT_8x32_RX_EPOCH_STATE_ACTIVE_NEW ||
         state == NIOS_PKT_8x32_RX_EPOCH_STATE_ACTIVE);
}

#define NIOS_PKT_8x32_RF_LINK_CMD_SET_SPEED     0x00 /* data: 0 = SS, 1 = HS */
#define NIOS_PKT_8x32_RF_LINK_CMD_SET_TAG       0x01 /* data: 8-bit host tag */
#define NIOS_PKT_8x32_RF_LINK_CMD_START         0x02
#define NIOS_PKT_8x32_RF_LINK_CMD_STOP          0x03
#define NIOS_PKT_8x32_RF_LINK_CMD_CLEAR_FAULTS  0x04

/* Flag bits */
#define NIOS_PKT_8x32_FLAG_WRITE      (1 << 0)
#define NIOS_PKT_8x32_FLAG_SUCCESS    (1 << 1)

/* Function to convert target ID to string */
static inline const char* target2str(uint8_t target_id) {
    switch (target_id) {
        case NIOS_PKT_8x32_TARGET_VERSION:
            return "FPGA Version";
        case NIOS_PKT_8x32_TARGET_CONTROL:
            return "FPGA Control/Config Register";
        case NIOS_PKT_8x32_TARGET_ADF4351:
            return "XB-200 ADF4351 Register (Write-Only)";
        case NIOS_PKT_8x32_TARGET_RFFE_CSR:
            return "RFFE Control & Status GPIO";
        case NIOS_PKT_8x32_TARGET_ADF400X:
            return "ADF400x Config";
        case NIOS_PKT_8x32_TARGET_FASTLOCK:
            return "AD9361 Fast Lock Profile";

        case NIOS_PKT_8x32_TARGET_RX_EPOCH_CTRL:
            return "RX Epoch Gate Control (Write-Only)";
        case NIOS_PKT_8x32_TARGET_RX_EPOCH_SETTLE:
            return "Deprecated RX Epoch Sample-Discard Target (Ignored)";
        case NIOS_PKT_8x32_TARGET_RX_EPOCH_STATUS:
            return "RX Epoch Gate Status";
        case NIOS_PKT_8x32_TARGET_RX_EPOCH_TS_LO:
            return "RX Epoch Gate First-Valid Timestamp, Low Word";
        case NIOS_PKT_8x32_TARGET_RX_EPOCH_TS_HI:
            return "RX Epoch Gate First-Valid Timestamp, High Word";
        case NIOS_PKT_8x32_TARGET_TX_RETUNE_GATE:
            return "Timestamped TX Retune Gate";
        case NIOS_PKT_8x32_TARGET_RETUNE2_FAILURES:
            return "Deferred Retune2 Execution Failure Counter";
        case NIOS_PKT_8x32_TARGET_RETUNE2_SUCCESSES:
            return "Completed Retune2 Activation Counter";
        case NIOS_PKT_8x32_TARGET_RETUNE2_COMPLETION:
            return "Retune2 Applied Completion Record";

        /* Reserved for user customizations */
        case NIOS_PKT_8x32_TARGET_USR1:
            return "User Defined 1";
        case NIOS_PKT_8x32_TARGET_USR128:
            return "User Defined 128";

        default:
            return "Unknown Target ID";
    }
}

/* Pack the request buffer */
static inline void nios_pkt_8x32_pack(uint8_t *buf, uint8_t target, bool write,
                                      uint8_t addr, uint32_t data)
{
    buf[NIOS_PKT_8x32_IDX_MAGIC]     = NIOS_PKT_8x32_MAGIC;
    buf[NIOS_PKT_8x32_IDX_TARGET_ID] = target;

    if (write) {
        buf[NIOS_PKT_8x32_IDX_FLAGS] = NIOS_PKT_8x32_FLAG_WRITE;
    } else {
        buf[NIOS_PKT_8x32_IDX_FLAGS] = 0x00;
    }

    buf[NIOS_PKT_8x32_IDX_RESV1] = 0x00;

    buf[NIOS_PKT_8x32_IDX_ADDR] = addr;

    buf[NIOS_PKT_8x32_IDX_DATA + 0] = data & 0xff;
    buf[NIOS_PKT_8x32_IDX_DATA + 1] = (data >> 8);
    buf[NIOS_PKT_8x32_IDX_DATA + 2] = (data >> 16);
    buf[NIOS_PKT_8x32_IDX_DATA + 3] = (data >> 24);

    buf[NIOS_PKT_8x32_IDX_RESV2 + 0] = 0x00;
    buf[NIOS_PKT_8x32_IDX_RESV2 + 1] = 0x00;
    buf[NIOS_PKT_8x32_IDX_RESV2 + 2] = 0x00;
    buf[NIOS_PKT_8x32_IDX_RESV2 + 3] = 0x00;
    buf[NIOS_PKT_8x32_IDX_RESV2 + 4] = 0x00;
    buf[NIOS_PKT_8x32_IDX_RESV2 + 5] = 0x00;
    buf[NIOS_PKT_8x32_IDX_RESV2 + 6] = 0x00;
}

/* Unpack the request buffer */
static inline void nios_pkt_8x32_unpack(const uint8_t *buf, uint8_t *target,
                                        bool *write, uint8_t *addr,
                                        uint32_t *data)
{
    if (target != NULL) {
        *target = buf[NIOS_PKT_8x32_IDX_TARGET_ID];
    }

    if (write != NULL) {
        *write  = (buf[NIOS_PKT_8x32_IDX_FLAGS] & NIOS_PKT_8x32_FLAG_WRITE) != 0;
    }

    if (addr != NULL) {
        *addr   = buf[NIOS_PKT_8x32_IDX_ADDR];
    }

    if (data != NULL) {
        *data   = ((uint32_t) buf[NIOS_PKT_8x32_IDX_DATA + 0] << 0)  |
                  ((uint32_t) buf[NIOS_PKT_8x32_IDX_DATA + 1] << 8)  |
                  ((uint32_t) buf[NIOS_PKT_8x32_IDX_DATA + 2] << 16) |
                  ((uint32_t) buf[NIOS_PKT_8x32_IDX_DATA + 3] << 24);
    }
}

/* Pack the response buffer */
static inline void nios_pkt_8x32_resp_pack(uint8_t *buf, uint8_t target,
                                           bool write, uint8_t addr,
                                           uint32_t data, bool success)
{
    nios_pkt_8x32_pack(buf, target, write, addr, data);

    if (success) {
        buf[NIOS_PKT_8x32_IDX_FLAGS] |= NIOS_PKT_8x32_FLAG_SUCCESS;
    }
}

/* Unpack the response buffer */
static inline void nios_pkt_8x32_resp_unpack(const uint8_t *buf,
                                             uint8_t *target, bool *write,
                                             uint8_t *addr, uint32_t *data,
                                             bool *success)
{
    nios_pkt_8x32_unpack(buf, target, write, addr, data);

    if ((buf[NIOS_PKT_8x32_IDX_FLAGS] & NIOS_PKT_8x32_FLAG_SUCCESS) != 0) {
        *success = true;
    } else {
        *success = false;
    }
}

#endif
