#ifndef BLADERF2_RX_LOSS_COUNTER_POLICY_H_
#define BLADERF2_RX_LOSS_COUNTER_POLICY_H_

#include <stdbool.h>
#include <stdint.h>

/* RX loss-counter accounting of a streaming session.
 *
 * The FPGA RX overflow counter (fifo_writer overflow_count) resets only with
 * the sample-domain reset, which the FX3 pulses only when both RX_EN and
 * TX_EN were low. A new RX session therefore may start with a non-zero
 * counter, so its baseline is always read from the device - before the lane
 * changes when the other direction already streams, after enable_module
 * (after any reset) and before START when it does not. */

enum bladerf2_rx_loss_baseline_point {
    BLADERF2_RX_LOSS_BASELINE_NONE = 0,     /* not the first RX enable */
    BLADERF2_RX_LOSS_BASELINE_BEFORE_ENABLE, /* other direction streams */
    BLADERF2_RX_LOSS_BASELINE_AFTER_ENABLE,  /* idle: after reset, pre-START */
};

static inline enum bladerf2_rx_loss_baseline_point
bladerf2_rx_loss_baseline_point(bool rx_first_enable,
                                bool other_direction_active)
{
    if (!rx_first_enable) {
        return BLADERF2_RX_LOSS_BASELINE_NONE;
    }
    return other_direction_active ? BLADERF2_RX_LOSS_BASELINE_BEFORE_ENABLE
                                  : BLADERF2_RX_LOSS_BASELINE_AFTER_ENABLE;
}

enum bladerf2_rx_loss_observation {
    BLADERF2_RX_LOSS_UNCHANGED = 0,
    BLADERF2_RX_LOSS_BASELINE_SET, /* no baseline yet: adopt, no report */
    BLADERF2_RX_LOSS_REPORT,       /* counter grew: a loss in this session */
    BLADERF2_RX_LOSS_COUNTER_RESET /* counter went back: reset under us */
};

/* Classify one polled counter value against the session baseline and
 * advance the baseline. */
static inline enum bladerf2_rx_loss_observation
bladerf2_rx_loss_observe(uint64_t *last, bool *valid, uint64_t count)
{
    if (!*valid) {
        *last = count;
        *valid = true;
        return BLADERF2_RX_LOSS_BASELINE_SET;
    }
    if (count < *last) {
        *last = count;
        return BLADERF2_RX_LOSS_COUNTER_RESET;
    }
    if (count > *last) {
        *last = count;
        return BLADERF2_RX_LOSS_REPORT;
    }
    return BLADERF2_RX_LOSS_UNCHANGED;
}

#endif
