#include <assert.h>
#include <stdio.h>

#include "rx_loss_counter_policy.h"

/* sdr-scanner live414: RX session restarted with TX idle while the FX3 did
 * not reset the sample domain; the counter still held 914 from the earlier
 * session. A baseline of 0 reported those 914 as a loss of the new session. */
static void restart_without_reset_is_not_a_loss(void)
{
    uint64_t last = 0;
    bool valid = false;
    uint64_t const counter_at_start = 914;

    assert(bladerf2_rx_loss_baseline_point(true, false) ==
           BLADERF2_RX_LOSS_BASELINE_AFTER_ENABLE);
    /* baseline read from the device after enable_module, before START */
    last = counter_at_start;
    valid = true;
    assert(bladerf2_rx_loss_observe(&last, &valid, 914) ==
           BLADERF2_RX_LOSS_UNCHANGED);
    /* a real overflow in this session is still reported */
    assert(bladerf2_rx_loss_observe(&last, &valid, 915) ==
           BLADERF2_RX_LOSS_REPORT);
    assert(last == 915);
}

static void baseline_points(void)
{
    assert(bladerf2_rx_loss_baseline_point(false, false) ==
           BLADERF2_RX_LOSS_BASELINE_NONE);
    assert(bladerf2_rx_loss_baseline_point(false, true) ==
           BLADERF2_RX_LOSS_BASELINE_NONE);
    assert(bladerf2_rx_loss_baseline_point(true, true) ==
           BLADERF2_RX_LOSS_BASELINE_BEFORE_ENABLE);
}

static void observe_transitions(void)
{
    uint64_t last = 0;
    bool valid = false;

    assert(bladerf2_rx_loss_observe(&last, &valid, 3884) ==
           BLADERF2_RX_LOSS_BASELINE_SET);
    assert(valid && last == 3884);
    assert(bladerf2_rx_loss_observe(&last, &valid, 3825) ==
           BLADERF2_RX_LOSS_COUNTER_RESET);
    assert(last == 3825);
    assert(bladerf2_rx_loss_observe(&last, &valid, 3825) ==
           BLADERF2_RX_LOSS_UNCHANGED);
}

int main(void)
{
    restart_without_reset_is_not_a_loss();
    baseline_points();
    observe_transitions();
    printf("rx loss counter policy: PASS\n");
    return 0;
}
