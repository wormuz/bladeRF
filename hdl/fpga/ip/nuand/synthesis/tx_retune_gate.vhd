-- Timestamp-aligned TX baseband fence for an RFPLL transition.
-- The sample/metadata FIFOs continue draining on their original timeline;
-- only the DAC IQ values are replaced with zero from the requested boundary
-- until the host confirms the final RFIC state. This preserves packet/FIFO
-- alignment and makes the muted interval observable instead of replaying
-- stale queued IQ after the retune.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fifo_readwrite_p.all;

entity tx_retune_gate is
    generic (
        NUM_STREAMS : natural := 2
    );
    port (
        clock               : in  std_logic;
        reset               : in  std_logic;
        timestamp           : in  unsigned(63 downto 0);
        timestamp_reset     : in  std_logic := '0';

        arm                 : in  std_logic := '0';
        arm_immediate       : in  std_logic := '0';
        target_timestamp    : in  unsigned(63 downto 0) := (others => '0');
        complete            : in  std_logic := '0';
        abort               : in  std_logic := '0';
        underflow           : in  std_logic := '0';

        in_samples          : in  sample_streams_t(0 to NUM_STREAMS-1);
        out_samples         : out sample_streams_t(0 to NUM_STREAMS-1);

        state               : out unsigned(1 downto 0) := "00";
        muted               : out std_logic := '0';
        mute_start_event    : out std_logic := '0';
        resume_event        : out std_logic := '0';
        mute_start_timestamp : out unsigned(63 downto 0) := (others => '0');
        muted_sample_count  : out unsigned(63 downto 0) := (others => '0')
    );
end entity;

architecture rtl of tx_retune_gate is
    type timestamp_order_parts_t is record
        sign_diff : std_logic;
        high_eq   : std_logic;
        high_lt   : std_logic;
        high_gt   : std_logic;
        low_lt    : std_logic;
        low_gt    : std_logic;
    end record;

    constant STATE_ACTIVE : unsigned(1 downto 0) := "00";
    constant STATE_ARMED  : unsigned(1 downto 0) := "01";
    constant STATE_MUTED  : unsigned(1 downto 0) := "10";
    constant STATE_ERROR  : unsigned(1 downto 0) := "11";

    signal state_i : unsigned(1 downto 0) := STATE_ACTIVE;
    signal state_accepts_first_i : std_logic := '1';
    signal state_armed_i : std_logic := '0';
    signal target_bank0_i : unsigned(63 downto 0) := (others => '0');
    signal target_bank1_i : unsigned(63 downto 0) := (others => '0');
    signal target_bank_select_i : std_logic := '0';
    signal target_bank_effective_select_i : std_logic;
    signal target_bank_active_write_i : std_logic;
    signal target_bank_armed_write_i : std_logic;
    signal target_bank0_write_en_i : std_logic;
    signal target_bank1_write_en_i : std_logic;
    attribute keep : boolean;
    attribute keep of target_bank_active_write_i : signal is TRUE;
    attribute keep of target_bank_armed_write_i : signal is TRUE;
    attribute keep of target_bank0_write_en_i : signal is TRUE;
    attribute keep of target_bank1_write_en_i : signal is TRUE;
    signal target_reached_bank0_i : std_logic;
    signal target_reached_bank1_i : std_logic;
    signal target_reached_i : std_logic;
    -- Lookahead form of "timestamp has reached the bank target" (see
    -- reach_lookahead): the 64-bit subtract ends in these flops instead of
    -- running on through the bank select into the state register.
    signal reached_ge_bank0_r : std_logic := '0';
    signal reached_ge_bank1_r : std_logic := '0';
    signal reached_m1_bank0_r : std_logic := '0';
    signal reached_m1_bank1_r : std_logic := '0';
    signal timestamp_lsb_r    : std_logic := '0';
    signal reached_ge_target_r : std_logic := '0';
    signal reached_m1_target_r : std_logic := '0';
    signal target_m1_r         : unsigned(63 downto 0) := (others => '1');
    signal target_bank0_m1_i   : unsigned(63 downto 0) := (others => '1');
    signal target_bank1_m1_i   : unsigned(63 downto 0) := (others => '1');
    signal bank0_fresh_r       : std_logic_vector(1 downto 0) := "00";
    signal bank1_fresh_r       : std_logic_vector(1 downto 0) := "00";
    signal timestamp_ticked_i  : std_logic;
    signal timestamp_reset_r   : std_logic := '0';
    signal reached_valid_i     : std_logic;
    signal target_reached_target_i : std_logic;
    signal target_after_bank0_i : std_logic;
    signal target_after_bank1_i : std_logic;
    signal target_after_stage0_bank0_i : timestamp_order_parts_t;
    signal target_after_stage0_bank1_i : timestamp_order_parts_t;
    signal target_after_stage1_bank0_i : timestamp_order_parts_t := (
        sign_diff => '0', high_eq => '1', high_lt => '0', high_gt => '0',
        low_lt => '0', low_gt => '0');
    signal target_after_stage1_bank1_i : timestamp_order_parts_t := (
        sign_diff => '0', high_eq => '1', high_lt => '0', high_gt => '0',
        low_lt => '0', low_gt => '0');
    signal replacement_compare_pending_i : std_logic := '0';
    signal immediate_i : std_logic := '0';
    signal muted_i : std_logic := '0';
    signal abort_i : std_logic;
    signal mute_start_timestamp_i : unsigned(63 downto 0) := (others => '0');
    signal muted_sample_count_i : unsigned(63 downto 0) := (others => '0');

    -- Modulo half-range ordering: a signed 64-bit difference is nonnegative
    -- exactly when current_ts has reached target_ts. Keep this as one native
    -- arithmetic operation so Quartus can map the compare onto the Cyclone V
    -- carry chain; the hand-built 16-bit borrow tree mapped through MLAB/LAB
    -- stages and became the critical timestamp-to-DAC path.
    function timestamp_reached(
        current_ts : unsigned(63 downto 0);
        target_ts  : unsigned(63 downto 0)
    ) return boolean is
        variable delta : signed(63 downto 0);
    begin
        delta := signed(current_ts) - signed(target_ts);
        return delta(63) = '0';
    end function;

    -- a < b as the borrow of a - b, a carry chain: the relational operators
    -- became four-level LUT trees from target_timestamp (-0.069 ns, hosted
    -- A4 2026-10-23).
    function less_than(a, b : unsigned) return std_logic is
        variable d : unsigned(a'length downto 0);
    begin
        d := ('0' & a) - ('0' & b);
        return d(a'length);
    end function;

    -- Partial comparisons for the queued-boundary ordering pipeline. Splitting
    -- the low 63-bit lexicographic compare lets Quartus register the two
    -- halves before the final one-bit decision, instead of routing a full
    -- timestamp comparator into the bank selector in one cycle.
    function timestamp_order_parts(
        left_ts  : unsigned(63 downto 0);
        right_ts : unsigned(63 downto 0)
    ) return timestamp_order_parts_t is
        variable parts : timestamp_order_parts_t;
    begin
        parts.sign_diff := left_ts(63) xor right_ts(63);
        if left_ts(62 downto 32) = right_ts(62 downto 32) then
            parts.high_eq := '1';
        else
            parts.high_eq := '0';
        end if;
        parts.high_lt := less_than(left_ts(62 downto 32), right_ts(62 downto 32));
        parts.high_gt := less_than(right_ts(62 downto 32), left_ts(62 downto 32));
        parts.low_lt := less_than(left_ts(31 downto 0), right_ts(31 downto 0));
        parts.low_gt := less_than(right_ts(31 downto 0), left_ts(31 downto 0));
        return parts;
    end function;

    function timestamp_after(parts : timestamp_order_parts_t)
        return boolean is
    begin
        if parts.sign_diff = '1' then
            return parts.high_lt = '1' or
                   (parts.high_eq = '1' and parts.low_lt = '1');
        end if;
        return parts.high_gt = '1' or
               (parts.high_eq = '1' and parts.low_gt = '1');
    end function;
begin
    -- Compare each target bank in parallel and select the one-bit result.
    -- This keeps the bank selector out of the 64-bit timestamp comparator.
    -- The TX timestamp counter (time_tamer) only holds or adds one per
    -- clock, so "reached this clock" is known from the previous clock:
    -- it had already reached the target, or it stood one tick short and
    -- has ticked since (its LSB changed). Both terms are registered and
    -- each ends a short path: "had reached" is the sign of one subtract
    -- from two registers, "one tick short" is an equality against the
    -- registered target-minus-one. No mux and no second arithmetic stage
    -- sits in front of either (build 20c6d6cf compared against the muxed
    -- next bank value and tested the difference for -1 in the same clock:
    -- Slow 0C setup -0.594 ns; the direct compare of build 94e81acd failed
    -- by -0.122 ns into state_i).
    -- A third unit follows target_timestamp itself. The controller holds
    -- the target for three clocks before ARM (arm_pending, arm_compare_lead,
    -- arm), so on the ARM edge this unit already describes the value the
    -- bank is about to take: it answers the ARM-edge compare and stands in
    -- for a bank during the one clock after that bank was written.
    -- A counter reset (tx.vhd timestamp_reset, asynchronous to the count) is
    -- the one step that is not hold-or-increment: from target - 1 it would
    -- read as a tick onto the target. In the first clock of that reset no
    -- term is used; the following clock compares against the reset count.
    -- The fresh window also needs the target unchanged for one clock after
    -- ARM; the control handshake cannot deliver a new word that soon.
    reach_lookahead : process(clock, reset)
        variable d0, d1, dt : signed(63 downto 0);
    begin
        if reset = '1' then
            reached_ge_bank0_r <= '0';
            reached_ge_bank1_r <= '0';
            reached_ge_target_r <= '0';
            reached_m1_bank0_r <= '0';
            reached_m1_bank1_r <= '0';
            reached_m1_target_r <= '0';
            target_m1_r        <= (others => '1');
            bank0_fresh_r      <= "00";
            target_bank0_m1_i  <= (others => '1');
            target_bank1_m1_i  <= (others => '1');
            bank1_fresh_r      <= "00";
            timestamp_lsb_r    <= '0';
            timestamp_reset_r  <= '0';
        elsif rising_edge(clock) then
            d0 := signed(timestamp) - signed(target_bank0_i);
            d1 := signed(timestamp) - signed(target_bank1_i);
            dt := signed(timestamp) - signed(target_timestamp);
            reached_ge_bank0_r  <= not d0(63);
            reached_ge_bank1_r  <= not d1(63);
            reached_ge_target_r <= not dt(63);
            target_m1_r <= target_timestamp - 1;
            if timestamp = target_bank0_m1_i then
                reached_m1_bank0_r <= '1';
            else
                reached_m1_bank0_r <= '0';
            end if;
            if timestamp = target_bank1_m1_i then
                reached_m1_bank1_r <= '1';
            else
                reached_m1_bank1_r <= '0';
            end if;
            if timestamp = target_m1_r then
                reached_m1_target_r <= '1';
            else
                reached_m1_target_r <= '0';
            end if;
            target_bank0_m1_i <= target_bank0_i - 1;
            target_bank1_m1_i <= target_bank1_i - 1;
            bank0_fresh_r   <= bank0_fresh_r(0) & target_bank0_write_en_i;
            bank1_fresh_r   <= bank1_fresh_r(0) & target_bank1_write_en_i;
            timestamp_lsb_r <= timestamp(0);
            timestamp_reset_r <= timestamp_reset;
        end if;
    end process;

    timestamp_ticked_i <= timestamp(0) xor timestamp_lsb_r;
    reached_valid_i <= not (timestamp_reset and not timestamp_reset_r);
    target_reached_target_i <= reached_valid_i and
        (reached_ge_target_r or (reached_m1_target_r and timestamp_ticked_i));
    target_reached_bank0_i <= target_reached_target_i when bank0_fresh_r /= "00"
        else reached_valid_i and
             (reached_ge_bank0_r or (reached_m1_bank0_r and timestamp_ticked_i));
    target_reached_bank1_i <= target_reached_target_i when bank1_fresh_r /= "00"
        else reached_valid_i and
             (reached_ge_bank1_r or (reached_m1_bank1_r and timestamp_ticked_i));

    -- synthesis translate_off
    lookahead_check : process(clock)
        variable direct : boolean;
    begin
        if rising_edge(clock) and reset = '0' and state_i = STATE_ARMED and
           reached_valid_i = '1' then
            if target_bank_select_i = '1' then
                direct := timestamp_reached(timestamp, target_bank1_i);
            else
                direct := timestamp_reached(timestamp, target_bank0_i);
            end if;
            assert (target_reached_i = '1') = direct
                report "tx_retune_gate: lookahead reach differs from the direct compare"
                severity error;
        end if;
        if rising_edge(clock) and reset = '0' and arm = '1' and
           reached_valid_i = '1' then
            assert (target_reached_target_i = '1') =
                   timestamp_reached(timestamp, target_timestamp)
                report "tx_retune_gate: lookahead reach of the ARM target differs from the direct compare"
                severity error;
        end if;
    end process;
    -- synthesis translate_on
    target_reached_i <= target_reached_bank1_i when target_bank_select_i = '1'
                        else target_reached_bank0_i;
    target_after_stage0_bank0_i <= timestamp_order_parts(
        target_bank0_i, target_timestamp);
    target_after_stage0_bank1_i <= timestamp_order_parts(
        target_bank1_i, target_timestamp);
    -- Keep the 32-bit partial comparisons out of a single RX-clock path.
    -- The controller gives the target timestamp a lead interval before ARM;
    -- stage 1 captures partials, then the registered result below is ready
    -- before the gate consumes ARM. Keeping the final selector input
    -- registered prevents comparator logic from feeding the 64-bit bank
    -- write mux in the same cycle.
    compare_timestamp_parts : process(clock, reset)
    begin
        if reset = '1' then
            target_after_stage1_bank0_i <= (
                sign_diff => '0', high_eq => '1', high_lt => '0',
                high_gt => '0', low_lt => '0', low_gt => '0');
            target_after_stage1_bank1_i <= (
                sign_diff => '0', high_eq => '1', high_lt => '0',
                high_gt => '0', low_lt => '0', low_gt => '0');
        elsif rising_edge(clock) then
            target_after_stage1_bank0_i <= target_after_stage0_bank0_i;
            target_after_stage1_bank1_i <= target_after_stage0_bank1_i;
        end if;
    end process;

    compare_timestamp_order : process(clock, reset)
    begin
        if reset = '1' then
            target_after_bank0_i <= '0';
            target_after_bank1_i <= '0';
        elsif rising_edge(clock) then
            if timestamp_after(target_after_stage1_bank0_i) then
                target_after_bank0_i <= '1';
            else
                target_after_bank0_i <= '0';
            end if;
            if timestamp_after(target_after_stage1_bank1_i) then
                target_after_bank1_i <= '1';
            else
                target_after_bank1_i <= '0';
            end if;
        end if;
    end process;

    -- The target timestamp and each bank are registered for a full compare
    -- stage before selector feedback. This effective selector also directs a
    -- back-to-back request into the bank that remains inactive after the
    -- pending comparison resolves.
    target_bank_effective_select_i <=
        (target_bank_select_i and not target_after_bank1_i) or
        (not target_bank_select_i and target_after_bank0_i)
        when state_armed_i = '1' and replacement_compare_pending_i = '1'
        else target_bank_select_i;

    -- FIFO underflow is a local data-plane fault. Mute in this gate rather
    -- than waiting for the host's periodic fault monitor.
    abort_i <= abort or underflow;

    -- Factor command acceptance from bank selection. The fitted path was
    -- selector-Q into the 64-bit bank D mux; with this structure it drives
    -- only the local bank-enable gates.
    target_bank_active_write_i <= '1' when abort_i = '0' and arm = '1' and
        state_accepts_first_i = '1' else '0';
    target_bank_armed_write_i <= '1' when abort_i = '0' and arm = '1' and
        state_armed_i = '1' else '0';
    target_bank0_write_en_i <= target_bank_active_write_i or
        (target_bank_armed_write_i and target_bank_effective_select_i);
    target_bank1_write_en_i <= target_bank_armed_write_i and
        not target_bank_effective_select_i;

    -- Timestamp subtraction is wrap-safe for targets less than 2^63 ticks
    -- away, matching the NIOS scheduled-retune future-time constraint.
    due : process(all)
    begin
        if abort_i = '1' or
           (arm = '1' and (arm_immediate = '1' or
                           target_reached_target_i = '1')) or
           state_i = STATE_MUTED or state_i = STATE_ERROR or
           (state_i = STATE_ARMED and
            (immediate_i = '1' or target_reached_i = '1' or
             (replacement_compare_pending_i = '1' and
              target_reached_target_i = '1'))) then
            muted_i <= '1';
        else
            muted_i <= '0';
        end if;
    end process;

    count_suppressed_samples : process(clock, reset)
        variable any_valid : std_logic;
    begin
        if reset = '1' then
            muted_sample_count_i <= (others => '0');
        elsif rising_edge(clock) then
            any_valid := '0';
            for i in in_samples'range loop
                any_valid := any_valid or in_samples(i).data_v;
            end loop;
            if muted_i = '1' and any_valid = '1' then
                muted_sample_count_i <= muted_sample_count_i + 1;
            end if;
        end if;
    end process;

    gate_samples : process(all)
        variable samples_v : sample_streams_t(0 to NUM_STREAMS-1);
    begin
        samples_v := in_samples;
        if muted_i = '1' then
            for i in in_samples'range loop
                samples_v(i).data_i := (others => '0');
                samples_v(i).data_q := (others => '0');
                -- Explicitly keep DAC data-valid asserted so the RFFE path
                -- loads zero even while the host FIFO is momentarily empty.
                -- fifo_reader itself continues consuming timestamped samples.
                samples_v(i).data_v := '1';
            end loop;
        end if;
        out_samples <= samples_v;
    end process;

    -- Keep target storage writes independent of the scheduled-boundary
    -- comparison.  In STATE_ARMED the comparison can toggle the active-bank
    -- selector, while the incoming request is written to the bank that was
    -- inactive at the start of this cycle.  Combining these in the FSM made
    -- the comparator/selector feedback path also drive the 64-bit bank D
    -- inputs in the fitted netlist.
    target_banks : process(clock, reset)
    begin
        if reset = '1' then
            target_bank0_i <= (others => '0');
            target_bank1_i <= (others => '0');
        elsif rising_edge(clock) then
            if target_bank0_write_en_i = '1' then
                target_bank0_i <= target_timestamp;
            end if;
            if target_bank1_write_en_i = '1' then
                target_bank1_i <= target_timestamp;
            end if;
        end if;
    end process;

    state_machine : process(clock, reset)
        variable due_now : boolean;
        variable next_bank_select : std_logic;
        variable next_state_v : unsigned(1 downto 0);
    begin
        if reset = '1' then
            state_i <= STATE_ACTIVE;
            state_accepts_first_i <= '1';
            state_armed_i <= '0';
            target_bank_select_i <= '0';
            replacement_compare_pending_i <= '0';
            immediate_i <= '0';
            mute_start_timestamp_i <= (others => '0');
            mute_start_event <= '0';
            resume_event <= '0';
        elsif rising_edge(clock) then
            next_state_v := state_i;
            mute_start_event <= '0';
            resume_event <= '0';
            due_now := target_reached_i = '1';

            if abort_i = '0' and state_i = STATE_ARMED and
               replacement_compare_pending_i = '1' then
                next_bank_select :=
                    (target_bank_select_i and not target_after_bank1_i) or
                    (not target_bank_select_i and target_after_bank0_i);
                target_bank_select_i <= next_bank_select;
            end if;

            if abort_i = '1' then
                next_state_v := STATE_ERROR;
                replacement_compare_pending_i <= '0';
                if state_i /= STATE_MUTED and state_i /= STATE_ERROR then
                    mute_start_timestamp_i <= timestamp;
                    mute_start_event <= '1';
                end if;
            elsif arm = '1' then
                if state_i = STATE_ACTIVE then
                    target_bank_select_i <= '0';
                    replacement_compare_pending_i <= '0';
                    immediate_i <= arm_immediate;
                    if arm_immediate = '1' or
                       target_reached_target_i = '1' then
                        next_state_v := STATE_MUTED;
                        mute_start_timestamp_i <= timestamp;
                        mute_start_event <= '1';
                    else
                        next_state_v := STATE_ARMED;
                    end if;
                elsif state_i = STATE_ERROR then
                    -- Recovery after an abort remains muted immediately.
                    -- Waiting until a future scheduled boundary here would
                    -- briefly replay stale IQ while RFIC state is unknown.
                    -- A fresh ARM and later COMPLETE are both required to
                    -- resume the stream.
                    target_bank_select_i <= '0';
                    replacement_compare_pending_i <= '0';
                    immediate_i <= arm_immediate;
                    next_state_v := STATE_MUTED;
                elsif state_i = STATE_ARMED then
                    -- A simultaneous new ARM is captured into the bank that
                    -- remains inactive after the pending comparison resolves.
                    -- A replacement whose target has already been reached
                    -- mutes on this edge, as a first ARM does: muted_i is
                    -- already high in this clock (process due), and without
                    -- this term it dropped again for the clock(s) the bank
                    -- order compare takes to select the new target.
                    if arm_immediate = '1' or due_now or
                       target_reached_target_i = '1' then
                        next_state_v := STATE_MUTED;
                        replacement_compare_pending_i <= '0';
                        mute_start_timestamp_i <= timestamp;
                        mute_start_event <= '1';
                    elsif arm = '1' then
                        replacement_compare_pending_i <= '1';
                    else
                        replacement_compare_pending_i <= '0';
                    end if;
                end if;
            elsif state_i = STATE_ARMED then
                replacement_compare_pending_i <= '0';
                -- While the bank order compare of a replacement is pending,
                -- the replacement target itself is watched: a target reached
                -- in that clock is the earlier of the two by definition.
                if immediate_i = '1' or due_now or
                   (replacement_compare_pending_i = '1' and
                    target_reached_target_i = '1') then
                    next_state_v := STATE_MUTED;
                    mute_start_timestamp_i <= timestamp;
                    mute_start_event <= '1';
                end if;
            elsif state_i = STATE_MUTED and complete = '1' then
                next_state_v := STATE_ACTIVE;
                immediate_i <= '0';
                resume_event <= '1';
            end if;

            -- Registered decodes of the state that the bank write enables
            -- consume. They are loaded from the same next-state value as
            -- state_i, so they always equal its decode; the write-enable
            -- path (fanout: two 64-bit banks) starts at a flop instead of
            -- running through the state decode (fitted seed 6: three LUT
            -- levels, state -> target_bank0_i enable, slack -0.313 ns).
            state_i <= next_state_v;
            if next_state_v = STATE_ACTIVE or next_state_v = STATE_ERROR then
                state_accepts_first_i <= '1';
            else
                state_accepts_first_i <= '0';
            end if;
            if next_state_v = STATE_ARMED then
                state_armed_i <= '1';
            else
                state_armed_i <= '0';
            end if;
        end if;
    end process;

    state <= state_i;
    muted <= muted_i;
    mute_start_timestamp <= mute_start_timestamp_i;
    muted_sample_count <= muted_sample_count_i;
end architecture;
