library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;
    use std.env.all;

library work;
    use work.fifo_readwrite_p.all;

entity tx_retune_gate_tb is
end entity;

architecture test of tx_retune_gate_tb is
    signal clock : std_logic := '0';
    signal reset : std_logic := '1';
    signal timestamp : unsigned(63 downto 0) := (others => '0');
    signal timestamp_reset : std_logic := '0';
    signal arm, immediate, complete, abort : std_logic := '0';
    signal underflow_pulse : std_logic := '0';
    signal underflow_to_gate : std_logic;
    signal first_data_seen : std_logic := '0';
    signal target_timestamp : unsigned(63 downto 0) := (others => '0');
    signal samples_in : sample_streams_t(0 to 1) := (others => (
        data_i => to_signed(1234, 16),
        data_q => to_signed(-567, 16),
        data_v => '1'));
    signal samples_out : sample_streams_t(0 to 1);
    signal state : unsigned(1 downto 0);
    signal muted, mute_start_event, resume_event : std_logic;
    signal mute_start_timestamp : unsigned(63 downto 0);
    signal muted_sample_count : unsigned(63 downto 0);
begin
    clock <= not clock after 5 ns;
    underflow_to_gate <= '0' when state = "10" or state = "11" or
                                  first_data_seen = '0' else
                         underflow_pulse;

    dut : entity work.tx_retune_gate
        generic map (NUM_STREAMS => 2)
        port map (
            clock => clock,
            reset => reset,
            timestamp => timestamp,
            timestamp_reset => timestamp_reset,
            arm => arm,
            arm_immediate => immediate,
            target_timestamp => target_timestamp,
            complete => complete,
            abort => abort,
            -- tx.v masks the FIFO reader's registered event once the gate
            -- has already muted output; the event may lag the mute edge.
            underflow => underflow_to_gate,
            in_samples => samples_in,
            out_samples => samples_out,
            state => state,
            muted => muted,
            mute_start_event => mute_start_event,
            resume_event => resume_event,
            mute_start_timestamp => mute_start_timestamp,
            muted_sample_count => muted_sample_count);

    stimulus : process
        -- The DUT's timestamp is a counter (time_tamer): per clock it holds
        -- or adds one. Arrive at a value the way the counter does: stand
        -- one tick short for a clock edge, then tick.
        procedure ts_at(value : unsigned(63 downto 0)) is
        begin
            timestamp <= value - 1;
            wait until rising_edge(clock);
            wait for 100 ps;
            timestamp <= value;
        end procedure;
        -- The controller registers the target, then raises ARM two clocks
        -- later (arm_pending, arm_compare_lead, arm): the gate sees ARM on
        -- the third edge after the target. The gate's target compare relies
        -- on that lead.
        procedure target_lead is
        begin
            wait until rising_edge(clock);
            wait until falling_edge(clock);
            wait until rising_edge(clock);
            wait until falling_edge(clock);
        end procedure;
        procedure queue_arm_at(value : unsigned(63 downto 0)) is
        begin
            -- Model the controller's two-cycle target lead for the
            -- registered partial and final TX bank-order comparisons.
            target_timestamp <= value;
            wait until rising_edge(clock);
            wait until falling_edge(clock);
            wait until rising_edge(clock);
            wait until falling_edge(clock);
            arm <= '1';
            wait until rising_edge(clock);
            wait until falling_edge(clock);
            arm <= '0';
            wait until rising_edge(clock);
            wait until falling_edge(clock);
        end procedure;
    begin
        wait for 20 ns;
        wait until falling_edge(clock);
        reset <= '0';
        wait for 1 ns;
        assert muted = '0' and samples_out(0).data_i = to_signed(1234, 16)
            report "active TX gate changed IQ" severity failure;

        target_timestamp <= to_unsigned(10, 64);
        target_lead;
        arm <= '1';
        wait until rising_edge(clock);
        wait until falling_edge(clock);
        arm <= '0';
        assert state = "01" and muted = '0'
            report "future TX retune did not arm without muting early"
            severity failure;

        ts_at(to_unsigned(9, 64));
        wait for 1 ns;
        assert muted = '0'
            report "TX gate muted before the scheduled boundary"
            severity failure;
        ts_at(to_unsigned(10, 64));
        wait for 1 ns;
        assert muted = '1' and samples_out(0).data_i = to_signed(0, 16) and
               samples_out(1).data_q = to_signed(0, 16) and
               samples_out(0).data_v = '1'
            report "TX gate did not replace boundary IQ with valid zero-IQ"
            severity failure;
        wait until rising_edge(clock);
        wait for 1 ns;
        assert state = "10" and mute_start_event = '1' and
               mute_start_timestamp = to_unsigned(10, 64)
            report "TX mute event did not capture the scheduled boundary"
            severity failure;
        assert muted_sample_count /= 0
            report "TX fence did not count consumed suppressed samples"
            severity failure;

        ts_at(to_unsigned(12, 64));
        complete <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        complete <= '0';
        assert state = "00" and muted = '0' and resume_event = '1' and
               samples_out(0).data_i = to_signed(1234, 16)
            report "TX gate failed to resume after RFIC completion"
            severity failure;

        -- A queued replacement must never move an already armed mute
        -- boundary later. This exercises the compare that selects which
        -- timestamp is retained when ARM arrives in STATE_ARMED.
        ts_at(to_unsigned(20, 64));
        target_timestamp <= to_unsigned(40, 64);
        target_lead;
        arm <= '1';
        wait until rising_edge(clock);
        wait until falling_edge(clock);
        arm <= '0';
        queue_arm_at(to_unsigned(50, 64));
        ts_at(to_unsigned(39, 64));
        wait for 1 ns;
        assert state = "01" and muted = '0'
            report "later replacement moved the queued boundary"
            severity failure;
        ts_at(to_unsigned(40, 64));
        wait for 1 ns;
        assert muted = '1'
            report "gate failed to retain the earlier queued boundary"
            severity failure;
        wait until rising_edge(clock);
        wait for 1 ns;
        assert state = "10" and mute_start_timestamp = to_unsigned(40, 64)
            report "retained earlier boundary was not recorded exactly"
            severity failure;
        complete <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        complete <= '0';
        assert state = "00" and muted = '0'
            report "TX gate failed to resume after later-target test"
            severity failure;

        -- Conversely, an earlier replacement must supersede the queued
        -- boundary and mute at the replacement timestamp.
        ts_at(to_unsigned(50, 64));
        target_timestamp <= to_unsigned(80, 64);
        target_lead;
        arm <= '1';
        wait until rising_edge(clock);
        wait until falling_edge(clock);
        arm <= '0';
        queue_arm_at(to_unsigned(65, 64));
        -- A later queued request must not replace the already selected 65
        -- tick boundary when it is written into the other target bank.
        queue_arm_at(to_unsigned(70, 64));
        ts_at(to_unsigned(64, 64));
        wait for 1 ns;
        assert state = "01" and muted = '0'
            report "earlier replacement muted before its boundary"
            severity failure;
        ts_at(to_unsigned(65, 64));
        wait for 1 ns;
        assert muted = '1'
            report "earlier replacement did not move the boundary earlier"
            severity failure;
        wait until rising_edge(clock);
        wait for 1 ns;
        assert state = "10" and mute_start_timestamp = to_unsigned(65, 64)
            report "earlier replacement boundary was not recorded exactly"
            severity failure;
        complete <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        complete <= '0';
        assert state = "00" and muted = '0'
            report "TX gate failed to resume after earlier-target test"
            severity failure;

        -- The same two orderings across the high timestamp word: the bank
        -- order compares high and low words separately.
        ts_at(to_unsigned(5, 64));
        target_timestamp <= x"000000010000000A";
        target_lead;
        arm <= '1';
        wait until rising_edge(clock);
        wait until falling_edge(clock);
        arm <= '0';
        queue_arm_at(to_unsigned(20, 64));
        ts_at(to_unsigned(20, 64));
        wait for 1 ns;
        assert muted = '1'
            report "earlier replacement in a lower high word did not move the boundary"
            severity failure;
        wait until rising_edge(clock);
        wait for 1 ns;
        assert state = "10" and mute_start_timestamp = to_unsigned(20, 64)
            report "lower-high-word replacement boundary was not recorded exactly"
            severity failure;
        complete <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        complete <= '0';

        ts_at(to_unsigned(5, 64));
        target_timestamp <= to_unsigned(20, 64);
        target_lead;
        arm <= '1';
        wait until rising_edge(clock);
        wait until falling_edge(clock);
        arm <= '0';
        queue_arm_at(x"000000010000000A");
        ts_at(to_unsigned(20, 64));
        wait for 1 ns;
        assert muted = '1'
            report "later replacement in a higher high word moved the boundary"
            severity failure;
        wait until rising_edge(clock);
        wait for 1 ns;
        assert state = "10" and mute_start_timestamp = to_unsigned(20, 64)
            report "higher-high-word replacement kept the wrong boundary"
            severity failure;
        complete <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        complete <= '0';
        assert state = "00" and muted = '0'
            report "TX gate failed to resume after high-word order test"
            severity failure;

        -- After selecting one replacement bank, a still earlier request in
        -- the now-inactive bank must become active and retain its boundary.
        ts_at(to_unsigned(50, 64));
        target_timestamp <= to_unsigned(80, 64);
        target_lead;
        arm <= '1';
        wait until rising_edge(clock);
        wait until falling_edge(clock);
        arm <= '0';
        queue_arm_at(to_unsigned(65, 64));
        queue_arm_at(to_unsigned(60, 64));
        ts_at(to_unsigned(59, 64));
        wait for 1 ns;
        assert state = "01" and muted = '0'
            report "second earlier replacement muted before its boundary"
            severity failure;
        ts_at(to_unsigned(60, 64));
        wait for 1 ns;
        assert muted = '1'
            report "second earlier replacement did not select its target bank"
            severity failure;
        wait until rising_edge(clock);
        wait for 1 ns;
        assert state = "10" and mute_start_timestamp = to_unsigned(60, 64)
            report "second earlier replacement boundary was not exact"
            severity failure;
        complete <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        complete <= '0';
        assert state = "00" and muted = '0'
            report "TX gate failed to resume after repeated replacement test"
            severity failure;

        -- Modulo ordering must also choose the earlier boundary across the
        -- 64-bit wrap: FFFF...FFF0 precedes 0000...0010.
        ts_at(unsigned'(x"ffffffffffffff00"));
        target_timestamp <= to_unsigned(16, 64);
        target_lead;
        arm <= '1';
        wait until rising_edge(clock);
        wait until falling_edge(clock);
        arm <= '0';
        queue_arm_at(unsigned'(x"fffffffffffffff0"));
        ts_at(unsigned'(x"ffffffffffffffef"));
        wait for 1 ns;
        assert state = "01" and muted = '0'
            report "wraparound replacement muted before the earlier target"
            severity failure;
        ts_at(unsigned'(x"fffffffffffffff0"));
        wait for 1 ns;
        assert muted = '1'
            report "wraparound replacement failed to select earlier target"
            severity failure;
        wait until rising_edge(clock);
        wait for 1 ns;
        assert state = "10" and
               mute_start_timestamp = unsigned'(x"fffffffffffffff0")
            report "wraparound replacement boundary was not exact"
            severity failure;
        complete <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        complete <= '0';
        assert state = "00" and muted = '0'
            report "TX gate failed to resume after wraparound test"
            severity failure;

        -- Ordering must remain correct when two close timestamps straddle
        -- the signed 64-bit boundary. The second target is later and must
        -- not replace the first target merely because its sign bit differs.
        ts_at(unsigned'(x"7fffffffffffff00"));
        target_timestamp <= unsigned'(x"7ffffffffffffff8");
        target_lead;
        arm <= '1';
        wait until rising_edge(clock);
        wait until falling_edge(clock);
        arm <= '0';
        queue_arm_at(unsigned'(x"8000000000000008"));
        ts_at(unsigned'(x"7ffffffffffffff7"));
        wait for 1 ns;
        assert state = "01" and muted = '0'
            report "signed-boundary replacement muted before earlier target"
            severity failure;
        ts_at(unsigned'(x"7ffffffffffffff8"));
        wait for 1 ns;
        assert muted = '1'
            report "signed-boundary ordering selected the later target"
            severity failure;
        wait until rising_edge(clock);
        wait for 1 ns;
        assert state = "10" and
               mute_start_timestamp = unsigned'(x"7ffffffffffffff8")
            report "signed-boundary earlier target was not exact"
            severity failure;
        complete <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        complete <= '0';
        assert state = "00" and muted = '0'
            report "TX gate failed to resume after signed-boundary test"
            severity failure;

        -- Startup FIFO starvation before the first host buffer is admitted
        -- must not fault TX, including the first empty cycles after the gate
        -- resumes. Once data has reached the reader, a real underflow episode
        -- fail-closes TX; a fresh ARM then recovers without a stale display
        -- level re-triggering abort.
        underflow_pulse <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        underflow_pulse <= '0';
        assert state = "00" and muted = '0'
            report "startup underflow before first TX data faulted the gate"
            severity failure;
        first_data_seen <= '1';
        underflow_pulse <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        underflow_pulse <= '0';
        wait for 1 ns;
        assert state = "11" and muted = '1' and
               samples_out(0).data_i = to_signed(0, 16)
            report "TX abort did not fail closed" severity failure;

        ts_at(unsigned'(x"fffffffffffffffe"));
        target_timestamp <= to_unsigned(1, 64);
        immediate <= '0';
        target_lead;
        arm <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        arm <= '0';
        -- An ERROR-state recovery must remain muted immediately, even when
        -- the fresh ARM names a future timestamp. Otherwise stale queued IQ
        -- leaks before RFIC recovery completes.
        assert state = "10" and muted = '1' and
               samples_out(0).data_i = to_signed(0, 16)
            report "TX gate recovery ARM reopened output before completion"
            severity failure;
        for i in 0 to 3 loop
            wait until rising_edge(clock);
        end loop;
        wait for 1 ns;
        assert state = "10" and muted = '1' and underflow_pulse = '0'
            report "TX gate did not retain recovery mute after event pulse"
            severity failure;
        underflow_pulse <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        underflow_pulse <= '0';
        assert state = "10" and muted = '1'
            report "late underflow pulse aborted an already-muted TX gate"
            severity failure;
        ts_at(unsigned'(x"ffffffffffffffff"));
        wait for 1 ns;
        assert muted = '1' report "TX gate unmuted during recovery"
            severity failure;
        ts_at(to_unsigned(1, 64));
        wait for 1 ns;
        complete <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        complete <= '0';
        assert state = "00" and muted = '0' and resume_event = '1' and
               samples_out(0).data_i = to_signed(1234, 16)
            report "TX gate did not resume after recovery completion"
            severity failure;

        -- The split comparator must preserve the exact modulo boundary
        -- across a low-half carry, without muting one tick early.
        ts_at(unsigned'(x"00000000ffffffff"));
        target_timestamp <= unsigned'(x"0000000100000000");
        immediate <= '0';
        target_lead;
        arm <= '1';
        wait until rising_edge(clock);
        wait until falling_edge(clock);
        arm <= '0';
        assert state = "01" and muted = '0'
            report "split comparator released one tick before low-half carry"
            severity failure;
        ts_at(unsigned'(x"0000000100000000"));
        wait for 1 ns;
        assert muted = '1'
            report "split comparator missed exact low-half carry boundary"
            severity failure;
        wait until rising_edge(clock);
        wait for 1 ns;
        assert state = "10" and mute_start_event = '1' and
               mute_start_timestamp = unsigned'(x"0000000100000000")
            report "split comparator changed the scheduled mute timestamp"
            severity failure;

        complete <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        complete <= '0';
        assert state = "00" and muted = '0'
            report "TX gate failed to re-arm after carry-boundary test"
            severity failure;
        ts_at(unsigned'(x"0000ffffffffffff"));
        target_timestamp <= unsigned'(x"0001000000000000");
        target_lead;
        arm <= '1';
        wait until rising_edge(clock);
        wait until falling_edge(clock);
        arm <= '0';
        assert state = "01" and muted = '0'
            report "split comparator muted early across 48-bit carry"
            severity failure;
        ts_at(unsigned'(x"0001000000000000"));
        wait for 1 ns;
        assert muted = '1'
            report "split comparator missed 48-bit carry boundary"
            severity failure;
        wait until rising_edge(clock);
        wait for 1 ns;
        assert state = "10" and
               mute_start_timestamp = unsigned'(x"0001000000000000")
            report "48-bit carry changed the TX mute timestamp"
            severity failure;
        complete <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        complete <= '0';
        assert state = "00" and muted = '0'
            report "TX gate failed to re-arm after 48-bit carry test"
            severity failure;
        ts_at(unsigned'(x"fffffffffffffffe"));
        target_timestamp <= to_unsigned(1, 64);
        target_lead;
        arm <= '1';
        wait until rising_edge(clock);
        wait until falling_edge(clock);
        arm <= '0';
        assert state = "01" and muted = '0'
            report "split comparator muted early across 64-bit wrap"
            severity failure;
        ts_at(to_unsigned(1, 64));
        wait for 1 ns;
        assert muted = '1'
            report "split comparator missed target across 64-bit wrap"
            severity failure;
        wait until rising_edge(clock);
        wait for 1 ns;
        assert state = "10" and mute_start_timestamp = to_unsigned(1, 64)
            report "64-bit wrap changed the TX mute timestamp"
            severity failure;

        -- A request that arrives after its scheduled timestamp must still
        -- fail closed through the full ordering comparator on the ARM path.
        complete <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        complete <= '0';
        ts_at(to_unsigned(100, 64));
        target_timestamp <= to_unsigned(99, 64);
        target_lead;
        arm <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        arm <= '0';
        assert state = "10" and muted = '1' and
               mute_start_timestamp = to_unsigned(100, 64)
            report "late TX gate ARM did not fail closed immediately"
            severity failure;


        -- A counter reset one tick short of an armed target is not a tick
        -- onto the target (tx.vhd resets the TX timestamp when metadata
        -- mode ends, without resetting the gate).
        complete <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        complete <= '0';
        ts_at(to_unsigned(1000, 64));
        target_timestamp <= to_unsigned(1100, 64);
        target_lead;
        arm <= '1';
        wait until rising_edge(clock);
        wait until falling_edge(clock);
        arm <= '0';
        ts_at(to_unsigned(1099, 64));
        wait until rising_edge(clock);
        wait for 100 ps;
        timestamp_reset <= '1';
        timestamp <= (others => '0');
        wait for 1 ns;
        assert muted = '0'
            report "TX gate took a counter reset for the scheduled boundary"
            severity failure;
        wait until rising_edge(clock);
        wait for 1 ns;
        assert state = "01" and muted = '0'
            report "TX gate muted after a counter reset short of its target"
            severity failure;
        timestamp_reset <= '0';
        ts_at(to_unsigned(1100, 64));
        wait for 1 ns;
        assert muted = '1'
            report "TX gate missed its boundary after a counter reset"
            severity failure;
        report "tx_retune_gate_tb: PASS" severity note;
        stop;
        wait;
    end process;
end architecture;
