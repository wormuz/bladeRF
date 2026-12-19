-- Randomized check of the tx_retune_gate target comparison in ARMED.
--
-- A seeded generator drives arm, arm_immediate, abort, complete, the target
-- and the timestamp counter. The counter holds or advances by one per clock
-- (never more), with bursts of consecutive holds and ticks, and with start
-- values at 0, just below the 64-bit wrap, and at the signed-delta midpoint.
-- Targets land 0..3 ticks from the timestamp at ARM, including the case where
-- the target is written three clock edges before ARM. A reference model of
-- the active and just-written target runs beside the DUT.
--
-- While the gate is ARMED the external muted output must equal the "ideal-min"
-- model: muted is high as soon as the timestamp has reached the earlier of the
-- target in force and the target written by a replacement ARM in the previous
-- clock (or on abort, or on an ARM that is immediate or already due). Any
-- difference is counted; the first one is printed with clock, timestamp and
-- both targets, and the run ends with a failure if the count is not zero.
--
-- Run (GHDL, VHDL-2008), see host/misc/run_tx_retune_gate_rand_tb.sh:
--   ghdl -r --std=08 tx_retune_gate_rand_tb -gSEED=1 -gSTART_MODE=0 \
--       --assert-level=error
library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;
    use ieee.math_real.all;
    use std.env.all;
    use std.textio.all;

library work;
    use work.fifo_readwrite_p.all;

entity tx_retune_gate_rand_tb is
    generic (
        SEED       : positive := 1;
        NCYC       : positive := 220000;
        START_MODE : natural  := 0
    );
end entity;

architecture test of tx_retune_gate_rand_tb is
    signal clock : std_logic := '0';
    signal reset : std_logic := '1';
    signal timestamp : unsigned(63 downto 0) := (others => '0');
    signal arm, immediate, complete, abort : std_logic := '0';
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

    function reached(ts, t : unsigned(63 downto 0)) return boolean is
        variable d : unsigned(63 downto 0);
    begin
        d := ts - t;
        return d(63) = '0';
    end function;
begin
    clock <= not clock after 5 ns;

    dut : entity work.tx_retune_gate
        generic map (NUM_STREAMS => 2)
        port map (
            clock => clock, reset => reset, timestamp => timestamp,
            arm => arm, arm_immediate => immediate,
            target_timestamp => target_timestamp,
            complete => complete, abort => abort, underflow => '0',
            in_samples => samples_in, out_samples => samples_out,
            state => state, muted => muted,
            mute_start_event => mute_start_event, resume_event => resume_event,
            mute_start_timestamp => mute_start_timestamp,
            muted_sample_count => muted_sample_count);

    stim : process
        variable s1 : positive := SEED;
        variable s2 : positive := SEED * 7 + 3;
        variable r  : real;
        variable ts : unsigned(63 downto 0);
        variable tgt : unsigned(63 downto 0);
        variable phase : natural := 0;
        variable plan : std_logic_vector(0 to 2);
        variable plan_n : natural := 0;
        variable mode : natural := 0;
        variable mode_left : natural := 0;
        variable ptick : real := 1.0;
        variable imm_seq : std_logic;
        variable tick : std_logic;
        variable delta : integer;
        variable ts_e : unsigned(63 downto 0);
        variable sstate : unsigned(1 downto 0);
        variable prev_state : unsigned(1 downto 0) := "00";

        -- model
        variable act_t, pend_t, chk_t : unsigned(63 downto 0) := (others => '0');
        variable pend : boolean := false;
        variable sel : std_logic := '0';
        variable chk_n : natural := 0;
        variable chk_bank : std_logic := '0';
        variable chk_d : integer := 0;
        variable acc : boolean;
        variable exp_m, exp_i : boolean;
        variable due_act : boolean;
        variable diff : signed(63 downto 0);
        variable widx : natural;

        -- counters
        variable cyc, n_arm, n_repl, n_repl_early, n_repl_late, n_imm_arm : natural := 0;
        variable n_abort, n_complete : natural := 0;
        type nat4 is array (0 to 3) of natural;
        variable cyc_st, ent_st, arm_st : nat4 := (0, 0, 0, 0);
        variable cyc_bank : nat4 := (0, 0, 0, 0);
        variable n_d1_arm, n_d1_acc, n_d0, n_d2, n_d3, n_neg : natural := 0;
        variable n_w2 : nat4 := (0, 0, 0, 0);  -- index: bank*2 + (d=1?0:1)
        variable n_w2_all : natural := 0;
        variable n_armed_chk, n_arm_chk : natural := 0;
        variable n_ideal_bad : natural := 0;
        variable n_pend_reach_first : natural := 0;
        variable L : line;

        impure function rnd return real is
            variable x : real;
        begin
            uniform(s1, s2, x);
            return x;
        end function;
        impure function rint(lo, hi : integer) return integer is
        begin
            return lo + integer(floor(rnd * real(hi - lo + 1)));
        end function;
        impure function rnd64 return unsigned is
            variable v : unsigned(63 downto 0);
        begin
            for i in 0 to 3 loop
                v(16*i+15 downto 16*i) := to_unsigned(rint(0, 65535), 16);
            end loop;
            return v;
        end function;
        impure function draw_tick return std_logic is
        begin
            if rnd < ptick then return '1'; else return '0'; end if;
        end function;
    begin
        case START_MODE is
            when 0 => ts := (others => '0');
            when 1 => ts := x"FFFFFFFFFFFF0000";
            when 2 => ts := x"7FFFFFFFFFFF8000";
            when others => ts := rnd64;
        end case;
        timestamp <= ts;
        wait for 22 ns;
        wait until rising_edge(clock);
        wait for 1 ns;
        reset <= '0';
        tgt := rnd64;
        target_timestamp <= tgt;

        for n in 1 to NCYC loop
            wait until rising_edge(clock);
            -- ===== sample pre-edge values (DUT has not updated yet) =====
            sstate := state;
            cyc := cyc + 1;
            cyc_st(to_integer(sstate)) := cyc_st(to_integer(sstate)) + 1;
            if sstate /= prev_state then
                ent_st(to_integer(sstate)) := ent_st(to_integer(sstate)) + 1;
            end if;
            prev_state := sstate;
            if abort = '1' then n_abort := n_abort + 1; end if;
            if complete = '1' then n_complete := n_complete + 1; end if;

            if sstate = "01" then
                n_armed_chk := n_armed_chk + 1;
                if sel = '0' then
                    cyc_bank(0) := cyc_bank(0) + 1;
                else
                    cyc_bank(1) := cyc_bank(1) + 1;
                end if;
                exp_m := reached(timestamp, act_t) or abort = '1' or
                         (arm = '1' and (immediate = '1' or reached(timestamp, target_timestamp)));
                exp_i := exp_m or (pend and reached(timestamp, pend_t));
                if (muted = '1') /= exp_i then
                    n_ideal_bad := n_ideal_bad + 1;
                    if n_ideal_bad = 1 then
                        write(L, string'("ideal-min mismatch cyc=") & integer'image(cyc) &
                            " ts=" & to_hstring(timestamp) & " act=" & to_hstring(act_t) &
                            " pend_t=" & to_hstring(pend_t) & " muted=" & std_logic'image(muted));
                        writeline(output, L);
                    end if;
                end if;
            end if;
            if arm = '1' then
                n_arm_chk := n_arm_chk + 1;
            end if;

            -- window "bank written, ts reaches target within 2 following clocks"
            if chk_n > 0 then
                if reached(timestamp, chk_t) then
                    n_w2_all := n_w2_all + 1;
                    widx := 0;
                    if chk_bank = '1' then widx := 2; end if;
                    if chk_d /= 1 then widx := widx + 1; end if;
                    n_w2(widx) := n_w2(widx) + 1;
                    chk_n := 0;
                else
                    chk_n := chk_n - 1;
                end if;
            end if;

            -- model update
            if pend and abort = '0' and sstate = "01" then
                diff := signed(act_t - pend_t);
                if diff > 0 then
                    act_t := pend_t;
                    sel := not sel;
                end if;
                pend := false;
            end if;
            if abort = '1' then
                pend := false;
            elsif arm = '1' then
                n_arm := n_arm + 1;
                arm_st(to_integer(sstate)) := arm_st(to_integer(sstate)) + 1;
                if immediate = '1' then n_imm_arm := n_imm_arm + 1; end if;
                diff := signed(target_timestamp - timestamp);
                if diff = 1 then n_d1_arm := n_d1_arm + 1; end if;
                if diff = 0 then n_d0 := n_d0 + 1; end if;
                if diff = 2 then n_d2 := n_d2 + 1; end if;
                if diff = 3 then n_d3 := n_d3 + 1; end if;
                if diff < 0 then n_neg := n_neg + 1; end if;
                acc := false;
                if sstate = "00" then
                    if immediate = '0' and not reached(timestamp, target_timestamp) then
                        act_t := target_timestamp; sel := '0'; pend := false;
                        acc := true; chk_bank := '0';
                    end if;
                elsif sstate = "01" then
                    n_repl := n_repl + 1;
                    if signed(act_t - target_timestamp) > 0 then
                        n_repl_early := n_repl_early + 1;
                    else
                        n_repl_late := n_repl_late + 1;
                    end if;
                    if not (immediate = '1' or reached(timestamp, act_t)) then
                        pend := true; pend_t := target_timestamp;
                        acc := true; chk_bank := not sel;
                    end if;
                end if;
                if acc and diff > 0 then
                    if diff = 1 then n_d1_acc := n_d1_acc + 1; end if;
                    chk_n := 2; chk_t := target_timestamp;
                    if diff = 1 then chk_d := 1; else chk_d := 2; end if;
                end if;
            end if;

            -- ===== drive next-cycle inputs =====
            wait for 1 ns;
            if mode_left = 0 then
                mode := rint(0, 4);
                mode_left := rint(100, 1500);
                case mode is
                    when 0 => ptick := 1.0;
                    when 1 => ptick := 0.7;
                    when 2 => ptick := 0.3;
                    when 3 => ptick := 0.08;
                    when others => ptick := 0.5;
                end case;
            end if;
            mode_left := mode_left - 1;

            complete <= '0';
            abort <= '0';
            arm <= '0';
            if sstate = "10" then
                if rnd < 0.15 then complete <= '1'; end if;
            elsif rnd < 0.01 then
                complete <= '1';
            end if;
            if rnd < 0.003 then abort <= '1'; end if;

            if phase = 0 or phase = 6 then
                -- idle: maybe start a sequence
                phase := 0;
                if (sstate = "00" and rnd < 0.3) or (sstate = "01" and rnd < 0.2) or
                   (sstate = "11" and rnd < 0.3) or (sstate = "10" and rnd < 0.05) then
                    phase := 1;
                end if;
            else
                phase := phase + 1;
            end if;

            if phase = 1 then
                for i in 0 to 2 loop plan(i) := draw_tick; end loop;
                plan_n := 3;
                ts_e := ts;
                for i in 0 to 2 loop
                    if plan(i) = '1' then ts_e := ts_e + 1; end if;
                end loop;
                r := rnd;
                if r < 0.4 then
                    case rint(0, 7) is
                        when 0 => delta := 0;
                        when 1 => delta := 1;
                        when 2 => delta := 2;
                        when 3 => delta := 3;
                        when 4 => delta := 1;
                        when 5 => delta := 2;
                        when 6 => delta := -1;
                        when others => delta := -3;
                    end case;
                else
                    delta := rint(-5, 40);
                end if;
                if delta >= 0 then
                    tgt := ts_e + to_unsigned(delta, 64);
                else
                    tgt := ts_e - to_unsigned(-delta, 64);
                end if;
                if rnd < 0.07 then imm_seq := '1'; else imm_seq := '0'; end if;
            end if;

            if phase >= 1 and phase <= 6 then
                target_timestamp <= tgt;
                if phase <= 3 then immediate <= imm_seq; else immediate <= '0'; end if;
                if phase = 3 then arm <= '1'; end if;
            else
                tgt := rnd64;
                target_timestamp <= tgt;
                if rnd < 0.5 then immediate <= '1'; else immediate <= '0'; end if;
            end if;

            if plan_n > 0 then
                tick := plan(3 - plan_n);
                plan_n := plan_n - 1;
            else
                tick := draw_tick;
            end if;
            if tick = '1' then ts := ts + 1; end if;
            timestamp <= ts;
        end loop;

        assert n_ideal_bad = 0
            report "ideal-min mismatches = " & integer'image(n_ideal_bad)
            severity failure;
        write(L, string'("tx_retune_gate_rand_tb: PASS seed=") & integer'image(SEED) &
              " start_mode=" & integer'image(START_MODE) &
              " cycles=" & integer'image(cyc) & " arms=" & integer'image(n_arm) &
              " replacements=" & integer'image(n_repl));
        writeline(output, L);
        finish;
    end process;
end architecture;
