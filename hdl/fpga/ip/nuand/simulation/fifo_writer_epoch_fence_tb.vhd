-- The RX epoch gate deliberately withholds IQ during an RF transition. That
-- interval must not trip fifo_writer's no-progress watchdog, while the same
-- watchdog must resume after the gate admits the next epoch.
library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fifo_readwrite_p.all;
    use work.fx3_gpif_p.all;

entity fifo_writer_epoch_fence_tb is
end entity;

architecture tb of fifo_writer_epoch_fence_tb is
    constant CLK_PERIOD : time := 8 ns;
    signal clock : std_logic := '0';
    signal reset : std_logic := '1';
    signal done : boolean := false;
    signal enable : std_logic := '1';
    signal packed_en : std_logic := '0';
    signal discard_active : std_logic := '0';
    signal epoch_gate_fault : std_logic := '0';
    signal epoch_meta_enable : std_logic := '0';
    signal epoch_id : unsigned(7 downto 0) := (others => '0');
    signal link_start_toggle : std_logic := '0';
    signal clear_fault_toggle : std_logic := '0';
    signal sample_ctrls : sample_controls_t(0 to 1) :=
        (others => SAMPLE_CONTROL_DISABLE);
    signal samples : sample_streams_t(0 to 1) := (others => ZERO_SAMPLE);
    signal fifo_write : std_logic;
    signal fifo_full : std_logic := '0';
    signal fifo_usedw : std_logic_vector(11 downto 0) := (others => '0');
    signal meta_fifo_usedw : std_logic_vector(3 downto 0) := (others => '0');
    signal fifo_clear : std_logic;
    signal fifo_data : std_logic_vector(63 downto 0);
    signal meta_write : std_logic;
    signal meta_data : std_logic_vector(127 downto 0);
    signal packet_ready : std_logic;
    signal overflow_led : std_logic;
    signal overflow_count : unsigned(63 downto 0);
    signal link_active : std_logic;
    signal fault_sticky : std_logic_vector(5 downto 0);
    signal fault_context : std_logic_vector(24 downto 0);
    signal fence_mark : std_logic;
    signal gpif_diag : std_logic_vector(2 downto 0) := (others => '0');
    signal abort_active : std_logic;
    signal epoch_counter : unsigned(7 downto 0);
    -- META/sample pairing while the gate sits in ERROR: every header is
    -- followed by exactly one SS packet of sample words (pads included).
    constant PKT_WORDS : natural := ((GPIF_BUF_SIZE_SS - 4) * 32) / 64;
    signal check_pairs : boolean := false;
    signal pkt_headers : natural := 0;
    signal pkt_words_seen : natural := 0;
    signal pkt_errors : natural := 0;
    signal fault_headers : natural := 0;
    signal fault_words : natural := 0;
begin
    clock <= not clock after CLK_PERIOD/2 when not done else '0';

    pairing : process(clock)
    begin
        if rising_edge(clock) and check_pairs then
            if meta_write = '1' then
                -- A word committed with its header opens the new packet,
                -- as in fifo_writer's own pkt_words accounting.
                if pkt_headers > 0 and pkt_words_seen /= PKT_WORDS then
                    report "packet " & integer'image(pkt_headers) & " holds " &
                           integer'image(pkt_words_seen) & " words, expected " &
                           integer'image(PKT_WORDS) severity error;
                    pkt_errors <= pkt_errors + 1;
                end if;
                pkt_headers <= pkt_headers + 1;
                if fifo_write = '1' then
                    pkt_words_seen <= 1;
                else
                    pkt_words_seen <= 0;
                end if;
                if epoch_gate_fault = '1' then
                    fault_headers <= fault_headers + 1;
                end if;
            elsif fifo_write = '1' then
                pkt_words_seen <= pkt_words_seen + 1;
            end if;
            if fifo_write = '1' and epoch_gate_fault = '1' then
                fault_words <= fault_words + 1;
            end if;
        end if;
    end process;

    dut : entity work.fifo_writer
        generic map (
            NUM_STREAMS => 2,
            FIFO_USEDW_WIDTH => 12,
            FIFO_DATA_WIDTH => 64,
            META_FIFO_USEDW_WIDTH => 4,
            META_FIFO_DATA_WIDTH => 128,
            PROGRESS_TIMEOUT_LOG2 => 4
        )
        port map (
            clock => clock,
            reset => reset,
            enable => enable,
            usb_speed => '0',
            meta_en => '1',
            packet_en => '0',
            highly_packed_mode_en => packed_en,
            timestamp => (others => '0'),
            mini_exp => (others => '0'),
            rx_epoch_meta_enable => epoch_meta_enable,
            rx_epoch_id => epoch_id,
            rx_epoch_discard_active => discard_active,
            rx_epoch_gate_fault => epoch_gate_fault,
            in_sample_controls => sample_ctrls,
            in_samples => samples,
            fifo_usedw => fifo_usedw,
            fifo_clear => fifo_clear,
            fifo_write => fifo_write,
            fifo_full => fifo_full,
            fifo_data => fifo_data,
            packet_control => PACKET_CONTROL_DEFAULT,
            packet_ready => packet_ready,
            meta_fifo_full => '0',
            meta_fifo_usedw => meta_fifo_usedw,
            meta_fifo_data => meta_data,
            meta_fifo_write => meta_write,
            overflow_led => overflow_led,
            overflow_count => overflow_count,
            overflow_duration => (others => '0'),
            link_start_toggle => link_start_toggle,
            clear_fault_toggle => clear_fault_toggle,
            link_active => link_active,
            link_epoch_counter => epoch_counter,
            fault_sticky => fault_sticky,
            fault_context => fault_context,
            fault_context_fence => fence_mark,
            gpif_diag => gpif_diag,
            abort_active => abort_active
        );

    stimulus : process
    begin
        wait for 10*CLK_PERIOD;
        wait until rising_edge(clock);
        reset <= '0';
        for i in 1 to 10 loop wait until rising_edge(clock); end loop;
        for i in 0 to 1 loop
            sample_ctrls(i).enable <= '1';
            sample_ctrls(i).data_req <= '1';
        end loop;
        wait until rising_edge(clock);
        check_pairs <= true;
        link_start_toggle <= '1';
        wait until rising_edge(clock);
        wait until link_active = '1';

        -- A terminal gate fault stops the writer from appending zero-IQ
        -- keepalives to the packet whose META header already names the
        -- certified epoch.
        for i in 0 to 1 loop
            samples(i).data_v <= '1';
            samples(i).data_i <= (others => '0');
            samples(i).data_q <= (others => '0');
        end loop;
        wait until fifo_write = '1';
        wait until falling_edge(clock);
        -- rx.vhd: the gate's discard indication covers ERROR as well.
        epoch_gate_fault <= '1';
        discard_active <= '1';
        wait for 1 ns;
        assert abort_active = '1' and fifo_write = '0' and meta_write = '0'
            report "RX epoch gate fault did not immediately fence sample/META writes"
            severity failure;
        wait until rising_edge(clock);
        assert fifo_write = '0'
            report "RX epoch gate fault allowed another sample FIFO write"
            severity failure;
        for i in 1 to 24 loop wait until rising_edge(clock); end loop;
        assert fault_sticky = "000000"
            report "RX epoch gate fault was misreported as a FIFO no-progress fault"
            severity failure;
        -- ERROR keeps emitting zero-IQ keepalives: the writer must frame them
        -- as whole META packets after padding the packet the fault cut, or
        -- the FX3 starves and the host cancels its URBs.
        -- Keepalive cadence like rx_clock: one tuple every other cycle.
        for i in 1 to 10 * PKT_WORDS loop
            wait until rising_edge(clock);
            for k in 0 to 1 loop
                samples(k).data_v <= not samples(k).data_v;
            end loop;
            exit when fault_headers >= 3;
        end loop;
        assert fault_headers >= 3 and fault_words > 2 * PKT_WORDS
            report "writer stayed silent during RX epoch gate ERROR: " &
                   integer'image(fault_headers) & " headers, " &
                   integer'image(fault_words) & " words"
            severity failure;
        assert pkt_errors = 0
            report "META/sample pairing broken across RX epoch gate ERROR"
            severity failure;
        check_pairs <= false;
        -- Drain the keepalive pipeline inside the fence, so the watchdog
        -- checks below still see an epoch that never moved a real sample.
        wait until falling_edge(clock);
        samples <= (others => ZERO_SAMPLE);
        for i in 1 to 3 loop wait until rising_edge(clock); end loop;
        wait until falling_edge(clock);
        epoch_gate_fault <= '0';
        discard_active <= '0';
        wait for 1 ns;
        assert abort_active = '0'
            report "RX epoch gate fault abort did not release for recovery"
            severity failure;
        for i in 1 to 3 loop wait until rising_edge(clock); end loop;

        -- With no sample writes, advance through threshold detection so the
        -- watchdog has staged a pending event. A fence on the following edge
        -- must not erase a fault already detected before the fence.
        -- One clock more than the threshold itself: the watchdog reads a
        -- registered copy of the fence, so it restarts one clock after the
        -- fence drops.
        for i in 1 to 15 loop wait until rising_edge(clock); end loop;
        wait until falling_edge(clock);
        discard_active <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        assert fault_sticky(1) = '1'
            report "epoch fence erased a watchdog fault detected before the fence"
            severity failure;

        clear_fault_toggle <= '1';
        wait until rising_edge(clock);
        clear_fault_toggle <= '0';
        wait until rising_edge(clock);
        wait for 1 ns;
        assert fault_sticky = "000000"
            report "explicit fault clear failed during epoch fence"
            severity failure;

        discard_active <= '1';
        for i in 1 to 40 loop wait until rising_edge(clock); end loop;
        assert fault_sticky = "000000"
            report "intentional epoch fence tripped the progress watchdog"
            severity failure;

        discard_active <= '0';
        -- The fence drop publishes the reader snapshot, marked as such.
        for i in 1 to 3 loop wait until rising_edge(clock); end loop;
        wait for 1 ns;
        assert fence_mark = '1' and fault_sticky = "000000"
            report "fence drop did not publish the reader snapshot"
            severity failure;
        assert fault_context(13 downto 5) = fifo_usedw(11 downto 3)
            report "fence snapshot does not carry the sample FIFO fill"
            severity failure;

        -- A terminal RX gate fault must not erase a transport watchdog event
        -- that matured immediately before the gate fault was observed.
        for i in 1 to 15 loop wait until rising_edge(clock); end loop;
        wait until falling_edge(clock);
        epoch_gate_fault <= '1';
        wait until rising_edge(clock);
        wait for 1 ns;
        assert fault_sticky(1) = '1'
            report "RX gate fault erased a watchdog event detected beforehand"
            severity failure;
        epoch_gate_fault <= '0';
        clear_fault_toggle <= '0';
        wait until rising_edge(clock);
        clear_fault_toggle <= '1';
        wait until rising_edge(clock);
        clear_fault_toggle <= '0';
        wait until rising_edge(clock);
        wait for 1 ns;
        assert fault_sticky = "000000"
            report "explicit fault clear failed after RX gate fault"
            severity failure;

        for i in 1 to 24 loop wait until rising_edge(clock); end loop;
        wait for 1 ns;
        assert fault_sticky(1) = '1'
            report "progress watchdog did not resume after epoch fence"
            severity failure;

        -- Start a clean epoch, prove RX sample writes begin, then hold the
        -- downstream sample FIFO full. The watchdog must distinguish this
        -- backpressure from a link that never produced a sample.
        wait until falling_edge(clock);
        link_start_toggle <= '0';
        for i in 1 to 5 loop wait until rising_edge(clock); end loop;
        for i in 0 to 1 loop
            samples(i).data_i <= to_signed(16#123#, 16);
            samples(i).data_q <= to_signed(-16#123#, 16);
            samples(i).data_v <= '1';
        end loop;
        fifo_usedw <= x"010";
        meta_fifo_usedw <= "1010";
        gpif_diag <= "111";
        packed_en <= '1';
        wait until fifo_write = '1';
        fifo_full <= '1';
        for i in 1 to 64 loop
            wait until rising_edge(clock);
            wait for 1 ns;
            assert fifo_write = '0'
                report "packed RX writer continued committing while FIFO was full"
                severity failure;
            exit when fault_sticky(5) = '1';
        end loop;
        assert fault_sticky(2) = '1' and fault_sticky(5) = '1'
            report "full FIFO stall was not classified as GPIF backpressure"
            severity failure;
        assert fence_mark = '0' and fault_context(1) = '1' and fault_context(2) = '1'
            report "stall context did not preserve valid input and HOLDOFF state"
            severity failure;
        -- Sample fill in 1/512 of the 4096-word FIFO: the top nine count bits.
        assert fault_context(13 downto 5) = fifo_usedw(11 downto 3) and
               fault_context(21 downto 14) = "0000000" & meta_fifo_usedw(3) and
               fault_context(24 downto 22) = "111"
            report "stall context did not preserve quantized sample/META occupancy"
            severity failure;

        fifo_full <= '0';
        for i in 1 to 64 loop
            wait until rising_edge(clock);
            wait for 1 ns;
            exit when fifo_write = '1';
        end loop;
        assert fifo_write = '1'
            report "packed RX writer did not resume after FIFO backpressure"
            severity failure;
        packed_en <= '0';

        -- Reset and begin a fresh epoch, admit one sample, then stop upstream
        -- sample-valid while both FIFOs remain writable. The context snapshot
        -- must show no downstream-full indication and no valid input sample.
        reset <= '1';
        wait for 3*CLK_PERIOD;
        reset <= '0';
        for i in 1 to 10 loop wait until rising_edge(clock); end loop;
        epoch_meta_enable <= '1';
        epoch_id <= to_unsigned(7, 8);
        samples(0).data_i <= to_signed(2044, 16);
        samples(0).data_q <= to_signed(100, 16);
        samples(0).data_v <= '1';
        samples(1).data_i <= to_signed(-100, 16);
        samples(1).data_q <= to_signed(-2048, 16);
        samples(1).data_v <= '1';
        for i in 1 to 5 loop wait until rising_edge(clock); end loop;
        assert meta_data(31) = '1' and meta_data(9 downto 8) = "11" and
               meta_data(7 downto 0) = x"07"
            report "epoch META tag did not report per-lane ADC clipping"
            severity failure;
        -- The last clipping sample of epoch 7 is still in flight when the ID
        -- becomes 8: it must not mark the new epoch.
        epoch_id <= to_unsigned(8, 8);
        samples <= (others => ZERO_SAMPLE);
        for i in 1 to 5 loop wait until rising_edge(clock); end loop;
        assert meta_data(31) = '1' and meta_data(9 downto 8) = "00" and
               meta_data(7 downto 0) = x"08"
            report "clipping from the previous epoch leaked into the new epoch tag"
            severity failure;
        epoch_meta_enable <= '0';
        samples <= (others => ZERO_SAMPLE);
        for i in 1 to 2 loop wait until rising_edge(clock); end loop;
        assert meta_data(31 downto 0) = x"12344321"
            report "legacy META tag changed when epoch metadata was disabled"
            severity failure;
        fifo_full <= '0';
        for i in 0 to 1 loop samples(i).data_v <= '1'; end loop;
        wait until falling_edge(clock);
        link_start_toggle <= '1';
        wait until link_active = '1';
        wait until fifo_write = '1';
        for i in 0 to 1 loop samples(i).data_v <= '0'; end loop;
        for i in 1 to 64 loop
            wait until rising_edge(clock);
            exit when fault_sticky(2) = '1';
        end loop;
        assert fault_sticky(2) = '1' and fault_sticky(5) = '0'
            report "non-full stalled sample stream was not captured"
            severity failure;
        assert fault_context(0) = '0' and fault_context(1) = '0' and
               fault_context(3) = '1'
            report "sample-stall context did not distinguish absent valid data"
            severity failure;

        report "fifo_writer_epoch_fence_tb: PASS" severity note;
        done <= true;
        wait;
    end process;
end architecture;
