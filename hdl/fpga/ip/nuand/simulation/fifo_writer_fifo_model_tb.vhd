-- fifo_writer against a behavioural model of the RX sample dcfifo, with an
-- optional register stage (LATENCY = 1) between the writer's wreq/wdata and
-- the FIFO, as rx.vhd places it for timing.
--
-- Property: the FIFO never sees wrreq while it is full. The dcfifo's overflow
-- check would drop such a word silently, while the writer has already
-- counted it into the packet.
--
-- FIFO model (rx_fifo wrapper: OVERFLOW_CHECKING ON, DELAY_WRUSEDW 1):
--   wrfull   follows the write pointer on the clock after the write;
--   wrusedw  is one register behind that; a full FIFO reads usedw 0.
-- The reader stops at every phase of the packet in turn, so the fill
-- meets the writer's room threshold at every value.
--
-- Run:
--   ghdl -r fifo_writer_fifo_model_tb -gLATENCY=0 --stop-time=200ms
--   ghdl -r fifo_writer_fifo_model_tb -gLATENCY=1 --stop-time=200ms

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fifo_readwrite_p.all;
    use work.fx3_gpif_p.all;

entity fifo_writer_fifo_model_tb is
    generic (
        USEDW_BITS : natural := 13;
        LATENCY    : natural := 1;
        EPISODES   : natural := 1100;
        META       : natural := 1;
        HS         : natural := 0;   -- usb_speed
        EIGHT      : natural := 0;   -- eight_bit_mode_en
        PACKED     : natural := 0;   -- highly_packed_mode_en
        SISO       : natural := 0;   -- only stream 0 enabled
        FENCE      : natural := 0    -- rx_epoch_discard_active held
    );
end entity;

architecture tb of fifo_writer_fifo_model_tb is

    constant NSTREAMS   : natural := 2;
    constant CLK_PERIOD : time    := 8 ns;
    constant DEPTH      : natural := 2**USEDW_BITS;
    constant META_EN    : std_logic := std_logic'val(2 + META);  -- '0' or '1'

    signal clock        : std_logic := '0';
    signal reset        : std_logic := '1';
    signal enable       : std_logic := '0';
    signal done         : boolean   := false;

    signal timestamp    : unsigned(63 downto 0) := (others => '0');

    signal sample_ctrls : sample_controls_t(0 to NSTREAMS-1) :=
                              (others => SAMPLE_CONTROL_DISABLE);
    signal samples      : sample_streams_t(0 to NSTREAMS-1) :=
                              (others => ZERO_SAMPLE);

    signal fifo_usedw   : std_logic_vector(USEDW_BITS-1 downto 0) := (others => '0');
    signal fifo_full    : std_logic := '0';
    signal fifo_clear   : std_logic;
    signal fifo_write   : std_logic;
    signal fifo_data    : std_logic_vector(63 downto 0);
    signal wreq_q       : std_logic := '0';

    signal meta_usedw   : std_logic_vector(4 downto 0) := (others => '0');
    signal meta_data    : std_logic_vector(127 downto 0);
    signal meta_write   : std_logic;

    signal packet_ready : std_logic;
    signal ovf_led      : std_logic;
    signal ovf_count    : unsigned(63 downto 0);

    signal link_start_toggle  : std_logic := '0';
    signal fault_sticky       : std_logic_vector(5 downto 0);
    signal abort_active       : std_logic;

    signal count        : natural range 0 to DEPTH := 0;
    signal drain        : natural range 0 to 2 := 0;
    signal written      : natural := 0;
    signal dropped      : natural := 0;
    signal fulls        : natural := 0;
    signal peak         : natural := 0;

begin

    clock <= not clock after CLK_PERIOD/2 when not done else '0';

    U_dut : entity work.fifo_writer
        generic map (
            NUM_STREAMS           => NSTREAMS,
            FIFO_USEDW_WIDTH      => fifo_usedw'length,
            FIFO_DATA_WIDTH       => fifo_data'length,
            FIFO_WRITE_LATENCY    => LATENCY,
            META_FIFO_USEDW_WIDTH => meta_usedw'length,
            META_FIFO_DATA_WIDTH  => meta_data'length
        )
        port map (
            clock                 => clock,
            reset                 => reset,
            enable                => enable,

            usb_speed             => std_logic'val(2 + HS),
            meta_en               => META_EN,
            packet_en             => '0',
            eight_bit_mode_en     => std_logic'val(2 + EIGHT),
            highly_packed_mode_en => std_logic'val(2 + PACKED),
            timestamp             => timestamp,
            mini_exp              => (others => '0'),
            rx_epoch_meta_enable  => '1',
            rx_epoch_id           => x"2A",
            rx_epoch_discard_active => std_logic'val(2 + FENCE),

            in_sample_controls    => sample_ctrls,
            in_samples            => samples,

            fifo_usedw            => fifo_usedw,
            fifo_clear            => fifo_clear,
            fifo_write            => fifo_write,
            fifo_full             => fifo_full,
            fifo_data             => fifo_data,

            packet_control        => PACKET_CONTROL_DEFAULT,
            packet_ready          => packet_ready,

            meta_fifo_full        => '0',
            meta_fifo_usedw       => meta_usedw,
            meta_fifo_data        => meta_data,
            meta_fifo_write       => meta_write,

            overflow_led          => ovf_led,
            overflow_count        => ovf_count,
            overflow_duration     => to_unsigned(0, 16),

            link_start_toggle     => link_start_toggle,
            link_stop_toggle      => '0',
            clear_fault_toggle    => '0',
            fault_sticky          => fault_sticky,
            abort_active          => abort_active
        );

    ts_proc : process(clock)
    begin
        if rising_edge(clock) and reset = '0' then
            timestamp <= timestamp + 1;
        end if;
    end process;

    feed_proc : process(clock)
    begin
        if rising_edge(clock) then
            for i in 0 to NSTREAMS-1 loop
                samples(i).data_i <= to_signed(i*256 + 1, 16);
                samples(i).data_q <= to_signed(i*256 + 2, 16);
                samples(i).data_v <= sample_ctrls(i).enable;
            end loop;
        end if;
    end process;

    fifo_full <= '1' when count = DEPTH else '0';

    fifo_model : process(clock)
        variable c  : natural range 0 to DEPTH;
        variable wr : std_logic;
    begin
        if rising_edge(clock) then
            wreq_q <= fifo_write;
            if LATENCY = 0 then
                wr := fifo_write;
            else
                wr := wreq_q;
            end if;
            c := count;
            if reset = '1' then
                c := 0;
            else
                if wr = '1' then
                    if c = DEPTH then
                        dropped <= dropped + 1;
                    else
                        c := c + 1;
                        written <= written + 1;
                    end if;
                end if;
                if c = DEPTH then
                    fulls <= fulls + 1;
                end if;
                if c > peak then
                    peak <= c;
                end if;
                if c >= drain then
                    c := c - drain;
                else
                    c := 0;
                end if;
            end if;
            -- DELAY_WRUSEDW: the count of the clock before this edge.
            fifo_usedw <= std_logic_vector(to_unsigned(count mod DEPTH, USEDW_BITS));
            count <= c;
        end if;
    end process;

    stim : process

        procedure ticks(n : natural) is
        begin
            for i in 1 to n loop
                wait until rising_edge(clock);
            end loop;
        end procedure;


    begin
        reset <= '1';
        wait for 10*CLK_PERIOD;
        wait until rising_edge(clock);
        reset <= '0';
        ticks(12);

        for i in 0 to NSTREAMS-1-SISO loop
            sample_ctrls(i).enable   <= '1';
            sample_ctrls(i).data_req <= '1';
        end loop;
        enable <= '1';
        link_start_toggle <= not link_start_toggle;

        -- One episode per phase of the packet against the fill: the reader
        -- holds the fill level for e clocks, then stops. The level it holds
        -- depends on the parity of the drain before it, so both parities
        -- are run (j): over a packet period of episodes the packet decision
        -- then meets every fill value.
        for j in 0 to 1 loop
            for e in 0 to EPISODES - 1 loop
                drain <= 2;
                while count > DEPTH - 1500 - j loop
                    ticks(1);
                end loop;
                drain <= 1;
                ticks(e);
                drain <= 0;
                ticks(2000);
            end loop;
        end loop;

        report "fifo_writer_fifo_model_tb: LATENCY=" & integer'image(LATENCY) &
               " META=" & integer'image(META) & " HS=" & integer'image(HS) &
               " EIGHT=" & integer'image(EIGHT) & " PACKED=" & integer'image(PACKED) &
               " SISO=" & integer'image(SISO) & " FENCE=" & integer'image(FENCE) &
               " written=" & integer'image(written) &
               " dropped=" & integer'image(dropped) &
               " full_clocks=" & integer'image(fulls) &
               " peak=" & integer'image(peak) &
               " ovf_count=" & integer'image(to_integer(ovf_count));
        assert written > EPISODES * 1000
            report "stream not running" severity failure;
        -- Without META the writer stops at the room threshold, and a held fence
        -- halves the fill: the peak check applies to the META stream only.
        assert META = 0 or FENCE = 1 or peak > DEPTH - 1026
            report "the fill never reached the room threshold" severity failure;
        assert dropped = 0
            report "wrreq reached a full FIFO: " & integer'image(dropped) &
                   " words dropped by the overflow check"
            severity failure;
        report "fifo_writer_fifo_model_tb: PASS" severity note;
        done <= true;
        wait;
    end process;

end architecture;
