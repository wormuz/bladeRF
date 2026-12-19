-- Intentional end of a TX burst must not be reported as an underflow.
--
-- A burst is one or more DMA buffers. After the last one the host sends
-- nothing, so the sample FIFO runs dry at the buffer boundary. Without a
-- marker the reader cannot tell this from a host that fell behind, and the
-- library revokes the TX session on the underflow event (measured on the
-- board 2026-12-19: one START|END burst -> tx_underrun, loss count 1).
--
-- The host marks the header of the last buffer of a burst with bit 0 of the
-- flags word (header bit 96). This bench plays one buffer and then starves
-- the FIFO at the boundary:
--   END_FLAG = false : the dry FIFO is an underflow (host fell behind)
--   END_FLAG = true  : the dry FIFO is the end of the burst, no underflow
--
-- One SuperSpeed message is GPIF_BUF_SIZE_SS 32-bit words: a 4-word header and
-- the payload, which is all the FIFO holds when the burst ends.
--
--   ghdl -a --std=08 fx3_gpif_p.vhd fifo_readwrite_p.vhd \
--                    fifo_reader.vhd fifo_reader_burst_end_tb.vhd
--   ghdl -r --std=08 fifo_reader_burst_end_tb -gEND_FLAG=true --assert-level=error

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;
library work;
    use work.fifo_readwrite_p.all;
    use work.fx3_gpif_p.all;

entity fifo_reader_burst_end_tb is
    generic (
        END_FLAG : boolean := true;
        -- The host fell behind inside the marked buffer: half the payload arrives.
        TRUNCATED : boolean := false;
        NSTREAMS : natural := 2     -- the board builds two streams; the host enables one
    );
end entity;

architecture sim of fifo_reader_burst_end_tb is

    signal clock      : std_logic := '0';
    signal reset      : std_logic := '1';
    signal enable     : std_logic := '0';
    signal timestamp  : unsigned(63 downto 0) := (others => '0');

    signal fifo_read  : std_logic;
    signal fifo_empty : std_logic := '0';
    function payload_words return natural is
    begin
        if TRUNCATED then
            return (GPIF_BUF_SIZE_SS - 4) / NSTREAMS / 2;
        end if;
        return (GPIF_BUF_SIZE_SS - 4) / NSTREAMS;
    end function;
    constant BUFFER_WORDS : natural := payload_words;
    signal reads      : natural := 0;

    signal pkt_ctrl   : packet_control_t;
    signal pkt_empty  : std_logic;

    signal m_read     : std_logic;
    signal m_empty    : std_logic := '0';
    signal m_data     : std_logic_vector(127 downto 0) := (others => '0');

    signal in_ctrl    : sample_controls_t(0 to NSTREAMS-1) := (0 => SAMPLE_CONTROL_ENABLE, others => SAMPLE_CONTROL_DISABLE);
    signal out_smp    : sample_streams_t(0 to NSTREAMS-1);

    signal uf_led     : std_logic;
    signal uf_count   : unsigned(63 downto 0);
    signal uf_event   : std_logic;
    signal fault_sticky : std_logic_vector(4 downto 0);
    signal link_start_toggle : std_logic := '0';
    signal done       : boolean := false;

begin

    clock <= not clock after 5 ns when not done else '0';

    -- Header: timestamp 0 is "transmit now"; flags word is bits 127..96.
    m_data(96) <= '1' when END_FLAG else '0';

    meta_drain : process(clock)
    begin
        if rising_edge(clock) then
            if reset = '1' then
                m_empty <= '0';
            elsif m_read = '1' then
                m_empty <= '1';
            end if;
        end if;
    end process;

    tick : process(clock)
    begin
        if rising_edge(clock) and reset = '0' then
            timestamp <= timestamp + 1;
        end if;
    end process;

    -- Show-ahead FIFO holding the payload of one message.
    fifo_model : process(clock)
    begin
        if rising_edge(clock) then
            if reset = '1' then
                reads <= 0;
                fifo_empty <= '0';
            elsif fifo_read = '1' and fifo_empty = '0' then
                reads <= reads + 1;
                if reads + 1 = BUFFER_WORDS then
                    fifo_empty <= '1';
                end if;
            end if;
        end if;
    end process;

    U_fifo_reader : entity work.fifo_reader
        generic map (
            NUM_STREAMS           => NSTREAMS,
            FIFO_READ_THROTTLE    => 0,
            FIFO_USEDW_WIDTH      => 12,
            FIFO_DATA_WIDTH       => 64,
            META_FIFO_USEDW_WIDTH => 3,
            META_FIFO_DATA_WIDTH  => 128,
            PROGRESS_TIMEOUT_LOG2 => 22
        )
        port map (
            clock                 => clock,
            reset                 => reset,
            enable                => enable,
            usb_speed             => '0',
            meta_en               => '1',
            packet_en             => '0',
            eight_bit_mode_en     => '0',
            highly_packed_mode_en => '0',
            timestamp             => timestamp,
            fifo_usedw            => (others => '1'),
            fifo_read             => fifo_read,
            fifo_empty            => fifo_empty,
            fifo_data             => x"0123456789abcdef",
            fifo_holdoff          => '0',
            packet_control        => pkt_ctrl,
            packet_empty          => pkt_empty,
            packet_ready          => '0',
            meta_fifo_usedw       => "001",
            meta_fifo_read        => m_read,
            meta_fifo_empty       => m_empty,
            meta_fifo_data        => m_data,
            in_sample_controls    => in_ctrl,
            out_samples           => out_smp,
            underflow_led         => uf_led,
            underflow_count       => uf_count,
            underflow_event       => uf_event,
            underflow_duration    => x"ffff",
            underflow_suppress    => '0',
            link_start_toggle     => link_start_toggle,
            fault_sticky          => fault_sticky,
            loopback_data         => open,
            loopback_data_valid   => open
        );

    stim : process
    begin
        wait for 50 ns;
        reset <= '0';
        wait for 100 ns;
        enable <= '1';
        wait for 10 ns;
        link_start_toggle <= not link_start_toggle;
        wait for 60 us;
        assert reads = BUFFER_WORDS
            report "read " & integer'image(reads) & " of " & integer'image(BUFFER_WORDS) & " words"
            severity failure;
        report "END_FLAG = " & boolean'image(END_FLAG) &
               "  underflows = " & integer'image(to_integer(uf_count));
        if END_FLAG and not TRUNCATED then
            assert uf_count = 0
                report "end of a marked burst was counted as an underflow"
                severity failure;
        else
            assert uf_count = 1
                report "FIFO ran dry after an unmarked buffer and was not counted"
                severity failure;
        end if;

        done <= true;
        wait;
    end process;

end architecture;
