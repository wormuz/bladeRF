-- Copyright (c) 2017 Nuand LLC
--
-- Permission is hereby granted, free of charge, to any person obtaining a copy
-- of this software and associated documentation files (the "Software"), to deal
-- in the Software without restriction, including without limitation the rights
-- to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
-- copies of the Software, and to permit persons to whom the Software is
-- furnished to do so, subject to the following conditions:
--
-- The above copyright notice and this permission notice shall be included in
-- all copies or substantial portions of the Software.
--
-- THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
-- IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
-- FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
-- AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
-- LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
-- OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
-- THE SOFTWARE.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fifo_readwrite_p.all;
    use work.fx3_gpif_p.all;

entity fifo_reader is
    generic (
        NUM_STREAMS           : natural                 := 1;
        FIFO_READ_THROTTLE    : natural range 0 to 255  := 1;
        FIFO_USEDW_WIDTH      : natural                 := 12;
        FIFO_DATA_WIDTH       : natural                 := 32;
        META_FIFO_USEDW_WIDTH : natural                 := 3;
        META_FIFO_DATA_WIDTH  : natural                 := 128;
        PROGRESS_TIMEOUT_LOG2 : natural                 := 22
    );
    port (
        clock               :   in      std_logic;
        reset               :   in      std_logic;
        enable              :   in      std_logic;
        -- Fault recovery clears only queued-stream parser/prefetch state;
        -- link epoch and sticky diagnostic state remain intact.
        fifo_flush          :   in      std_logic := '0';

        usb_speed           :   in      std_logic;
        meta_en             :   in      std_logic;
        packet_en           :   in      std_logic;
        eight_bit_mode_en   :   in      std_logic;
        highly_packed_mode_en : in      std_logic;
        timestamp           :   in      unsigned(63 downto 0);

        fifo_usedw          :   in      std_logic_vector(FIFO_USEDW_WIDTH-1 downto 0);
        fifo_read           :   buffer  std_logic := '0';
        fifo_empty          :   in      std_logic;
        fifo_data           :   in      std_logic_vector(FIFO_DATA_WIDTH-1 downto 0);
        fifo_holdoff        :   in      std_logic := '0';

        packet_control      :   out     packet_control_t;
        packet_empty        :   out     std_logic;
        packet_ready        :   in      std_logic;

        meta_fifo_usedw     :   in      std_logic_vector(META_FIFO_USEDW_WIDTH-1 downto 0);
        meta_fifo_read      :   buffer  std_logic := '0';
        meta_fifo_empty     :   in      std_logic;
        meta_fifo_data      :   in      std_logic_vector(META_FIFO_DATA_WIDTH-1 downto 0);

        -- TX producers qualify data_req with each stream's enable before
        -- entering this timing-critical FIFO reader. Keep enable separately
        -- for channel-map/offset decoding.
        in_sample_controls  :   in      sample_controls_t(0 to NUM_STREAMS-1) := (others => SAMPLE_CONTROL_DISABLE);
        out_samples         :   out     sample_streams_t(0 to NUM_STREAMS-1)  := (others => ZERO_SAMPLE);

        underflow_led       :   buffer  std_logic;
        underflow_count     :   buffer  unsigned(63 downto 0);
        -- One-cycle pulse for each new underflow episode. Keep this separate
        -- from underflow_led, whose visibility timer may remain asserted
        -- across recovery and hide a later independent underflow.
        underflow_event     :   out     std_logic := '0';
        underflow_duration  :   in      unsigned(15 downto 0);
        -- A timestamped RF transition deliberately replaces TX IQ with
        -- zeros. FIFO starvation during that acknowledged mute interval is
        -- not an output underrun and must not poison the TX epoch.
        underflow_suppress  :   in      std_logic := '0';

        -- Speed Latch & Monitor / link epoch (Stage 2)
        link_start_toggle          :   in      std_logic := '0';
        usb_speed_mismatch         :   out     std_logic := '0';
        link_active                :   out     std_logic := '0';
        speed_latched              :   out     std_logic := '0';
        protocol_start_violation   :   out     std_logic := '0';
        link_epoch_counter         :   out     unsigned(7 downto 0) := (others => '0');

        -- Abort path / sticky transport-fault flags (Stage 3)
        link_stop_toggle           :   in      std_logic := '0';
        clear_fault_toggle         :   in      std_logic := '0';
        fault_sticky               :   out     std_logic_vector(4 downto 0) := (others => '0');
        abort_active                :   out     std_logic := '0';
        -- Proof that THIS direction consumed the current epoch toggle.
        -- epoch_ack mirrors the toggle it acted on, so the system domain can
        -- compare it against the toggle it issued; epoch_valid says an epoch
        -- was ever consumed at all. Both are needed: after reset the toggle
        -- and a zeroed ack would compare equal, and the host would read
        -- "epoch applied" before any epoch existed.
        --
        -- link_active cannot serve this purpose. It rises with the start but
        -- also drops on stop and abort while the toggle stands still, so it
        -- conflates "consumed this epoch" with "still running".
        epoch_ack                   :   out     std_logic := '0';
        epoch_valid                 :   out     std_logic := '0';

        -- Data/valid pair for the TX digital-loopback FIFO. In packed mode
        -- the sample FIFO is read ahead, so loopback follows logical
        -- consumption from the local queue rather than physical prefetch.
        loopback_data               :   out     std_logic_vector(FIFO_DATA_WIDTH-1 downto 0);
        loopback_data_valid         :   out     std_logic
  );
end entity;

architecture simple of fifo_reader is

    constant DMA_BUF_SIZE_SS    : natural   := GPIF_BUF_SIZE_SS;
    constant DMA_BUF_SIZE_HS    : natural   := GPIF_BUF_SIZE_HS;

    signal   dma_buf_size       : natural range DMA_BUF_SIZE_HS to DMA_BUF_SIZE_SS := DMA_BUF_SIZE_SS;
    signal   underflow_detected : std_logic := '0';
    signal   underflow_inc      : std_logic := '0';

    -- Speed Latch & Monitor: FX3 samples USB speed once per RF-link epoch
    -- and never re-derives pcktSize/burstLen/dmaCfg.size afterward. The
    -- FPGA must mirror that behavior -- freeze usb_speed on each new link
    -- epoch (host-driven toggle, not a level) and flag (sticky) if the
    -- link speed changes underneath us within the same epoch, instead of
    -- silently re-sizing the DMA buffer mid-stream.
    --
    -- `enable` alone is NOT a reliable epoch boundary: it is a level that
    -- means "TX/RX datapath enabled" and can stay '1' across an FX3
    -- restart (USB reconnect, repeated stream-start) that changes speed
    -- without ever dropping enable. The host must signal a new epoch
    -- explicitly via link_start_toggle. Enable high with no epoch is ARMED
    -- (held, no fault) because stock FX3 raises enable in the same vendor
    -- command that resets the fabric; the violation is a START while
    -- enable is low.
    signal   latched_usb_speed  : std_logic := '0';  -- '0' == SS, matches DMA_BUF_SIZE_SS reset value below
    signal   speed_mismatch     : std_logic := '0';
    signal   link_active_i      : std_logic := '0';
    signal   speed_latched_i    : std_logic := '0';
    signal   protocol_violation : std_logic := '0';
    signal   expected_idle_i    : std_logic;
    signal   epoch_counter      : unsigned(7 downto 0) := (others => '0');
    signal   link_toggle_prev   : std_logic := '0';
    signal   link_start_event_i : std_logic;
    signal   link_start_mismatch_packed_i : std_logic;
    attribute keep : boolean;
    attribute keep of link_start_mismatch_packed_i : signal is TRUE;
    -- Toggle inputs arrive through synchronizers that still hold the
    -- pre-reset value for a few cycles after this block leaves reset,
    -- while the controller that drives them was reset to zero: every
    -- toggle that was '1' reads as a falling edge. Measured on hardware
    -- as rx_abort=1 rx_fault=1 tx_fault=1 at the first status read after
    -- every FX3-induced fabric reset. Pulses are ignored until this
    -- counter runs out; prev registers keep tracking meanwhile.
    signal   settle_count   : unsigned(2 downto 0) := (others => '1');

    -- Abort path / sticky transport-fault flags (Stage 3): mirrors
    -- fifo_writer's latch_usb_speed extension. See that file for the full
    -- rationale -- set-dominant sticky bits, registered abort_active_i,
    -- cleared only by reset / new epoch / explicit clear-fault pulse.
    constant FAULT_BIT_SPEED_MISMATCH     : natural := 0;
    constant FAULT_BIT_START_NO_PROGRESS  : natural := 1;  -- epoch started, nothing ever read
    constant FAULT_BIT_GPIF_TIMEOUT       : natural := 2;  -- reads were flowing, then stopped
    constant FAULT_BIT_PROTOCOL_ERROR     : natural := 3;
    constant FAULT_BIT_FIFO_ABORT         : natural := 4;

    signal fault_sticky_i      : std_logic_vector(4 downto 0) := (others => '0');

    -- Progress watchdogs, mirroring fifo_writer. Same two questions, same
    -- timeout, watching fifo_read instead of fifo_write:
    --
    --   start   the epoch began and nothing was ever read out of the FIFO.
    --           The link came up but the host is not supplying samples, or
    --           FX3 never armed the OUT endpoint.
    --   stall   samples were flowing and stopped.
    --
    -- Told apart by whether this epoch ever moved a sample. Without that,
    -- a TX link that never started and one that wedged report identically,
    -- and they need different actions.
    --
    -- ⛔ Both directions must report, not just RX. Leaving these undriven
    -- here means a wedged transmitter looks healthy while the receiver
    -- reports the same fault -- an asymmetry that reads as an RX problem.
    signal progress_count      : unsigned(PROGRESS_TIMEOUT_LOG2 downto 0)
                                    := (others => '0');
    signal read_this_epoch     : std_logic := '0';
    signal abort_active_i      : std_logic := '0';
    signal epoch_ack_i         : std_logic := '0';
    signal epoch_valid_i       : std_logic := '0';
    signal stop_toggle_prev    : std_logic := '0';
    signal clear_toggle_prev   : std_logic := '0';

    type meta_state_t is (
        META_LOAD,
        META_EVAL,
        META_WAIT,
        META_DOWNCOUNT,
        ABORTED
    );

    type meta_fsm_t is record
        state           : meta_state_t;
        dma_downcount   : natural range 0 to DMA_BUF_SIZE_SS;
        meta_pkt_sop    : std_logic;
        meta_pkt_eop    : std_logic;
        skip_padding    : std_logic;
        burst_end       : std_logic;
        meta_read       : std_logic;
        meta_cache      : std_logic_vector(META_FIFO_DATA_WIDTH-1 downto 0);
        meta_p_time     : unsigned(63 downto 0);
        meta_p_time_r   : unsigned(63 downto 0);
        meta_time_go    : std_logic;
        meta_fifo_empty : std_logic;
        meta_fifo_data  : std_logic_vector(META_FIFO_DATA_WIDTH-1 downto 0);
        meta_header     : unsigned(63 downto 0);
        meta_header_valid : std_logic;
        meta_header_is_now : std_logic;
        -- Sign of the modulo-2^64 timestamp delta, split at 32 bits so the
        -- subtract carry chain stays short. Registered one cycle ahead using
        -- the raw header. Scheduled targets must be within
        -- the unambiguous forward half-range (< 2^63 ticks).
        due_time        : std_logic;
        due_sentinel    : std_logic;
        due_low_borrow  : unsigned(0 downto 0);
        due_high_time   : unsigned(31 downto 0);
        -- Time reached or TX_NOW sentinel, precomputed in the same cycle.
        due_combined    : std_logic;
    end record;

    constant META_FSM_RESET_VALUE : meta_fsm_t := (
        state           => META_LOAD,
        dma_downcount   => 0,
        meta_pkt_sop    => '0',
        meta_pkt_eop    => '0',
        skip_padding    => '0',
        burst_end       => '0',
        meta_read       => '0',
        meta_cache      => (others => '0'),
        meta_p_time     => (others => '-'),
        meta_p_time_r   => (others => '-'),
        meta_time_go    => '0',
        meta_fifo_empty => '1',
        meta_fifo_data  => (others => '0'),
        meta_header     => (others => '0'),
        meta_header_valid => '0',
        meta_header_is_now => '0',
        due_time        => '0',
        due_sentinel    => '0',
        due_low_borrow  => (others => '0'),
        due_high_time   => (others => '0'),
        due_combined    => '0'
    );

    signal meta_current : meta_fsm_t := META_FSM_RESET_VALUE;
    signal meta_future  : meta_fsm_t := META_FSM_RESET_VALUE;

    -- Timestamp the first sample read will carry, for the due borrow. The
    -- read comes four clocks after the compared timestamp, and the timestamp
    -- does not step every clock (time_tamer: one tick per two clocks), so the
    -- lead is the tick count of the last four clocks, not a fixed +4. With
    -- S = ticks over the three clocks before this one, the registered
    -- candidates are T+S and T+S+2: if the timestamp steps again now, both
    -- the base and the lead gain one. Exact for a timestamp that steps every
    -- clock, every other clock or every fourth clock. Not cleared by
    -- fifo_flush: it tracks the timestamp, not the FIFO.
    signal ts_lsb_r       : std_logic := '0';
    signal ts_step_r      : std_logic_vector(1 downto 0) := (others => '0');
    signal ts_lead_low_r  : unsigned(31 downto 0) := (others => '0');
    signal ts_lead2_low_r : unsigned(31 downto 0) := (others => '0');
    signal ts_lead_high_r : unsigned(31 downto 0) := (others => '0');
    signal ts_lead2_high_r : unsigned(31 downto 0) := (others => '0');

    type fifo_state_t is (
        COMPUTE_ENABLED_CHANNELS,
        COMPUTE_OFFSETS,
        READ_PACKET,
        READ_SAMPLES,
        READ_THROTTLE,
        READ_HOLDOFF
    );

    type ch_offsets_t is array( natural range <> ) of natural range fifo_data'low to fifo_data'high;

    type fifo_fsm_t is record
        state               : fifo_state_t;
        downcount           : natural range 0 to FIFO_READ_THROTTLE;
        sample_controls_reg : sample_controls_t(in_sample_controls'range);
        enabled_channels    : natural range 0 to in_sample_controls'length;
        ch_shift            : natural range 0 to out_samples'high;
        ch_offsets          : ch_offsets_t(in_sample_controls'range);
        samples_left_init   : natural range 0 to in_sample_controls'length;
        samples_left        : natural range 0 to in_sample_controls'length;
        packet_control      : packet_control_t;
        packet_data_cache   : std_logic_vector(31 downto 0);
        fifo_read           : std_logic;
        out_samples         : sample_streams_t(out_samples'range);
        eight_bit_sample_sel: std_logic;

        -- Highly packed mode signals
        packed_cycle        : integer range 0 to 4;
    end record;

    constant FIFO_FSM_RESET_VALUE : fifo_fsm_t := (
        state               => COMPUTE_ENABLED_CHANNELS,
        downcount           => FIFO_READ_THROTTLE,
        sample_controls_reg => (others => SAMPLE_CONTROL_DISABLE),
        enabled_channels    => 0,
        ch_shift            => 0,
        ch_offsets          => (others => 0),
        samples_left_init   => 0,
        samples_left        => 0,
        packet_control      => PACKET_CONTROL_DEFAULT,
        packet_data_cache   => (others => '0'),
        fifo_read           => '0',
        out_samples         => (others => ZERO_SAMPLE),
        eight_bit_sample_sel => '0',
        packed_cycle        => 0
    );

    signal fifo_current : fifo_fsm_t := FIFO_FSM_RESET_VALUE;
    signal fifo_future  : fifo_fsm_t := FIFO_FSM_RESET_VALUE;
    signal packed_buffer_i : std_logic_vector(47 downto 0) := (others => '0');
    signal packed_buffer_write_i : std_logic := '0';
    signal packed_buffer_data_i : std_logic_vector(47 downto 0) := (others => '0');

    -- Decouple the packed sample unpacker from the show-ahead FIFO. The
    -- two-word queue absorbs the FIFO read latency so a scheduled-start
    -- decision never drives the M10K read port combinationally.
    signal packed_word0_i : std_logic_vector(63 downto 0) := (others => '0');
    signal packed_word1_i : std_logic_vector(63 downto 0) := (others => '0');
    signal packed_head_i : std_logic := '0';
    signal packed_tail_i : std_logic := '0';
    signal packed_count_i : natural range 0 to 2 := 0;
    signal packed_active_i : std_logic := '0';
    signal packed_input_enable_i : std_logic;
    signal packed_refill_i : std_logic;
    signal packed_pop_i : std_logic;
    signal packed_pop_valid_i : std_logic;
    signal packed_pop_request_i : std_logic;
    signal packed_data_i : std_logic_vector(63 downto 0);
    signal packed_loopback_data_i : std_logic_vector(63 downto 0) := (others => '0');
    signal packed_loopback_valid_i : std_logic := '0';
    signal sample_fifo_empty_i : std_logic;
    signal sample_fifo_starved_i : std_logic;

    function borrow32(a, b : unsigned(31 downto 0)) return std_logic is
        variable d : unsigned(32 downto 0);
    begin
        d := ('0' & a) - ('0' & b);
        return d(32);
    end function;

begin

    link_start_event_i <= '1' when link_start_toggle /= link_toggle_prev and
                                   enable = '1' and settle_count = 0
                          else '0';
    -- Keep only the synchronized toggle mismatch on the packed FIFO
    -- admission path. The event decoder below also includes enable and reset
    -- settling policy; those terms lengthen the path to the TX FIFO M10K.
    -- A mismatch can conservatively pause reads while disabled/reset settling
    -- is in progress (both already prohibit valid TX consumption).
    link_start_mismatch_packed_i <= '1' when
        link_start_toggle /= link_toggle_prev
        else '0';
    expected_idle_i <= '1' when enable = '1' and meta_en = '1' and
                                ((meta_current.state = META_WAIT and
                                  meta_current.due_combined = '0') or
                                 (meta_current.state = META_LOAD and
                                  meta_current.meta_fifo_empty = '1'))
                       else '0';
    -- The mode bit comes from the synchronized FX3 control word. Register the
    -- decoded mode before it fans out into FIFO read/ram-control logic; STA
    -- showed that direct fanout as a setup-critical path to the TX FIFO RAM.
    packed_mode_select : process(clock, reset)
    begin
        if reset = '1' then
            packed_active_i <= '0';
        elsif rising_edge(clock) then
            if fifo_flush = '1' then
                packed_active_i <= '0';
            elsif highly_packed_mode_en = '1' and NUM_STREAMS = 2 and
                  FIFO_DATA_WIDTH = 64 and packet_en = '0' then
                packed_active_i <= '1';
            else
                packed_active_i <= '0';
            end if;
        end if;
    end process;
    packed_input_enable_i <= '1' when meta_en = '0' or
                                      meta_current.state = META_EVAL or
                                      meta_current.state = META_WAIT or
                                      meta_current.state = META_DOWNCOUNT
                             else '0';
    -- Keep packed loopback consumption independent of the full next-state
    -- decode. In the fitted design, fifo_future.fifo_read carried the FSM's
    -- packed-cycle arithmetic through the loopback valid/data capture path.
    packed_pop_request : process(all)
        variable read_req_v : std_logic;
    begin
        read_req_v := '0';
        for i in in_sample_controls'range loop
            read_req_v := read_req_v or
                in_sample_controls(i).data_req;
        end loop;

        packed_pop_request_i <= '0';
        if packed_active_i = '1' and fifo_current.state = READ_SAMPLES and
           fifo_holdoff = '0' and packed_count_i /= 0 and
           (meta_en = '0' or meta_current.meta_time_go = '1') and
           read_req_v = '1' and fifo_current.samples_left = 0 then
            if eight_bit_mode_en = '1' then
                packed_pop_request_i <= fifo_current.eight_bit_sample_sel;
            elsif fifo_current.packed_cycle /= 3 then
                packed_pop_request_i <= '1';
            end if;
        end if;
    end process;
    -- Register the FIFO refill request. The previous combinational request
    -- decoded packed_count_i and drove the asynchronous FIFO M10K address
    -- stall path in the same cycle. Predict the queue occupancy after this
    -- cycle's registered refill/pop instead, so the RAM control path starts
    -- at a register while preserving the two-word queue limit.
    packed_refill_request : process(clock, reset)
        variable count_after_v : integer range 0 to 2;
    begin
        if reset = '1' then
            packed_refill_i <= '0';
        elsif rising_edge(clock) then
            if fifo_flush = '1' then
                packed_refill_i <= '0';
            else
                count_after_v := packed_count_i;
                if packed_refill_i = '1' and packed_pop_valid_i = '0' then
                    count_after_v := count_after_v + 1;
                elsif packed_pop_valid_i = '1' and packed_refill_i = '0' then
                    count_after_v := count_after_v - 1;
                end if;

                if packed_active_i = '1' and
                   packed_input_enable_i = '1' and enable = '1' and
                   link_active_i = '1' and abort_active_i = '0' and
                   fifo_holdoff = '0' and
                   link_start_mismatch_packed_i = '0' and
                   link_start_event_i = '0' and fifo_empty = '0' and
                   count_after_v < 2 then
                    packed_refill_i <= '1';
                else
                    packed_refill_i <= '0';
                end if;
            end if;
        end if;
    end process;
    packed_pop_i <= packed_pop_request_i;
    packed_pop_valid_i <= '1' when packed_pop_i = '1' and
                                   packed_count_i /= 0 and enable = '1' and
                                   link_active_i = '1' and abort_active_i = '0' and
                                   link_start_mismatch_packed_i = '0' and fifo_holdoff = '0'
                          else '0';
    packed_data_i <= packed_word0_i when packed_head_i = '0' else packed_word1_i;
    sample_fifo_empty_i <= '1' when packed_active_i = '1' and packed_count_i = 0
                           else '0' when packed_active_i = '1'
                           else fifo_empty;
    sample_fifo_starved_i <= '1' when packed_active_i = '1' and
                                      packed_count_i = 0 and fifo_empty = '1'
                             else '1' when packed_active_i = '0' and fifo_empty = '1'
                             else '0';

    -- In packed mode the external FIFO can be read ahead up to two words.
    -- The unpacker consumes the local queue at its existing logical read
    -- points; other formats retain the original registered FIFO interface.
    fifo_read <= '0' when fifo_flush = '1' else
                 packed_refill_i when packed_active_i = '1' else
                 fifo_current.fifo_read;

    -- The local queue is popped on fifo_future.fifo_read, one cycle before
    -- fifo_current.fifo_read reaches the logical-consumption boundary. Keep
    -- that early control for queue management, but publish loopback data and
    -- valid together on the registered logical-read cycle.
    packed_loopback_tap : process(clock, reset)
    begin
        if reset = '1' then
            packed_loopback_data_i <= (others => '0');
            packed_loopback_valid_i <= '0';
        elsif rising_edge(clock) then
            if fifo_flush = '1' then
                packed_loopback_data_i <= (others => '0');
                packed_loopback_valid_i <= '0';
            else
                packed_loopback_valid_i <= '0';
                if packed_pop_valid_i = '1' then
                    packed_loopback_data_i <= packed_data_i;
                    packed_loopback_valid_i <= '1';
                end if;
            end if;
        end if;
    end process;

    loopback_data <= packed_loopback_data_i when packed_active_i = '1' else fifo_data;
    loopback_data_valid <= '0' when fifo_flush = '1' else
                           packed_loopback_valid_i when packed_active_i = '1'
                           else fifo_current.fifo_read;

    packed_word_queue : process(clock, reset)
        variable refill_v : boolean;
        variable pop_v : boolean;
        variable count_v : integer range 0 to 2;
    begin
        if reset = '1' then
            packed_word0_i <= (others => '0');
            packed_word1_i <= (others => '0');
            packed_head_i <= '0';
            packed_tail_i <= '0';
            packed_count_i <= 0;
        elsif rising_edge(clock) then
            if fifo_flush = '1' then
                packed_word0_i <= (others => '0');
                packed_word1_i <= (others => '0');
                packed_head_i <= '0';
                packed_tail_i <= '0';
                packed_count_i <= 0;
            elsif packed_active_i = '0' or enable = '0' or link_active_i = '0' or
               abort_active_i = '1' or link_start_event_i = '1' then
                packed_head_i <= '0';
                packed_tail_i <= '0';
                packed_count_i <= 0;
            elsif enable = '1' then
                refill_v := packed_refill_i = '1';
                pop_v := packed_pop_valid_i = '1';
                count_v := packed_count_i;

                if refill_v then
                    if packed_tail_i = '0' then
                        packed_word0_i <= fifo_data;
                    else
                        packed_word1_i <= fifo_data;
                    end if;
                    packed_tail_i <= not packed_tail_i;
                end if;

                if pop_v then
                    packed_head_i <= not packed_head_i;
                end if;

                if refill_v and not pop_v then
                    count_v := count_v + 1;
                elsif pop_v and not refill_v then
                    count_v := count_v - 1;
                end if;
                packed_count_i <= count_v;
            end if;
        end if;
    end process;

    -- Throw compile/synthesis error if things don't make sense
    assert ( (in_sample_controls'low = out_samples'low) and
             (in_sample_controls'high = out_samples'high) )
        report "in_sample_controls must have same range as out_samples"
        severity failure;

    -- Speed Latch & Monitor: fix the USB speed used for buffer-size math
    -- on each new link epoch (toggle on link_start_toggle, not a level),
    -- hold it for the duration of the epoch, and sticky-flag any observed
    -- change so it can be reported via a status register without
    -- perturbing dma_buf_size mid-epoch. `enable` is checked separately
    -- as a sanity signal: rising without a prior epoch is a protocol
    -- violation (sticky, independent of speed_mismatch) -- it never
    -- "heals" the protocol or clears mismatch by itself.
    latch_usb_speed : process( clock, reset )
        variable stop_link_pulse   : std_logic;
        variable clear_fault_pulse : std_logic;
        variable abort_active_next : std_logic;
    begin
        if( reset = '1' ) then
            latched_usb_speed  <= '0';  -- matches DMA_BUF_SIZE_SS reset value
            speed_mismatch     <= '0';
            link_active_i      <= '0';
            speed_latched_i    <= '0';
            protocol_violation <= '0';
            epoch_counter      <= (others => '0');
            link_toggle_prev   <= '0';
            settle_count       <= (others => '1');
            fault_sticky_i     <= (others => '0');
            progress_count     <= (others => '0');
            read_this_epoch    <= '0';
            abort_active_i     <= '0';
            stop_toggle_prev   <= '0';
            clear_toggle_prev  <= '0';
            -- epoch_valid_i MUST clear on reset. Left set, the system domain
            -- would compare a stale ack against a fresh toggle and could
            -- report an epoch applied that no direction ever consumed.
            epoch_ack_i        <= '0';
            epoch_valid_i      <= '0';
        elsif( rising_edge(clock) ) then

            -- Shared START: a direction whose enable is low ignores the
            -- edge (see fifo_writer for the rationale). prev still tracks.
            if( settle_count /= 0 ) then
                settle_count <= settle_count - 1;
            end if;

            link_toggle_prev <= link_start_toggle;

            stop_link_pulse := '0';
            if( link_stop_toggle /= stop_toggle_prev and settle_count = 0 ) then
                stop_link_pulse := '1';
            end if;
            stop_toggle_prev <= link_stop_toggle;

            clear_fault_pulse := '0';
            if( clear_fault_toggle /= clear_toggle_prev and settle_count = 0 ) then
                clear_fault_pulse := '1';
            end if;
            clear_toggle_prev <= clear_fault_toggle;

            if( link_start_event_i = '1' ) then
                latched_usb_speed <= usb_speed;
                speed_mismatch    <= '0';
                link_active_i     <= '1';
                -- Mirror the toggle we just acted on, and record that an
                -- epoch has now been consumed at least once.
                epoch_ack_i       <= link_start_toggle;
                epoch_valid_i     <= '1';
                -- ⛔ Це ЗАФІКСОВАНА ШВИДКІСТЬ (0=SS, 1=HS), а не «епоха була»:
                -- хост перевіряє інваріант speed_latched == usb_speed_live, і
                -- прапорець «щось зафіксовано» зробив би його завжди хибним.
                -- Факт наявності епохи несе link_active.
                speed_latched_i   <= usb_speed;
                epoch_counter     <= epoch_counter + 1;
                -- A new epoch restarts both watchdogs from nothing-seen.
                progress_count    <= (others => '0');
                read_this_epoch   <= '0';
            elsif( link_active_i = '1' ) then
                if( usb_speed /= latched_usb_speed ) then
                    speed_mismatch <= '1';
                end if;

                -- Progress watchdog. A read clears the counter and marks
                -- the epoch as having moved data; otherwise it runs. Only
                -- while the link is up: a stopped link is not stalled.
                if( enable = '0' ) then
                    -- Disabled while the shared epoch is still up (see
                    -- fifo_writer): hold the watchdog, not a stall.
                    progress_count  <= (others => '0');
                elsif( expected_idle_i = '1' ) then
                    -- A scheduled packet intentionally waits for its target;
                    -- META_LOAD with an empty metadata FIFO also means the
                    -- host has no transfer queued yet. Neither is a stalled
                    -- GPIF transfer, even if sample words were prefetched.
                    progress_count <= (others => '0');
                elsif( read_this_epoch = '0' and fifo_empty = '1' ) then
                    -- TX is enabled before the host necessarily submits its
                    -- first buffer. An empty FIFO is an idle producer, not a
                    -- stalled transfer. Arm the progress watchdog once the
                    -- first sample is queued; after any read, an empty FIFO
                    -- remains a real GPIF stall and is still detected.
                    progress_count  <= (others => '0');
                elsif( fifo_read = '1' ) then
                    progress_count  <= (others => '0');
                    read_this_epoch <= '1';
                elsif( progress_count(PROGRESS_TIMEOUT_LOG2) = '0' ) then
                    -- Saturates rather than wrapping: a wrap would clear
                    -- the evidence and re-arm the fault every 34 ms.
                    progress_count <= progress_count + 1;
                end if;
            end if;

            -- No protocol violation exists any more (see fifo_writer). Port
            -- kept, held low, so the status word layout is unchanged.
            protocol_violation <= '0';

            -- Sticky transport-fault flags: set-dominant, cleared only by
            -- reset / new epoch / explicit clear-fault pulse -- never by
            -- the fault condition healing.
            if( link_start_event_i = '1' ) then
                fault_sticky_i <= (others => '0');
            elsif( clear_fault_pulse = '1' ) then
                fault_sticky_i <= (others => '0');
            end if;

            if( usb_speed /= latched_usb_speed and link_active_i = '1' and link_start_event_i = '0' ) then
                fault_sticky_i(FAULT_BIT_SPEED_MISMATCH) <= '1';
            end if;

            -- Progress faults, same timeout told apart by whether this
            -- epoch ever moved a sample. Guarded on start_link_pulse = '0'
            -- so the clear at the top of a new epoch is not undone by a
            -- counter that has not been reset yet in the same cycle.
            if( link_active_i = '1' and enable = '1' and link_start_event_i = '0' and
                progress_count(PROGRESS_TIMEOUT_LOG2) = '1' and
                expected_idle_i = '0' and
                (read_this_epoch = '1' or fifo_empty = '0') ) then
                if( read_this_epoch = '0' ) then
                    fault_sticky_i(FAULT_BIT_START_NO_PROGRESS) <= '1';
                else
                    fault_sticky_i(FAULT_BIT_GPIF_TIMEOUT) <= '1';
                end if;
            end if;

            -- FAULT_BIT_PROTOCOL_ERROR is never set; position kept so the
            -- vector layout does not shift.

            -- What abort_active_i becomes this cycle absent a new epoch:
            -- computed from LEVEL conditions, independent of this same
            -- cycle's fault_sticky_i writes.
            abort_active_next := '0';
            if( stop_link_pulse = '1'
                or (usb_speed /= latched_usb_speed and link_active_i = '1' and link_start_event_i = '0')
                or abort_active_i = '1' ) then
                abort_active_next := '1';
            end if;

            -- FAULT_BIT_FIFO_ABORT: set on the RISING EDGE of abort_active
            -- only -- re-testing a held level every cycle would immediately
            -- re-set this bit right after a clear-fault pulse cleared it
            -- (self-referential loop).
            if( abort_active_next = '1' and abort_active_i = '0' ) then
                fault_sticky_i(FAULT_BIT_FIFO_ABORT) <= '1';
            end if;

            -- abort_active: set on any fault trigger or a stop pulse;
            -- cleared only by reset or a new epoch. A stop pulse drops
            -- link_active_i but leaves sticky faults and epoch_counter
            -- untouched so the host can read them after stop.
            if( link_start_event_i = '1' ) then
                abort_active_i <= '0';
            else
                abort_active_i <= abort_active_next;
            end if;

            if( stop_link_pulse = '1' ) then
                link_active_i <= '0';
            end if;

        end if;
    end process;

    usb_speed_mismatch       <= speed_mismatch;
    link_active               <= link_active_i;
    speed_latched             <= speed_latched_i;
    protocol_start_violation  <= protocol_violation;
    link_epoch_counter        <= epoch_counter;
    fault_sticky              <= fault_sticky_i;
    abort_active              <= abort_active_i;
    epoch_ack                 <= epoch_ack_i;
    epoch_valid               <= epoch_valid_i;

    -- Determine the DMA buffer size based on the latched USB speed
    calc_buf_size : process( clock, reset )
    begin
        if( reset = '1' ) then
            dma_buf_size <= DMA_BUF_SIZE_SS;
        elsif( rising_edge(clock) ) then
            if( latched_usb_speed = '0' ) then
                dma_buf_size <= DMA_BUF_SIZE_SS;
            else
                dma_buf_size <= DMA_BUF_SIZE_HS;
            end if;
        end if;
    end process;


    -- ------------------------------------------------------------------------
    -- META FIFO FSM
    -- ------------------------------------------------------------------------

    ts_lead_regs : process( clock )
        variable step  : std_logic;
        variable prev  : unsigned(2 downto 0);
        variable ts_lo : unsigned(32 downto 0);
        variable lead  : unsigned(32 downto 0);
        variable lead2 : unsigned(32 downto 0);
    begin
        if( rising_edge(clock) ) then
            step := timestamp(0) xor ts_lsb_r;
            -- The ticks of the two earlier clocks are registered, so all four
            -- sums start at registers. This clock's step only selects between
            -- them: it used to sit in front of the 32-bit carry chain, which
            -- left the path timestamp[0] -> ts_lead2_low_r[31] at -0.081 ns.
            prev  := ("00" & ts_step_r(0)) + ("00" & ts_step_r(1));
            ts_lo := '0' & timestamp(31 downto 0);
            if( step = '1' ) then
                lead  := ts_lo + (prev + 1);
                lead2 := ts_lo + (prev + 3);
            else
                lead  := ts_lo + prev;
                lead2 := ts_lo + (prev + 2);
            end if;
            ts_lead_low_r   <= lead(31 downto 0);
            ts_lead2_low_r  <= lead2(31 downto 0);
            ts_lead_high_r  <= timestamp(63 downto 32) + lead(32 downto 32);
            ts_lead2_high_r <= timestamp(63 downto 32) + lead2(32 downto 32);
            ts_step_r <= ts_step_r(0) & step;
            ts_lsb_r  <= timestamp(0);
        end if;
    end process;

    -- Meta FIFO synchronous process
    meta_fsm_sync : process( clock, reset )
    begin
        if( reset = '1' ) then
            meta_current <= META_FSM_RESET_VALUE;
        elsif( rising_edge(clock) ) then
            if fifo_flush = '1' then
                meta_current <= META_FSM_RESET_VALUE;
            else
                meta_current <= meta_future;
            end if;
        end if;
    end process;

    packet_empty <= '1' when ( meta_current.meta_fifo_empty = '1' and meta_current.state /= META_WAIT ) else '0' ;

    -- Meta FIFO combinatorial process
    meta_fsm_comb : process( all )
        constant  META_NOW      : unsigned(63 downto 0) := (others => '1');
        variable  meta_time     : unsigned(63 downto 0);
        variable  packet_len    : integer;
        variable  ts_load_high  : unsigned(31 downto 0);
        variable  cmp_tgt       : unsigned(63 downto 0);
        variable  v_due_time    : std_logic;
        variable  v_fifo_borrow : std_logic;
        variable  v_header_borrow : std_logic;
        variable  v_high_delta : unsigned(32 downto 0);
        variable  v_due_sentinel : std_logic;
    begin

        meta_future <= meta_current;

        meta_future.meta_read <= '0';
        meta_future.meta_pkt_sop <= '0';
        meta_future.meta_pkt_eop <= '0';
        meta_future.meta_fifo_empty <= meta_fifo_empty;
        meta_future.meta_fifo_data  <= meta_fifo_data;
        -- Use the header the meta FIFO is presenting now, not the copy
        -- registered on the previous cycle. That copy is all zeros out of
        -- reset, and "0 - 1" wraps to all ones -- which is exactly the
        -- META_NOW sentinel. META_WAIT then sees meta_p_time =
        -- MAX_TIMESTAMP and opens the gate immediately, so a burst
        -- scheduled in the future is emitted at once and nothing is left
        -- to send when its timestamp actually arrives.
        -- ⛔ Do NOT register meta_fifo_data before this subtraction to break
        -- the "M10K output -> 64-bit borrow chain -> comparator" timing path.
        -- Tried and reverted: a registered copy is all zeros out of reset,
        -- "0 - 1" wraps to all ones, which is exactly the META_NOW sentinel,
        -- and fifo_reader_tb fails with "gate leaked: feed ran before its
        -- timestamp" (2045 reads before the target instead of 0). This is the
        -- same defect commit 441b90a9 fixed. The subtraction must consume the
        -- header the FIFO is presenting now.
        meta_time := meta_current.meta_header - 1;
        meta_future.meta_p_time_r <= meta_time;

        -- Pipeline the modulo timestamp comparison by one cycle. The low
        -- word borrow is registered each cycle; the high-word subtraction
        -- consumes the previous borrow. The borrow stage compares the lead
        -- timestamp (ts_lead_regs): the timestamp the first sample read will
        -- carry, so a burst starts on its header tick at any timestamp step
        -- rate. Updates continue while META_WAIT is active. A raw zero
        -- header is the TX_NOW sentinel.
        cmp_tgt := meta_current.meta_header;
        v_due_time := '0';

        -- High word of the lead timestamp (ts_lead_regs), aligned with the
        -- low-word borrow below and subtracted in the high stage next cycle.
        if timestamp(0) /= ts_lsb_r then
            ts_load_high := ts_lead2_high_r;
        else
            ts_load_high := ts_lead_high_r;
        end if;
        meta_future.due_high_time <= ts_load_high;

        -- Low word of the lead timestamp from registers: an adder or a wrap
        -- compare on the time-tamer bus in front of these compares missed
        -- setup (sweep A4 2026-10-22, hosted A4 2026-10-23). a < b is the
        -- borrow of a - b, a carry chain: the relational operator became a
        -- six-level LUT tree from the registered META word.
        if timestamp(0) /= ts_lsb_r then
            v_fifo_borrow := borrow32(ts_lead2_low_r,
                                      unsigned(meta_current.meta_fifo_data(63 downto 32)));
            v_header_borrow := borrow32(ts_lead2_low_r, cmp_tgt(31 downto 0));
        else
            v_fifo_borrow := borrow32(ts_lead_low_r,
                                      unsigned(meta_current.meta_fifo_data(63 downto 32)));
            v_header_borrow := borrow32(ts_lead_low_r, cmp_tgt(31 downto 0));
        end if;

        if meta_current.state = META_LOAD and
           meta_current.meta_fifo_empty = '0' and
           (packet_en = '0' or packet_ready = '1') then
            meta_future.due_low_borrow <= (0 => v_fifo_borrow);
        else
            meta_future.due_low_borrow <= (0 => v_header_borrow);
        end if;

        v_high_delta := ('0' & meta_current.due_high_time) -
                        ('0' & cmp_tgt(63 downto 32)) -
                        resize(meta_current.due_low_borrow,
                               v_high_delta'length);
        if meta_current.meta_header_valid = '1' and
           v_high_delta(31) = '0' then
            v_due_time := '1';
        end if;
        meta_future.due_time <= v_due_time;

        -- Sentinel test does not depend on the timestamp, so it stays off the
        -- critical chain. cmp_tgt is now the raw header, so "transmit now" is
        -- a header of zero here, not MAX_TIMESTAMP -- MAX_TIMESTAMP is what
        -- zero becomes after the -1 that produces meta_p_time.
        if( meta_current.meta_header_valid = '1' and
            meta_current.meta_header_is_now = '1' ) then
            v_due_sentinel := '1';
        else
            v_due_sentinel := '0';
        end if;
        meta_future.due_sentinel <= v_due_sentinel;
        meta_future.due_combined <= v_due_time or v_due_sentinel;

        case meta_current.state is

            when META_LOAD =>

                meta_future.skip_padding <= '0';
                meta_future.meta_p_time <= meta_current.meta_p_time_r;
                meta_future.meta_cache  <= meta_current.meta_fifo_data;

                if( meta_current.dma_downcount = NUM_STREAMS ) then
                    meta_future.dma_downcount <= 0;
                end if;

                if( fifo_current.ch_shift = 0 ) then
                    if( meta_current.meta_fifo_empty = '0' and (packet_en = '0' or
                               (packet_en = '1' and packet_ready = '1') ) ) then
                       meta_future.meta_read <= '1';
                       meta_future.meta_header <= unsigned(meta_current.meta_fifo_data(95 downto 32));
                       meta_future.meta_header_valid <= '1';
                       -- Flags word bit 0: last buffer of a burst (host sync_tx BURST_END).
                       meta_future.burst_end <= meta_current.meta_fifo_data(96);
                       if unsigned(meta_current.meta_fifo_data(95 downto 32)) = 0 then
                           meta_future.meta_header_is_now <= '1';
                       else
                           meta_future.meta_header_is_now <= '0';
                       end if;
                       meta_future.state     <= META_EVAL;
                       meta_future.meta_time_go <= '0';
                    else
                       meta_future.meta_time_go  <= '0';
                    end if;
                end if;

            when META_EVAL =>
                meta_future.state <= META_WAIT;
                if( packet_en = '1' or
                    not (v_due_time = '1' or v_due_sentinel = '1') ) then
                    meta_future.meta_time_go <= '0';
                else
                    meta_future.meta_time_go <= '1';
                end if;

            when META_WAIT =>

                if( packet_en = '1' ) then
                   packet_len := to_integer(unsigned(meta_current.meta_cache(15 downto 0)));
                   meta_future.dma_downcount <= packet_len - 1;
                else
                   meta_future.dma_downcount <= dma_buf_size - 4;
                end if;

                -- Consume the registered modulo-time decision and NOW
                -- sentinel computed in META_EVAL.
                if( meta_current.due_combined = '1'
                        and ( packet_en = '0' or ( packet_en = '1' and packet_ready = '1' ) ) ) then
                    meta_future.meta_time_go <= '1';
                    meta_future.state        <= META_DOWNCOUNT;
                    meta_future.meta_pkt_sop <= '1';
                else
                    meta_future.meta_time_go <= '0';
                end if;

            when META_DOWNCOUNT =>

                meta_future.meta_time_go  <= '1';
                if( packet_en = '0' ) then
                   if( fifo_current.fifo_read = '1') then
                      meta_future.dma_downcount <= meta_current.dma_downcount - NUM_STREAMS;
                      if( meta_current.dma_downcount <= 2 ) then
                          -- Look for 2 because of the 2 cycles passing
                          -- through META_LOAD and META_WAIT after this.
                          meta_future.state <= META_LOAD;
                      end if;
                   end if;
                else
                   if( fifo_current.packet_control.data_valid = '1') then
                      meta_future.dma_downcount <= meta_current.dma_downcount - 1;
                   end if;
                   if( meta_current.dma_downcount <= 1 and packet_ready = '1' ) then
                       meta_future.state <= META_LOAD;
                       meta_future.meta_pkt_eop <= '1';
                   end if;
                end if;

                if( meta_current.meta_cache(0) = '1' ) then
                   meta_future.skip_padding <= '1';
                end if;

            when ABORTED =>

                -- Sticky halt: only a new epoch (start pulse) leaves this
                -- state. abort_active_i clears the same cycle the start
                -- pulse registers (latch_usb_speed process).
                meta_future.meta_read <= '0';
                if( abort_active_i = '0' ) then
                    meta_future.state <= META_LOAD;
                end if;

            when others =>

                meta_future.state <= META_LOAD;

        end case;

        -- Abort?
        -- abort_active_i is registered (latch_usb_speed process); reading
        -- it here only steers meta_future.state/meta_read, which reaches
        -- the meta FIFO interface through meta_current on the FOLLOWING
        -- clock -- the output assignment below stays a plain mirror of
        -- meta_current.meta_read, unchanged.
        -- One priority chain, same as fifo_writer. Two sequential overrides
        -- stack another multiplexer on the next-state logic, and the second
        -- one wins: with the disable clause separate, dropping enable reset
        -- the FSM straight out of ABORTED without a new epoch, which defeats
        -- the sticky halt. Abort wins.
        if( abort_active_i = '1' ) then
            meta_future.meta_read <= '0';
            meta_future.state     <= ABORTED;
        elsif( (enable = '0') or (meta_en = '0') or (link_active_i = '0') ) then
            -- link_active_i = '0' with enable high is ARMED: held until START.
            meta_future <= META_FSM_RESET_VALUE;
        end if;

        -- Output assignments
        if fifo_flush = '1' then
            meta_future <= META_FSM_RESET_VALUE;
            meta_fifo_read <= '0';
        else
            meta_fifo_read <= meta_current.meta_read;
        end if;

    end process;


    -- ------------------------------------------------------------------------
    -- SAMPLE FIFO FSM
    -- ------------------------------------------------------------------------

    -- Sample FIFO synchronous process
    fifo_fsm_sync : process( clock, reset )
    begin
        if( reset = '1' ) then
            fifo_current <= FIFO_FSM_RESET_VALUE;
        elsif( rising_edge(clock) ) then
            if fifo_flush = '1' then
                fifo_current <= FIFO_FSM_RESET_VALUE;
            else
                fifo_current <= fifo_future;
            end if;
        end if;
    end process;

    -- Keep the wide SC12 carry buffer out of the aggregate FSM record. A
    -- dedicated enabled register avoids the record-wide next-state mux on
    -- this datapath while preserving the original update edge. Do not gate
    -- this prefetch with meta_time_go: the FIFO head remains stable while a
    -- scheduled packet waits, then the packed read request advances it one
    -- clock before the first output sample. Capturing each stable head early
    -- keeps the metadata due signal off the 48-bit buffer-enable path and
    -- does not make any sample visible before its timestamp.
    packed_buffer_write_comb : process(all)
        variable read_req_v : std_logic;
    begin
        read_req_v := '0';
        for i in in_sample_controls'range loop
            read_req_v := read_req_v or
                in_sample_controls(i).data_req;
        end loop;

        packed_buffer_data_i <=
            packed_data_i(packed_data_i'high downto packed_data_i'high-47);
        packed_buffer_write_i <= '0';
        if( packed_active_i = '1' and
            fifo_current.state = READ_SAMPLES and fifo_holdoff = '0' and
            packed_count_i /= 0 and fifo_current.samples_left = 0 and
            read_req_v = '1' ) then
            -- This predicate is the exact write condition from the READ_SAMPLES
            -- branch. It intentionally does not depend on packed_cycle: cycle
            -- 3 advances the carry buffer without consuming a FIFO word.
            packed_buffer_write_i <= '1';
        end if;
    end process;

    packed_buffer_sync : process(clock, reset)
    begin
        if reset = '1' then
            packed_buffer_i <= (others => '0');
        elsif rising_edge(clock) then
            if fifo_flush = '1' then
                packed_buffer_i <= (others => '0');
            elsif packed_buffer_write_i = '1' then
                packed_buffer_i <= packed_buffer_data_i;
            end if;
        end if;
    end process;

    -- Sample FIFO combinatorial process
    fifo_fsm_comb : process( all )

        -- --------------------------------------------------------------------
        -- MIMO UNPACKER: STEP 1 of 5
        -- --------------------------------------------------------------------
        -- The sample FIFO output is a wide data bus that may contain more
        -- than one sample for a given channel. This function unpacks
        -- the bus into an array of sample streams. For example, a 2x2 MIMO
        -- design with 16-bit samples will pack its data into a 64-bit wide
        -- bus in one of the following ways:
        --      | 63:48 | 47:32 | 31:16 | 15:0 | Bits
        --   1. |   Q1  |   I1  |   Q0  |  I0  | Channels 0 & 1 enabled
        --   2. |   Q0' |   I0' |   Q0  |  I0  | Channel 0 only enabled
        --   3. |   Q1' |   I1' |   Q1  |  I1  | Channel 1 only enabled
        -- This function will return an array of length 2. The 0th
        -- element containing I0/Q0, and the 1st element I1/Q1. It is up
        -- to the state machine to select between element 0 and 1 based
        -- on which stream(s) is/are enabled.
        function unpack( c : sample_controls_t;
                         d : std_logic_vector ) return sample_streams_t is
            variable rv          : sample_streams_t(c'range);
            constant OFFSET_UNIT : natural := rv(rv'low).data_i'length +
                                              rv(rv'low).data_q'length;
            -- The following 4 constants are platform-specific and perhaps
            -- should be parameters instead. This is good enough for now.
            constant I_HIGH      : natural := 11;
            constant I_LOW       : natural := 0;
            constant Q_HIGH      : natural := 27;
            constant Q_LOW       : natural := 16;
        begin
            -- Ensure the array indices are normalized
            assert (c'low = 0) and (c'high >= c'low)
                report "Invalid range for parameter 'c'"
                severity failure;

            for i in rv'range loop
                rv(i).data_i := resize(signed(shift_right(unsigned(d),i*OFFSET_UNIT)(I_HIGH downto I_LOW)),rv(i).data_i'length);
                rv(i).data_q := resize(signed(shift_right(unsigned(d),i*OFFSET_UNIT)(Q_HIGH downto Q_LOW)),rv(i).data_q'length);
                rv(i).data_v := '0';
            end loop;

            return rv;
        end function;

        -- --------------------------------------------------------------------
        -- MIMO UNPACKER: STEP 1 of 5 (8-bit/half band mode)
        -- --------------------------------------------------------------------
        -- The sample FIFO output is a wide data bus that may contain more
        -- than one sample for a given channel. This function unpacks
        -- the bus into an array of sample streams. For example, a 2x2 MIMO
        -- design with 8-bit samples will pack its data into a 64-bit wide
        -- bus in one of the following ways:
        --      |           Sample 1            |          Sample 0            |
        --      | 63:56 | 55:48 | 47:40 | 39:32 | 31:24 | 23:16 | 15:8  | 7:0  | Bits
        --   1. |   Q1  |   I1  |   Q0  |  I0   |   Q1  |   I1  |   Q0  |  I0  | Channels 0 & 1 enabled
        --   2. |   Q0' |   I0' |   Q0  |  I0   |   Q0' |   I0' |   Q0  |  I0  | Channel 0 only enabled
        --   3. |   Q1' |   I1' |   Q1  |  I1   |   Q1' |   I1' |   Q1  |  I1  | Channel 1 only enabled
        --
        -- Note: This function is meant to be ran twice to retreive both samples on the bus
        function unpack_eight_bit_mode( c : sample_controls_t;
                                        d : std_logic_vector;
                                        sample : std_logic ) return sample_streams_t is

            variable rv : sample_streams_t(c'range);
            constant OFFSET_UNIT        : natural := 16;
            constant SAMPLE_OFFSET_UNIT : natural := 2 * OFFSET_UNIT;
            -- The following 4 constants are platform-specific and perhaps
            -- should be parameters instead. This is good enough for now.
            constant I_HIGH  :  natural := 7;
            constant I_LOW   :  natural := 0;
            constant Q_HIGH  :  natural := 15;
            constant Q_LOW   :  natural := 8;

            -- 8bit mode constants
            constant SIGMA_DELTA_BITS : signed (3 downto 0) := "0000";
        begin
            -- Ensure the array indices are normalized
            assert (c'low = 0) and (c'high >= c'low)
                report "Invalid range for parameter 'c'"
                severity failure;

            if (sample = '0') then
                for i in rv'range loop
                    rv(i).data_i := shift_left(resize(signed(shift_right(unsigned(d),i*OFFSET_UNIT)(I_HIGH downto I_LOW)), rv(i).data_i'length),4);
                    rv(i).data_q := shift_left(resize(signed(shift_right(unsigned(d),i*OFFSET_UNIT)(Q_HIGH downto Q_LOW)), rv(i).data_q'length),4);
                    rv(i).data_v := '0';
                end loop;
            elsif (sample = '1') then
                for i in rv'range loop
                    rv(i).data_i := shift_left(resize(signed(shift_left(shift_right(unsigned(d),i*OFFSET_UNIT + SAMPLE_OFFSET_UNIT)(I_HIGH downto I_LOW),0)), rv(i).data_i'length),4);
                    rv(i).data_q := shift_left(resize(signed(shift_left(shift_right(unsigned(d),i*OFFSET_UNIT + SAMPLE_OFFSET_UNIT)(Q_HIGH downto Q_LOW),0)), rv(i).data_q'length),4);
                    rv(i).data_v := '0';
                end loop;
            else
                report "fifo_reader: Sample choice out of range" severity failure;
            end if;

            return rv;
        end function;

        -- --------------------------------------------------------------------
        -- MIMO UNPACKER: STEP 1 of 5 (SC12Q11 Highly Packed Mode)
        -- --------------------------------------------------------------------
        -- The sample FIFO output is a wide data bus that contains multiple
        -- 12-bit I/Q samples packed across multiple cycles. This procedure unpacks
        -- data from a 64-bit wide bus across three cycles to extract eight 12-bit I/Q pairs.
        --
        -- The packing scheme for 12-bit samples across three 64-bit cycles:
        -- Cycle 1: | 63:60 | 59:48 | 47:36 | 35:24 | 23:12 | 11:0  | Bit indices
        --          |  Q0'  |   I0  |   Q1  |   I1  |   Q0  |  I0   | Samples
        --           [-----][--------full 12-bit samples-----------]
        --            4-bit
        --           overlap
        --
        -- Cycle 2: | 63:56 | 55:44 | 43:32 | 31:20 | 19:8  |  7:0  | Bit indices
        --          |  I1'  |   Q0  |   I0  |   Q1  |  I1   |  Q0'  | Samples
        --           [-----][--------full 12-bit samples--------][---]
        --            8-bit                                       8-bit
        --           overlap                                     overlap
        --
        -- Cycle 3: | 63:52 | 51:40 | 39:28 | 27:16 | 15:4  |  3:0  | Bit indices
        --          |   Q1  |   I1  |   Q0  |   I0  |  Q1   |  I1'  | Samples
        --           [--------full 12-bit samples-----------][-----]
        --                                                    4-bit
        --                                                   overlap
        --
        -- Note: Samples with apostrophes (') indicate partial samples that span
        -- across cycle boundaries. The complete samples are reconstructed by
        -- combining these partial segments from different cycles.
        procedure unpack_sc12q11(
            signal data : in std_logic_vector(63 downto 0);
            signal previous_data : in std_logic_vector(47 downto 0);
            signal cycle : in integer;
            variable rv : out sample_streams_t
        ) is
            constant OFFSET_UNIT : natural := 24;
        begin
            for i in rv'range loop
                rv(i).data_i := resize(signed(shift_right(unsigned(data),i*OFFSET_UNIT)(11 downto 0)),rv(i).data_i'length);
                rv(i).data_q := resize(signed(shift_right(unsigned(data),i*OFFSET_UNIT)(23 downto 12)),rv(i).data_q'length);
                rv(i).data_v := '0';
            end loop;

            if (cycle = 1) then
                rv(0).data_i := resize(signed(previous_data(43 downto 32)),rv(0).data_i'length);
                rv(0).data_q := resize(signed(data(7 downto 0) & previous_data(47 downto 44)),rv(0).data_q'length);
                rv(1).data_i := resize(signed(shift_right(unsigned(data),8)(11 downto 0)),rv(1).data_i'length);
                rv(1).data_q := resize(signed(shift_right(unsigned(data),8)(23 downto 12)),rv(1).data_q'length);
            elsif (cycle = 2) then
                rv(0).data_i := resize(signed(previous_data(27 downto 16)),rv(0).data_i'length);
                rv(0).data_q := resize(signed(previous_data(39 downto 28)),rv(0).data_q'length);
                rv(1).data_i := resize(signed(data(3 downto 0) & previous_data(47 downto 40)), rv(1).data_i'length);
                rv(1).data_q := resize(signed(data(15 downto 4)), rv(1).data_q'length);
            elsif (cycle = 3) then
                rv(0).data_i := resize(signed(previous_data(11 downto 0)),rv(0).data_i'length);
                rv(0).data_q := resize(signed(previous_data(23 downto 12)),rv(0).data_q'length);
                rv(1).data_i := resize(signed(previous_data(35 downto 24)),rv(0).data_i'length);
                rv(1).data_q := resize(signed(previous_data(47 downto 36)),rv(0).data_q'length);
            end if;
        end procedure;

        -- --------------------------------------------------------------------
        -- MIMO UNPACKER: STEP 3 of 5
        -- --------------------------------------------------------------------
        -- The FIFO data has been unpacked into an array containing I and Q
        -- samples for each of the possible channels they belong to. We need to
        -- figure out which index of this unpacked array belongs to which
        -- channel so we can output it to the correct endpoint, as follows:
        --   a. All channel indices start at 0.
        --   b. For each channel, add 1 to the index for each previous
        --      channel that is enabled. For 2x2 MIMO:
        --        ch_enabled | array index of the unpacked data stream
        --        0 & 1      | ch0 = 0    ; ch1 = 0 + 1 = 1
        --        0 only     | ch0 = 0    ; ch1 = -     = 0 (ch1 is disabled, doesn't matter)
        --        1 only     | ch0 = - = 0; ch1 = 0 + 0 = 0 (ch0 is disabled, doesn't matter)
        function compute_initial_channel_offsets( x : sample_controls_t ) return ch_offsets_t is
            variable rv : ch_offsets_t(x'range) := (others => 0);
        begin
            rv := (others => 0);
            for i in x'low+1 to x'high loop
                for j in x'low to x'high-1 loop
                    if( x(j).enable = '1' ) then
                        rv(i) := rv(i) + 1;
                    end if;
                end loop;
            end loop;
            return rv;
        end function;

        variable unpacked : sample_streams_t(out_samples'range);
        variable read_req : std_logic := '0';

    begin

        fifo_future <= fifo_current;

        fifo_future.fifo_read <= '0';
        fifo_future.packet_control.pkt_sop <= meta_current.meta_pkt_sop;

        fifo_future.packet_control.data_valid <= '0';
        -- MIMO UNPACKER: STEP 1 of 5
        if (packed_active_i = '1') then
            unpack_sc12q11(
                data => packed_data_i,
                previous_data => packed_buffer_i,
                cycle => fifo_current.packed_cycle,
                rv => unpacked
            );
        elsif (eight_bit_mode_en = '1') then
            unpacked := unpack_eight_bit_mode(fifo_current.sample_controls_reg, fifo_data, fifo_current.eight_bit_sample_sel);
        else
            unpacked := unpack(fifo_current.sample_controls_reg, fifo_data);
        end if;

        for i in fifo_future.out_samples'range loop
            if( fifo_current.sample_controls_reg(i).enable = '1' ) then
                fifo_future.out_samples(i) <= unpacked(fifo_current.ch_offsets(i) + fifo_current.ch_shift);
            end if;
        end loop;

        case fifo_current.state is

            when COMPUTE_ENABLED_CHANNELS =>

                -- MIMO UNPACKER: STEP 2 of 5
                --   Count the number of enabled channels
                fifo_future.enabled_channels <= count_enabled_channels(in_sample_controls);

                -- Register the sample control settings
                fifo_future.sample_controls_reg <= in_sample_controls;

                fifo_future.state <= COMPUTE_OFFSETS;

            when COMPUTE_OFFSETS =>

                -- MIMO UNPACKER: STEP 3 of 5
                fifo_future.ch_offsets <= compute_initial_channel_offsets(fifo_current.sample_controls_reg);

                -- MIMO UNPACKER: STEP 4 of 5
                --   Compute the number of valid samples that each channel has remaining in fifo_data that
                --   still need to be processed (not including the first). This becomes the number of clock
                --   cycles to wait before asserting the FIFO read request to get a new batch of samples.
                fifo_future.samples_left_init <= NUM_STREAMS - fifo_current.enabled_channels;

                if (fifo_current.samples_left = FIFO_FSM_RESET_VALUE.samples_left) then
                    fifo_future.samples_left <= NUM_STREAMS - fifo_current.enabled_channels;
                    fifo_future.ch_shift     <= 0;
                end if;

                if( packet_en = '1' ) then
                    fifo_future.state <= READ_PACKET;
                    fifo_future.samples_left <= NUM_STREAMS - 1;
                else
                    fifo_future.state <= READ_SAMPLES;
                end if;

            when READ_PACKET =>
                if( meta_current.meta_pkt_eop = '1' and meta_current.skip_padding = '1') then
                    fifo_future.samples_left <= NUM_STREAMS - 1;
                end if;

                if( fifo_data'high > 31) then
                    if( fifo_current.samples_left = 0) then
                        fifo_future.packet_control.data <= fifo_current.packet_data_cache;
                    elsif( fifo_current.samples_left = 1) then
                        fifo_future.packet_control.data <= fifo_data(31 downto 0);
                        fifo_future.packet_data_cache   <= fifo_data(63 downto 32);
                    end if;
                else
                    fifo_future.packet_control.data <= fifo_data(31 downto 0);
                end if;

                fifo_future.packet_control.pkt_eop <= '0';

                if( meta_current.meta_time_go = '1' and meta_current.dma_downcount > 0 and packet_ready = '1' ) then
                    if( meta_current.dma_downcount = 1 ) then
                        fifo_future.packet_control.pkt_eop <= '1';
                    end if;
                    fifo_future.packet_control.data_valid <= '1';

                    if( fifo_current.samples_left = NUM_STREAMS - 1) then
                        fifo_future.fifo_read    <= '1';
                     end if;

                    if( fifo_current.samples_left = 0 ) then
                        fifo_future.samples_left <= NUM_STREAMS - 1;
                    else
                        -- With one or two streams, this branch can only
                        -- observe samples_left = 1: the packet reader cycles
                        -- between 0 and NUM_STREAMS-1. Spell out that state
                        -- transition instead of synthesizing a natural-width
                        -- decrement on the TX sample path.
                        if( NUM_STREAMS <= 2 ) then
                            fifo_future.samples_left <= 0;
                        else
                            fifo_future.samples_left <= fifo_current.samples_left - 1;
                        end if;
                    end if;
                end if;

            when READ_SAMPLES =>

                fifo_future.downcount <= FIFO_FSM_RESET_VALUE.downcount;

                if( fifo_holdoff = '1' ) then
                    -- Pause for a spell
                    fifo_future.state <= READ_HOLDOFF;

                elsif( sample_fifo_empty_i = '0' and
                       (meta_en = '0' or (meta_en = '1' and meta_current.meta_time_go = '1')) ) then

                    -- Check for valid data request
                    read_req := '0';
                    for i in in_sample_controls'range loop
                        read_req := read_req or in_sample_controls(i).data_req;
                        fifo_future.out_samples(i).data_v <= in_sample_controls(i).data_req;
                    end loop;

                    -- Received a valid data request
                    if( read_req = '1' ) then
                        if( fifo_current.samples_left = 0 ) then
                            fifo_future.samples_left <= fifo_current.samples_left_init;
                            fifo_future.ch_shift     <= 0;
                            fifo_future.fifo_read    <= read_req;
                            if( eight_bit_mode_en = '1' ) then
                                fifo_future.fifo_read <= read_req and fifo_current.eight_bit_sample_sel;
                                fifo_future.eight_bit_sample_sel <= not fifo_current.eight_bit_sample_sel;
                            elsif (packed_active_i = '1') then
                                fifo_future.packed_cycle <= (fifo_current.packed_cycle + 1);
                                if fifo_current.packed_cycle = 3 then
                                    fifo_future.packed_cycle <= 0;
                                    fifo_future.fifo_read <= '0';
                                end if;
                            end if;
                        else
                            -- MIMO UNPACKER: STEP 5 of 5
                            --   Add the number of enabled channels to each channel's offset index.
                            --   This points that channel to the next valid sample in the current fifo_data.
                            fifo_future.ch_shift     <= fifo_current.ch_shift + fifo_current.enabled_channels;
                            -- For one or two streams, the nonzero branch is
                            -- exactly the 1 -> 0 transition. Preserve the
                            -- general decrement for wider configurations.
                            if( NUM_STREAMS <= 2 ) then
                                fifo_future.samples_left <= 0;
                            else
                                fifo_future.samples_left <= fifo_current.samples_left - 1;
                            end if;
                        end if;

                        if( FIFO_FSM_RESET_VALUE.downcount /= 0 ) then
                            fifo_future.state <= READ_THROTTLE;
                        end if;
                    end if;

                end if;

            when READ_THROTTLE =>

                -- If in this state, downcount is guaranteed to be >= 1
                if( fifo_current.downcount = 1 ) then
                    fifo_future.state     <= READ_SAMPLES;
                else
                    fifo_future.downcount <= fifo_current.downcount - 1;
                end if;

            when READ_HOLDOFF =>

                if( fifo_holdoff = '0' ) then
                    fifo_future.state <= READ_SAMPLES;
                end if;

            when others =>

                fifo_future.state <= FIFO_FSM_RESET_VALUE.state;

        end case;

        -- Abort?
        -- abort_active_i is registered (latch_usb_speed process); reading it
        -- here only steers fifo_future.state/fifo_read, which reaches the
        -- output on the FOLLOWING clock through fifo_current -- the output
        -- assignment below stays a plain mirror of fifo_current, unchanged.
        if( enable = '0' or abort_active_i = '1' or link_active_i = '0' ) then
            fifo_future.fifo_read <= '0';
            fifo_future.state     <= FIFO_FSM_RESET_VALUE.state;
            for i in fifo_current.out_samples'range loop
                fifo_future.out_samples(i).data_v <= '0';
            end loop;
        end if;

        if( sample_fifo_empty_i = '1' and packet_en = '0' ) then
            -- Re-evaluate the MIMO settings
            fifo_future.state <= FIFO_FSM_RESET_VALUE.state;
        end if;

        -- Output assignments
        out_samples <= fifo_current.out_samples;

        packet_control <= fifo_current.packet_control;

    end process;


    -- ------------------------------------------------------------------------
    -- UNDERFLOW
    -- ------------------------------------------------------------------------

    -- Underflow detection
    detect_underflows : process( clock, reset )
    begin
        if( reset = '1' ) then
            underflow_detected <= '0';
        elsif( rising_edge( clock ) ) then
            underflow_detected <= '0';
            if( enable = '1' and underflow_suppress = '0' and
                sample_fifo_starved_i = '1' and
                -- The FIFO running dry at the boundary of a buffer the host
                -- marked as the last of its burst is the end of the burst.
                not (meta_current.burst_end = '1' and meta_current.state = META_LOAD) and
                (meta_en = '0' or (meta_en = '1' and meta_current.meta_time_go = '1')) ) then
                underflow_detected <= '1';
            end if;
        end if;
    end process;

    -- Count the number of times we underflow, but only if they are discontinuous
    -- meaning we have an underflow condition, a non-underflow condition, then
    -- another underflow condition counts as 2 underflows, but an underflow condition
    -- followed by N underflow conditions counts as a single underflow condition.
    count_underflows : process( clock, reset )
        variable prev_underflow : std_logic := '0';
    begin
        if( reset = '1' ) then
            prev_underflow  := '0';
            underflow_count <= (others =>'0');
            underflow_event <= '0';
            underflow_inc   <= '0';
        elsif( rising_edge( clock ) ) then
            -- The counter steps a cycle after the event: the edge decision
            -- drove the enables of all 64 counter bits, placed beside the
            -- NIOS-side handshake, in one cycle (-0.130 ns, hosted A4
            -- 2026-10-23).
            underflow_event <= '0';
            underflow_inc   <= '0';
            if( prev_underflow = '0' and underflow_detected = '1' ) then
                underflow_event <= '1';
                underflow_inc   <= '1';
            end if;
            if( underflow_inc = '1' ) then
                underflow_count <= underflow_count + 1;
            end if;
            prev_underflow := underflow_detected;
        end if;
    end process;

    -- Active high assertion for underflow_duration when the underflow
    -- condition has been detected.  The LED will stay asserted
    -- if multiple underflows have occurred
    blink_underflow_led : process( clock, reset )
        variable downcount : natural range 0 to 2**underflow_duration'length-1 := 0;
    begin
        if( reset = '1' ) then
            downcount     := 0;
            underflow_led <= '0';
        elsif( rising_edge(clock) ) then
            -- Default to not being asserted
            underflow_led <= '0';

            -- Countdown so we can see what happened
            if( downcount /= 0 ) then
                downcount     := downcount - 1;
                underflow_led <= '1';
            end if;

            -- Underflow occurred so light it up
            if( underflow_detected = '1' ) then
                downcount := to_integer(underflow_duration);
            end if;
        end if;
    end process;

end architecture;
