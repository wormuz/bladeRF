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

entity fifo_writer is
    generic (
        NUM_STREAMS           : natural := 1;
        FIFO_USEDW_WIDTH      : natural := 12;
        -- log2 of the real sample FIFO depth in write words when fifo_usedw
        -- is a zero-extended count of a smaller FIFO; 0: FIFO_USEDW_WIDTH.
        FIFO_DEPTH_LOG2       : natural := 0;
        -- Register stages between fifo_write/fifo_data and the FIFO (rx.vhd);
        -- the packet decision keeps that many more words free (ROOM_LAG).
        FIFO_WRITE_LATENCY    : natural := 0;
        FIFO_DATA_WIDTH       : natural := 32;
        META_FIFO_USEDW_WIDTH : natural := 5;
        META_FIFO_DATA_WIDTH  : natural := 128;
        PROGRESS_TIMEOUT_LOG2 : natural := 22
    );
    port (
        clock               :   in      std_logic;
        reset               :   in      std_logic;
        enable              :   in      std_logic;

        usb_speed           :   in      std_logic;
        meta_en             :   in      std_logic;
        packet_en           :   in      std_logic;
        eight_bit_mode_en   :   in      std_logic := '0';
        highly_packed_mode_en : in      std_logic;
        timestamp           :   in      unsigned(63 downto 0);
        mini_exp            :   in      std_logic_vector(1 downto 0);
        -- RX epoch identity is opt-in so legacy META contents stay intact.
        rx_epoch_meta_enable :  in      std_logic := '0';
        rx_epoch_id          :  in      unsigned(7 downto 0) := (others => '0');
        -- A retune intentionally withholds IQ while RF events are pending.
        -- Do not diagnose that fence as a no-progress transport failure.
        rx_epoch_discard_active : in   std_logic := '0';
        -- Entry into a terminal RX epoch-gate fault ends (pads) the packet
        -- whose META header already carries the formerly certified epoch;
        -- the gate's zero-IQ keepalives then continue in new packets.
        rx_epoch_gate_fault  : in      std_logic := '0';

        in_sample_controls  :   in      sample_controls_t(0 to NUM_STREAMS-1) := (others => SAMPLE_CONTROL_DISABLE);
        in_samples          :   in      sample_streams_t(0 to NUM_STREAMS-1)  := (others => ZERO_SAMPLE);

        fifo_usedw          :   in      std_logic_vector(FIFO_USEDW_WIDTH-1 downto 0);
        fifo_clear          :   buffer  std_logic;
        fifo_write          :   buffer  std_logic := '0';
        fifo_full           :   in      std_logic;
        fifo_data           :   out     std_logic_vector(FIFO_DATA_WIDTH-1 downto 0) := (others => '0');

        packet_control      :   in      packet_control_t;
        packet_ready        :   out     std_logic;

        meta_fifo_full      :   in     std_logic;
        meta_fifo_usedw     :   in     std_logic_vector(META_FIFO_USEDW_WIDTH-1 downto 0);
        meta_fifo_data      :   out    std_logic_vector(META_FIFO_DATA_WIDTH-1 downto 0) := (others => '0');
        meta_fifo_write     :   out    std_logic := '0';

        overflow_led        :   buffer  std_logic;
        overflow_count      :   buffer  unsigned(63 downto 0);
        overflow_duration   :   in      unsigned(15 downto 0);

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
        fault_sticky               :   out     std_logic_vector(5 downto 0) := (others => '0');
        fault_context              :   out     std_logic_vector(24 downto 0) := (others => '0');
        -- fault_context is the fill of the sample FIFO and the reader's state
        -- on the clock the epoch fence dropped, not the context of a fault.
        fault_context_fence        :   out     std_logic := '0';
        gpif_diag                  :   in      std_logic_vector(2 downto 0) := (others => '0');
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
        epoch_valid                 :   out     std_logic := '0'
    );
end entity;

architecture simple of fifo_writer is

    function depth_log2_or(log2 : natural; width : natural) return natural is
    begin
        if log2 /= 0 then
            return log2;
        end if;
        return width;
    end function;

    -- Real sample FIFO depth: fifo_usedw is that FIFO's count, zero-extended.
    constant FIFO_DEPTH_BITS : natural := depth_log2_or(FIFO_DEPTH_LOG2, FIFO_USEDW_WIDTH);

    constant DMA_BUF_SIZE_SS   : natural   := GPIF_BUF_SIZE_SS;
    constant DMA_BUF_SIZE_HS   : natural   := GPIF_BUF_SIZE_HS;

    signal dma_buf_size        : natural range DMA_BUF_SIZE_HS to DMA_BUF_SIZE_SS := DMA_BUF_SIZE_SS;

    signal fifo_enough         : boolean   := false;
    signal discard_active_r    : std_logic := '0';
    signal overflow_detected   : std_logic := '0';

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
    -- explicitly via link_start_toggle. Enable high with no epoch is the
    -- ARMED state -- FIFO held in clear, samples discarded, no fault --
    -- because stock FX3 firmware resets the fabric and raises enable in
    -- one vendor command, so enable always precedes the START. The
    -- protocol violation is a START while enable is low.
    signal latched_usb_speed   : std_logic := '0';  -- '0' == SS, matches DMA_BUF_SIZE_SS reset value below
    signal speed_mismatch      : std_logic := '0';
    signal link_active_i       : std_logic := '0';
    signal speed_latched_i     : std_logic := '0';
    signal protocol_violation  : std_logic := '0';
    signal epoch_counter       : unsigned(7 downto 0) := (others => '0');
    signal link_toggle_prev    : std_logic := '0';
    -- Toggle inputs arrive through synchronizers that still hold the
    -- pre-reset value for a few cycles after this block leaves reset,
    -- while the controller that drives them was reset to zero: every
    -- toggle that was '1' reads as a falling edge. Measured on hardware
    -- as rx_abort=1 rx_fault=1 tx_fault=1 at the first status read after
    -- every FX3-induced fabric reset. Pulses are ignored until this
    -- counter runs out; prev registers keep tracking meanwhile.
    signal settle_count    : unsigned(2 downto 0) := (others => '1');

    -- Abort path / sticky transport-fault flags (Stage 3): a fault detected
    -- in this clock domain stops the transfer locally (registered FSM
    -- transition) instead of waiting for Nios to poll a status register and
    -- issue a stop. `fault_sticky` bits are set-dominant and only clear on
    -- reset, a new epoch, or an explicit clear-fault pulse -- never merely
    -- because the fault condition went away, so the host can always read
    -- what happened even after link_active has dropped.
    constant FAULT_BIT_SPEED_MISMATCH     : natural := 0;
    constant FAULT_BIT_START_NO_PROGRESS  : natural := 1;  -- epoch started, nothing ever written
    constant FAULT_BIT_GPIF_TIMEOUT       : natural := 2;  -- writes were flowing, then stopped
    constant FAULT_BIT_PROTOCOL_ERROR     : natural := 3;
    constant FAULT_BIT_FIFO_ABORT         : natural := 4;
    constant FAULT_BIT_FIFO_FULL_AT_STALL : natural := 5;

    signal fault_sticky_i      : std_logic_vector(5 downto 0) := (others => '0');
    -- Captured on the first GPIF-timeout edge: meta FIFO full, valid enabled
    -- input sample present, writer in HOLDOFF, META packet written, and room
    -- for another full DMA buffer, respectively.
    signal fault_context_i     : std_logic_vector(24 downto 0) := (others => '0');
    signal fault_context_shadow_i : std_logic_vector(24 downto 0) := (others => '0');
    signal fault_context_pending_i : std_logic := '0';
    signal fault_context_fence_i : std_logic := '0';
    signal fence_prev_i        : std_logic := '0';
    signal start_fault_pending_i : std_logic := '0';
    signal fault_fifo_full_pending_i : std_logic := '0';
    signal gpif_diag_rx        : std_logic_vector(2 downto 0) := (others => '0');

    -- Progress watchdogs for FAULT_BIT_START_NO_PROGRESS and
    -- FAULT_BIT_GPIF_TIMEOUT. Both watch the same event -- a write into the
    -- sample FIFO -- but answer different questions:
    --
    --   start   the epoch began and nothing was ever written. The link came
    --           up but no data flows: FX3 never armed, wrong alt-setting,
    --           the endpoint is not being drained.
    --   stall   data was flowing and stopped. That is the FX3 defect we
    --           cannot fix in firmware, so the gateware has to name it.
    --
    -- Told apart by whether any write has happened this epoch. Without that
    -- distinction a silent link and a wedged one report the same fault, and
    -- they need different actions from the host.
    --
    -- The limit is in sample clocks. 2^22 is ~34 ms at 122.88 MHz and ~68 ms
    -- at 61.44 -- far longer than any legitimate gap between USB buffers,
    -- short enough that the host learns within one poll. It is held at zero
    -- while rx_epoch_discard_active marks an intentional RF transition fence.
    -- A power of two keeps the comparison to one bit, not a magnitude compare.
    signal progress_count      : unsigned(PROGRESS_TIMEOUT_LOG2 downto 0)
                                    := (others => '0');
    signal wrote_this_epoch    : std_logic := '0';
    -- Registered copy of the epoch fence for the watchdog only. The fence
    -- is decoded combinationally from the epoch controller's arm/abort
    -- flags; feeding it straight into the 22-bit counter clear and the
    -- fault-pending enable put those flags on 90 failing setup paths
    -- (seed 5, 2026-12-19: -0.830 ns). One clock of delay is nothing beside
    -- the 2**PROGRESS_TIMEOUT_LOG2 watchdog interval.
    signal watchdog_paused     : std_logic := '0';
    -- The data write seen by the watchdog, one clock late for the same
    -- reason: fifo_write is decoded from the abort and META state, and that
    -- decode drove the synchronous clear of all progress_count bits
    -- (build 35a48a64: -0.288 ns, abort_active_i -> progress_count[*]).
    signal data_write_r        : std_logic := '0';
    signal abort_active_i      : std_logic := '0';
    signal abort_active_out    : std_logic := '0';
    -- An RX epoch gate fault is a packet-boundary EVENT, not a level: its
    -- entry edge aborts the open packet like a host abort (pad, no clear),
    -- then the writer frames the gate's zero-IQ keepalives as usual. Held as
    -- a level it suppressed every write for the whole ERROR state, the FX3
    -- starved, the host cancelled its URBs and the stream died.
    signal gate_fault_d        : std_logic := '0';
    signal gate_fault_edge     : std_logic;
    -- Abort as the writer FSMs see it; abort_active_out stays the status.
    signal abort_ctl           : std_logic;
    -- fx3_gpif pairs META and sample FIFO positionally: one header, then
    -- (dma_buf_size - 4) dwords. An abort that lands after a header leaves
    -- its packet short in the sample FIFO (no clear until RX is disabled),
    -- and every later header would be read with samples (missing count)
    -- ticks newer than its timestamp, accumulating per abort. Committed
    -- words since the last committed header are counted, and the packet is
    -- completed with zero words before ABORTED may issue the next header.
    signal pkt_open            : std_logic := '0';
    signal pkt_words           : natural range 0 to 65536;
    signal pkt_words_base      : natural range 0 to 65536 := 0;
    signal pkt_write_d         : std_logic := '0';
    signal pkt_meta_d          : std_logic := '0';
    signal pkt_rst_d           : std_logic := '1';
    signal pkt_short           : std_logic;
    signal pad_write           : std_logic := '0';
    -- One copy of pad_write per data byte for the zero-word select in front of
    -- the sample FIFO: a single register fanned out to all 64 data inputs of
    -- M10K spread over the device (-0.226 ns hosted, -0.133 ns sweep A4
    -- 2026-10-23). dont_merge/preserve keep the copies apart.
    signal pad_write_byte      : std_logic_vector(FIFO_DATA_WIDTH/8-1 downto 0) := (others => '0');
    attribute dont_merge : boolean;
    attribute preserve   : boolean;
    attribute dont_merge of pad_write_byte : signal is true;
    attribute preserve   of pad_write_byte : signal is true;
    signal fifo_write_i        : std_logic;
    signal meta_fifo_write_i   : std_logic;
    signal epoch_ack_i         : std_logic := '0';
    signal epoch_valid_i       : std_logic := '0';
    signal stop_toggle_prev    : std_logic := '0';
    signal clear_toggle_prev   : std_logic := '0';
    -- Sticky ADC rail indicators for the current certified RX epoch.  These
    -- are carried in reserved bits of the opt-in sample-META epoch tag.
    signal rx_epoch_clip_sticky : std_logic_vector(1 downto 0) := (others => '0');
    signal rx_epoch_clip_id     : unsigned(7 downto 0) := (others => '0');
    -- Rail hits one cycle after the sample, tagged with the epoch it belongs to:
    -- abs() behind the epoch gate mux was a negating adder chain into the sticky
    -- bits (hosted Slow 0C setup -0.020 ns).  META samples the sticky bits only
    -- at block start, so the extra cycle does not change what a block reports.
    signal rx_epoch_clip_hit    : std_logic_vector(1 downto 0) := (others => '0');
    signal rx_epoch_clip_hit_id : unsigned(7 downto 0) := (others => '0');

    -- Keep the metadata FSM explicitly one-hot. The previous enum/case next
    -- state mux placed two wide selectors between the registered fifo_enough
    -- decision and META_WRITE, violating setup on the RX clock.
    subtype meta_state_t is std_logic_vector(4 downto 0);
    constant META_IDLE_BIT          : natural := 0;
    constant META_WRITE_BIT         : natural := 1;
    constant META_DOWNCOUNT_BIT     : natural := 2;
    constant META_PACKET_WAIT_BIT   : natural := 3;
    constant META_ABORTED_BIT       : natural := 4;
    constant META_IDLE_STATE        : meta_state_t := "00001";
    constant META_WRITE_STATE       : meta_state_t := "00010";
    constant META_DOWNCOUNT_STATE   : meta_state_t := "00100";
    constant META_PACKET_WAIT_STATE : meta_state_t := "01000";
    constant META_ABORTED_STATE     : meta_state_t := "10000";

    type meta_fsm_t is record
        dma_downcount   : natural range 0 to 65536;
        meta_write      : std_logic;
        meta_data       : std_logic_vector(meta_fifo_data'range);
        meta_written    : std_logic;
    end record;

    constant META_FSM_RESET_VALUE : meta_fsm_t := (
        dma_downcount   => 0,
        meta_write      => '0',
        meta_data       => (others => '-'),
        meta_written    => '0'
    );

    signal meta_current : meta_fsm_t := META_FSM_RESET_VALUE;
    signal meta_future  : meta_fsm_t := META_FSM_RESET_VALUE;
    signal meta_state_current : meta_state_t := META_IDLE_STATE;
    signal meta_state_future  : meta_state_t := META_IDLE_STATE;

    type fifo_state_t is (
        CLEAR,
        WRITE_SAMPLES,
        WRITE_PACKET_PAYLOAD,
        HOLDOFF
    );

    type ch_offsets_t is array( natural range <> ) of natural range fifo_data'low to fifo_data'high;

    type fifo_fsm_t is record
        state               : fifo_state_t;
        fifo_clear          : std_logic;
        fifo_write          : std_logic;
        fifo_data           : unsigned(fifo_data'range);
        fifo_12b_buf        : unsigned(95 downto 0);
        write_cycle         : natural range 0 to 3;
        samples_left        : natural range 0 to in_sample_controls'length;
        in_sample_controls_r: sample_controls_t(0 to NUM_STREAMS-1);
        in_samples_r        : sample_streams_t(0 to NUM_STREAMS-1);
        eight_bit_delay     : std_logic;
    end record;

    constant FIFO_FSM_RESET_VALUE : fifo_fsm_t := (
        state               => CLEAR,
        fifo_clear          => '1',
        fifo_write          => '0',
        fifo_data           => (others => '-'),
        fifo_12b_buf        => (others => '-'),
        write_cycle         => 0,
        samples_left        => 0,
        in_sample_controls_r=> (others => SAMPLE_CONTROL_DISABLE),
        in_samples_r        => (others => ZERO_SAMPLE),
        eight_bit_delay     => '0'
    );

    signal fifo_current : fifo_fsm_t := FIFO_FSM_RESET_VALUE;
    signal fifo_future  : fifo_fsm_t := FIFO_FSM_RESET_VALUE;
    signal packed_write_cycle_sel_i : std_logic_vector(3 downto 0) := "0001";
    signal highly_packed_mode_en_r   : std_logic := '0';

    signal sync_mini_exp: std_logic_vector(1 downto 0);

    signal meta_fifo_used_v_r : unsigned(meta_fifo_usedw'length downto 0) := (others => '0');
    signal fifo_used_v_r      : unsigned(fifo_usedw'length downto 0) := (others => '0');
    -- fifo_full one clock late, for the pad decision: the FIFO's full compare
    -- straight into pad_write_byte closed by seed only (-0.218 ns, seed 6,
    -- c0e68ca5). A pad word belongs to a packet whose room the room check
    -- already kept free, so full cannot rise inside it.
    signal fifo_full_r        : std_logic := '0';

    function both_streams_enabled( controls : sample_controls_t ) return boolean is
    begin
        if( controls'length /= 2 ) then
            return false;
        end if;
        for i in controls'range loop
            if( controls(i).enable /= '1' ) then
                return false;
            end if;
        end loop;
        return true;
    end function;

    -- SC12 slice for a one-hot packed_write_cycle_sel_i with bit 0 low: an
    -- AND-OR of the three slices by their own select bits. A case on the
    -- whole 4-bit word decoded the select into a fanout-35 LUT before the
    -- 64-bit mux (setup -0.023 ns, sweep A4 2026-10-22).
    function packed_slice( buf : unsigned(95 downto 0);
                           sel : std_logic_vector(3 downto 0) )
                           return unsigned is
        variable rv : unsigned(FIFO_DATA_WIDTH-1 downto 0) := (others => '0');
    begin
        for b in rv'range loop
            rv(b) := (sel(1) and buf(b)) or
                     (sel(2) and buf(b + 16)) or
                     (sel(3) and buf(b + 32));
        end loop;
        return rv;
    end function;

begin

    -- Keep the wide sample formatter's mode select local to this clock
    -- domain. The synchronized control bit otherwise fans into the full
    -- sample-pack mux and misses the 8 ns RX-clock setup requirement. The
    -- TX reader registers the same mode before packed consumption, so both
    -- sides apply a control update on the same local edge.
    packed_mode_select : process(clock, reset)
    begin
        if reset = '1' then
            highly_packed_mode_en_r <= '0';
        elsif rising_edge(clock) then
            highly_packed_mode_en_r <= highly_packed_mode_en;
        end if;
    end process;

    -- Decode the packed-word phase one cycle ahead with the FSM state. The
    -- binary write_cycle previously selected a 64-bit SC12 slice through a
    -- multi-level mux on the RX FIFO data-register path.
    packed_write_cycle_select : process(clock, reset)
    begin
        if reset = '1' then
            packed_write_cycle_sel_i <= "0001";
        elsif rising_edge(clock) then
            case fifo_future.write_cycle is
                when 0 => packed_write_cycle_sel_i <= "0001";
                when 1 => packed_write_cycle_sel_i <= "0010";
                when 2 => packed_write_cycle_sel_i <= "0100";
                when 3 => packed_write_cycle_sel_i <= "1000";
            end case;
            -- Fold the packed-mode enable into the select: "0001" picks no
            -- SC12 slice. highly_packed_mode_en is the D input of
            -- highly_packed_mode_en_r, so this select matches the register
            -- it replaces on every cycle, and the mode bit no longer fans
            -- into the 64-bit fifo_data mux (-0.53 ns on the 8 ns RX clock).
            if highly_packed_mode_en = '0' then
                packed_write_cycle_sel_i <= "0001";
            end if;
        end if;
    end process;

    -- Throw an error if port widths don't make sense
    assert (fifo_data'length >= (NUM_STREAMS*2*in_samples(in_samples'low).data_i'length) )
        report "fifo_data port width too narrow to support " & integer'image(NUM_STREAMS) & " MIMO streams."
        severity failure;
    assert FIFO_DATA_WIDTH mod 8 = 0
        report "fifo_data width must be whole bytes (pad_write_byte)"
        severity failure;

    -- This classifier is observed only while a link epoch is active. A
    -- synchronous reset is sufficient because link_active_i is asynchronously
    -- cleared by the main state process and START clears this bit before the
    -- new epoch becomes active. Keeping reset off both the async clear and
    -- this register's data cone avoids the fitted S102 same-source violation.
    wrote_this_epoch_proc : process(clock)
    begin
        if rising_edge(clock) then
            if reset = '1' then
                wrote_this_epoch <= '0';
            elsif link_start_toggle /= link_toggle_prev and enable = '1' and
                  settle_count = 0 then
                wrote_this_epoch <= '0';
            elsif link_active_i = '1' and enable = '1' and
                  rx_epoch_discard_active = '0' and fifo_write = '1' and pad_write = '0' then
                wrote_this_epoch <= '1';
            end if;
        end if;
    end process;

    -- Speed Latch & Monitor: fix the USB speed used for buffer-size math
    -- on each new link epoch (toggle on link_start_toggle, not a level),
    -- hold it for the duration of the epoch, and sticky-flag any observed
    -- change so it can be reported via a status register without
    -- perturbing dma_buf_size mid-epoch. `enable` is checked separately
    -- as a sanity signal: rising without a prior epoch is a protocol
    -- violation (sticky, independent of speed_mismatch) -- it never
    -- "heals" the protocol or clears mismatch by itself.
    latch_usb_speed : process( clock, reset )
        variable start_link_pulse  : std_logic;
        variable stop_link_pulse   : std_logic;
        variable clear_fault_pulse : std_logic;
        variable abort_active_next : std_logic;
        variable sample_valid_at_stall : std_logic;
        variable fault_context_snapshot : std_logic_vector(24 downto 0);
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
            fault_context_i    <= (others => '0');
            fault_context_fence_i <= '0';
            fault_context_shadow_i <= (others => '0');
            fault_context_pending_i <= '0';
            start_fault_pending_i <= '0';
            fault_fifo_full_pending_i <= '0';
            progress_count     <= (others => '0');
            watchdog_paused    <= '0';
            data_write_r       <= '0';
            abort_active_i     <= '0';
            stop_toggle_prev   <= '0';
            clear_toggle_prev  <= '0';
            -- epoch_valid_i MUST clear on reset. Left set, the system domain
            -- would compare a stale ack against a fresh toggle and could
            -- report an epoch applied that no direction ever consumed.
            epoch_ack_i        <= '0';
            epoch_valid_i      <= '0';
        elsif( rising_edge(clock) ) then

            -- The START toggle is shared by both directions (one host
            -- command, one epoch -- no split-brain). A direction whose
            -- enable is low is not part of that epoch and ignores the edge
            -- entirely: no link_active, no ack, no fault. The prev register
            -- still tracks, so the next START is a fresh edge for it.
            -- (Architect decision, 2026-09-11: option 1, in place of a
            -- "START on a dead datapath" fault that fired on TX in every
            -- RX-only session by construction.)
            if( settle_count /= 0 ) then
                settle_count <= settle_count - 1;
            end if;

            start_link_pulse := '0';
            if( link_start_toggle /= link_toggle_prev and enable = '1' and settle_count = 0 ) then
                start_link_pulse := '1';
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
            watchdog_paused <= rx_epoch_discard_active or rx_epoch_gate_fault;
            data_write_r    <= fifo_write and not pad_write;

            -- Keep a continuously refreshed diagnostic sample. The timeout
            -- decision is pipelined below, so the shadow preserves the values
            -- from the edge that raised the pending event without placing the
            -- discard/abort qualification chain on the wide context register.
            sample_valid_at_stall := '0';
            for i in 0 to NUM_STREAMS-1 loop
                if( fifo_current.in_sample_controls_r(i).enable = '1' and
                    fifo_current.in_samples_r(i).data_v = '1' ) then
                    sample_valid_at_stall := '1';
                end if;
            end loop;
            fault_context_snapshot := (others => '0');
            fault_context_snapshot(0) := meta_fifo_full;
            fault_context_snapshot(1) := sample_valid_at_stall;
            if( fifo_current.state = HOLDOFF ) then
                fault_context_snapshot(2) := '1';
            end if;
            fault_context_snapshot(3) := meta_current.meta_written;
            if( fifo_enough ) then
                fault_context_snapshot(4) := '1';
            end if;
            for i in 0 to 8 loop
                -- Top nine bits of the real FIFO's count: fill in 1/512 of
                -- its depth, whatever the depth.
                if( i + FIFO_DEPTH_BITS - 9 >= 0 ) then
                    fault_context_snapshot(5 + i) := fifo_usedw(i + FIFO_DEPTH_BITS - 9);
                end if;
            end loop;
            for i in 0 to 7 loop
                if( i + 3 < meta_fifo_usedw'length ) then
                    fault_context_snapshot(14 + i) := meta_fifo_usedw(i + 3);
                end if;
            end loop;
            fault_context_snapshot(24 downto 22) := gpif_diag_rx;
            fault_context_shadow_i <= fault_context_snapshot;

            if( start_link_pulse = '1' ) then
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
                fault_context_i   <= (others => '0');
                fault_context_fence_i <= '0';
            elsif( link_active_i = '1' ) then
                if( usb_speed /= latched_usb_speed ) then
                    speed_mismatch <= '1';
                end if;

                -- Progress watchdog. A write clears the counter and marks
                -- the epoch as having moved data; otherwise the counter
                -- runs. Only while the link is up: a stopped link is not
                -- stalled, it is stopped, and flagging that would make the
                -- fault meaningless.
                if( enable = '0' ) then
                    -- Disabled while the (shared) epoch is still up, e.g.
                    -- RX taken down while TX streams: not stalled, simply
                    -- not part of the stream. Hold the watchdog at zero so
                    -- it neither fires now nor fires the instant enable
                    -- returns. Measured before this: rx_fault=1 at TX
                    -- disable in every RX+TX session, from this counter.
                    progress_count   <= (others => '0');
                elsif( watchdog_paused = '1' ) then
                    -- Fencing is an expected data-plane pause. Restart the
                    -- watchdog after the gate admits the next valid epoch.
                    -- A terminal gate fault is already reported by the RX
                    -- epoch controller; classifying its intentional FIFO
                    -- suppression as a second no-progress transport fault
                    -- would report the wrong cause.
                    progress_count   <= (others => '0');
                elsif( data_write_r = '1' ) then
                    progress_count   <= (others => '0');
                elsif( progress_count(PROGRESS_TIMEOUT_LOG2) = '0' ) then
                    -- Saturates instead of wrapping: once the top bit is
                    -- set the fault is latched, and a wrap would clear the
                    -- evidence and re-arm the same fault every 34 ms.
                    progress_count <= progress_count + 1;
                end if;
            end if;

            -- No protocol violation exists any more. "Enable rose without
            -- an epoch" is the only order stock FX3 allows (it resets the
            -- fabric and raises enable in one vendor command), so it is
            -- ARMED, not a fault; and "START while enable is low" is the
            -- normal case for the unused direction of a shared START, so it
            -- is ignored above. protocol_violation stays a port, held low,
            -- so the status word keeps its layout.
            protocol_violation <= '0';

            -- Sticky transport-fault flags: set-dominant, latched by their
            -- own event, cleared only by reset / new epoch / explicit
            -- clear-fault pulse -- never by the fault condition healing.
            -- A new epoch (start pulse) clears the whole vector first so a
            -- fresh link doesn't inherit the previous epoch's faults; the
            -- set terms below are checked in the same cycle and win, which
            -- only matters for FAULT_BIT_PROTOCOL_ERROR (fed from a signal
            -- that can theoretically coincide with a start pulse).
            if( start_link_pulse = '1' ) then
                fault_sticky_i <= (others => '0');
                fault_context_i <= (others => '0');
                fault_context_fence_i <= '0';
            elsif( clear_fault_pulse = '1' ) then
                fault_sticky_i <= (others => '0');
                fault_context_i <= (others => '0');
                fault_context_fence_i <= '0';
            end if;

            if( usb_speed /= latched_usb_speed and link_active_i = '1' and start_link_pulse = '0' ) then
                fault_sticky_i(FAULT_BIT_SPEED_MISMATCH) <= '1';
            end if;

            -- Progress faults. Same timeout, told apart by whether this
            -- epoch ever moved a sample: nothing written at all is a link
            -- that never started, writes that stopped is a link that
            -- wedged. Guarded on start_link_pulse = '0' like the term
            -- above, so the clear at the top of a new epoch is not undone
            -- by a counter that has not been reset yet in the same cycle.
            -- Detect the slow progress fault into a one-cycle pending event.
            -- This is not on the sample-valid path; the extra clock is
            -- negligible beside the watchdog interval and prevents the
            -- abort/discard decode from feeding the wide snapshot register.
            start_fault_pending_i <= '0';
            fault_context_pending_i <= '0';
            if( start_link_pulse = '1' ) then
                start_fault_pending_i <= '0';
                fault_context_pending_i <= '0';
            elsif( link_active_i = '1' and enable = '1' and
                   watchdog_paused = '0' and
                   progress_count(PROGRESS_TIMEOUT_LOG2) = '1' ) then
                if( wrote_this_epoch = '0' and
                    fault_sticky_i(FAULT_BIT_START_NO_PROGRESS) = '0' and
                    start_fault_pending_i = '0' ) then
                    start_fault_pending_i <= '1';
                elsif( wrote_this_epoch = '1' and
                       fault_sticky_i(FAULT_BIT_GPIF_TIMEOUT) = '0' and
                       fault_context_pending_i = '0' ) then
                    fault_context_pending_i <= '1';
                    fault_fifo_full_pending_i <= fifo_full;
                end if;
            end if;

            -- Publish each sticky flag and its context snapshot on the same
            -- edge, preserving the host's atomic status/context contract.
            -- A fence suppresses new watchdog detections, but an event staged
            -- before the fence remains a real pre-fence fault and must be
            -- published. Clearing it here would make a one-cycle race hide
            -- an already-detected invalid transport condition.
            if( start_link_pulse = '0' ) then
                if( start_fault_pending_i = '1' ) then
                    fault_sticky_i(FAULT_BIT_START_NO_PROGRESS) <= '1';
                end if;
                if( fault_context_pending_i = '1' ) then
                    fault_sticky_i(FAULT_BIT_GPIF_TIMEOUT) <= '1';
                    if( fault_fifo_full_pending_i = '1' ) then
                        fault_sticky_i(FAULT_BIT_FIFO_FULL_AT_STALL) <= '1';
                    end if;
                    fault_context_i <= fault_context_shadow_i;
                    fault_context_fence_i <= '0';
                end if;
            end if;

            -- Epoch fence dropped with no stall published: keep what the
            -- reader looked like on that clock (same snapshot layout as the
            -- stall context). The host reads it beside the RX loss counter;
            -- a later stall overwrites it and clears the mark.
            fence_prev_i <= rx_epoch_discard_active;
            if( fence_prev_i = '1' and rx_epoch_discard_active = '0' and
                fault_context_pending_i = '0' and
                fault_sticky_i(FAULT_BIT_GPIF_TIMEOUT) = '0' ) then
                fault_context_i       <= fault_context_shadow_i;
                fault_context_fence_i <= '1';
            end if;

            -- FAULT_BIT_PROTOCOL_ERROR is never set: see protocol_violation
            -- above. The bit position is kept so the vector layout the host
            -- decodes does not shift.

            -- What abort_active_i becomes this cycle absent a new epoch:
            -- computed from LEVEL conditions (stop pulse or any of the
            -- other fault triggers), independent of fault_sticky_i itself,
            -- so it does not depend on this same cycle's sticky writes.
            abort_active_next := '0';
            if( stop_link_pulse = '1'
                or (usb_speed /= latched_usb_speed and link_active_i = '1' and start_link_pulse = '0')
                or abort_active_i = '1' ) then
                abort_active_next := '1';
            end if;

            -- FAULT_BIT_FIFO_ABORT: set on the RISING EDGE of abort_active
            -- only, i.e. the one cycle an abort actually discards in-flight
            -- FSM state. Re-testing a held level every cycle would
            -- immediately re-set this bit right after a clear-fault pulse
            -- cleared it (self-referential loop) -- the edge form is clean.
            if( abort_active_next = '1' and abort_active_i = '0' ) then
                fault_sticky_i(FAULT_BIT_FIFO_ABORT) <= '1';
            end if;

            -- abort_active: set on any fault trigger or a stop pulse;
            -- cleared only by reset or a new epoch. A stop pulse drops
            -- link_active_i but deliberately leaves the sticky faults and
            -- epoch_counter untouched so the host can still read them
            -- after the datapath has stopped.
            if( start_link_pulse = '1' ) then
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
    fault_context             <= fault_context_i;
    fault_context_fence       <= fault_context_fence_i;
    abort_active_out          <= abort_active_i or rx_epoch_gate_fault;
    abort_active              <= abort_active_out;
    gate_fault_edge           <= rx_epoch_gate_fault and not gate_fault_d;
    abort_ctl                 <= abort_active_i or gate_fault_edge;

    gate_fault_edge_reg : process( clock, reset )
    begin
        if( reset = '1' ) then
            gate_fault_d <= '0';
        elsif( rising_edge(clock) ) then
            gate_fault_d <= rx_epoch_gate_fault;
        end if;
    end process;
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

    -- Calculate whether there's enough room in the destination FIFO
    calc_fifo_free : process( clock, reset )
        constant FIFO_MAX    : natural := 2**FIFO_DEPTH_BITS;
        -- fifo_usedw counts write words of FIFO_DATA_WIDTH bits; dma_buf_size
        -- is in 32-bit words. Comparing the two directly asked a 64-bit FIFO
        -- for room for two DMA buffers: with 4096 write words the writer held
        -- off at half fill (2048), 89 us at 2 x 23.04 MS/s, and dropped
        -- samples while the other half was free (RX_X2 gap=830, qualification
        -- 0bb5f16d).
        constant DWORDS_PER_WRITE : natural := FIFO_DATA_WIDTH / 32;
        constant META_MAX    : natural := 2**meta_fifo_usedw'length;
        -- Words the packet decision cannot see. Packets follow each other
        -- with no idle clock, a word per clock, so between the fill that
        -- fifo_enough reflects and the first word of the packet it admits
        -- lie: 1 + FIFO_WRITE_LATENCY words still on their way to the FIFO's
        -- write pointer, 3 clocks of wrusedw register (rx_fifo
        -- DELAY_WRUSEDW = 1), fifo_used_v_r and fifo_enough, and 1 clock
        -- from the decision to the packet's META write: 5 +
        -- FIFO_WRITE_LATENCY words. The packet is dma_buf_size /
        -- DWORDS_PER_WRITE words and the compare below is strict, which
        -- covers one of them; ROOM_LAG is the rest. Without it a reader that
        -- stopped at the wrong packet phase left the packet short of room:
        -- wrreq met a full FIFO and its overflow check dropped words the
        -- writer had counted (fifo_writer_fifo_model_tb: 2 words in 1100
        -- phases on the RTL before this allowance; with it the worst phase
        -- ends exactly full).
        constant ROOM_LAG    : natural := 4 + FIFO_WRITE_LATENCY;
        variable fence_reserve_v : natural range 0 to FIFO_MAX / 2 := 0;
        variable fifo_used_v : unsigned(fifo_usedw'length downto 0) := (others => '0');
        variable meta_fifo_used_v : unsigned(meta_fifo_usedw'length downto 0) := (others => '0');
    begin
        if( reset = '1' ) then
            fifo_enough <= false;
            fifo_used_v := (others => '0');
            meta_fifo_used_v_r <= (others => '0');
            fifo_used_v_r <= (others => '0');
            fifo_full_r <= '0';
        elsif( rising_edge(clock) ) then
            -- the outputs of the dcfifo are not registered so give the long combinatorial
            -- data path, let's register the values. one extra clock cycle will not change
            -- the fidelity of the result. the meta_fifo represents at minimum 204 timestamps.
            -- there is no way for an off by 1 clock cycle timing to overflow the meta fifo
            -- when the buffer leaves 4 full meta buffers empty
            -- usedw has no MSB bit: a full FIFO reads 0, so full stands for the depth.
            if( fifo_full = '1' ) then
                fifo_used_v := to_unsigned(FIFO_MAX, fifo_used_v'length);
            else
                fifo_used_v := resize(unsigned(fifo_usedw), fifo_used_v'length);
            end if;
            fifo_used_v_r <= fifo_used_v;
            fifo_full_r <= fifo_full;
            meta_fifo_used_v := unsigned(meta_fifo_full & meta_fifo_usedw);
            meta_fifo_used_v_r <= meta_fifo_used_v;

            -- Epoch fence: the gate's zero-IQ keepalives are disposable, so
            -- they may only use the lower half of the FIFO. A reader that
            -- stalls under the fence used to leave the FIFO full of them; the
            -- epoch then opened with no room for a DMA buffer and every
            -- packet boundary dropped a buffer of real samples (sdr-scanner
            -- live418: 10 of 181 sessions, loss counts 1861..27446 in steps
            -- of ~1900). With the reserve the epoch opens with at least half
            -- the FIFO free.
            -- Limit: if the writer is still held by the reserve on the clock
            -- the fence ends, the packet starts two clocks later and the first
            -- two samples of the epoch are not written. The META timestamp
            -- is that of the first written sample, so the delivered stream
            -- has no gap and the loss counter does not move (GHDL: first
            -- valid 9012, first META and first written sample 9014).
            if( rx_epoch_discard_active = '1' ) then
                fence_reserve_v := FIFO_MAX / 2;
            else
                fence_reserve_v := 0;
            end if;
            if( fifo_full = '0' and ((FIFO_MAX - fifo_used_v_r) > ( dma_buf_size / DWORDS_PER_WRITE ) + fence_reserve_v + ROOM_LAG) and
                ( ( meta_en = '1' and meta_fifo_full = '0' and ( META_MAX - 4 ) > meta_fifo_used_v_r )
                   or (meta_en = '0') ) ) then
                fifo_enough <= true;
            else
                fifo_enough <= false;
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------------
    -- MINI EXP PIN SYNCHRONIZER
    -- ------------------------------------------------------------------------
    generate_sync_mimo_rx_en : for i in mini_exp'range generate
        U_sync_mini_exp : entity work.synchronizer
            generic map (
                RESET_LEVEL         =>  '0'
                )
            port map (
                reset               =>  '0',
                clock               =>  clock,
                async               =>  mini_exp(i),
                sync                =>  sync_mini_exp(i)
            );
    end generate;

    -- The GPIF DMA control pins live in pclk. Synchronize the three levels
    -- before copying them into the RX-clock fault snapshot; they are
    -- diagnostic state, not control inputs to the sample writer.
    generate_sync_gpif_diag : for i in gpif_diag'range generate
        U_sync_gpif_diag : entity work.synchronizer
            generic map (RESET_LEVEL => '0')
            port map (
                reset => reset,
                clock => clock,
                async => gpif_diag(i),
                sync => gpif_diag_rx(i)
            );
    end generate;

    -- ------------------------------------------------------------------------
    -- META FIFO WRITER
    -- ------------------------------------------------------------------------

    -- Meta FIFO synchronous process
    meta_fsm_sync : process( clock, reset )
    begin
        if( reset = '1' ) then
            meta_current <= META_FSM_RESET_VALUE;
            meta_state_current <= META_IDLE_STATE;
        elsif( rising_edge(clock) ) then
            meta_current <= meta_future;
            meta_state_current <= meta_state_future;
        end if;
    end process;

    -- Keep RX metadata state decode on its own narrow path. The fitted image
    -- measured fifo_enough through the record-wide payload mux and global
    -- abort/disable overrides to the state bits (−0.245 ns setup). This
    -- process computes only state transitions; payload and write controls
    -- remain in meta_fsm_comb below.
    meta_state_comb : process(all)
        variable next_state : meta_state_t;
        variable sample_present : std_logic;
        variable downcount_done : std_logic;
        variable fifo_enough_i : std_logic;
    begin
        next_state := meta_state_current;
        sample_present := '0';
        fifo_enough_i := '0';
        if fifo_enough then
            fifo_enough_i := '1';
        end if;
        for i in in_samples'range loop
            if in_samples(i).data_v = '1' then
                sample_present := '1';
            end if;
        end loop;

        downcount_done := '0';
        if meta_current.dma_downcount <= 2 then
            if eight_bit_mode_en = '0' or
               (fifo_future.eight_bit_delay = '1' and
                fifo_future.samples_left = 0) then
                downcount_done := '1';
            end if;
        end if;
        if both_streams_enabled(fifo_current.in_sample_controls_r) and
           eight_bit_mode_en = '0' and
           meta_current.dma_downcount <= NUM_STREAMS + 2 then
            downcount_done := '1';
        end if;

        -- Derive each one-hot D input independently. In particular the
        -- registered fifo_enough signal now reaches META_WRITE through one
        -- local product term, without the enum selector and record-wide
        -- abort/disable override muxes.
        next_state := (others => '0');
        next_state(META_IDLE_BIT) :=
            (meta_state_current(META_IDLE_BIT) and not fifo_enough_i) or
            (meta_state_current(META_IDLE_BIT) and fifo_enough_i and
             packet_en and not packet_control.pkt_sop) or
            (meta_state_current(META_DOWNCOUNT_BIT) and downcount_done) or
            (meta_state_current(META_PACKET_WAIT_BIT) and
             packet_control.data_valid and packet_control.pkt_eop) or
            (meta_state_current(META_ABORTED_BIT) and not abort_ctl and
             not pkt_short);
        next_state(META_WRITE_BIT) :=
            (meta_state_current(META_IDLE_BIT) and fifo_enough_i and
             not packet_en) or
            (meta_state_current(META_WRITE_BIT) and
             not ((not meta_fifo_full) and sample_present));
        next_state(META_DOWNCOUNT_BIT) :=
            (meta_state_current(META_WRITE_BIT) and
             (not meta_fifo_full) and sample_present) or
            (meta_state_current(META_DOWNCOUNT_BIT) and not downcount_done);
        next_state(META_PACKET_WAIT_BIT) :=
            (meta_state_current(META_IDLE_BIT) and fifo_enough_i and
             packet_en and packet_control.pkt_sop) or
            (meta_state_current(META_PACKET_WAIT_BIT) and
             not (packet_control.data_valid and packet_control.pkt_eop));
        next_state(META_ABORTED_BIT) := abort_ctl or
            (meta_state_current(META_ABORTED_BIT) and pkt_short);

        -- Abort dominates disable, matching the prior sticky-halt behavior.
        if abort_ctl = '1' then
            next_state := META_ABORTED_STATE;
        elsif enable = '0' or meta_en = '0' or link_active_i = '0' then
            next_state := META_IDLE_STATE;
        end if;

        meta_state_future <= next_state;
    end process;

    packet_ready <= '1' when fifo_enough else '0';

    -- Meta FIFO combinatorial process
    meta_fsm_comb : process( all )
        variable packet_flags : std_logic_vector(7 downto 0);
        variable epoch_tag_flags : std_logic_vector(23 downto 0);
    begin

        meta_future            <= meta_current;

        meta_future.meta_write <= '0';
        -- currently the GPIF modules overwrites the bottom 16 bits of the flags field
        if( packet_en = '0' ) then
           if( rx_epoch_meta_enable = '1' ) then
               -- The first metadata dword is ignored in sample-META mode.
               -- Preserve its size and carry an explicit marker, per-lane
               -- sticky ADC clipping indicators, and epoch ID.
               epoch_tag_flags := (others => '0');
               epoch_tag_flags(23) := '1';
               epoch_tag_flags(1 downto 0) := rx_epoch_clip_sticky;
               meta_future.meta_data <= x"FFF" & "11" & sync_mini_exp & x"FFFF" &
                       std_logic_vector(timestamp) & epoch_tag_flags &
                       std_logic_vector(rx_epoch_id);
           else
               meta_future.meta_data <= x"FFF" & "11" & sync_mini_exp & x"FFFF" &
                       std_logic_vector(timestamp) & x"12344321";
           end if;
        else
           packet_flags := packet_control.pkt_flags;
           meta_future.meta_data  <= x"FFF" & "11" & sync_mini_exp & x"FFFF" & std_logic_vector(timestamp) &
                          packet_control.pkt_core_id & packet_flags &
                          std_logic_vector(to_unsigned(integer(meta_current.dma_downcount), 16));
        end if;


        if meta_state_current(META_IDLE_BIT) = '1' then

                meta_future.dma_downcount <= dma_buf_size - 4;

                if( fifo_enough ) then
                    if( packet_en = '1' ) then
                       if( packet_control.pkt_sop = '1' ) then
                          -- meta is not written yet, but there should be space
                          meta_future.meta_written <= '1';

                          -- EOP and VALID must be asserted together, count the last VALID now
                          if( packet_control.data_valid = '1') then
                             meta_future.dma_downcount <= 2;
                          else
                             meta_future.dma_downcount <= 1;
                          end if;
                       end if;
                    end if;
                else
                    meta_future.meta_written <= '0';
                end if;

        elsif meta_state_current(META_WRITE_BIT) = '1' then

                for i in in_samples'range loop
                    if (meta_fifo_full = '0' and in_samples(i).data_v = '1') then
                        meta_future.meta_write <= '1';
                        meta_future.meta_written <= '1';
                    end if;
                end loop;

        elsif meta_state_current(META_DOWNCOUNT_BIT) = '1' then

                if( fifo_current.fifo_write = '1' and meta_current.meta_write = '0' ) then
                    meta_future.dma_downcount <= meta_current.dma_downcount - NUM_STREAMS;
                end if;

        elsif meta_state_current(META_PACKET_WAIT_BIT) = '1' then

                if( packet_control.data_valid = '1' ) then
                   meta_future.dma_downcount <= meta_current.dma_downcount + 1;

                   if( packet_control.pkt_eop = '1' ) then
                       meta_future.meta_write  <= '1';
                   end if;
                end if;

        elsif meta_state_current(META_ABORTED_BIT) = '1' then

                -- Sticky halt: only a new epoch (start pulse) leaves this
                -- state. abort_active_i clears the same cycle the start
                -- pulse registers (latch_usb_speed process), so testing it
                -- here is reading the same registered signal the "Abort?"
                -- clause below reads to enter this state -- symmetric.
                meta_future.meta_write   <= '0';
                meta_future.meta_written <= '0';

        end if;

        -- Abort and disable steer state in meta_state_comb above. They mask
        -- payload sidebands here; metadata data remains driven by
        -- meta_current.meta_data.
        if( abort_ctl = '1' ) then
            meta_future.meta_write    <= '0';
            meta_future.meta_written  <= '0';
        elsif( (enable = '0') or (meta_en = '0') or (link_active_i = '0') ) then
            -- link_active_i = '0' with enable high is ARMED: held here until
            -- the epoch arrives, same as not enabled.
            meta_future.meta_write    <= '0';
            meta_future.meta_written  <= '0';
        end if;

        -- Output assignments
        -- Keep the RX epoch fault entry edge on a local write-mask path.
        -- Factoring it through abort_active_out put the state->meta-DCFIFO
        -- write path through the shared OR before the FIFO's own full check
        -- (setup -0.464 ns on the fitted xA4 image). The Boolean conditions
        -- are unchanged; this avoids loading that high-fanout status net with
        -- the metadata write timing path.
        meta_fifo_write <= meta_current.meta_write and
                           not abort_active_i and
                           not gate_fault_edge;
        meta_fifo_data  <= meta_current.meta_data;

    end process;

    -- Committed-word accounting per META packet (see pkt_open). Uses the
    -- masked FIFO write strobes, so a write cancelled on a fault edge is
    -- not counted. Packet mode frames by its own EOP and is not padded.
    meta_fifo_write_i <= meta_current.meta_write and
                         not abort_active_i and
                         not gate_fault_edge;
    fifo_write_i <= fifo_write;

    -- The write strobes are registered before they reach the count: as a
    -- live operand of the 17-bit increment they put the RX epoch gate's
    -- valid/fault mux (fanout 63) in front of a carry chain (setup
    -- -0.466 ns, sweep A4 2026-10-22). pkt_words is the count through the
    -- previous cycle, built from the registered strobes of that cycle.
    pkt_words <= 0 when pkt_rst_d = '1' else
                 1 when pkt_meta_d = '1' and pkt_write_d = '1' else
                 0 when pkt_meta_d = '1' else
                 pkt_words_base + 1 when pkt_write_d = '1' and
                                         pkt_words_base < 65536 else
                 pkt_words_base;

    pkt_short <= '1' when pkt_open = '1' and
                          pkt_words < ((dma_buf_size - 4) * 32) / FIFO_DATA_WIDTH
                 else '0';

    packet_pad : process( clock, reset )
        variable pad_target : natural;
        variable pad_room   : boolean;
    begin
        if( reset = '1' ) then
            pkt_open       <= '0';
            pkt_words_base <= 0;
            pkt_write_d    <= '0';
            pkt_meta_d     <= '0';
            pkt_rst_d      <= '1';
            pad_write      <= '0';
            pad_write_byte <= (others => '0');
        elsif( rising_edge(clock) ) then
            pkt_words_base <= pkt_words;
            pkt_write_d    <= fifo_write_i;
            pkt_meta_d     <= meta_fifo_write_i;
            if( enable = '0' or meta_en = '0' or packet_en = '1' ) then
                pkt_rst_d <= '1';
            else
                pkt_rst_d <= '0';
            end if;

            if( meta_fifo_write_i = '1' ) then
                pkt_open <= '1';
            end if;
            -- Disabling RX resets both RX FIFOs (rx_fifo_read_reset).
            if( enable = '0' or meta_en = '0' or packet_en = '1' ) then
                pkt_open <= '0';
            end if;

            -- The count after this cycle's write. In ABORTED the only write
            -- is the pad itself (registered), so it is pkt_words plus
            -- pad_write and the live strobe stays out of the decision.
            pad_target := ((dma_buf_size - 4) * 32) / FIFO_DATA_WIDTH;
            -- pkt_words + pad_write < pad_target without the two carry chains
            -- (pkt_words = base + strobe, then + pad_write): compare the
            -- registered base against pad_target - 0/1/2 and pick by the
            -- strobes (-1.04 ns into pad_write_byte, sweep A4 2026-10-23).
            -- pkt_words saturates at 65536, far above any pad_target.
            if( pkt_rst_d = '1' ) then
                pad_room := pad_write = '0' or 1 < pad_target;
            elsif( pkt_meta_d = '1' ) then
                if( pkt_write_d = '1' and pad_write = '1' ) then
                    pad_room := 2 < pad_target;
                elsif( pkt_write_d = '1' or pad_write = '1' ) then
                    pad_room := 1 < pad_target;
                else
                    pad_room := 0 < pad_target;
                end if;
            elsif( pkt_write_d = '1' and pad_write = '1' ) then
                pad_room := pkt_words_base < pad_target - 2;
            elsif( pkt_write_d = '1' or pad_write = '1' ) then
                pad_room := pkt_words_base < pad_target - 1;
            else
                pad_room := pkt_words_base < pad_target;
            end if;
            -- synthesis translate_off
            if( pad_write = '1' ) then
                assert pad_room = (pkt_words + 1 < pad_target)
                    report "fifo_writer: pad_room differs from pkt_words + 1 < target"
                    severity failure;
            else
                assert pad_room = (pkt_words < pad_target)
                    report "fifo_writer: pad_room differs from pkt_words < target"
                    severity failure;
            end if;
            -- synthesis translate_on
            pad_write <= '0';
            pad_write_byte <= (others => '0');
            if( meta_state_current(META_ABORTED_BIT) = '1' and
                abort_ctl = '0' and enable = '1' and meta_en = '1' and
                packet_en = '0' and link_active_i = '1' and fifo_full_r = '0' and
                pkt_open = '1' ) then
                if( pad_room ) then
                    pad_write <= '1';
                    pad_write_byte <= (others => '1');
                end if;
            end if;
            -- Holds by construction: ABORTED masks the sample path.
            assert not( meta_state_current(META_ABORTED_BIT) = '1' and
                        fifo_write_i = '1' and pad_write = '0' )
                report "fifo_writer: a sample write in ABORTED is not counted by the pad decision"
                severity failure;
            assert pad_write_byte = (pad_write_byte'range => pad_write)
                report "fifo_writer: pad_write_byte copies disagree with pad_write"
                severity failure;
        end if;
    end process;

    -- Detect signed SC16 samples at or beyond the ADC's usable rail.  The
    -- flags deliberately remain sticky for the epoch so the host cannot miss
    -- a short clipping burst between USB META messages.  Bits are reset when
    -- epoch metadata is disabled or the epoch ID changes; legacy META remains
    -- byte-for-byte unchanged.
    track_rx_epoch_clipping : process(clock, reset)
    begin
        if reset = '1' then
            rx_epoch_clip_sticky <= (others => '0');
            rx_epoch_clip_id <= (others => '0');
            rx_epoch_clip_hit <= (others => '0');
            rx_epoch_clip_hit_id <= (others => '0');
        elsif rising_edge(clock) then
            rx_epoch_clip_hit <= (others => '0');
            rx_epoch_clip_hit_id <= rx_epoch_id;
            for i in 0 to NUM_STREAMS-1 loop
                if in_samples(i).data_v = '1' and i < 2 and
                   (in_samples(i).data_i >= 2044 or in_samples(i).data_i <= -2044 or
                    in_samples(i).data_q >= 2044 or in_samples(i).data_q <= -2044) then
                    rx_epoch_clip_hit(i) <= '1';
                end if;
            end loop;

            if rx_epoch_meta_enable = '0' then
                rx_epoch_clip_sticky <= (others => '0');
                rx_epoch_clip_id <= rx_epoch_id;
            else
                if rx_epoch_clip_id /= rx_epoch_id then
                    rx_epoch_clip_sticky <= (others => '0');
                    rx_epoch_clip_id <= rx_epoch_id;
                end if;
                for i in 0 to 1 loop
                    if rx_epoch_clip_hit(i) = '1' and rx_epoch_clip_hit_id = rx_epoch_id then
                        rx_epoch_clip_sticky(i) <= '1';
                    end if;
                end loop;
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------------
    -- SAMPLE FIFO WRITER
    -- ------------------------------------------------------------------------

    -- Sample FIFO synchronous process
    fifo_fsm_sync : process( clock, reset )
    begin
        if( reset = '1' ) then
            fifo_current <= FIFO_FSM_RESET_VALUE;
        elsif( rising_edge(clock) ) then
            fifo_current <= fifo_future;
        end if;
    end process;

    -- Sample FIFO combinatorial process
    fifo_fsm_comb : process( all )

        -- --------------------------------------------------------------------
        -- MIMO PACKER: STEP 1 of 3
        -- --------------------------------------------------------------------
        -- This block receives samples as an array of sample streams, one
        -- element per channel. These streams need to be packed into a single,
        -- wide bus that is written to a FIFO and eventually delivered to the
        -- host. When all channels are enabled, this wide bus will contain one
        -- I/Q sample pair for each channel. When channels are disabled, the
        -- wide bus may contain multiple samples from the remaining enabled
        -- channels in order to more efficiently use the available USB bandwidth.
        -- For example, a 2x2 MIMO design with 16-bit samples will pack its data
        -- into a 64-bit wide bus in one of the following ways:
        --      | 63:48 | 47:32 | 31:16 | 15:0 | Bit indices
        --   1. |   Q1  |   I1  |   Q0  |  I0  | Channels 0 & 1 enabled
        --   2. |   Q0' |   I0' |   Q0  |  I0  | Channel 0 only enabled
        --   3. |   Q1' |   I1' |   Q1  |  I1  | Channel 1 only enabled
        function pack( sc : sample_controls_t;
                       ss : sample_streams_t;
                       d  : unsigned ) return unsigned is
            constant LEN  : natural           := ss(ss'low).data_i'length + ss(ss'low).data_q'length;
            variable rv   : unsigned(d'range) := (others => '0');
        begin
            rv := d;
            for i in sc'range loop
                if( (sc(i).enable = '1') and (ss(i).data_v = '1') ) then
                    rv := unsigned(ss(i).data_q) & unsigned(ss(i).data_i) &
                          rv(rv'high downto rv'low+LEN);
                end if;
            end loop;
            return rv;
        end function;

        -- --------------------------------------------------------------------
        -- MIMO PACKER: STEP 1 of 3 (8bit mode)
        -- --------------------------------------------------------------------
        -- This block receives samples as an array of sample streams, one
        -- element per channel. These streams need to be packed into a single,
        -- wide bus that is written to a FIFO and eventually delivered to the
        -- host. When all channels are enabled, this wide bus will contain one
        -- I/Q sample pair for each channel. When channels are disabled, the
        -- wide bus may contain multiple samples from the remaining enabled
        -- channels in order to more efficiently use the available USB bandwidth.
        -- For example, a 2x2 MIMO design with 16-bit samples will pack its data
        -- into a 64-bit wide bus in one of the following ways:
        --      |          Sample Set 1         |          Sample Set 0        |
        --      | 63:56 | 55:48 | 47:40 | 39:32 | 31:24 | 23:16 |  15:8 |  7:0 | Bit indices
        --   1. |   Q1  |   I1  |   Q0  |  I0   |   Q1  |   I1  |   Q0  |  I0  | Channels 0 & 1 enabled
        --   2. |   Q0' |   I0' |   Q0  |  I0   |   Q0' |   I0' |   Q0  |  I0  | Channel 0 only enabled
        --   3. |   Q1' |   I1' |   Q1  |  I1   |   Q1' |   I1' |   Q1  |  I1  | Channel 1 only enabled
        function pack_eight_bit_mode( sc : sample_controls_t;
                                      ss : sample_streams_t;
                                      d  : unsigned ) return unsigned is
            constant IQ_PAIR_LEN  : natural := ss(ss'low).data_i'length/2 + ss(ss'low).data_q'length/2;
            variable rv           : unsigned(d'range) := (others => '0');
        begin
            rv := d;
            for i in sc'range loop
                if( (sc(i).enable = '1') and (ss(i).data_v = '1') ) then
                    rv := unsigned(ss(i).data_q(11 downto 4)) &
                          unsigned(ss(i).data_i(11 downto 4)) &
                          rv(rv'high downto rv'low+IQ_PAIR_LEN);
                end if;
            end loop;
            return rv;
        end function;


        -- --------------------------------------------------------------------
        -- MIMO PACKER: STEP 1 of 3 (SC12Q11 Highly Packed Mode)
        -- --------------------------------------------------------------------
        -- This block receives samples as an array of sample streams, one
        -- element per channel. These streams need to be packed into a single,
        -- wide bus that is written to a FIFO and delivered to the host.
        -- For SC12Q11 (SC16_Q11_PACKED) format, each I and Q sample is 12 bits wide.
        --
        -- This packing scheme efficiently utilizes the available bandwidth
        -- for the SC12Q11 format, allowing for 8 complete IQ pairs every 3 cycles.
        --
        -- The packing process fills 3 cycles of a 64-bit buffer with 8 24b IQ pairs:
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
        function pack_sc12q11( sc : sample_controls_t;
                               ss : sample_streams_t;
                               d  : unsigned ) return unsigned is
            constant IQ_PAIR_LEN  : positive := 24;
            variable rv           : unsigned(d'range) := (others => '0');
        begin
            rv := d;
            for i in sc'range loop
                if( (sc(i).enable = '1') and (ss(i).data_v = '1') ) then
                    rv := unsigned(ss(i).data_q(11 downto 0)) &
                          unsigned(ss(i).data_i(11 downto 0)) &
                          rv(rv'high downto rv'low+IQ_PAIR_LEN);
                end if;
            end loop;
            return rv;
        end function;

        procedure handle_fifo_write(
            signal fifo_current : in fifo_fsm_t;
            signal meta_current : in meta_fsm_t;
            signal meta_en : in std_logic;
            signal eight_bit_mode_en : in std_logic;
            variable write_req : out std_logic;
            signal fifo_future : out fifo_fsm_t
        ) is
            variable in_sample_controls : sample_controls_t(0 to NUM_STREAMS-1);
            variable in_samples         : sample_streams_t(0 to NUM_STREAMS-1);
        begin
            in_sample_controls  := fifo_current.in_sample_controls_r;
            in_samples          := fifo_current.in_samples_r;

            if( ((meta_current.meta_written = '1') or (meta_en = '0')) ) then
                -- Check for valid data
                write_req := '0';
                for i in in_sample_controls'range loop
                    if( in_sample_controls(i).enable = '1' ) then
                        write_req := write_req or in_samples(i).data_v;
                    end if;
                end loop;

                -- Received valid data
                if( write_req = '1' ) then
                    if( fifo_current.samples_left = 0 ) then
                        fifo_future.samples_left <= NUM_STREAMS - count_enabled_channels(in_sample_controls);
                        fifo_future.fifo_write <= write_req;

                        if( eight_bit_mode_en = '1' ) then
                            fifo_future.fifo_write <= write_req and fifo_current.eight_bit_delay;
                            fifo_future.eight_bit_delay <= not fifo_current.eight_bit_delay;
                        end if;

                        if( highly_packed_mode_en_r = '1' ) then
                            fifo_future.write_cycle <= (fifo_current.write_cycle + 1) mod 4;
                            if fifo_current.write_cycle = 0 then
                                fifo_future.fifo_write <= '0';
                            end if;
                        end if;
                    else
                        -- MIMO PACKER: STEP 3 of 3
                        fifo_future.samples_left <= fifo_current.samples_left - 1;
                    end if;
                end if;
            else
                fifo_future.fifo_write <= '0';
            end if;
        end;

        variable write_req : std_logic := '0';

    begin

        fifo_future            <= fifo_current;

        fifo_future.fifo_clear <= '0';
        fifo_future.fifo_write <= '0';

        fifo_future.in_samples_r <= in_samples;
        fifo_future.in_sample_controls_r <= in_sample_controls;

        -- MIMO PACKER: STEP 1 of 3
        if( packet_en = '0' ) then
            fifo_future.fifo_data  <= pack(fifo_current.in_sample_controls_r,
                                           fifo_current.in_samples_r,
                                           fifo_current.fifo_data);

            if( highly_packed_mode_en_r = '1' ) then
                fifo_future.fifo_12b_buf <= pack_sc12q11(
                    sc => in_sample_controls,
                    ss => in_samples,
                    d => fifo_current.fifo_12b_buf
                );
            end if;

            -- packed_write_cycle_sel_i is "0001" unless packed mode is on.
            if( packed_write_cycle_sel_i(0) = '0' ) then
                fifo_future.fifo_data <= packed_slice(fifo_current.fifo_12b_buf,
                                                      packed_write_cycle_sel_i);
            end if;

            if( eight_bit_mode_en = '1' ) then
                fifo_future.fifo_data <= pack_eight_bit_mode(fifo_current.in_sample_controls_r,
                                                             fifo_current.in_samples_r,
                                                             fifo_current.fifo_data);
            end if;
        end if;

        case fifo_current.state is

            when CLEAR =>

                -- MIMO PACKER: STEP 2 of 3
                --   Compute "samples left" to fill up the fifo_data bus
                fifo_future.samples_left      <= NUM_STREAMS - count_enabled_channels(in_sample_controls);

                if( enable = '1' ) then
                    fifo_future.fifo_clear <= '0';
                    if( packet_en = '1' ) then
                       fifo_future.state      <= WRITE_PACKET_PAYLOAD;
                       fifo_future.samples_left <= NUM_STREAMS - 1;
                    else
                       fifo_future.state      <= WRITE_SAMPLES;
                    end if;
                else
                    fifo_future.fifo_clear <= '1';
                    fifo_future.eight_bit_delay <= '0';
                end if;

            when WRITE_PACKET_PAYLOAD =>

                -- Stage packet payload independently of the FIFO-capacity
                -- decision. packet_ready is fifo_enough, so a conforming
                -- producer holds this DWORD stable until acceptance. Latching
                -- it while not ready is harmless: it cannot be committed
                -- until the acceptance branch below, and it removes the
                -- registered free-space flag from the wide fifo_data mux.
                if( packet_control.data_valid = '1' ) then
                    if( packet_control.pkt_eop = '1' and fifo_current.samples_left /= 0 ) then
                        if (fifo_current.fifo_data'high > 31) then
                            fifo_future.fifo_data(fifo_future.fifo_data'high
                                        downto fifo_future.fifo_data'high - 31) <= (others => '0');
                        end if;
                        fifo_future.fifo_data(31 downto 0) <= unsigned(packet_control.data);
                    elsif( fifo_current.samples_left = 0 ) then
                        if (fifo_current.fifo_data'high > 31) then
                            fifo_future.fifo_data <= unsigned(packet_control.data) &
                               fifo_current.fifo_data(fifo_current.fifo_data'high downto 32);
                        else
                            fifo_future.fifo_data <= unsigned(packet_control.data);
                        end if;
                    else
                        fifo_future.fifo_data(fifo_future.fifo_data'high
                                    downto fifo_future.fifo_data'high - 31) <=
                                          unsigned(packet_control.data);

                        if (fifo_current.fifo_data'high > 31) then
                            fifo_future.fifo_data(fifo_future.fifo_data'high - 32 downto 0) <=
                                     (others => '0');
                        end if;
                    end if;
                end if;

                if( meta_current.meta_written = '1' or (fifo_enough and packet_control.pkt_sop = '1' )) then
                    -- This code converts DWORD packet data into a fifo_data std_logic_vector
                    -- that is controlled by a generic.
                    if( packet_control.data_valid = '1' ) then
                        if( packet_control.pkt_eop = '1' and fifo_current.samples_left /= 0 ) then
                           -- End of packet asserted before fifo_data is full;
                           -- commit the partial DWORD assembled above.
                           fifo_future.samples_left <= NUM_STREAMS - 1;
                           fifo_future.fifo_write <= '1';
                        elsif( fifo_current.samples_left = 0 ) then
                           -- DWORDs perfectly filled fifo_data, commit fifo_data
                           fifo_future.samples_left <= NUM_STREAMS - 1;
                           fifo_future.fifo_write <= '1';
                        else
                           fifo_future.samples_left <= fifo_current.samples_left - 1;
                        end if;

                    end if;
                end if;

            when WRITE_SAMPLES =>

                handle_fifo_write(
                    fifo_current       => fifo_current,
                    meta_current       => meta_current,
                    meta_en            => meta_en,
                    eight_bit_mode_en  => eight_bit_mode_en,
                    write_req          => write_req,
                    fifo_future        => fifo_future
                );

                -- Without META there is no per-packet room decision: the
                -- stream used to run until fifo_full and the words already
                -- on their way met a full FIFO, where its overflow check
                -- dropped them (fifo_writer_fifo_model_tb META=0: 2 words
                -- per stall). It now stops on the same room threshold as a
                -- META packet, so wrreq never reaches a full FIFO in either
                -- mode and the FIFO needs no overflow check in its write
                -- pointer path.
                if( fifo_full = '1' or ( meta_en = '0' and not fifo_enough ) or
                    ( meta_current.meta_written = '0' and meta_en = '1') ) then
                    fifo_future.fifo_write <= '0';
                    fifo_future.state      <= HOLDOFF;
                    fifo_future.write_cycle <= fifo_current.write_cycle;
                    -- Let the SC12 staging register take its normal sample
                    -- update on this edge. Holding its 96-bit payload from
                    -- the combinational full feedback created a measured
                    -- FIFO-reset/status-to-buffer setup path. The stream is
                    -- already invalidated on downstream full; HOLDOFF holds
                    -- the staging register on following cycles.
                end if;

            when HOLDOFF =>
                fifo_future.write_cycle <= fifo_current.write_cycle;
                fifo_future.fifo_12b_buf <= fifo_current.fifo_12b_buf;
                if( fifo_enough ) then
                    fifo_future.state <= WRITE_SAMPLES;

                    handle_fifo_write(
                        fifo_current       => fifo_current,
                        meta_current       => meta_current,
                        meta_en            => meta_en,
                        eight_bit_mode_en  => eight_bit_mode_en,
                        write_req          => write_req,
                        fifo_future        => fifo_future
                    );

                end if;

            when others =>

                fifo_future.state <= CLEAR;

        end case;

        -- Abort?
        -- abort_active_i / gate_fault_edge steer fifo_future.state and mask
        -- the registered fifo_write output immediately, so a gate fault
        -- cannot commit a write on the same edge that it is observed.
        -- ARMED (enable high, no epoch yet) holds the FIFO in clear too, so
        -- the first sample written belongs to the epoch, not to the interval
        -- before it.
        if( enable = '0' or abort_active_i = '1' or link_active_i = '0' ) then
            fifo_future.fifo_clear <= '1';
            fifo_future.fifo_write <= '0';
            fifo_future.state      <= CLEAR;
        elsif( gate_fault_edge = '1' ) then
            -- A gate fault ends the open packet (padded from ABORTED) but
            -- keeps the FIFO: committed packets stay, and the gate's zero-IQ
            -- keepalives continue in fresh META packets while it is in ERROR.
            fifo_future.fifo_write <= '0';
            fifo_future.state      <= CLEAR;
        end if;

        -- Output assignments
        fifo_clear <= fifo_current.fifo_clear;
        -- Gate faults can arrive between the writer FSM's clock edges. Mask
        -- both sides of the sample/META pair on the entry cycle so a
        -- previously registered write cannot cross the fault boundary alone.
        -- Only the entry edge masks: ERROR keepalives then flow in packets.
        -- A pad word is written only from ABORTED with meta_written low, so
        -- the sample path never commits on the same edge.
    fifo_write <= (fifo_current.fifo_write and
                   not abort_active_i and
                   not gate_fault_edge) or pad_write;
        for b in pad_write_byte'range loop
            if( pad_write_byte(b) = '1' ) then
                fifo_data(8*b+7 downto 8*b) <= (others => '0');
            else
                fifo_data(8*b+7 downto 8*b) <=
                    std_logic_vector(fifo_current.fifo_data(8*b+7 downto 8*b));
            end if;
        end loop;

    end process;


    -- ------------------------------------------------------------------------
    -- OVERFLOW
    -- ------------------------------------------------------------------------

    -- Overflow detection
    detect_overflows : process( clock, reset )
    begin
        if( reset = '1' ) then
            overflow_detected <= '0';
        elsif( rising_edge( clock ) ) then
            overflow_detected <= '0';
            -- The room check drops its fence reserve one clock after the fence
            -- ends; HOLDOFF on that clock is the fence's tail, not a loss.
            discard_active_r <= rx_epoch_discard_active;
            -- Fenced zero-IQ keepalives that meet a full FIFO are the
            -- intentional epoch fence, not a loss (same rule as HOLDOFF below).
            if( enable = '1' and in_samples(in_samples'low).data_v = '1' and
                fifo_full = '1' and fifo_current.fifo_clear = '0' and
                rx_epoch_discard_active = '0' ) then
                overflow_detected <= '1';
            end if;
            -- A sample that arrives while the writer waits in HOLDOFF for
            -- room for a whole DMA buffer (fifo_enough false) is dropped
            -- just as surely as one that meets a full FIFO: HOLDOFF does not
            -- write it, and the next packet's META header carries a later
            -- timestamp. Count it as an overflow so the RX loss counter the
            -- host polls names the gap; before this the drop was silent and
            -- the host only saw a timestamp discontinuity inside a transfer.
            -- An intentional epoch fence is not a loss. The FSM writes from
            -- the registered copy (in_samples_r), so that is the sample
            -- HOLDOFF drops; reading it also keeps this check off the raw
            -- mux_streams data_v, whose added load put the 8 ns RX-clock
            -- path 30 ps short.
            if( enable = '1' and
                fifo_current.in_samples_r(fifo_current.in_samples_r'low).data_v = '1' and
                fifo_current.state = HOLDOFF and not fifo_enough and
                fifo_current.fifo_clear = '0' and
                rx_epoch_discard_active = '0' and
                discard_active_r = '0' ) then
                overflow_detected <= '1';
            end if;
        end if;
    end process;

    -- Count the number of times we overflow, but only if they are discontinuous
    -- meaning we have an overflow condition, a non-overflow condition, then
    -- another overflow condition counts as 2 overflows, but an overflow condition
    -- followed by N overflow conditions counts as a single overflow condition.
    count_overflows : process( clock, reset )
        variable prev_overflow : std_logic := '0';
    begin
        if( reset = '1' ) then
            prev_overflow  := '0';
            overflow_count <= (others =>'0');
        elsif( rising_edge( clock ) ) then
            if( prev_overflow = '0' and overflow_detected = '1' ) then
                overflow_count <= overflow_count + 1;
            end if;
            prev_overflow := overflow_detected;
        end if;
    end process;

    -- Active high assertion for overflow_duration when the overflow
    -- condition has been detected.  The LED will stay asserted
    -- if multiple overflows have occurred
    blink_overflow_led : process( clock, reset )
        variable downcount : natural range 0 to 2**overflow_duration'length-1;
    begin
        if( reset = '1' ) then
            downcount    := 0;
            overflow_led <= '0';
        elsif( rising_edge(clock) ) then
            -- Default to not being asserted
            overflow_led <= '0';

            -- Countdown so we can see what happened
            if( overflow_detected = '1' ) then
                downcount := to_integer(overflow_duration);
            elsif( downcount /= 0 ) then
                downcount := downcount - 1;
                overflow_led <= '1';
            end if;
        end if;
    end process;

end architecture;
