-- ADR-0207 BLADE_RF_EVENT_DRIVEN_RF_STATE_001 §6: RX epoch gate.
--
-- Placed between the ADC sample stream and rx_fifo (ADR §6.2 preferred
-- topology: AD9361 RX samples -> timestamp counter attachment ->
-- rx_epoch_gate -> rx_fifo -> packetizer -> FX3/USB). Suppresses IQ
-- admission for the duration of a retune transition, then opens on the first
-- ADC sample after epoch_complete reaches this sample domain. While fenced,
-- zero-IQ keepalive samples preserve USB stream liveness; libbladeRF rejects
-- them because no RX epoch is certified. The epoch opens only when every
-- enabled RX lane presents its first valid sample, so RX_X2 cannot certify a
-- paired epoch from RX1 or RX2 alone.
-- The epoch boundary is an event, not a sample-count discard or wall-clock
-- delay, and it never resets or re-derives the global RX timestamp
-- (epoch_id is a SEPARATE monotonic counter so the host can tell apart
-- "no new samples yet" from "stream actually broke").
--
-- Copyright (c) 2026 bladeRF project contributors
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

entity rx_epoch_gate is
    generic (
        -- Matches fifo_writer's NUM_STREAMS generic -- both consume the
        -- same adc_controls'length range from rx.vhd, fixed via generic
        -- rather than a port self-reference (VHDL does not allow a port
        -- to reference another port's 'range within the same port
        -- clause; fifo_writer.vhd already works around this the same way).
        NUM_STREAMS : natural := 2
    );
    port (
        clock               : in  std_logic;
        reset               : in  std_logic;

        -- Sample-domain input (post ADC, pre rx_fifo).
        in_sample_controls  : in  sample_controls_t(0 to NUM_STREAMS-1);
        in_samples          : in  sample_streams_t(0 to NUM_STREAMS-1);
        rx_timestamp        : in  unsigned(63 downto 0);

        -- Host control (synchronized by the caller into `clock` domain --
        -- this entity assumes single-cycle pulses already in `clock`,
        -- matching the existing link_start_toggle/link_stop_toggle
        -- convention in rx.vhd rather than inventing a second one).
        epoch_arm           : in  std_logic := '0';
        epoch_complete       : in  std_logic := '0';
        epoch_abort          : in  std_logic := '0';
        epoch_id_in          : in  unsigned(7 downto 0) := (others => '0');

        -- Sample-domain output (into rx_fifo).
        out_sample_controls : out sample_controls_t(0 to NUM_STREAMS-1);
        out_samples         : out sample_streams_t(0 to NUM_STREAMS-1);
        -- Timestamp delayed with the registered sample output. Downstream
        -- metadata must use this value, not the live timestamp counter.
        out_timestamp       : out unsigned(63 downto 0) := (others => '0');

        -- Status, mirrors into rx_epoch_status PIO.
        out_epoch_id         : out unsigned(7 downto 0)  := (others => '0');
        out_state            : out unsigned(3 downto 0)  := (others => '0');
        out_discard_active   : out std_logic := '0';
        -- Immediate sample-domain indication that the certified epoch has
        -- entered the terminal ERROR state. The RX FIFO writer uses this to
        -- abort an in-flight USB buffer before zero-IQ keepalives can inherit
        -- the old epoch's packet metadata.
        out_fault             : out std_logic := '0';
        epoch_start_event    : out std_logic := '0';
        first_valid_timestamp : out unsigned(63 downto 0) := (others => '0')
    );
end entity;

architecture arch of rx_epoch_gate is

    -- Bit-exact with ADR-0207 §6.1 state machine names; numeric encoding
    -- matches RX_EPOCH_STATUS debug states documented in §9.
    constant STATE_ACTIVE     : unsigned(3 downto 0) := "0000";
    constant STATE_PENDING    : unsigned(3 downto 0) := "0001";
    constant STATE_WAIT_FIRST_SAMPLE : unsigned(3 downto 0) := "0010";
    constant STATE_ACTIVE_NEW : unsigned(3 downto 0) := "0011";
    constant STATE_ERROR      : unsigned(3 downto 0) := "0100";

    signal state            : unsigned(3 downto 0) := STATE_ACTIVE;
    signal first_valid_ts_r : unsigned(63 downto 0) := (others => '0');
    -- Dedicated copy of state(2) for the RX FIFO write mask. state(2) also
    -- feeds the FSM decode (fanout 14); the fitted path state(2) -> fifo_write
    -- -> RAM write enable missed setup by 0.083 ns, 1.7 ns of it routing from
    -- the shared register. A separate register lets the fitter place it next
    -- to the writer.
    signal fault_q          : std_logic := '0';
    attribute dont_merge : boolean;
    attribute dont_merge of fault_q : signal is true;
    attribute preserve : boolean;
    attribute preserve of fault_q : signal is true;
    signal sample_tuple_q   : sample_streams_t(0 to NUM_STREAMS-1) :=
                              (others => ZERO_SAMPLE);
    signal forward_samples_q : std_logic := '0';
    -- Reset/unarmed identity. Host epoch allocation reserves zero so an
    -- FPGA reset cannot reproduce a certified epoch tag after 8-bit wrap.
    signal active_epoch_id  : unsigned(7 downto 0)  := (others => '0');
begin

    -- ACTIVE_NEW lasts one clock, the one after the admitting edge:
    -- out_timestamp is that edge's timestamp and is about to be latched.
    first_valid_timestamp <= out_timestamp when state = STATE_ACTIVE_NEW
                             else first_valid_ts_r;

    -- Capture the incoming tuple and its one-bit real-IQ decision in the
    -- same stage as the timestamp below. Applying the zero-IQ selection
    -- after these registers preserves the existing external cycle alignment
    -- while removing the high-fanout enable/state mux from the input-to-data
    -- register path identified in the fitted timing report.
    output_samples : process(all)
        variable samples_v : sample_streams_t(0 to NUM_STREAMS-1);
    begin
        samples_v := sample_tuple_q;
        if forward_samples_q = '0' then
            for i in samples_v'range loop
                samples_v(i).data_i := (others => '0');
                samples_v(i).data_q := (others => '0');
            end loop;
        end if;
        out_samples <= samples_v;
    end process;

    gate : process(clock, reset)
        variable next_state_v : unsigned(3 downto 0);
        variable any_enabled : std_logic;
        variable all_enabled_valid : std_logic;
        variable enabled_lane_count : natural;
        variable valid_enabled_lane_count : natural;
        variable partial_enabled_valid : boolean;
        variable keepalive_data_valid : std_logic;
        variable forward_samples : boolean;
        variable samples_v : sample_streams_t(0 to NUM_STREAMS-1);
    begin
        if( reset = '1' ) then
            state               <= STATE_ACTIVE;
            fault_q             <= '0';
            active_epoch_id      <= (others => '0');
            out_sample_controls  <= (in_sample_controls'range => SAMPLE_CONTROL_DISABLE);
            sample_tuple_q       <= (others => ZERO_SAMPLE);
            forward_samples_q    <= '0';
            out_timestamp        <= (others => '0');
            out_epoch_id         <= (others => '0');
            out_state            <= STATE_ACTIVE;
            epoch_start_event    <= '0';
            first_valid_ts_r     <= (others => '0');
        elsif( rising_edge(clock) ) then
            next_state_v := state;
            epoch_start_event <= '0'; -- single-cycle pulse by default
            -- The sample path below is registered. Keep the corresponding
            -- timestamp in the same pipeline stage so fifo_writer metadata
            -- names the sample it describes rather than the next ADC tick.
            out_timestamp <= rx_timestamp;
            forward_samples := false;

            -- A common epoch boundary must be a real sample on every enabled
            -- ADC lane. RX_X1 enables one lane; RX_X2 requires both lanes.
            any_enabled := '0';
            all_enabled_valid := '1';
            enabled_lane_count := 0;
            valid_enabled_lane_count := 0;
            keepalive_data_valid := '0';
            for i in in_sample_controls'range loop
                if( in_sample_controls(i).enable = '1' ) then
                    any_enabled := '1';
                    enabled_lane_count := enabled_lane_count + 1;
                    if( in_samples(i).data_v /= '1' ) then
                        all_enabled_valid := '0';
                    else
                        valid_enabled_lane_count :=
                            valid_enabled_lane_count + 1;
                        keepalive_data_valid := '1';
                    end if;
                end if;
            end loop;
            all_enabled_valid := all_enabled_valid and any_enabled;
            partial_enabled_valid := enabled_lane_count > 1 and
                valid_enabled_lane_count > 0 and
                valid_enabled_lane_count < enabled_lane_count;
            case state is
                when STATE_ACTIVE =>
                    if( epoch_abort = '1' ) then
                        -- Keep the continuous transport alive on the very
                        -- cycle that invalidates an active epoch. Do not
                        -- forward the current RF samples: emit zero-IQ
                        -- keepalives just like PENDING and ERROR.
                        out_sample_controls <= in_sample_controls;
                        next_state_v := STATE_ERROR;
                    elsif( epoch_arm = '1' ) then
                        -- Fence on the ARM edge itself. The host has already
                        -- revoked admission, but do not enqueue one more old-
                        -- epoch ADC sample while the registered FSM enters
                        -- PENDING. Preserve lane enables and sample-valid so
                        -- transport liveness is unchanged.
                        out_sample_controls <= in_sample_controls;
                    elsif( partial_enabled_valid ) then
                        -- RX_X2 is one sample tuple, not two independent
                        -- streams. Once active, a one-lane valid gap means
                        -- the pair can no longer be proven aligned. Fence
                        -- both lanes and publish ERROR instead of marking a
                        -- partial tuple as valid IQ. The IQ bus may still
                        -- carry its ordinary source value while data_v is 0;
                        -- fifo_writer never admits an invalid sample. Keeping
                        -- this validity decision out of the 32-bit IQ mux
                        -- avoids a measured 8.5 ns data_v-to-data_i path.
                        out_sample_controls <= in_sample_controls;
                        forward_samples := true;
                        next_state_v := STATE_ERROR;
                    else
                        out_sample_controls <= in_sample_controls;
                        forward_samples := true;
                    end if;

                    if( epoch_arm = '1' and epoch_abort = '0' ) then
                        next_state_v           := STATE_PENDING;
                        active_epoch_id <= epoch_id_in;
                    end if;

                when STATE_PENDING =>
                    -- Keep servicing the stream (ADR §6.3 step 1/8: never
                    -- stop consuming USB buffers during retune), but replace
                    -- old-LO IQ with zero-IQ keepalives so async USB does not
                    -- time out while the host waits for transition events.
                    out_sample_controls <= in_sample_controls;

                    if( epoch_abort = '1' ) then
                        -- The RFIC may already have changed even when the
                        -- host reports failure. Never reopen samples under
                        -- the aborted epoch (or pretend the old LO returned).
                        next_state_v := STATE_ERROR;
                    elsif( epoch_arm = '1' ) then
                        -- A newer request supersedes a transition that has
                        -- not completed. Keep the fence closed and bind all
                        -- subsequent completion events to the new epoch ID.
                        active_epoch_id <= epoch_id_in;
                    elsif( epoch_complete = '1' ) then
                        -- Completion only arms the new epoch.  The RX
                        -- sample-valid pulse is asynchronous to this
                        -- control event, so wait for an actual sample
                        -- before publishing ACTIVE_NEW to the host.
                        next_state_v := STATE_WAIT_FIRST_SAMPLE;
                    end if;

                when STATE_WAIT_FIRST_SAMPLE =>
                    -- This state is event-waiting, not a fixed settling
                    -- delay. Admit and timestamp the first real sample on
                    -- the same edge, then publish ACTIVE_NEW for one cycle
                    -- so the host cannot observe success before the
                    -- timestamp latch is valid.
                    out_sample_controls <= in_sample_controls;

                    if( epoch_abort = '1' ) then
                        next_state_v := STATE_ERROR;
                    elsif( epoch_arm = '1' ) then
                        -- Re-arm wins over a coincident ADC-valid edge. The
                        -- sample remains suppressed above and cannot certify
                        -- the superseded request.
                        active_epoch_id <= epoch_id_in;
                        next_state_v := STATE_PENDING;
                    elsif( all_enabled_valid = '1' ) then
                        out_sample_controls  <= in_sample_controls;
                        forward_samples := true;
                        epoch_start_event    <= '1';
                        next_state_v := STATE_ACTIVE_NEW;
                    end if;

                when STATE_ACTIVE_NEW =>
                    -- The timestamp of the admitting edge is taken here,
                    -- one clock later, from out_timestamp (registered on
                    -- every clock, so it still holds it): the latch enable
                    -- is then this state's decode alone. Gated by the
                    -- ADC-valid decode in WAIT_FIRST_SAMPLE it failed Slow
                    -- 85C setup by -0.017 ns (build 94e81acd,
                    -- adc_enable_r -> first_valid_timestamp). The port shows
                    -- out_timestamp during this one clock (see below), so
                    -- the status snapshot of ACTIVE_NEW carries the value.
                    first_valid_ts_r <= out_timestamp;
                    -- The first sample was admitted and timestamped in
                    -- STATE_WAIT_FIRST_SAMPLE on the preceding edge. Hold the new
                    -- epoch active and expose the completion marker.
                    if( epoch_abort = '1' ) then
                        -- The host may revoke the just-opened epoch before
                        -- observing the following ACTIVE cycle. Preserve the
                        -- stream with zero-IQ keepalives while withholding
                        -- all samples from this epoch.
                        out_sample_controls <= in_sample_controls;
                        next_state_v := STATE_ERROR;
                    elsif( epoch_arm = '1' ) then
                        -- A request may arrive before the one-cycle
                        -- ACTIVE_NEW certificate has retired. Fence on this
                        -- edge and replace the candidate epoch atomically.
                        out_sample_controls <= in_sample_controls;
                        active_epoch_id <= epoch_id_in;
                        next_state_v := STATE_PENDING;
                    elsif( partial_enabled_valid ) then
                        -- Keep RX_X2 fail-closed through the certificate
                        -- handoff cycle as well as steady ACTIVE operation.
                        out_sample_controls <= in_sample_controls;
                        forward_samples := true;
                        next_state_v := STATE_ERROR;
                    else
                        out_sample_controls <= in_sample_controls;
                        forward_samples := true;
                        next_state_v               := STATE_ACTIVE;
                    end if;

                when others =>
                    -- STATE_ERROR is fail-closed for IQ: only zero-IQ
                    -- keepalives continue to the USB transport so an
                    -- invalidated continuous stream remains restartable.
                    -- The host epoch certificate is revoked until a later
                    -- explicit ARM/COMPLETE transaction admits real samples.
                    out_sample_controls <= in_sample_controls;
                    if( epoch_abort = '1' ) then
                        next_state_v := STATE_ERROR;
                    elsif( epoch_arm = '1' ) then
                        active_epoch_id <= epoch_id_in;
                        next_state_v := STATE_PENDING;
                    end if;
            end case;

            -- Register the final sample tuple at the epoch boundary. Keeping
            -- the zero-IQ/real-IQ selection out of fifo_writer's combinational
            -- data-valid path removes a measured critical path while retaining
            -- cycle alignment with out_timestamp.
            for i in samples_v'range loop
                samples_v(i) := in_samples(i);
                -- RX_X2 is admitted as a tuple: both enabled lanes must be
                -- valid on this edge. This masks the validity bits without
                -- putting either lane's data_v through the IQ data mux.
                -- RX_X1 reduces to its single lane's valid bit.
                if forward_samples then
                    samples_v(i).data_v := in_sample_controls(i).enable and
                                           all_enabled_valid;
                else
                    samples_v(i).data_v := in_sample_controls(i).enable and
                                           keepalive_data_valid;
                end if;
            end loop;
            sample_tuple_q    <= samples_v;
            if forward_samples then
                forward_samples_q <= '1';
            else
                forward_samples_q <= '0';
            end if;

            out_epoch_id       <= active_epoch_id;
            out_state          <= state;
            state              <= next_state_v;
            fault_q            <= next_state_v(2);
        end if;
    end process;

    -- The data fence takes effect on the ARM/ABORT edge itself. Make its
    -- watchdog/status indication visible during that same cycle instead of
    -- waiting for the registered FSM state to advance one clock later.
    -- fifo_writer samples this signal on the edge, so a progress timeout
    -- coincident with ARM cannot be misreported as a transport stall.
    -- STATE_ACTIVE is asynchronously restored on reset, so this decode is
    -- already low during reset. Avoid feeding reset directly into a CDC
    -- snapshot data bit: that made Quartus flag the source register's D and
    -- asynchronous clear as the same signal (Design Assistant S102).
    -- The externally visible state encodings keep their documented values,
    -- but the three fenced/error states are exactly the states where bit 0
    -- and bit 1 differ, plus ERROR (bit 2). This compact decode avoids three
    -- equality comparators on the RX writer's progress watchdog path.
    out_discard_active <= ((state(1) xor state(0)) or state(2)) or
                          epoch_arm or epoch_abort;

    -- STATE_ERROR is the only encoding with bit 2 set. Decode that dedicated
    -- bit directly so state(0) does not feed the sample FIFO write mask.
    out_fault <= fault_q;

end architecture;
