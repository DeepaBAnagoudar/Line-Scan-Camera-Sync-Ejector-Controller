// =============================================================================
// Module: rear_slave_rx
// Description:
//   Slave FPGA receiver & ejector controller (Rear Line-Scan Camera) running
//   at 40 MHz. Detects the 100 ns link_sync start-of-line pulse to restart
//   frame reception immediately, samples 10 Mbit/s link_data at a fixed
//   bit-cell offset (SAMPLE_OFFSET), verifies SOF and CRC-8 before locking
//   line phase (since_sync + LINK_DELAY_CLKS + 6) for 0-clock steady-state
//   skew, and simultaneously latches all 63 ejector outputs with glitch-free
//   re-triggerable pneumatic valve hold timers.
// Standard: Synthesizable Verilog-2001 (no SystemVerilog or # delays).
// =============================================================================

`timescale 1ns / 1ps

module rear_slave_rx #(
    parameter integer CLK_FREQ         = 40000000,
    parameter integer LINE_PERIOD_CLKS = 2240,
    parameter integer NUM_EJECTORS     = 63,
    parameter integer VALVE_ON_CLKS    = 48000,
    parameter integer FRAME_BITS       = 96,
    parameter integer SERIAL_CLK_DIV   = 4,
    parameter integer LINK_DELAY_CLKS  = 2,
    parameter integer SAMPLE_OFFSET    = 2,
    parameter integer ACK_PULSE_CLKS   = 8
) (
    input  wire                    clk_40m,
    input  wire                    rst_n,

    // Rear camera interface & ejector outputs
    input  wire [NUM_EJECTORS-1:0] rear_eject_mask,
    output reg  [NUM_EJECTORS-1:0] ejector_out,
    output reg                     rear_line_start,
    output reg                     sync_locked,
    output reg                     pkt_valid_pulse,
    output reg                     pkt_crc_err_pulse,
    output reg  [7:0]              last_rx_cmd,
    output reg  [8:0]              last_rx_aux,
    output reg  [15:0]             rx_ok_cnt,
    output reg  [15:0]             crc_err_cnt,

    // Physical SN75C1168 Link Pins
    input  wire                    link_sync,
    input  wire                    link_data,
    output reg                     status_from_rear,
    input  wire                    aux_rsvd
);

    // -------------------------------------------------------------------------
    // Local Parameters & Width Helpers (Verilog-2001)
    // -------------------------------------------------------------------------
    localparam [7:0] PREAMBLE_SOF   = 8'hA5;
    localparam [7:0] CMD_SYNC       = 8'h00;
    localparam [7:0] CMD_EJECT_MASK = 8'h01;
    localparam [7:0] CRC_POLY       = 8'h07;
    localparam [7:0] CRC_INIT       = 8'hFF;

    localparam integer PAYLOAD_BITS = FRAME_BITS - 16;
    localparam integer RSVD_BITS    = FRAME_BITS - 24 - NUM_EJECTORS;

    function integer clog2;
        input integer value;
        integer v;
        begin
            v = value - 1;
            for (clog2 = 0; v > 0; clog2 = clog2 + 1) begin
                v = v >> 1;
            end
        end
    endfunction

    function [7:0] calc_crc8;
        input [PAYLOAD_BITS-1:0] data_in;
        integer i;
        reg [7:0] crc;
        reg       fb;
        begin
            crc = CRC_INIT;
            for (i = PAYLOAD_BITS - 1; i >= 0; i = i - 1) begin
                fb = crc[7] ^ data_in[i];
                crc = {crc[6:0], 1'b0} ^ (fb ? CRC_POLY : 8'h00);
            end
            calc_crc8 = crc;
        end
    endfunction

    localparam integer LINE_CNT_W = clog2(LINE_PERIOD_CLKS);
    localparam integer BIT_CNT_W  = clog2(FRAME_BITS);
    localparam integer PHASE_W    = clog2(SERIAL_CLK_DIV);
    localparam integer TIMER_W    = clog2(VALVE_ON_CLKS + 1);
    localparam integer ACK_CNT_W  = clog2(ACK_PULSE_CLKS + 1);

    // -------------------------------------------------------------------------
    // Internal Registers
    // -------------------------------------------------------------------------
    // 2-FF input synchronizers for link_sync and link_data
    reg                      sync_s1;
    reg                      sync_s2;
    reg                      sync_d;
    reg                      data_s1;
    reg                      data_s2;

    wire                     link_sync_rise;
    assign link_sync_rise = sync_s2 & ~sync_d;

    // Deserializer & fixed bit-cell framing
    reg                      rx_active;
    reg [FRAME_BITS-1:0]     rx_shift_reg;
    reg [FRAME_BITS-1:0]     rx_frame_buf;
    reg [BIT_CNT_W-1:0]      rx_bit_cnt;
    reg [PHASE_W-1:0]        bit_phase;
    reg [LINE_CNT_W-1:0]     since_sync;
    reg                      rx_frame_check;
    reg                      sof_bad_wait_idle;

    // Decoded fields from rx_frame_buf
    wire [7:0]               buf_sof;
    wire [7:0]               buf_cmd;
    wire [NUM_EJECTORS-1:0]  buf_front_mask;
    wire [RSVD_BITS-1:0]     buf_rsvd;
    wire [PAYLOAD_BITS-1:0]  buf_payload;
    wire [7:0]               buf_crc_rx;
    wire [7:0]               buf_crc_calc;
    wire                     frame_crc_ok;
    wire                     frame_sof_ok;

    assign buf_sof        = rx_frame_buf[FRAME_BITS-1 : FRAME_BITS-8];
    assign buf_cmd        = rx_frame_buf[FRAME_BITS-9 : FRAME_BITS-16];
    assign buf_front_mask = rx_frame_buf[FRAME_BITS-17 : FRAME_BITS-16-NUM_EJECTORS];
    assign buf_rsvd       = rx_frame_buf[FRAME_BITS-17-NUM_EJECTORS : 8];
    assign buf_payload    = rx_frame_buf[FRAME_BITS-9 : 8];
    assign buf_crc_rx     = rx_frame_buf[7:0];
    assign buf_crc_calc   = calc_crc8(buf_payload);
    assign frame_sof_ok   = (buf_sof == PREAMBLE_SOF);
    assign frame_crc_ok   = (buf_crc_calc == buf_crc_rx);

    // CRC-gated line phase alignment (since_sync + LINK_DELAY_CLKS + 6)
    wire [LINE_CNT_W:0]      aligned_phase_sum;
    wire [LINE_CNT_W-1:0]    aligned_line_cnt;
    assign aligned_phase_sum = since_sync + LINK_DELAY_CLKS + 6;
    assign aligned_line_cnt  = (aligned_phase_sum >= LINE_PERIOD_CLKS) ?
                               (aligned_phase_sum - LINE_PERIOD_CLKS) :
                               aligned_phase_sum[LINE_CNT_W-1:0];

    // Synchronized line cycle & ACK generator
    reg [LINE_CNT_W-1:0]     slave_line_cnt;
    reg [ACK_CNT_W-1:0]      ack_cnt;

    // Per-ejector pneumatic valve pulse-stretcher timers
    reg [TIMER_W-1:0]        valve_timer [0:NUM_EJECTORS-1];
    reg [NUM_EJECTORS-1:0]   combined_mask;

    integer idx;

    // -------------------------------------------------------------------------
    // Main Sequential Logic
    // -------------------------------------------------------------------------
    always @(posedge clk_40m) begin
        if (!rst_n) begin
            sync_s1           <= 1'b0;
            sync_s2           <= 1'b0;
            sync_d            <= 1'b0;
            data_s1           <= 1'b0;
            data_s2           <= 1'b0;

            rx_active         <= 1'b0;
            rx_shift_reg      <= {FRAME_BITS{1'b0}};
            rx_frame_buf      <= {FRAME_BITS{1'b0}};
            rx_bit_cnt        <= {BIT_CNT_W{1'b0}};
            bit_phase         <= {PHASE_W{1'b0}};
            since_sync        <= {LINE_CNT_W{1'b0}};
            rx_frame_check    <= 1'b0;
            sof_bad_wait_idle <= 1'b0;

            slave_line_cnt    <= {LINE_CNT_W{1'b0}};
            rear_line_start   <= 1'b0;
            sync_locked       <= 1'b0;
            status_from_rear  <= 1'b0;
            ack_cnt           <= {ACK_CNT_W{1'b0}};

            pkt_valid_pulse   <= 1'b0;
            pkt_crc_err_pulse <= 1'b0;
            last_rx_cmd       <= 8'd0;
            last_rx_aux       <= 9'd0;
            rx_ok_cnt         <= 16'd0;
            crc_err_cnt       <= 16'd0;

            ejector_out       <= {NUM_EJECTORS{1'b0}};
            for (idx = 0; idx < NUM_EJECTORS; idx = idx + 1) begin
                valve_timer[idx] <= {TIMER_W{1'b0}};
            end
        end else begin
            // Default single-cycle pulses
            rx_frame_check    <= 1'b0;
            pkt_valid_pulse   <= 1'b0;
            pkt_crc_err_pulse <= 1'b0;
            rear_line_start   <= 1'b0;

            // 2-FF input synchronization
            sync_s1 <= link_sync;
            sync_s2 <= sync_s1;
            sync_d  <= sync_s2;
            data_s1 <= link_data;
            data_s2 <= data_s1;

            // -----------------------------------------------------------------
            // Status / ACK Handshake Line (status_from_rear)
            // -----------------------------------------------------------------
            if (ack_cnt != {ACK_CNT_W{1'b0}}) begin
                ack_cnt          <= ack_cnt - 1'b1;
                status_from_rear <= 1'b0;
            end else begin
                status_from_rear <= 1'b1;
            end

            // -----------------------------------------------------------------
            // Immediate Framing Restart & Fixed Bit-Cell Sampler
            // -----------------------------------------------------------------
            if (link_sync_rise) begin
                rx_active         <= 1'b1;
                since_sync        <= {LINE_CNT_W{1'b0}};
                sof_bad_wait_idle <= 1'b0;
                rx_frame_check    <= 1'b0;
                bit_phase         <= {{(PHASE_W-1){1'b0}}, 1'b1};
                if (SAMPLE_OFFSET == 0) begin
                    rx_shift_reg <= {rx_shift_reg[FRAME_BITS-2:0], data_s2};
                    rx_bit_cnt   <= {{(BIT_CNT_W-1){1'b0}}, 1'b1};
                end else begin
                    rx_bit_cnt   <= {BIT_CNT_W{1'b0}};
                end
            end else if (rx_active) begin
                since_sync <= since_sync + 1'b1;

                if (bit_phase == SERIAL_CLK_DIV - 1) begin
                    bit_phase <= {PHASE_W{1'b0}};
                end else begin
                    bit_phase <= bit_phase + 1'b1;
                end

                if (!sof_bad_wait_idle && (bit_phase == SAMPLE_OFFSET[PHASE_W-1:0])) begin
                    rx_shift_reg <= {rx_shift_reg[FRAME_BITS-2:0], data_s2};

                    // Early SOF validation at bit 7
                    if ((rx_bit_cnt == 7) && ({rx_shift_reg[6:0], data_s2} != PREAMBLE_SOF)) begin
                        sof_bad_wait_idle <= 1'b1;
                        rx_active         <= 1'b0;
                        rx_bit_cnt        <= {BIT_CNT_W{1'b0}};
                        pkt_crc_err_pulse <= 1'b1;
                        crc_err_cnt       <= crc_err_cnt + 1'b1;
                    end else if (rx_bit_cnt == FRAME_BITS - 1) begin
                        rx_frame_buf   <= {rx_shift_reg[FRAME_BITS-2:0], data_s2};
                        rx_frame_check <= 1'b1;
                        rx_active      <= 1'b0;
                        rx_bit_cnt     <= {BIT_CNT_W{1'b0}};
                    end else begin
                        rx_bit_cnt <= rx_bit_cnt + 1'b1;
                    end
                end
            end

            // -----------------------------------------------------------------
            // Line Cycle Counter (remains idle until sync_locked == 1)
            // -----------------------------------------------------------------
            if (sync_locked) begin
                if (slave_line_cnt == LINE_PERIOD_CLKS - 1) begin
                    slave_line_cnt <= {LINE_CNT_W{1'b0}};
                end else begin
                    slave_line_cnt <= slave_line_cnt + 1'b1;
                end

                if (slave_line_cnt == {LINE_CNT_W{1'b0}}) begin
                    rear_line_start <= 1'b1;
                end
            end else begin
                slave_line_cnt  <= {LINE_CNT_W{1'b0}};
                rear_line_start <= 1'b0;
            end

            // -----------------------------------------------------------------
            // CRC-Gated Phase Alignment & Simultaneous Ejector Firing
            // -----------------------------------------------------------------
            if (rx_frame_check && frame_sof_ok && frame_crc_ok) begin
                pkt_valid_pulse <= 1'b1;
                rx_ok_cnt       <= rx_ok_cnt + 1'b1;
                last_rx_cmd     <= buf_cmd;
                last_rx_aux     <= (RSVD_BITS >= 9) ? buf_rsvd[8:0] : {{(9-RSVD_BITS){1'b0}}, buf_rsvd};

                // Emit ACK pulse on status_from_rear
                ack_cnt         <= ACK_PULSE_CLKS;

                // Lock or maintain 56 us line cadence phase (since_sync + LINK_DELAY_CLKS + 6)
                sync_locked     <= 1'b1;
                slave_line_cnt  <= aligned_line_cnt;

                if (buf_cmd == CMD_EJECT_MASK) begin
                    // Combine front & rear defect masks and simultaneously latch all 63 bits
                    combined_mask = buf_front_mask | rear_eject_mask;
                    for (idx = 0; idx < NUM_EJECTORS; idx = idx + 1) begin
                        if (combined_mask[idx]) begin
                            valve_timer[idx] <= VALVE_ON_CLKS - 1;
                            ejector_out[idx] <= 1'b1;
                        end else if (valve_timer[idx] != {TIMER_W{1'b0}}) begin
                            valve_timer[idx] <= valve_timer[idx] - 1'b1;
                            ejector_out[idx] <= 1'b1;
                        end else begin
                            ejector_out[idx] <= 1'b0;
                        end
                    end
                end else begin
                    for (idx = 0; idx < NUM_EJECTORS; idx = idx + 1) begin
                        if (valve_timer[idx] != {TIMER_W{1'b0}}) begin
                            valve_timer[idx] <= valve_timer[idx] - 1'b1;
                            ejector_out[idx] <= 1'b1;
                        end else begin
                            ejector_out[idx] <= 1'b0;
                        end
                    end
                end
            end else begin
                if (rx_frame_check) begin
                    pkt_crc_err_pulse <= 1'b1;
                    crc_err_cnt       <= crc_err_cnt + 1'b1;
                end

                for (idx = 0; idx < NUM_EJECTORS; idx = idx + 1) begin
                    if (valve_timer[idx] != {TIMER_W{1'b0}}) begin
                        valve_timer[idx] <= valve_timer[idx] - 1'b1;
                        ejector_out[idx] <= 1'b1;
                    end else begin
                        ejector_out[idx] <= 1'b0;
                    end
                end
            end
        end
    end

endmodule
