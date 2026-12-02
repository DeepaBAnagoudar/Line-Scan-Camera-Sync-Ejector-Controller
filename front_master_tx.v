// =============================================================================
// Module: front_master_tx
// Description:
//   Master FPGA transmitter (Front Line-Scan Camera) for a 40 MHz
//   Front-to-Rear synchronization and 63-channel ejector control protocol.
//   Generates a deterministic 56 us (2,240-clock) line_start_sync cadence,
//   handshakes with Rear Slave via status_from_rear, and transmits 96-bit
//   CRC-8 protected frames at 10 Mbit/s (4 clocks/bit) with a single 100 ns
//   (4-clock) link_sync start-of-line pulse simultaneous with MSB bit 95.
// Standard: Synthesizable Verilog-2001 (no SystemVerilog or # delays).
// =============================================================================

`timescale 1ns / 1ps

module front_master_tx #(
    parameter integer CLK_FREQ         = 40000000,
    parameter integer LINE_PERIOD_CLKS = 2240,
    parameter integer NUM_EJECTORS     = 63,
    parameter integer FRAME_BITS       = 96,
    parameter integer SERIAL_CLK_DIV   = 4
) (
    input  wire                    clk_40m,
    input  wire                    rst_n,

    // Front camera interface
    input  wire [NUM_EJECTORS-1:0] front_eject_mask,
    input  wire [7:0]              cmd_type,
    input  wire [8:0]              aux_payload,
    output reg                     line_start_sync,
    output reg                     rear_ready,
    output reg                     rear_ack_pulse,
    output reg  [15:0]             tx_frame_cnt,
    output reg  [15:0]             ack_rx_cnt,

    // Physical SN75C1168 Link Pins
    output reg                     link_sync,
    output reg                     link_data,
    input  wire                    status_from_rear,
    output reg                     aux_rsvd
);

    // -------------------------------------------------------------------------
    // Local Parameters & Width Helpers (Verilog-2001)
    // -------------------------------------------------------------------------
    localparam [7:0] PREAMBLE_SOF   = 8'hA5;
    localparam [7:0] CMD_SYNC       = 8'h00;
    localparam [7:0] CMD_EJECT_MASK = 8'h01;
    localparam [7:0] CRC_POLY       = 8'h07;
    localparam [7:0] CRC_INIT       = 8'hFF;

    localparam integer PAYLOAD_BITS = FRAME_BITS - 16; // CMD + MASK + RSVD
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

    // Combinational MSB-first CRC-8 over the payload (CMD + EJECT_MASK + RSVD)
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

    localparam [0:0] M_WAIT_REAR = 1'b0;
    localparam [0:0] M_RUN       = 1'b1;

    // -------------------------------------------------------------------------
    // Internal Registers
    // -------------------------------------------------------------------------
    reg                      state;
    reg [LINE_CNT_W-1:0]     line_cnt;
    reg                      first_sync_sent;

    // 2-FF Synchronizer + edge detect for status_from_rear
    reg                      stat_s1;
    reg                      stat_s2;
    reg                      stat_d;
    reg [5:0]                stat_low_cnt;

    // Serializer registers
    reg                      tx_active;
    reg [FRAME_BITS-1:0]     tx_shift_reg;
    reg [BIT_CNT_W-1:0]      bit_cnt;
    reg [PHASE_W-1:0]        bit_phase;

    // Frame assembly wires
    wire [7:0]                effective_cmd;
    wire [NUM_EJECTORS-1:0]   effective_mask;
    wire [RSVD_BITS-1:0]      effective_rsvd;
    wire [PAYLOAD_BITS-1:0]   frame_payload;
    wire [7:0]                frame_crc;

    assign effective_cmd  = (!first_sync_sent) ? CMD_SYNC : cmd_type;
    assign effective_mask = (!first_sync_sent) ? {NUM_EJECTORS{1'b0}} : front_eject_mask;
    assign effective_rsvd = (RSVD_BITS > 9) ? {{(RSVD_BITS-9){1'b0}}, aux_payload} : aux_payload[RSVD_BITS-1:0];
    assign frame_payload  = {effective_cmd, effective_mask, effective_rsvd};
    assign frame_crc      = calc_crc8(frame_payload);

    // -------------------------------------------------------------------------
    // Main Sequential Logic
    // -------------------------------------------------------------------------
    always @(posedge clk_40m) begin
        if (!rst_n) begin
            state           <= M_WAIT_REAR;
            line_cnt        <= {LINE_CNT_W{1'b0}};
            first_sync_sent <= 1'b0;
            line_start_sync <= 1'b0;

            stat_s1         <= 1'b0;
            stat_s2         <= 1'b0;
            stat_d          <= 1'b0;
            stat_low_cnt    <= 6'd0;
            rear_ready      <= 1'b0;
            rear_ack_pulse  <= 1'b0;

            tx_active       <= 1'b0;
            tx_shift_reg    <= {FRAME_BITS{1'b0}};
            bit_cnt         <= {BIT_CNT_W{1'b0}};
            bit_phase       <= {PHASE_W{1'b0}};

            link_sync       <= 1'b0;
            link_data       <= 1'b0;
            aux_rsvd        <= 1'b0;

            tx_frame_cnt    <= 16'd0;
            ack_rx_cnt      <= 16'd0;
        end else begin
            // Default single-cycle pulses
            line_start_sync <= 1'b0;
            rear_ack_pulse  <= 1'b0;
            aux_rsvd        <= 1'b0;

            // Synchronize status_from_rear into clk_40m domain
            stat_s1 <= status_from_rear;
            stat_s2 <= stat_s1;
            stat_d  <= stat_s2;

            // Track link readiness (ignore short low-going ACK pulses)
            if (stat_s2) begin
                stat_low_cnt <= 6'd0;
                rear_ready   <= 1'b1;
            end else begin
                if (stat_low_cnt < 6'd48) begin
                    stat_low_cnt <= stat_low_cnt + 1'b1;
                end else begin
                    rear_ready <= 1'b0;
                end
            end

            // Detect end of Rear's low-going ACK pulse while running
            if ((state == M_RUN) && stat_s2 && !stat_d && (tx_frame_cnt != 16'd0)) begin
                rear_ack_pulse <= 1'b1;
                ack_rx_cnt     <= ack_rx_cnt + 1'b1;
            end

            // Master line-cycle FSM
            case (state)
                M_WAIT_REAR: begin
                    link_sync <= 1'b0;
                    link_data <= 1'b0;
                    tx_active <= 1'b0;
                    line_cnt  <= {LINE_CNT_W{1'b0}};
                    if (stat_s2) begin
                        state <= M_RUN;
                    end
                end

                M_RUN: begin
                    // 2,240-clock (56 us) deterministic line timer
                    if (line_cnt == LINE_PERIOD_CLKS - 1) begin
                        line_cnt <= {LINE_CNT_W{1'b0}};
                    end else begin
                        line_cnt <= line_cnt + 1'b1;
                    end

                    // Launch frame & line_start_sync at start of each 56 us cycle
                    if (line_cnt == {LINE_CNT_W{1'b0}}) begin
                        line_start_sync <= 1'b1;
                        tx_shift_reg    <= {PREAMBLE_SOF, frame_payload, frame_crc};
                        tx_active       <= 1'b1;
                        bit_cnt         <= {BIT_CNT_W{1'b0}};
                        bit_phase       <= {PHASE_W{1'b0}};
                        first_sync_sent <= 1'b1;
                        tx_frame_cnt    <= tx_frame_cnt + 1'b1;
                    end

                    // 10 Mbit/s (4 clocks/bit) MSB-first serializer with 100 ns link_sync
                    if (tx_active) begin
                        // Drive link_sync high ONLY during first bit cell (bit_cnt == 0, 4 clocks = 100 ns)
                        link_sync <= (bit_cnt == {BIT_CNT_W{1'b0}}) ? 1'b1 : 1'b0;

                        if (bit_phase == {PHASE_W{1'b0}}) begin
                            link_data <= tx_shift_reg[FRAME_BITS-1];
                            bit_phase <= bit_phase + 1'b1;
                        end else if (bit_phase < (SERIAL_CLK_DIV - 1)) begin
                            bit_phase <= bit_phase + 1'b1;
                        end else begin
                            bit_phase <= {PHASE_W{1'b0}};
                            if (bit_cnt == FRAME_BITS - 1) begin
                                tx_active <= 1'b0;
                            end else begin
                                bit_cnt      <= bit_cnt + 1'b1;
                                tx_shift_reg <= {tx_shift_reg[FRAME_BITS-2:0], 1'b0};
                            end
                        end
                    end else begin
                        link_sync <= 1'b0;
                        link_data <= 1'b0;
                    end
                end

                default: begin
                    state <= M_WAIT_REAR;
                end
            endcase
        end
    end

endmodule
