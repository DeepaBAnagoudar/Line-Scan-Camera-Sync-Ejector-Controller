// =============================================================================
// Module: sync_system_top
// Description:
//   Top-level wrapper connecting front_master_tx (Front Camera FPGA) and
//   rear_slave_rx (Rear Camera FPGA) over a differential SN75C1168 physical
//   link modeling the 5 m transceiver + cable propagation delay via
//   synthesizable synchronous pipelines (SYNC_DELAY_CLKS, DATA_DELAY_CLKS,
//   and LINK_DELAY_CLKS).
// Standard: Synthesizable Verilog-2001 (no SystemVerilog or # delays).
// =============================================================================

`timescale 1ns / 1ps

module sync_system_top #(
    parameter integer CLK_FREQ         = 40000000,
    parameter integer LINE_PERIOD_CLKS = 2240,
    parameter integer NUM_EJECTORS     = 63,
    parameter integer VALVE_ON_CLKS    = 48000,
    parameter integer FRAME_BITS       = 96,
    parameter integer SERIAL_CLK_DIV   = 4,
    parameter integer LINK_DELAY_CLKS  = 2,
    parameter integer SYNC_DELAY_CLKS  = LINK_DELAY_CLKS,
    parameter integer DATA_DELAY_CLKS  = LINK_DELAY_CLKS,
    parameter integer SAMPLE_PHASE     = 2,
    parameter integer ACK_PULSE_CLKS   = 8
) (
    input  wire                    clk_40m,
    input  wire                    rst_n,

    // Front camera inputs & status
    input  wire [NUM_EJECTORS-1:0] front_eject_mask,
    input  wire [7:0]              cmd_type,
    input  wire [8:0]              aux_payload,
    output wire                    line_start_sync,
    output wire                    rear_ready,
    output wire                    rear_ack_pulse,
    output wire [15:0]             tx_frame_cnt,
    output wire [15:0]             ack_rx_cnt,

    // Rear camera inputs & ejector outputs
    input  wire [NUM_EJECTORS-1:0] rear_eject_mask,
    output wire [NUM_EJECTORS-1:0] ejector_out,
    output wire                    rear_line_start,
    output wire                    sync_locked,
    output wire                    pkt_valid_pulse,
    output wire                    pkt_crc_err_pulse,
    output wire [7:0]              last_rx_cmd,
    output wire [8:0]              last_rx_aux,
    output wire [15:0]             rx_ok_cnt,
    output wire [15:0]             crc_err_cnt,

    // Differential SN75C1168 physical link observation pins
    output wire                    line_sync_p,
    output wire                    line_sync_n,
    output wire                    link_data_p,
    output wire                    link_data_n,
    output wire                    status_from_rear_p,
    output wire                    status_from_rear_n,
    output wire                    aux_rsvd_p,
    output wire                    aux_rsvd_n
);

    // -------------------------------------------------------------------------
    // Internal Single-Ended & Differential Link Signals
    // -------------------------------------------------------------------------
    wire tx_link_sync;
    wire tx_link_data;
    wire tx_aux_rsvd;
    wire rx_status_from_rear;

    wire rx_link_sync;
    wire rx_link_data;
    wire rx_aux_rsvd;
    wire tx_status_from_rear;

    // Differential transceiver driver encoding
    assign line_sync_p        = tx_link_sync;
    assign line_sync_n        = ~tx_link_sync;
    assign link_data_p        = tx_link_data;
    assign link_data_n        = ~tx_link_data;
    assign status_from_rear_p = tx_status_from_rear;
    assign status_from_rear_n = ~tx_status_from_rear;
    assign aux_rsvd_p         = tx_aux_rsvd;
    assign aux_rsvd_n         = ~tx_aux_rsvd;

    // Synthesizable per-pair SN75C1168 cable + transceiver propagation pipelines
    generate
        if (SYNC_DELAY_CLKS == 0) begin : gen_sync_zero
            assign rx_link_sync = line_sync_p & ~line_sync_n;
        end else begin : gen_sync_pipe
            reg [SYNC_DELAY_CLKS-1:0] pipe_sync_p;
            reg [SYNC_DELAY_CLKS-1:0] pipe_sync_n;
            integer ds;
            always @(posedge clk_40m) begin
                if (!rst_n) begin
                    pipe_sync_p <= {SYNC_DELAY_CLKS{1'b0}};
                    pipe_sync_n <= {SYNC_DELAY_CLKS{1'b1}};
                end else begin
                    pipe_sync_p[0] <= line_sync_p;
                    pipe_sync_n[0] <= line_sync_n;
                    for (ds = 1; ds < SYNC_DELAY_CLKS; ds = ds + 1) begin
                        pipe_sync_p[ds] <= pipe_sync_p[ds-1];
                        pipe_sync_n[ds] <= pipe_sync_n[ds-1];
                    end
                end
            end
            assign rx_link_sync = pipe_sync_p[SYNC_DELAY_CLKS-1] & ~pipe_sync_n[SYNC_DELAY_CLKS-1];
        end

        if (DATA_DELAY_CLKS == 0) begin : gen_data_zero
            assign rx_link_data = link_data_p & ~link_data_n;
        end else begin : gen_data_pipe
            reg [DATA_DELAY_CLKS-1:0] pipe_data_p;
            reg [DATA_DELAY_CLKS-1:0] pipe_data_n;
            integer dd;
            always @(posedge clk_40m) begin
                if (!rst_n) begin
                    pipe_data_p <= {DATA_DELAY_CLKS{1'b0}};
                    pipe_data_n <= {DATA_DELAY_CLKS{1'b1}};
                end else begin
                    pipe_data_p[0] <= link_data_p;
                    pipe_data_n[0] <= link_data_n;
                    for (dd = 1; dd < DATA_DELAY_CLKS; dd = dd + 1) begin
                        pipe_data_p[dd] <= pipe_data_p[dd-1];
                        pipe_data_n[dd] <= pipe_data_n[dd-1];
                    end
                end
            end
            assign rx_link_data = pipe_data_p[DATA_DELAY_CLKS-1] & ~pipe_data_n[DATA_DELAY_CLKS-1];
        end

        if (LINK_DELAY_CLKS == 0) begin : gen_misc_zero
            assign rx_status_from_rear = status_from_rear_p & ~status_from_rear_n;
            assign rx_aux_rsvd         = aux_rsvd_p & ~aux_rsvd_n;
        end else begin : gen_misc_pipe
            reg [LINK_DELAY_CLKS-1:0] pipe_stat_p;
            reg [LINK_DELAY_CLKS-1:0] pipe_stat_n;
            reg [LINK_DELAY_CLKS-1:0] pipe_aux_p;
            reg [LINK_DELAY_CLKS-1:0] pipe_aux_n;
            integer dm;
            always @(posedge clk_40m) begin
                if (!rst_n) begin
                    pipe_stat_p <= {LINK_DELAY_CLKS{1'b0}};
                    pipe_stat_n <= {LINK_DELAY_CLKS{1'b1}};
                    pipe_aux_p  <= {LINK_DELAY_CLKS{1'b0}};
                    pipe_aux_n  <= {LINK_DELAY_CLKS{1'b1}};
                end else begin
                    pipe_stat_p[0] <= status_from_rear_p;
                    pipe_stat_n[0] <= status_from_rear_n;
                    pipe_aux_p[0]  <= aux_rsvd_p;
                    pipe_aux_n[0]  <= aux_rsvd_n;
                    for (dm = 1; dm < LINK_DELAY_CLKS; dm = dm + 1) begin
                        pipe_stat_p[dm] <= pipe_stat_p[dm-1];
                        pipe_stat_n[dm] <= pipe_stat_n[dm-1];
                        pipe_aux_p[dm]  <= pipe_aux_p[dm-1];
                        pipe_aux_n[dm]  <= pipe_aux_n[dm-1];
                    end
                end
            end
            assign rx_status_from_rear = pipe_stat_p[LINK_DELAY_CLKS-1] & ~pipe_stat_n[LINK_DELAY_CLKS-1];
            assign rx_aux_rsvd         = pipe_aux_p[LINK_DELAY_CLKS-1]  & ~pipe_aux_n[LINK_DELAY_CLKS-1];
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Master FPGA (Front Camera)
    // -------------------------------------------------------------------------
    front_master_tx #(
        .CLK_FREQ         (CLK_FREQ),
        .LINE_PERIOD_CLKS (LINE_PERIOD_CLKS),
        .NUM_EJECTORS     (NUM_EJECTORS),
        .FRAME_BITS       (FRAME_BITS),
        .SERIAL_CLK_DIV   (SERIAL_CLK_DIV)
    ) u_front_master_tx (
        .clk_40m          (clk_40m),
        .rst_n            (rst_n),
        .front_eject_mask (front_eject_mask),
        .cmd_type         (cmd_type),
        .aux_payload      (aux_payload),
        .line_start_sync  (line_start_sync),
        .rear_ready       (rear_ready),
        .rear_ack_pulse   (rear_ack_pulse),
        .tx_frame_cnt     (tx_frame_cnt),
        .ack_rx_cnt       (ack_rx_cnt),
        .link_sync        (tx_link_sync),
        .link_data        (tx_link_data),
        .status_from_rear (rx_status_from_rear),
        .aux_rsvd         (tx_aux_rsvd)
    );

    // -------------------------------------------------------------------------
    // Slave FPGA (Rear Camera & Ejector Controller)
    // -------------------------------------------------------------------------
    rear_slave_rx #(
        .CLK_FREQ         (CLK_FREQ),
        .LINE_PERIOD_CLKS (LINE_PERIOD_CLKS),
        .NUM_EJECTORS     (NUM_EJECTORS),
        .VALVE_ON_CLKS    (VALVE_ON_CLKS),
        .FRAME_BITS       (FRAME_BITS),
        .SERIAL_CLK_DIV   (SERIAL_CLK_DIV),
        .LINK_DELAY_CLKS  (LINK_DELAY_CLKS),
        .SAMPLE_OFFSET    (SAMPLE_PHASE),
        .ACK_PULSE_CLKS   (ACK_PULSE_CLKS)
    ) u_rear_slave_rx (
        .clk_40m           (clk_40m),
        .rst_n             (rst_n),
        .rear_eject_mask   (rear_eject_mask),
        .ejector_out       (ejector_out),
        .rear_line_start   (rear_line_start),
        .sync_locked       (sync_locked),
        .pkt_valid_pulse   (pkt_valid_pulse),
        .pkt_crc_err_pulse (pkt_crc_err_pulse),
        .last_rx_cmd       (last_rx_cmd),
        .last_rx_aux       (last_rx_aux),
        .rx_ok_cnt         (rx_ok_cnt),
        .crc_err_cnt       (crc_err_cnt),
        .link_sync         (rx_link_sync),
        .link_data         (rx_link_data),
        .status_from_rear  (tx_status_from_rear),
        .aux_rsvd          (rx_aux_rsvd)
    );

endmodule
