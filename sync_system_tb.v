// =============================================================================
// Testbench: sync_system_tb
// Description:
//   Self-checking verification testbench for the 40 MHz Front-to-Rear
//   Line-Scan Camera Synchronization and 63-Channel Ejector Control System.
//   Verifies:
//     1. Slave remains idle before receiving valid Master sync + handshake.
//     2. Total transfer + decision latency is well under 56 us (2,240 clocks)
//        and Slave line_start aligns within <= 1 clk_40m cycle (25 ns).
//     3. All 63 bits of ejector_out[62:0] transition on the exact same
//        clk_40m rising edge (0 skew between bit 0 and bit 62).
//     4. Corrupted CRC-8 packet is safely rejected without firing ejectors.
//     5. Back-to-back 56 us defect triggers hold valve outputs continuously
//        without glitching and expire accurately after VALVE_ON_CLKS (1.2 ms).
// =============================================================================

`timescale 1ns / 1ps

module sync_system_tb;

    parameter integer CLK_FREQ         = 40000000;
    parameter integer LINE_PERIOD_CLKS = 2240;
    parameter integer NUM_EJECTORS     = 63;
    parameter integer VALVE_ON_CLKS    = 48000; // 1.2 ms at 40 MHz
    parameter integer FRAME_BITS       = 96;
    parameter integer SERIAL_CLK_DIV   = 4;
    parameter integer LINK_DELAY_CLKS  = 2;
    parameter integer SYNC_DELAY_CLKS  = LINK_DELAY_CLKS;
    parameter integer DATA_DELAY_CLKS  = LINK_DELAY_CLKS;
    parameter integer SAMPLE_PHASE     = 2;
    parameter integer ACK_PULSE_CLKS   = 8;

    reg                     clk_40m;
    reg                     rst_n;

    reg  [NUM_EJECTORS-1:0] front_eject_mask;
    reg  [7:0]              cmd_type;
    reg  [8:0]              aux_payload;
    wire                    line_start_sync;
    wire                    rear_ready;
    wire                    rear_ack_pulse;
    wire [15:0]             tx_frame_cnt;
    wire [15:0]             ack_rx_cnt;

    reg  [NUM_EJECTORS-1:0] rear_eject_mask;
    wire [NUM_EJECTORS-1:0] ejector_out;
    wire                    rear_line_start;
    wire                    sync_locked;
    wire                    pkt_valid_pulse;
    wire                    pkt_crc_err_pulse;
    wire [7:0]              last_rx_cmd;
    wire [8:0]              last_rx_aux;
    wire [15:0]             rx_ok_cnt;
    wire [15:0]             crc_err_cnt;

    wire                    line_sync_p;
    wire                    line_sync_n;
    wire                    link_data_p;
    wire                    link_data_n;
    wire                    status_from_rear_p;
    wire                    status_from_rear_n;
    wire                    aux_rsvd_p;
    wire                    aux_rsvd_n;

    // -------------------------------------------------------------------------
    // DUT Instantiation
    // -------------------------------------------------------------------------
    sync_system_top #(
        .CLK_FREQ         (CLK_FREQ),
        .LINE_PERIOD_CLKS (LINE_PERIOD_CLKS),
        .NUM_EJECTORS     (NUM_EJECTORS),
        .VALVE_ON_CLKS    (VALVE_ON_CLKS),
        .FRAME_BITS       (FRAME_BITS),
        .SERIAL_CLK_DIV   (SERIAL_CLK_DIV),
        .LINK_DELAY_CLKS  (LINK_DELAY_CLKS),
        .SYNC_DELAY_CLKS  (SYNC_DELAY_CLKS),
        .DATA_DELAY_CLKS  (DATA_DELAY_CLKS),
        .SAMPLE_PHASE     (SAMPLE_PHASE),
        .ACK_PULSE_CLKS   (ACK_PULSE_CLKS)
    ) u_dut (
        .clk_40m            (clk_40m),
        .rst_n              (rst_n),
        .front_eject_mask   (front_eject_mask),
        .cmd_type           (cmd_type),
        .aux_payload        (aux_payload),
        .line_start_sync    (line_start_sync),
        .rear_ready         (rear_ready),
        .rear_ack_pulse     (rear_ack_pulse),
        .tx_frame_cnt       (tx_frame_cnt),
        .ack_rx_cnt         (ack_rx_cnt),
        .rear_eject_mask    (rear_eject_mask),
        .ejector_out        (ejector_out),
        .rear_line_start    (rear_line_start),
        .sync_locked        (sync_locked),
        .pkt_valid_pulse    (pkt_valid_pulse),
        .pkt_crc_err_pulse  (pkt_crc_err_pulse),
        .last_rx_cmd        (last_rx_cmd),
        .last_rx_aux        (last_rx_aux),
        .rx_ok_cnt          (rx_ok_cnt),
        .crc_err_cnt        (crc_err_cnt),
        .line_sync_p        (line_sync_p),
        .line_sync_n        (line_sync_n),
        .link_data_p        (link_data_p),
        .link_data_n        (link_data_n),
        .status_from_rear_p (status_from_rear_p),
        .status_from_rear_n (status_from_rear_n),
        .aux_rsvd_p         (aux_rsvd_p),
        .aux_rsvd_n         (aux_rsvd_n)
    );

    // -------------------------------------------------------------------------
    // 40 MHz Clock (25 ns period) & Global Cycle Counter
    // -------------------------------------------------------------------------
    initial clk_40m = 1'b0;
    always #12.5 clk_40m = ~clk_40m;

    integer cycle_cnt;
    always @(posedge clk_40m) begin
        if (!rst_n)
            cycle_cnt <= 0;
        else
            cycle_cnt <= cycle_cnt + 1;
    end

    // -------------------------------------------------------------------------
    // Continuous Monitors & Test Helpers
    // -------------------------------------------------------------------------
    integer err_count;
    integer t_master_start;
    integer t_slave_start;
    integer latency_clks;
    integer skew_clks;
    integer i;
    integer hold_cycles;
    integer ch5_drop_glitch;
    integer ch62_drop_glitch;
    reg     monitor_glitch;
    reg [NUM_EJECTORS-1:0] prev_ejector_out;

    always @(posedge clk_40m) begin
        if (!rst_n) begin
            prev_ejector_out <= {NUM_EJECTORS{1'b0}};
        end else begin
            prev_ejector_out <= ejector_out;
            if (monitor_glitch) begin
                if (!ejector_out[5])  ch5_drop_glitch  <= ch5_drop_glitch + 1;
                if (!ejector_out[62]) ch62_drop_glitch <= ch62_drop_glitch + 1;
            end
        end
    end

    task fail_msg;
        input [8*120-1:0] msg;
        begin
            $display("[FAIL @ cycle %0d] %0s", cycle_cnt, msg);
            err_count = err_count + 1;
        end
    endtask

    task wait_clks;
        input integer n;
        integer k;
        begin
            for (k = 0; k < n; k = k + 1) begin
                @(posedge clk_40m);
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Self-Checking Test Sequence
    // -------------------------------------------------------------------------
    initial begin
        $dumpfile("wave.vcd");
        $dumpvars(0, sync_system_tb);
        err_count        = 0;
        rst_n            = 1'b0;
        front_eject_mask = {NUM_EJECTORS{1'b0}};
        rear_eject_mask  = {NUM_EJECTORS{1'b0}};
        cmd_type         = 8'h01;
        aux_payload      = 9'h15A;
        monitor_glitch   = 1'b0;
        ch5_drop_glitch  = 0;
        ch62_drop_glitch = 0;

        $display("================================================================");
        $display(" 40 MHz Line-Scan Sync & 63-Ch Ejector Protocol Testbench");
        $display("================================================================");

        // Reset for 10 cycles
        wait_clks(10);
        @(negedge clk_40m);
        rst_n = 1'b1;

        // ---------------------------------------------------------------------
        // TEST 1: Slave remains idle before receiving valid Master sync
        // ---------------------------------------------------------------------
        $display("[TEST 1] Verifying Slave stays idle prior to valid Master sync...");
        // Drive rear_eject_mask all-1s before sync lock to ensure Slave ignores
        // ejector activity until synchronized by Master.
        rear_eject_mask = {NUM_EJECTORS{1'b1}};

        // Wait for Master's first line_start_sync (Frame 0 = CMD_SYNC)
        while (!line_start_sync) begin
            @(posedge clk_40m);
            #1;
        end
        t_master_start = cycle_cnt;

        // Check mid-frame (200 clocks in) that Slave is still unlocked & idle
        wait_clks(200);
        #1;
        if (sync_locked !== 1'b0)
            fail_msg("Slave sync_locked asserted before Frame 0 completed!");
        if (rear_line_start !== 1'b0)
            fail_msg("Slave rear_line_start pulsed before sync lock!");
        if (ejector_out !== {NUM_EJECTORS{1'b0}})
            fail_msg("Slave ejector_out fired before valid Master sync!");

        // Wait for Frame 0 valid packet + Master ACK reception (with lock timeout guard)
        while (!pkt_valid_pulse) begin
            @(posedge clk_40m);
            #1;
            if ((cycle_cnt - t_master_start) > 3000) begin
                fail_msg("Timeout waiting for Frame 0 lock (inter-pair skew out of tolerance)!");
                $display("================================================================");
                $display(" TESTBENCH FAILED with %0d error(s).", err_count);
                $display("================================================================");
                $finish;
            end
        end
        latency_clks = cycle_cnt - t_master_start;
        $display("[INFO] Frame 0 (CMD_SYNC) latency: %0d clocks (%0d ns)",
                 latency_clks, latency_clks * 25);

        if (latency_clks >= LINE_PERIOD_CLKS)
            fail_msg("Frame transfer + decision latency exceeded 56 us (2240 clocks)!");
        if (latency_clks > 500)
            fail_msg("Frame transfer + decision latency exceeded 500-clock budget!");

        if (sync_locked !== 1'b1)
            fail_msg("Slave did not assert sync_locked after valid Frame 0!");
        if (ejector_out !== {NUM_EJECTORS{1'b0}})
            fail_msg("CMD_SYNC should not fire ejectors!");

        // Confirm status_from_rear ACK pulse reached Master
        while (!rear_ack_pulse) begin
            @(posedge clk_40m);
            #1;
        end
        if (ack_rx_cnt < 1)
            fail_msg("Master did not record ACK pulse on status_from_rear!");
        $display("[PASS] TEST 1: Slave idle before sync; Frame 0 locked & ACKed in %0d clks.", latency_clks);

        // ---------------------------------------------------------------------
        // TEST 2: Line-start sync lock accuracy (<= 1 clock cycle = 25 ns)
        //         AND Simultaneous Bit 0 (Front) + Bit 62 (Rear) firing
        // ---------------------------------------------------------------------
        $display("[TEST 2] Verifying 56 us line_start alignment & Front|Rear OR firing...");
        // Set Front bit 0 and Rear bit 62
        front_eject_mask = 63'h0000_0000_0000_0001;
        rear_eject_mask  = 63'h4000_0000_0000_0000;
        cmd_type         = 8'h01;

        t_master_start = -1;
        t_slave_start  = -1;
        while ((t_master_start < 0) || (t_slave_start < 0)) begin
            @(posedge clk_40m);
            #1;
            if (line_start_sync && (t_master_start < 0)) t_master_start = cycle_cnt;
            if (rear_line_start && (t_slave_start < 0))  t_slave_start  = cycle_cnt;
        end
        skew_clks = (t_master_start >= t_slave_start) ?
                    (t_master_start - t_slave_start) :
                    (t_slave_start - t_master_start);
        $display("[INFO] Line 1 sync: Master=%0d, Slave=%0d, Skew=%0d clks (%0d ns)",
                 t_master_start, t_slave_start, skew_clks, skew_clks * 25);
        if (skew_clks > 1)
            fail_msg("Master/Slave line start skew exceeded 1 clock cycle (25 ns)!");

        // Clear masks after Master latched Line 1 mask; wait for Line 1 commit
        @(posedge clk_40m);
        front_eject_mask = {NUM_EJECTORS{1'b0}};
        rear_eject_mask  = 63'h4000_0000_0000_0000;

        while (!pkt_valid_pulse) begin
            @(posedge clk_40m);
            #1;
        end
        latency_clks = cycle_cnt - t_master_start;
        if (latency_clks >= LINE_PERIOD_CLKS)
            fail_msg("Line 1 transfer + decision latency exceeded 2240 clocks!");

        // On this exact posedge (pkt_valid_pulse), ejector_out latches all 63 bits
        if (ejector_out !== 63'h4000_0000_0000_0001) begin
            $display("  Observed ejector_out = %016h", ejector_out);
            fail_msg("Simultaneous Bit 0 (Front) and Bit 62 (Rear) did not latch together!");
        end
        if (prev_ejector_out !== {NUM_EJECTORS{1'b0}})
            fail_msg("ejector_out transitioned before pkt_valid_pulse commit edge!");
        if (last_rx_aux !== 9'h15A)
            fail_msg("Reserved/Aux payload mismatch!");

        rear_eject_mask = {NUM_EJECTORS{1'b0}};
        $display("[PASS] TEST 2: Line alignment skew=%0d clks; Bit 0 & Bit 62 fired simultaneously.", skew_clks);

        // Wait for VALVE_ON_CLKS (1.2 ms) timer to expire completely
        $display("[INFO] Waiting for 1.2 ms (48,000 clks) valve hold expiry...");
        hold_cycles = 0;
        while (ejector_out != {NUM_EJECTORS{1'b0}}) begin
            @(posedge clk_40m);
            #1;
            hold_cycles = hold_cycles + 1;
            if (hold_cycles > VALVE_ON_CLKS + 100) begin
                fail_msg("Valve hold timer failed to expire!");
                disable wait_expiry_guard;
            end
        end
        begin : wait_expiry_guard end
        $display("[INFO] Valves expired cleanly after %0d clks.", hold_cycles);
        if (hold_cycles !== VALVE_ON_CLKS)
            fail_msg("Valve hold duration did not match VALVE_ON_CLKS!");

        // ---------------------------------------------------------------------
        // TEST 3: All 63 bits transition on exact same clk_40m rising edge (0 skew)
        // ---------------------------------------------------------------------
        $display("[TEST 3] Verifying all 63 bits transition on single clk_40m edge...");
        // Wait until we are outside line_start_sync, then set all-1s mask for next frame
        while (line_start_sync) begin
            @(posedge clk_40m);
            #1;
        end
        front_eject_mask = {NUM_EJECTORS{1'b1}}; // 63'h7FFF_FFFF_FFFF_FFFF
        rear_eject_mask  = {NUM_EJECTORS{1'b0}};

        while (!line_start_sync) begin
            @(posedge clk_40m);
            #1;
        end
        front_eject_mask = {NUM_EJECTORS{1'b0}};

        // Confirm ejector_out stays 0 on EVERY cycle while shifting, then all 63
        // bits transition 0 -> 1 on the exact pkt_valid_pulse commit edge.
        while (!pkt_valid_pulse) begin
            @(posedge clk_40m);
            #1;
            if (!pkt_valid_pulse && (ejector_out !== {NUM_EJECTORS{1'b0}}))
                fail_msg("ejector_out disturbed before CRC verification completed!");
        end
        if (prev_ejector_out !== {NUM_EJECTORS{1'b0}})
            fail_msg("ejector_out was non-zero on cycle prior to commit!");
        if (ejector_out !== {NUM_EJECTORS{1'b1}}) begin
            $display("  Observed ejector_out = %016h", ejector_out);
            fail_msg("All 63 bits did not transition simultaneously on single clock edge!");
        end
        $display("[PASS] TEST 3: All 63 bits (0..62) latched simultaneously with 0 skew.");

        // Let valves expire before CRC error test
        while (ejector_out != {NUM_EJECTORS{1'b0}}) begin
            @(posedge clk_40m);
            #1;
        end

        // ---------------------------------------------------------------------
        // TEST 4: Corrupted CRC packet safely rejected
        // ---------------------------------------------------------------------
        $display("[TEST 4] Injecting bit error to verify CRC-8 rejection...");
        while (line_start_sync) begin
            @(posedge clk_40m);
            #1;
        end
        front_eject_mask = {NUM_EJECTORS{1'b1}};
        while (!line_start_sync) begin
            @(posedge clk_40m);
            #1;
        end
        front_eject_mask = {NUM_EJECTORS{1'b0}};

        // Wait ~200 cycles (inside payload bit region, well past SOF byte) and flip 1 bit
        wait_clks(200);
        if (u_dut.rx_link_data)
            force u_dut.rx_link_data = 1'b0;
        else
            force u_dut.rx_link_data = 1'b1;
        wait_clks(SERIAL_CLK_DIV);
        release u_dut.rx_link_data;

        // Wait for CRC error pulse and verify remainder of 56 us cycle has 0 firing
        while (!pkt_crc_err_pulse && !pkt_valid_pulse) begin
            @(posedge clk_40m);
            #1;
        end
        if (pkt_valid_pulse)
            fail_msg("Corrupted CRC packet was erroneously accepted!");
        if (crc_err_cnt < 1)
            fail_msg("crc_err_cnt did not increment on corrupted packet!");

        wait_clks(500);
        #1;
        if (ejector_out !== {NUM_EJECTORS{1'b0}})
            fail_msg("ejector_out fired on corrupted CRC packet!");
        $display("[PASS] TEST 4: Corrupted CRC-8 packet rejected cleanly (crc_err_cnt=%0d).", crc_err_cnt);

        // ---------------------------------------------------------------------
        // TEST 5: Back-to-back 56 us defect triggers hold valve open glitch-free
        // ---------------------------------------------------------------------
        $display("[TEST 5] Verifying back-to-back 56 us re-triggering & glitch-free hold...");
        // Cycle A: trigger ch 0 (front) + ch 5 (front) + ch 62 (rear)
        while (line_start_sync) begin
            @(posedge clk_40m);
            #1;
        end
        front_eject_mask = 63'h0000_0000_0000_0021; // bits 5 and 0
        rear_eject_mask  = 63'h4000_0000_0000_0000; // bit 62
        while (!line_start_sync) begin
            @(posedge clk_40m);
            #1;
        end
        // Prepare Cycle B (56 us later): re-trigger ONLY ch 5 & ch 62 (let ch 0 expire)
        front_eject_mask = 63'h0000_0000_0000_0020; // bit 5 only

        while (!pkt_valid_pulse) begin
            @(posedge clk_40m);
            #1;
        end
        if (ejector_out !== 63'h4000_0000_0000_0021)
            fail_msg("Initial back-to-back mask failed to fire!");

        // Enable continuous zero-drop monitor on ch 5 and ch 62
        monitor_glitch = 1'b1;

        // Wait through Cycle B commit (56 us later) and keep ch 5 & ch 62 for Cycle C too
        while (!line_start_sync) begin
            @(posedge clk_40m);
            #1;
        end
        front_eject_mask = 63'h0000_0000_0000_0020; // Cycle C re-trigger bit 5
        while (!pkt_valid_pulse) begin
            @(posedge clk_40m); // Cycle B commit
            #1;
        end

        // Wait through Cycle C commit, then clear all masks
        while (!line_start_sync) begin
            @(posedge clk_40m);
            #1;
        end
        front_eject_mask = {NUM_EJECTORS{1'b0}};
        rear_eject_mask  = {NUM_EJECTORS{1'b0}};
        while (!pkt_valid_pulse) begin
            @(posedge clk_40m); // Cycle C commit
            #1;
        end

        // Advance past Cycle A's original 48,000-clock expiry (~48,000 - 2*2240 = ~43,520 clks)
        // Wait 45,000 clocks: ch 0 must have turned OFF, while ch 5 and ch 62 MUST still be ON!
        wait_clks(45000);
        #1;
        if (ejector_out[0] !== 1'b0)
            fail_msg("Non-retriggered channel 0 did not expire on schedule!");
        if ((ejector_out[5] !== 1'b1) || (ejector_out[62] !== 1'b1))
            fail_msg("Re-triggered channels 5 / 62 dropped prematurely!");

        monitor_glitch = 1'b0;
        if ((ch5_drop_glitch != 0) || (ch62_drop_glitch != 0))
            fail_msg("Glitch detected on re-triggered ejector channels!");

        // Now wait for extended ch 5 / ch 62 timers to expire cleanly
        while (ejector_out != {NUM_EJECTORS{1'b0}}) begin
            @(posedge clk_40m);
            #1;
        end
        $display("[PASS] TEST 5: Back-to-back 56 us triggers extended hold with 0 glitches.");

        // ---------------------------------------------------------------------
        // Summary
        // ---------------------------------------------------------------------
        $display("================================================================");
        if (err_count == 0) begin
            $display(" ALL TESTS PASSED! rx_ok_cnt=%0d crc_err_cnt=%0d ack_rx_cnt=%0d",
                     rx_ok_cnt, crc_err_cnt, ack_rx_cnt);
        end else begin
            $display(" TESTBENCH FAILED with %0d error(s).", err_count);
        end
        $display("================================================================");
        $finish;
    end

endmodule
