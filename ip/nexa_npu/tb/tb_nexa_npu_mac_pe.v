//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_npu_mac_pe.v
//  Module      : tb_nexa_npu_mac_pe
//  Description : Self-checking testbench for nexa_npu_mac_pe.
//  Clock/Reset : 100 MHz clock, active-low reset
//  Version     : 1.0
//  Notes       : Every dot product is also computed in the testbench; the
//                results are matched in order and the latency (3 clocks from
//                the last pair to done_o) is checked for every result.
//                T1 directed corner cases (1-element sums, -128 * -128,
//                long sums), T2 random dot products back to back,
//                T3 random dot products with gaps and junk on first/last while
//                valid = 0, T4 reset in the middle of a dot product.
//                Last line printed: TB RESULT: PASS or TB RESULT: FAIL.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_npu_mac_pe;

    parameter N_RANDOM = 300;
    parameter SEED     = 7;
    localparam MAXOPS  = 2000;
    localparam LATENCY = 3;

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    reg                valid = 1'b0, first = 1'b0, last = 1'b0;
    reg  signed [7:0]  a = 8'sd0, w = 8'sd0;
    wire signed [31:0] acc;
    wire               done;

    nexa_npu_mac_pe #(.DATA_W(8), .ACC_W(32)) dut (
        .clk(clk), .rst_n(rst_n),
        .valid_i(valid), .first_i(first), .last_i(last),
        .a_i(a), .w_i(w),
        .acc_o(acc), .done_o(done)
    );

    //--------------------------------------------------------------------------
    // bookkeeping
    //--------------------------------------------------------------------------
    integer errors = 0;
    integer checks = 0;
    integer rseed  = SEED;
    integer cyc    = 0;
    always @(posedge clk) cyc <= cyc + 1;

    integer exp_n = 0;                         // results expected so far
    integer got_n = 0;                         // results seen
    reg signed [31:0] exp_val [0:MAXOPS-1];
    integer           exp_cyc [0:MAXOPS-1];    // cycle the last pair was driven

    // result monitor
    always @(posedge clk) begin
        if (rst_n && done) begin
            checks = checks + 2;
            if (got_n >= exp_n) begin
                errors = errors + 1;
                $display("[%0t] FAIL: done_o without a pending dot product", $time);
            end else begin
                if (acc !== exp_val[got_n]) begin
                    errors = errors + 1;
                    $display("[%0t] FAIL result %0d: got %0d expected %0d", $time, got_n, acc, exp_val[got_n]);
                end
                if ((cyc - exp_cyc[got_n]) != LATENCY) begin
                    errors = errors + 1;
                    $display("[%0t] FAIL result %0d: latency %0d expected %0d", $time, got_n,
                             cyc - exp_cyc[got_n], LATENCY);
                end
            end
            got_n = got_n + 1;
        end
    end

    //--------------------------------------------------------------------------
    // stimulus helpers
    //--------------------------------------------------------------------------
    function integer rnd_range;                // 0 .. n-1
        input integer n;
        integer r;
        begin r = $random(rseed); if (r < 0) r = -r; rnd_range = r % n; end
    endfunction

    function signed [7:0] rnd_val;             // random with extra weight on corner values
        input integer dummy;
        integer k;
        begin
            k = rnd_range(12);
            case (k)
                0:       rnd_val = -8'sd128;
                1:       rnd_val =  8'sd127;
                2:       rnd_val = -8'sd1;
                3:       rnd_val =  8'sd0;
                4:       rnd_val =  8'sd1;
                default: rnd_val = $random(rseed);
            endcase
        end
    endfunction

    task idle;                                 // n cycles with valid = 0 and junk on the rest
        input integer n;
        integer k;
        begin
            for (k = 0; k < n; k = k + 1) begin
                @(posedge clk); #1;
                valid = 1'b0;
                first = $random(rseed);
                last  = $random(rseed);
                a     = $random(rseed);
                w     = $random(rseed);
            end
        end
    endtask

    // send one dot product of len pairs. kind: 0 random values, 1 all (-128,-128),
    // 2 all (127,-128). gap_pct: chance of 1..3 idle cycles before each pair.
    task send_dot;
        input integer len;
        input integer kind;
        input integer gap_pct;
        integer i;
        reg signed [31:0] sum;
        reg signed [7:0]  av, wv;
        begin
            sum = 0;
            for (i = 0; i < len; i = i + 1) begin
                if (rnd_range(100) < gap_pct) idle(1 + rnd_range(3));
                case (kind)
                    1:       begin av = -8'sd128; wv = -8'sd128; end
                    2:       begin av =  8'sd127; wv = -8'sd128; end
                    default: begin av = rnd_val(0); wv = rnd_val(0); end
                endcase
                @(posedge clk); #1;
                valid = 1'b1;
                first = (i == 0);
                last  = (i == len - 1);
                a     = av;
                w     = wv;
                sum   = sum + av * wv;
                if (i == len - 1) begin
                    exp_val[exp_n] = sum;
                    exp_cyc[exp_n] = cyc;
                    exp_n = exp_n + 1;
                end
            end
        end
    endtask

    task stop_inputs;
        begin
            @(posedge clk); #1;
            valid = 1'b0; first = 1'b0; last = 1'b0;
        end
    endtask

    //--------------------------------------------------------------------------
    // watchdog
    //--------------------------------------------------------------------------
    initial begin
        #20000000;
        $display("TB RESULT: FAIL (timeout)");
        $finish;
    end

    //--------------------------------------------------------------------------
    // sequence
    //--------------------------------------------------------------------------
    integer n;
    initial begin
        repeat (5) @(posedge clk);
        #1 rst_n = 1'b1;
        repeat (3) @(posedge clk);
        checks = checks + 1;
        if (done !== 1'b0) begin errors = errors + 1; $display("FAIL: done_o after reset"); end

        // ---- T1: directed corner cases -----------------------------------------
        $display("T1 directed");
        send_dot(1,    1, 0);                  // 1 element: (-128)*(-128) = 16384
        send_dot(1,    2, 0);                  // 127 * -128 = -16256
        send_dot(2,    0, 0);
        send_dot(9,    0, 0);                  // a 3x3 window
        send_dot(1000, 1, 0);                  // 1000 * 16384 = 16384000
        send_dot(1000, 2, 0);                  // most negative sum per pair
        send_dot(1,    0, 0);
        stop_inputs;
        repeat (6) @(posedge clk);

        // ---- T2: random dot products, back to back ---------------------------------
        $display("T2 random back to back (%0d)", N_RANDOM);
        for (n = 0; n < N_RANDOM; n = n + 1)
            send_dot(1 + rnd_range(40), 0, 0);
        stop_inputs;
        repeat (6) @(posedge clk);

        // ---- T3: random with gaps and junk while valid = 0 -------------------------
        $display("T3 random with gaps (%0d)", N_RANDOM);
        for (n = 0; n < N_RANDOM; n = n + 1) begin
            send_dot(1 + rnd_range(30), 0, 40);
            if (rnd_range(3) == 0) idle(1 + rnd_range(5));
        end
        stop_inputs;
        repeat (6) @(posedge clk);

        // ---- T4: reset in the middle of a dot product ------------------------------
        $display("T4 reset mid dot product");
        // 5 pairs of a dot product that is never finished
        for (n = 0; n < 5; n = n + 1) begin
            @(posedge clk); #1;
            valid = 1'b1; first = (n == 0); last = 1'b0;
            a = 8'sd100; w = 8'sd100;
        end
        @(posedge clk); #1 rst_n = 1'b0;
        valid = 1'b0; first = 1'b0; last = 1'b0;
        repeat (3) @(posedge clk);
        #1 rst_n = 1'b1;
        repeat (3) @(posedge clk);
        checks = checks + 1;
        if (done !== 1'b0) begin errors = errors + 1; $display("FAIL: done_o after mid-op reset"); end
        send_dot(7, 0, 0);                     // must not see the old partial sum
        send_dot(3, 0, 20);
        stop_inputs;
        repeat (10) @(posedge clk);

        // ---- summary ------------------------------------------------------------------
        checks = checks + 1;
        if (got_n !== exp_n) begin
            errors = errors + 1;
            $display("FAIL: %0d results seen, %0d expected", got_n, exp_n);
        end
        $display("----------------------------------------------");
        $display(" dot products : %0d   checks : %0d   errors : %0d", exp_n, checks, errors);
        if (errors == 0) $display("TB RESULT: PASS - nexa_npu_mac_pe");
        else             $display("TB RESULT: FAIL - nexa_npu_mac_pe");
        $finish;
    end

endmodule
