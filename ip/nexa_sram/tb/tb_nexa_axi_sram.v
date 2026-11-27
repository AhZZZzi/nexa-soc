
`timescale 1ns/1ps

module tb_nexa_sram;

    // =====================================================
    // PARAMETERS
    // =====================================================

    parameter DATA_W    = 32;
    parameter ADDR_BITS = 15;
    parameter DEPTH     = 1 << ADDR_BITS;

    // =====================================================
    // SRAM SIGNALS
    // =====================================================

    reg clk;
    reg en;
    reg [DATA_W/8-1:0] we;
    reg [ADDR_BITS-1:0] addr;
    reg [DATA_W-1:0] wdata;
    wire [DATA_W-1:0] rdata;

    // =====================================================
    // BOOT MEMORY
    // =====================================================

    reg [31:0] boot_mem [0:DEPTH-1];

    reg [31:0] read_data;

    integer i;
    integer boot_words;
    integer errors;
    integer file_handle;

    reg [1023:0] boot_file;

    // =====================================================
    // DUT
    // =====================================================

    nexa_mem_1rw #(
        .DATA_W(DATA_W),
        .ADDR_BITS(ADDR_BITS),
        .INIT_FILE(""),
        .READ_ONLY(0)
    ) dut (
        .clk   (clk),
        .en    (en),
        .we    (we),
        .addr  (addr),
        .wdata (wdata),
        .rdata (rdata)
    );

    // =====================================================
    // CLOCK GENERATION
    // Period = 10 ns
    // =====================================================

    initial begin
        clk = 1'b0;
        forever #5 clk = ~clk;
    end

    // =====================================================
    // WRITE ONE WORD TO SRAM
    // =====================================================

    task write_word;
        input [ADDR_BITS-1:0] write_addr;
        input [31:0] write_data;

        begin
            @(negedge clk);

            en    = 1'b1;
            we    = 4'b1111;
            addr  = write_addr;
            wdata = write_data;

            @(posedge clk);
            #1;
        end
    endtask

    // =====================================================
    // READ ONE WORD FROM SRAM
    // =====================================================

    task read_word;
        input [ADDR_BITS-1:0] read_addr;
        output [31:0] read_value;

        begin
            @(negedge clk);

            en    = 1'b1;
            we    = 4'b0000;
            addr  = read_addr;
            wdata = 32'b0;

            // SRAM captures address at rising edge
            @(posedge clk);
            #1;

            read_value = rdata;
        end
    endtask

    // =====================================================
    // MAIN TEST
    // =====================================================

    initial begin

        // -------------------------------------------------
        // Initialize signals
        // -------------------------------------------------

        en         = 1'b0;
        we         = 4'b0000;
        addr       = {ADDR_BITS{1'b0}};
        wdata      = 32'b0;

        read_data  = 32'b0;

        errors     = 0;
        boot_words = 0;

        // -------------------------------------------------
        // Select boot.hex path
        // -------------------------------------------------

        if (!$value$plusargs("BOOT_HEX=%s", boot_file)) begin
            boot_file = "test_bus.hex";
        end

        // -------------------------------------------------
        // Check file existence
        // -------------------------------------------------

        file_handle = $fopen(boot_file, "r");

        if (file_handle == 0) begin
            $display("");
            $display("ERROR: Cannot open firmware file: %0s",
                     boot_file);
            $finish;
        end

        $fclose(file_handle);

        // -------------------------------------------------
        // Load firmware
        // -------------------------------------------------

        $display("");
        $display("======================================");
        $display("       NEXA SRAM BOOT.HEX TEST");
        $display("======================================");

        $display("Firmware file: %0s", boot_file);

        $readmemh(boot_file, boot_mem);

        // Count valid words.
        // The firmware file is expected to contain
        // consecutive 32-bit hexadecimal words.

        for (i = 0; i < DEPTH; i = i + 1) begin

            if ((^boot_mem[i]) !== 1'bx) begin
                boot_words = boot_words + 1;
            end
            else begin
                // Stop at the first unused memory entry.
                i = DEPTH;
            end

        end

        $display("Firmware words: %0d", boot_words);

        if (boot_words == 0) begin
            $display("ERROR: No valid firmware data found.");
            $finish;
        end

        // -------------------------------------------------
        // PHASE 1: WRITE FIRMWARE
        // -------------------------------------------------

        $display("");
        $display("--------------------------------------");
        $display("[1] WRITE FIRMWARE TO SRAM");
        $display("--------------------------------------");

        for (i = 0; i < boot_words; i = i + 1) begin

            write_word(i, boot_mem[i]);

        end

        $display("Write completed: %0d words", boot_words);

        // -------------------------------------------------
        // PHASE 2: READ BACK AND VERIFY
        // -------------------------------------------------

        $display("");
        $display("--------------------------------------");
        $display("[2] READ BACK AND VERIFY");
        $display("--------------------------------------");

        for (i = 0; i < boot_words; i = i + 1) begin

            read_word(i, read_data);

            if (read_data !== boot_mem[i]) begin

                errors = errors + 1;

                $display(
                    "FAIL: Addr=%h Expected=%h Actual=%h",
                    i,
                    boot_mem[i],
                    read_data
                );

            end

        end

        // -------------------------------------------------
        // PHASE 3: FINAL RESULT
        // -------------------------------------------------

        $display("");
        $display("======================================");
        $display("             TEST RESULT");
        $display("======================================");

        $display("Total firmware words : %0d", boot_words);
        $display("Total errors         : %0d", errors);

        if (errors == 0) begin

            $display("");
            $display("PASS: All %0d words verified successfully.",
                     boot_words);

        end
        else begin

            $display("");
            $display("FAIL: SRAM verification failed.");

        end

        $display("======================================");

        // -------------------------------------------------
        // Stop SRAM activity
        // -------------------------------------------------

        @(negedge clk);

        en    = 1'b0;
        we    = 4'b0000;
        addr  = 0;
        wdata = 0;

        #20;

        $finish;

    end

endmodule
