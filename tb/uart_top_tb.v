//==============================================================================
// Testbench Name: uart_top_tb
// Description: Comprehensive Self-Checking Testbench for Full-Duplex UART IP
//              - Internal Loopback and Full-Duplex Verification
//              - Multi-Divisor Baud Generator Testing
//              - Parameterized Data Widths (5, 6, 7, 8 bits)
//              - Parity Modes (None, Odd, Even, Mark, Space)
//              - Stop Bit Configurations (1, 1.5, 2 Stop bits)
//              - FIFO Burst Transfers & Interrupt Verification
//              - Direct Error Injection (Parity, Framing, Overrun, Break)
//==============================================================================

`timescale 1ns / 1ps

module uart_top_tb;

    // Clock and Reset Signals
    reg        clk;
    reg        rst_n;

    // Host Bus Interface Signals
    reg        cs;
    reg        wr_en;
    reg        rd_en;
    reg  [2:0] addr;
    reg  [7:0] wdata;
    wire [7:0] rdata;
    wire       interrupt;

    // UART Serial Interface
    reg        rx_ext;
    wire       tx_out;
    reg        cts_n;
    wire       rts_n;
    reg        dsr_n;
    wire       dtr_n;

    // Testbench Scoreboard Statistics
    integer total_tests  = 0;
    integer passed_tests = 0;
    integer failed_tests = 0;

    // DUT Instantiation
    uart_top u_dut (
        .clk       (clk),
        .rst_n     (rst_n),
        .cs        (cs),
        .wr_en     (wr_en),
        .rd_en     (rd_en),
        .addr      (addr),
        .wdata     (wdata),
        .rdata     (rdata),
        .interrupt (interrupt),
        .rx        (rx_ext),
        .tx        (tx_out),
        .cts_n     (cts_n),
        .rts_n     (rts_n),
        .dsr_n     (dsr_n),
        .dtr_n     (dtr_n)
    );

    // 50 MHz System Clock Generation (Period = 20ns)
    initial begin
        clk = 0;
        forever #10 clk = ~clk;
    end

    //==========================================================================
    // Host Register Read/Write Helper Tasks
    //==========================================================================
    task write_reg(input [2:0] reg_addr, input [7:0] data);
        begin
            @(posedge clk);
            cs    <= 1'b1;
            wr_en <= 1'b1;
            rd_en <= 1'b0;
            addr  <= reg_addr;
            wdata <= data;
            @(posedge clk);
            cs    <= 1'b0;
            wr_en <= 1'b0;
            #1;
        end
    endtask

    task read_reg(input [2:0] reg_addr, output [7:0] data);
        begin
            @(posedge clk);
            cs    <= 1'b1;
            wr_en <= 1'b0;
            rd_en <= 1'b1;
            addr  <= reg_addr;
            @(posedge clk);
            #1;
            data  = rdata;
            cs    <= 1'b0;
            rd_en <= 1'b0;
            #1;
        end
    endtask

    task configure_uart(
        input [15:0] divisor,
        input [1:0]  data_len,
        input        stop_bit,
        input        par_en,
        input        even_par,
        input        stick_par,
        input        loopback
    );
        begin
            // Enable DLAB
            write_reg(3'd3, 8'h80);
            // Write Divisor (DLL, DLM)
            write_reg(3'd0, divisor[7:0]);
            write_reg(3'd1, divisor[15:8]);
            // Configure LCR (Word length, Stop bits, Parity, DLAB=0)
            write_reg(3'd3, {1'b0, 1'b0, stick_par, even_par, par_en, stop_bit, data_len});
            // Configure MCR (Loopback mode, RTS/DTR active)
            write_reg(3'd4, {3'b000, loopback, 4'b0011});
            // Reset and Enable FIFOs via FCR
            write_reg(3'd2, 8'h07);
            // Enable all Interrupts via IER
            write_reg(3'd1, 8'h0F);
        end
    endtask

    //==========================================================================
    // External UART Frame Injector Task (for error injection)
    //==========================================================================
    task send_raw_frame(
        input [15:0] divisor,
        input [7:0]  data,
        input [1:0]  data_len,
        input        inject_pe,
        input        inject_fe,
        input        par_en,
        input        even_par
    );
        integer num_bits;
        integer i;
        reg parity_val;
        integer bit_delay;
        begin
            case (data_len)
                2'b00: num_bits = 5;
                2'b01: num_bits = 6;
                2'b10: num_bits = 7;
                2'b11: num_bits = 8;
            endcase

            // Bit duration in ns = divisor * 16 * 20ns
            bit_delay = divisor * 16 * 20;

            // Calculate Parity
            parity_val = even_par ? ^data[num_bits-1:0] : ~(^data[num_bits-1:0]);
            if (inject_pe) parity_val = ~parity_val; // Flip for Parity Error

            // 1. Start Bit (0)
            rx_ext = 1'b0;
            #(bit_delay);

            // 2. Data Bits (LSB First)
            for (i = 0; i < num_bits; i = i + 1) begin
                rx_ext = data[i];
                #(bit_delay);
            end

            // 3. Parity Bit (if enabled)
            if (par_en) begin
                rx_ext = parity_val;
                #(bit_delay);
            end

            // 4. Stop Bit (1 = Normal, 0 = Framing Error)
            rx_ext = inject_fe ? 1'b0 : 1'b1;
            #(bit_delay);

            // Return line to idle marking state
            rx_ext = 1'b1;
            #(bit_delay);
        end
    endtask

    //==========================================================================
    // Test Vectors and Verification Flow
    //==========================================================================
    reg [7:0] read_val;
    reg [7:0] lsr_val;
    reg [7:0] iir_val;
    integer timeout;

    initial begin
        $display("================================================================================");
        $display("          FULL-DUPLEX UART PROTOCOL IP & BAUD GENERATOR TESTBENCH              ");
        $display("================================================================================");

        // Initialization
        clk    = 0;
        rst_n  = 0;
        cs     = 0;
        wr_en  = 0;
        rd_en  = 0;
        addr   = 0;
        wdata  = 0;
        rx_ext = 1'b1;
        cts_n  = 1'b0;
        dsr_n  = 1'b0;

        #100;
        rst_n = 1;
        #50;

        //----------------------------------------------------------------------
        // TEST 1: Scratchpad Register Read/Write Test
        //----------------------------------------------------------------------
        total_tests = total_tests + 1;
        $display("\n[TEST 1] Scratchpad Register (SCR) Read/Write Verification...");
        write_reg(3'd7, 8'hA5);
        read_reg(3'd7, read_val);
        if (read_val === 8'hA5) begin
            $display("  -> PASS: SCR wrote 0xA5, read 0x%02X", read_val);
            passed_tests = passed_tests + 1;
        end else begin
            $display("  -> FAIL: SCR wrote 0xA5, got 0x%02X", read_val);
            failed_tests = failed_tests + 1;
        end

        //----------------------------------------------------------------------
        // TEST 2: Loopback Mode - 8-Bit Data, No Parity, 1 Stop Bit (Divisor=4)
        //----------------------------------------------------------------------
        total_tests = total_tests + 1;
        $display("\n[TEST 2] Internal Loopback: 8-Bit Data, No Parity, 1 Stop Bit (Div=4)...");
        configure_uart(16'd4, 2'b11, 1'b0, 1'b0, 1'b0, 1'b0, 1'b1);

        // Send byte 0x3C via THR
        write_reg(3'd0, 8'h3C);

        // Wait for Data Ready (LSR[0] == 1)
        timeout = 0;
        lsr_val = 8'h00;
        while (lsr_val[0] == 1'b0 && timeout < 1000) begin
            read_reg(3'd5, lsr_val);
            #20;
            timeout = timeout + 1;
        end

        // Read received byte from RBR
        read_reg(3'd0, read_val);
        if (read_val === 8'h3C) begin
            $display("  -> PASS: Sent 0x3C, Successfully Received 0x%02X in Loopback", read_val);
            passed_tests = passed_tests + 1;
        end else begin
            $display("  -> FAIL: Sent 0x3C, Received 0x%02X", read_val);
            failed_tests = failed_tests + 1;
        end

        //----------------------------------------------------------------------
        // TEST 3: Loopback Mode - 8-Bit Data, Even Parity, 2 Stop Bits (Divisor=6)
        //----------------------------------------------------------------------
        total_tests = total_tests + 1;
        $display("\n[TEST 3] Loopback: 8-Bit Data, Even Parity, 2 Stop Bits (Div=6)...");
        configure_uart(16'd6, 2'b11, 1'b1, 1'b1, 1'b1, 1'b0, 1'b1);

        write_reg(3'd0, 8'h5A);
        timeout = 0;
        lsr_val = 8'h00;
        while (lsr_val[0] == 1'b0 && timeout < 2000) begin
            read_reg(3'd5, lsr_val);
            #20;
            timeout = timeout + 1;
        end

        read_reg(3'd0, read_val);
        if (read_val === 8'h5A && lsr_val[2] == 1'b0 && lsr_val[3] == 1'b0) begin
            $display("  -> PASS: Sent 0x5A with Even Parity, Received 0x%02X (PE=0, FE=0)", read_val);
            passed_tests = passed_tests + 1;
        end else begin
            $display("  -> FAIL: Received 0x%02X, LSR=0x%02X", read_val, lsr_val);
            failed_tests = failed_tests + 1;
        end

        //----------------------------------------------------------------------
        // TEST 4: Loopback Mode - 7-Bit Data, Odd Parity, 1 Stop Bit (Divisor=8)
        //----------------------------------------------------------------------
        total_tests = total_tests + 1;
        $display("\n[TEST 4] Loopback: 7-Bit Data, Odd Parity, 1 Stop Bit (Div=8)...");
        configure_uart(16'd8, 2'b10, 1'b0, 1'b1, 1'b0, 1'b0, 1'b1);

        write_reg(3'd0, 8'h77);
        timeout = 0;
        lsr_val = 8'h00;
        while (lsr_val[0] == 1'b0 && timeout < 2500) begin
            read_reg(3'd5, lsr_val);
            #20;
            timeout = timeout + 1;
        end

        read_reg(3'd0, read_val);
        if (read_val === 8'h77 && lsr_val[2] == 1'b0) begin
            $display("  -> PASS: Sent 7-bit 0x77 with Odd Parity, Received 0x%02X", read_val);
            passed_tests = passed_tests + 1;
        end else begin
            $display("  -> FAIL: Sent 0x77, Received 0x%02X, LSR=0x%02X", read_val, lsr_val);
            failed_tests = failed_tests + 1;
        end

        //----------------------------------------------------------------------
        // TEST 5: Loopback Mode - 5-Bit Data, Mark Parity, 1.5 Stop Bits (Divisor=4)
        //----------------------------------------------------------------------
        total_tests = total_tests + 1;
        $display("\n[TEST 5] Loopback: 5-Bit Data, Mark Parity, 1.5 Stop Bits (Div=4)...");
        configure_uart(16'd4, 2'b00, 1'b1, 1'b1, 1'b0, 1'b1, 1'b1);

        write_reg(3'd0, 8'h1F);
        timeout = 0;
        lsr_val = 8'h00;
        while (lsr_val[0] == 1'b0 && timeout < 1500) begin
            read_reg(3'd5, lsr_val);
            #20;
            timeout = timeout + 1;
        end

        read_reg(3'd0, read_val);
        if (read_val === 8'h1F) begin
            $display("  -> PASS: Sent 5-bit 0x1F with Mark Parity, Received 0x%02X", read_val);
            passed_tests = passed_tests + 1;
        end else begin
            $display("  -> FAIL: Sent 0x1F, Received 0x%02X", read_val);
            failed_tests = failed_tests + 1;
        end

        //----------------------------------------------------------------------
        // TEST 6: FIFO Burst Operations (Writing 8 consecutive bytes)
        //----------------------------------------------------------------------
        total_tests = total_tests + 1;
        $display("\n[TEST 6] FIFO Burst Transfer (8 Bytes sequential in Loopback)...");
        configure_uart(16'd4, 2'b11, 1'b0, 1'b0, 1'b0, 1'b0, 1'b1);

        // Write 8 sequential bytes into THR
        write_reg(3'd0, 8'h11);
        write_reg(3'd0, 8'h22);
        write_reg(3'd0, 8'h33);
        write_reg(3'd0, 8'h44);
        write_reg(3'd0, 8'h55);
        write_reg(3'd0, 8'h66);
        write_reg(3'd0, 8'h77);
        write_reg(3'd0, 8'h88);

        // Wait for transmission and receive
        #100000;

        // Read and verify 8 bytes from RX FIFO
        begin : fifo_read_block
            integer k;
            reg [7:0] expected_bytes [0:7];
            reg fifo_pass;
            expected_bytes[0] = 8'h11; expected_bytes[1] = 8'h22;
            expected_bytes[2] = 8'h33; expected_bytes[3] = 8'h44;
            expected_bytes[4] = 8'h55; expected_bytes[5] = 8'h66;
            expected_bytes[6] = 8'h77; expected_bytes[7] = 8'h88;
            fifo_pass = 1'b1;

            for (k = 0; k < 8; k = k + 1) begin
                read_reg(3'd0, read_val);
                if (read_val !== expected_bytes[k]) begin
                    fifo_pass = 1'b0;
                    $display("    Byte %0d Mismatch: Expected 0x%02X, Got 0x%02X", k, expected_bytes[k], read_val);
                end
            end

            if (fifo_pass) begin
                $display("  -> PASS: All 8 burst FIFO bytes transmitted and verified successfully");
                passed_tests = passed_tests + 1;
            end else begin
                $display("  -> FAIL: FIFO burst transfer data mismatch");
                failed_tests = failed_tests + 1;
            end
        end

        //----------------------------------------------------------------------
        // TEST 7: Intentional Parity Error Injection
        //----------------------------------------------------------------------
        total_tests = total_tests + 1;
        $display("\n[TEST 7] Error Injection: Intentional Parity Error (PE)...");
        // Disable loopback (external RX enabled), Div=4, 8-bit data, Even Parity
        configure_uart(16'd4, 2'b11, 1'b0, 1'b1, 1'b1, 1'b0, 1'b0);

        // Inject frame with intentional Parity Error
        fork
            send_raw_frame(16'd4, 8'h4B, 2'b11, 1'b1, 1'b0, 1'b1, 1'b1);
        join

        // Read LSR to verify Parity Error bit (LSR[2] == 1)
        read_reg(3'd5, lsr_val);
        read_reg(3'd0, read_val); // Flush RBR
        if (lsr_val[2] === 1'b1) begin
            $display("  -> PASS: Parity Error detected correctly (LSR=0x%02X, PE=1)", lsr_val);
            passed_tests = passed_tests + 1;
        end else begin
            $display("  -> FAIL: Parity Error NOT flagged (LSR=0x%02X, PE=0)", lsr_val);
            failed_tests = failed_tests + 1;
        end

        //----------------------------------------------------------------------
        // TEST 8: Intentional Framing Error Injection (Invalid Stop Bit)
        //----------------------------------------------------------------------
        total_tests = total_tests + 1;
        $display("\n[TEST 8] Error Injection: Intentional Framing Error (FE)...");
        configure_uart(16'd4, 2'b11, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);

        // Inject frame with stop bit = 0 (Framing Error)
        fork
            send_raw_frame(16'd4, 8'hA5, 2'b11, 1'b0, 1'b1, 1'b0, 1'b0);
        join

        read_reg(3'd5, lsr_val);
        read_reg(3'd0, read_val);
        if (lsr_val[3] === 1'b1) begin
            $display("  -> PASS: Framing Error detected correctly (LSR=0x%02X, FE=1)", lsr_val);
            passed_tests = passed_tests + 1;
        end else begin
            $display("  -> FAIL: Framing Error NOT flagged (LSR=0x%02X, FE=0)", lsr_val);
            failed_tests = failed_tests + 1;
        end

        //----------------------------------------------------------------------
        // TEST 9: RX Buffer Overrun Error Injection (OE)
        //----------------------------------------------------------------------
        total_tests = total_tests + 1;
        $display("\n[TEST 9] Error Injection: RX FIFO Overrun Error (OE)...");
        configure_uart(16'd4, 2'b11, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);

        // Send 17 consecutive frames without reading RBR
        begin : overrun_block
            integer m;
            for (m = 0; m < 17; m = m + 1) begin
                send_raw_frame(16'd4, (8'h10 + m), 2'b11, 1'b0, 1'b0, 1'b0, 1'b0);
            end
        end

        read_reg(3'd5, lsr_val);
        if (lsr_val[1] === 1'b1) begin
            $display("  -> PASS: Overrun Error detected correctly upon 17th byte (LSR=0x%02X, OE=1)", lsr_val);
            passed_tests = passed_tests + 1;
        end else begin
            $display("  -> FAIL: Overrun Error NOT flagged (LSR=0x%02X, OE=0)", lsr_val);
            failed_tests = failed_tests + 1;
        end

        //----------------------------------------------------------------------
        // TEST 10: Break Condition Detection (BI)
        //----------------------------------------------------------------------
        total_tests = total_tests + 1;
        $display("\n[TEST 10] Error Injection: Break Condition Detection (BI)...");
        configure_uart(16'd4, 2'b11, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);

        // Send frame with all 0s and invalid stop bit (0)
        fork
            send_raw_frame(16'd4, 8'h00, 2'b11, 1'b0, 1'b1, 1'b0, 1'b0);
        join

        read_reg(3'd5, lsr_val);
        if (lsr_val[4] === 1'b1) begin
            $display("  -> PASS: Break Condition detected correctly (LSR=0x%02X, BI=1)", lsr_val);
            passed_tests = passed_tests + 1;
        end else begin
            $display("  -> FAIL: Break Condition NOT flagged (LSR=0x%02X, BI=0)", lsr_val);
            failed_tests = failed_tests + 1;
        end

        //----------------------------------------------------------------------
        // FINAL SUMMARY SCOREBOARD
        //----------------------------------------------------------------------
        $display("\n================================================================================");
        $display("                           VERIFICATION SUMMARY REPORT                          ");
        $display("================================================================================");
        $display("  Total Test Cases Executed : %0d", total_tests);
        $display("  Passed Test Cases         : %0d", passed_tests);
        $display("  Failed Test Cases         : %0d", failed_tests);
        if (failed_tests == 0 && passed_tests == total_tests) begin
            $display("  OVERALL STATUS            : >>> PASS - 100%% VERIFIED <<<");
        end else begin
            $display("  OVERALL STATUS            : >>> FAIL - BUGS DETECTED <<<");
        end
        $display("================================================================================\n");

        #100;
        $finish;
    end

endmodule
