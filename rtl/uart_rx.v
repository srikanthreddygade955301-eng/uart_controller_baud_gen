//==============================================================================
// Module Name: uart_rx
// Description: Full-Duplex UART Receiver Module with 16x Oversampling
//              - Metastability filter with 2-stage input synchronizer
//              - Robust 3-sample majority voting filter (samples at ticks 7, 8, 9)
//              - Configurable word length (5, 6, 7, 8 bits)
//              - Full error detection:
//                  * Framing Error (FE) - Stop bit sampled as 0
//                  * Parity Error (PE) - Odd, Even, Mark, Space check
//                  * Break Indicator (BI) - Continuous 0 frame condition
//==============================================================================

`timescale 1ns / 1ps

module uart_rx (
    input  wire        clk,          // System clock
    input  wire        rst_n,        // Active-low reset
    input  wire        baud_tick,    // 16x oversampling baud rate tick
    input  wire        rx,           // Raw serial input line
    input  wire [1:0]  data_bits,    // 00=5 bits, 01=6 bits, 10=7 bits, 11=8 bits
    input  wire        stop_bits,    // 0=1 stop bit, 1=2 stop bits
    input  wire        parity_en,    // 1=Enable parity check
    input  wire [1:0]  parity_type,  // 00=Odd, 01=Even, 10=Mark (1), 11=Space (0)
    output reg  [7:0]  rx_data,      // Received formatted data byte
    output reg         rx_done,      // Single-cycle received data strobe
    output reg         rx_busy,      // Receiver busy status
    output reg         parity_err,   // Parity error flag for received byte
    output reg         framing_err,  // Framing error flag for received byte
    output reg         break_cond    // Break condition detected flag
);

    // State definitions
    localparam STATE_IDLE   = 3'd0;
    localparam STATE_START  = 3'd1;
    localparam STATE_DATA   = 3'd2;
    localparam STATE_PARITY = 3'd3;
    localparam STATE_STOP   = 3'd4;

    reg [2:0] state;
    reg [5:0] tick_count;
    reg [2:0] bit_index;
    reg [7:0] shift_reg;

    // 2-stage synchronizer for rx input
    reg rx_sync1;
    reg rx_sync2;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_sync1 <= 1'b1;
            rx_sync2 <= 1'b1;
        end else begin
            rx_sync1 <= rx;
            rx_sync2 <= rx_sync1;
        end
    end

    // 3-Sample Majority Voting Filter Registers
    reg sample_7;
    reg sample_8;
    reg sample_9;
    wire voted_sample = (sample_7 & sample_8) | (sample_8 & sample_9) | (sample_7 & sample_9);

    // Determine max bit index from data_bits
    reg [2:0] num_data_bits;
    always @(*) begin
        case (data_bits)
            2'b00: num_data_bits = 3'd4; // 5 bits (0..4)
            2'b01: num_data_bits = 3'd5; // 6 bits (0..5)
            2'b10: num_data_bits = 3'd6; // 7 bits (0..6)
            2'b11: num_data_bits = 3'd7; // 8 bits (0..7)
        endcase
    end

    // Parity calculation on received data
    wire p_5bit = ^shift_reg[4:0];
    wire p_6bit = ^shift_reg[5:0];
    wire p_7bit = ^shift_reg[6:0];
    wire p_8bit = ^shift_reg[7:0];

    reg p_even;
    always @(*) begin
        case (data_bits)
            2'b00: p_even = p_5bit;
            2'b01: p_even = p_6bit;
            2'b10: p_even = p_7bit;
            2'b11: p_even = p_8bit;
        endcase
    end

    reg exp_parity;
    always @(*) begin
        case (parity_type)
            2'b00: exp_parity = ~p_even; // Odd
            2'b01: exp_parity =  p_even; // Even
            2'b10: exp_parity =  1'b1;   // Mark
            2'b11: exp_parity =  1'b0;   // Space
        endcase
    end

    reg rcvd_parity_bit;

    // Receiver FSM
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state           <= STATE_IDLE;
            tick_count      <= 6'd0;
            bit_index       <= 3'd0;
            shift_reg       <= 8'd0;
            rx_data         <= 8'd0;
            rx_done         <= 1'b0;
            rx_busy         <= 1'b0;
            parity_err      <= 1'b0;
            framing_err     <= 1'b0;
            break_cond      <= 1'b0;
            sample_7        <= 1'b1;
            sample_8        <= 1'b1;
            sample_9        <= 1'b1;
            rcvd_parity_bit <= 1'b0;
        end else begin
            rx_done <= 1'b0; // Default pulse low

            case (state)
                STATE_IDLE: begin
                    rx_busy    <= 1'b0;
                    tick_count <= 6'd0;
                    bit_index  <= 3'd0;

                    // Detect start bit falling edge
                    if (rx_sync2 == 1'b0) begin
                        state      <= STATE_START;
                        rx_busy    <= 1'b1;
                        tick_count <= 6'd0;
                    end
                end

                STATE_START: begin
                    rx_busy <= 1'b1;
                    if (baud_tick) begin
                        if (tick_count == 6'd7)  sample_7 <= rx_sync2;
                        if (tick_count == 6'd8)  sample_8 <= rx_sync2;
                        if (tick_count == 6'd9)  sample_9 <= rx_sync2;

                        if (tick_count == 6'd15) begin
                            tick_count <= 6'd0;
                            // Check majority voted start bit
                            if (voted_sample == 1'b0) begin
                                // Valid start bit confirmed
                                state     <= STATE_DATA;
                                bit_index <= 3'd0;
                                shift_reg <= 8'd0;
                            end else begin
                                // Glitch / False start bit -> return to IDLE
                                state <= STATE_IDLE;
                            end
                        end else begin
                            tick_count <= tick_count + 6'd1;
                        end
                    end
                end

                STATE_DATA: begin
                    rx_busy <= 1'b1;
                    if (baud_tick) begin
                        if (tick_count == 6'd7)  sample_7 <= rx_sync2;
                        if (tick_count == 6'd8)  sample_8 <= rx_sync2;
                        if (tick_count == 6'd9)  sample_9 <= rx_sync2;

                        if (tick_count == 6'd15) begin
                            tick_count <= 6'd0;
                            shift_reg[bit_index] <= voted_sample;

                            if (bit_index == num_data_bits) begin
                                if (parity_en) begin
                                    state <= STATE_PARITY;
                                end else begin
                                    state <= STATE_STOP;
                                end
                            end else begin
                                bit_index <= bit_index + 3'd1;
                            end
                        end else begin
                            tick_count <= tick_count + 6'd1;
                        end
                    end
                end

                STATE_PARITY: begin
                    rx_busy <= 1'b1;
                    if (baud_tick) begin
                        if (tick_count == 6'd7)  sample_7 <= rx_sync2;
                        if (tick_count == 6'd8)  sample_8 <= rx_sync2;
                        if (tick_count == 6'd9)  sample_9 <= rx_sync2;

                        if (tick_count == 6'd15) begin
                            tick_count      <= 6'd0;
                            rcvd_parity_bit <= voted_sample;
                            state           <= STATE_STOP;
                        end else begin
                            tick_count <= tick_count + 6'd1;
                        end
                    end
                end

                STATE_STOP: begin
                    rx_busy <= 1'b1;
                    if (baud_tick) begin
                        if (tick_count == 6'd7)  sample_7 <= rx_sync2;
                        if (tick_count == 6'd8)  sample_8 <= rx_sync2;
                        if (tick_count == 6'd9)  sample_9 <= rx_sync2;

                        if (tick_count == 6'd15) begin
                            tick_count <= 6'd0;
                            state      <= STATE_IDLE;
                            rx_busy    <= 1'b0;

                            // Check framing error (Stop bit must be 1)
                            if (voted_sample == 1'b0) begin
                                framing_err <= 1'b1;
                            end else begin
                                framing_err <= 1'b0;
                            end

                            // Check parity error
                            if (parity_en && (rcvd_parity_bit != exp_parity)) begin
                                parity_err <= 1'b1;
                            end else begin
                                parity_err <= 1'b0;
                            end

                            // Check Break condition (all 0s across frame with framing error)
                            if (shift_reg == 8'd0 && voted_sample == 1'b0 && (!parity_en || rcvd_parity_bit == 1'b0)) begin
                                break_cond <= 1'b1;
                            end else begin
                                break_cond <= 1'b0;
                            end

                            // Format output data byte
                            case (data_bits)
                                2'b00: rx_data <= {3'b000, shift_reg[4:0]};
                                2'b01: rx_data <= {2'b00,  shift_reg[5:0]};
                                2'b10: rx_data <= {1'b0,   shift_reg[6:0]};
                                2'b11: rx_data <= shift_reg;
                            endcase

                            rx_done <= 1'b1; // Output completion strobe
                        end else begin
                            tick_count <= tick_count + 6'd1;
                        end
                    end
                end

                default: begin
                    state   <= STATE_IDLE;
                    rx_busy <= 1'b0;
                end
            endcase
        end
    end

endmodule
