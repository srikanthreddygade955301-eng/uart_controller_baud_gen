//==============================================================================
// Module Name: uart_tx
// Description: Fully Parameterized Full-Duplex UART Transmitter Module
//              - 16x oversampling clock synchronization
//              - Configurable word length (5, 6, 7, 8 bits)
//              - Configurable parity (None, Odd, Even, Mark, Space)
//              - Configurable stop bits (1, 1.5, 2 stop bits)
//              - Break generation support (Forces TX low on break_ctrl)
//==============================================================================

`timescale 1ns / 1ps

module uart_tx (
    input  wire        clk,          // System clock
    input  wire        rst_n,        // Active-low reset
    input  wire        baud_tick,    // 16x oversampling baud rate tick
    input  wire [7:0]  tx_data,      // Byte to transmit
    input  wire        tx_start,     // Strobe to initiate transmission
    input  wire [1:0]  data_bits,    // 00=5 bits, 01=6 bits, 10=7 bits, 11=8 bits
    input  wire        stop_bits,    // 0=1 stop bit, 1=2 stop bits (1.5 for 5-bit data)
    input  wire        parity_en,    // 1=Enable parity generation
    input  wire [1:0]  parity_type,  // 00=Odd, 01=Even, 10=Mark (1), 11=Space (0)
    input  wire        break_ctrl,   // 1=Force TX line to 0 (Break condition)
    output reg         tx,           // Serial output line
    output reg         tx_busy,      // Transmitter busy status
    output reg         tx_done       // Single-cycle completion pulse
);

    // State definitions
    localparam STATE_IDLE   = 3'd0;
    localparam STATE_START  = 3'd1;
    localparam STATE_DATA   = 3'd2;
    localparam STATE_PARITY = 3'd3;
    localparam STATE_STOP   = 3'd4;

    reg [2:0] state;
    reg [5:0] tick_count;    // Counts 16x oversampling ticks (0 to 31)
    reg [2:0] bit_index;     // Data bit counter (0 to 7)
    reg [7:0] shift_reg;     // Shift register for data
    reg       calc_parity;   // Calculated parity bit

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

    // Determine stop bit ticks
    // 1 stop bit = 16 ticks (0..15)
    // 1.5 stop bits = 24 ticks (0..23) for 5 data bits
    // 2 stop bits = 32 ticks (0..31) for 6, 7, 8 data bits
    reg [5:0] stop_ticks;
    always @(*) begin
        if (!stop_bits) begin
            stop_ticks = 6'd15; // 1 stop bit
        end else if (data_bits == 2'b00) begin
            stop_ticks = 6'd23; // 1.5 stop bits for 5-bit word
        end else begin
            stop_ticks = 6'd31; // 2 stop bits
        end
    end

    // Parity calculation helper
    wire p_5bit = ^tx_data[4:0];
    wire p_6bit = ^tx_data[5:0];
    wire p_7bit = ^tx_data[6:0];
    wire p_8bit = ^tx_data[7:0];

    reg p_even;
    always @(*) begin
        case (data_bits)
            2'b00: p_even = p_5bit;
            2'b01: p_even = p_6bit;
            2'b10: p_even = p_7bit;
            2'b11: p_even = p_8bit;
        endcase
    end

    // Transmitter FSM
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= STATE_IDLE;
            tx          <= 1'b1;
            tx_busy     <= 1'b0;
            tx_done     <= 1'b0;
            tick_count  <= 6'd0;
            bit_index   <= 3'd0;
            shift_reg   <= 8'd0;
            calc_parity <= 1'b0;
        end else begin
            tx_done <= 1'b0; // Default strobe low

            // Break Control overrides TX line to spacing (logic 0)
            if (break_ctrl) begin
                tx <= 1'b0;
            end

            case (state)
                STATE_IDLE: begin
                    if (!break_ctrl) begin
                        tx <= 1'b1;
                    end
                    tx_busy    <= 1'b0;
                    tick_count <= 6'd0;
                    bit_index  <= 3'd0;

                    if (tx_start && !break_ctrl) begin
                        shift_reg  <= tx_data;
                        tx_busy    <= 1'b1;
                        state      <= STATE_START;
                        tx         <= 1'b0; // Start bit
                        tick_count <= 6'd0;

                        // Calculate parity bit based on selected mode
                        case (parity_type)
                            2'b00: calc_parity <= ~p_even; // Odd Parity
                            2'b01: calc_parity <=  p_even; // Even Parity
                            2'b10: calc_parity <=  1'b1;   // Mark Parity (Always 1)
                            2'b11: calc_parity <=  1'b0;   // Space Parity (Always 0)
                        endcase
                    end
                end

                STATE_START: begin
                    if (!break_ctrl) tx <= 1'b0;
                    tx_busy <= 1'b1;

                    if (baud_tick) begin
                        if (tick_count == 6'd15) begin
                            tick_count <= 6'd0;
                            state      <= STATE_DATA;
                            bit_index  <= 3'd0;
                            if (!break_ctrl) tx <= shift_reg[0]; // Output LSB
                        end else begin
                            tick_count <= tick_count + 6'd1;
                        end
                    end
                end

                STATE_DATA: begin
                    if (!break_ctrl) tx <= shift_reg[0];
                    tx_busy <= 1'b1;

                    if (baud_tick) begin
                        if (tick_count == 6'd15) begin
                            tick_count <= 6'd0;
                            if (bit_index == num_data_bits) begin
                                if (parity_en) begin
                                    state <= STATE_PARITY;
                                    if (!break_ctrl) tx <= calc_parity;
                                end else begin
                                    state <= STATE_STOP;
                                    if (!break_ctrl) tx <= 1'b1; // Stop bit
                                end
                            end else begin
                                bit_index <= bit_index + 3'd1;
                                shift_reg <= {1'b0, shift_reg[7:1]};
                                if (!break_ctrl) tx <= shift_reg[1];
                            end
                        end else begin
                            tick_count <= tick_count + 6'd1;
                        end
                    end
                end

                STATE_PARITY: begin
                    if (!break_ctrl) tx <= calc_parity;
                    tx_busy <= 1'b1;

                    if (baud_tick) begin
                        if (tick_count == 6'd15) begin
                            tick_count <= 6'd0;
                            state      <= STATE_STOP;
                            if (!break_ctrl) tx <= 1'b1; // Stop bit
                        end else begin
                            tick_count <= tick_count + 6'd1;
                        end
                    end
                end

                STATE_STOP: begin
                    if (!break_ctrl) tx <= 1'b1;
                    tx_busy <= 1'b1;

                    if (baud_tick) begin
                        if (tick_count >= stop_ticks) begin
                            tick_count <= 6'd0;
                            state      <= STATE_IDLE;
                            tx_busy    <= 1'b0;
                            tx_done    <= 1'b1; // Pulse done
                        end else begin
                            tick_count <= tick_count + 6'd1;
                        end
                    end
                end

                default: begin
                    state   <= STATE_IDLE;
                    tx      <= 1'b1;
                    tx_busy <= 1'b0;
                end
            endcase
        end
    end

endmodule
