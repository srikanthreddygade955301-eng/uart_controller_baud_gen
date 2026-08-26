//==============================================================================
// Module Name: uart_baud_gen
// Description: 16x Oversampling Programmable Baud Rate Generator
//              Generates a single-cycle tick pulse at 16x the target baud rate.
//              Baud Frequency = Clock_Freq / (16 * Divisor)
//              Divisor = Clock_Freq / (16 * Baud_Rate)
//==============================================================================

`timescale 1ns / 1ps

module uart_baud_gen (
    input  wire        clk,        // System Clock
    input  wire        rst_n,      // Active-low Synchronous/Asynchronous Reset
    input  wire        enable,     // Baud Generator Enable
    input  wire [15:0] divisor,    // 16-bit Divisor Latch (DLM, DLL)
    output reg         baud_tick   // 16x Baud Rate Oversampling Tick (1 cycle pulse)
);

    reg [15:0] counter;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            counter   <= 16'd0;
            baud_tick <= 1'b0;
        end else if (!enable || divisor == 16'd0) begin
            counter   <= 16'd0;
            baud_tick <= 1'b0;
        end else if (counter >= (divisor - 16'd1)) begin
            counter   <= 16'd0;
            baud_tick <= 1'b1;
        end else begin
            counter   <= counter + 16'd1;
            baud_tick <= 1'b0;
        end
    end

endmodule
