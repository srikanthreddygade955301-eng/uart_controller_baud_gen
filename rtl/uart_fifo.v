//==============================================================================
// Module Name: uart_fifo
// Description: 16-Entry Synchronous Circular Buffer FIFO for UART TX/RX
//              Parameterized Data Width (supports data + error tags)
//              Includes Status Flags, Fill Counter, Flush & Overrun Detection
//==============================================================================

`timescale 1ns / 1ps

module uart_fifo #(
    parameter DATA_WIDTH = 8,
    parameter FIFO_DEPTH = 16,
    parameter ADDR_WIDTH = 4
)(
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire                  flush,       // Synchronous clear/reset of FIFO contents
    input  wire                  wr_en,       // Write enable
    input  wire [DATA_WIDTH-1:0] wr_data,     // Write data
    input  wire                  rd_en,       // Read enable
    output wire [DATA_WIDTH-1:0] rd_data,     // Read data (First-word Fall-Through or Registered)
    output wire                  full,        // FIFO Full flag
    output wire                  empty,       // FIFO Empty flag
    output wire                  almost_full, // FIFO depth - 1
    output wire                  almost_empty,// FIFO count <= 1
    output reg  [ADDR_WIDTH:0]   count,       // Current number of entries (0 to FIFO_DEPTH)
    output reg                   overrun_err  // Strobe on write to full FIFO
);

    // Memory array
    reg [DATA_WIDTH-1:0] mem [0:FIFO_DEPTH-1];

    // Read and Write Pointers
    reg [ADDR_WIDTH-1:0] wr_ptr;
    reg [ADDR_WIDTH-1:0] rd_ptr;

    // Status flags
    assign empty        = (count == 0);
    assign full         = (count == FIFO_DEPTH);
    assign almost_full  = (count >= (FIFO_DEPTH - 1));
    assign almost_empty = (count <= 1);
    assign rd_data      = mem[rd_ptr];

    integer i;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr      <= {ADDR_WIDTH{1'b0}};
            rd_ptr      <= {ADDR_WIDTH{1'b0}};
            count       <= {(ADDR_WIDTH+1){1'b0}};
            overrun_err <= 1'b0;
            for (i = 0; i < FIFO_DEPTH; i = i + 1) begin
                mem[i] <= {DATA_WIDTH{1'b0}};
            end
        end else if (flush) begin
            wr_ptr      <= {ADDR_WIDTH{1'b0}};
            rd_ptr      <= {ADDR_WIDTH{1'b0}};
            count       <= {(ADDR_WIDTH+1){1'b0}};
            overrun_err <= 1'b0;
        end else begin
            overrun_err <= 1'b0;

            case ({wr_en && !full, rd_en && !empty})
                2'b10: begin // Write only
                    mem[wr_ptr] <= wr_data;
                    wr_ptr      <= (wr_ptr == FIFO_DEPTH - 1) ? {ADDR_WIDTH{1'b0}} : wr_ptr + 1'b1;
                    count       <= count + 1'b1;
                end

                2'b01: begin // Read only
                    rd_ptr      <= (rd_ptr == FIFO_DEPTH - 1) ? {ADDR_WIDTH{1'b0}} : rd_ptr + 1'b1;
                    count       <= count - 1'b1;
                end

                2'b11: begin // Simultaneous Read and Write
                    mem[wr_ptr] <= wr_data;
                    wr_ptr      <= (wr_ptr == FIFO_DEPTH - 1) ? {ADDR_WIDTH{1'b0}} : wr_ptr + 1'b1;
                    rd_ptr      <= (rd_ptr == FIFO_DEPTH - 1) ? {ADDR_WIDTH{1'b0}} : rd_ptr + 1'b1;
                    // Count remains unchanged
                end

                2'b00: begin
                    if (wr_en && full) begin
                        overrun_err <= 1'b1;
                    end
                end
            endcase
        end
    end

endmodule
