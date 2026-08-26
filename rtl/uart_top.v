//==============================================================================
// Module Name: uart_top
// Description: Full-Duplex UART Protocol IP with Configurable Baud Generator,
//              16-Byte TX/RX FIFOs, 16550-Compatible Host Register Architecture,
//              Error Detection (PE, FE, OE, BI) & Loopback Mode.
//==============================================================================

`timescale 1ns / 1ps

module uart_top (
    // Host Bus Interface
    input  wire        clk,         // System clock
    input  wire        rst_n,       // Active-low asynchronous reset
    input  wire        cs,          // Chip select
    input  wire        wr_en,       // Host Write Enable
    input  wire        rd_en,       // Host Read Enable
    input  wire [2:0]  addr,        // 3-bit Register Address (0x0 to 0x7)
    input  wire [7:0]  wdata,       // Host Write Data
    output reg  [7:0]  rdata,       // Host Read Data
    output wire        interrupt,   // Active-high Interrupt Output

    // UART Serial Interface
    input  wire        rx,          // Serial receive data
    output wire        tx,          // Serial transmit data
    input  wire        cts_n,       // Clear to Send (Active low)
    output wire        rts_n,       // Request to Send (Active low)
    input  wire        dsr_n,       // Data Set Ready (Active low)
    output wire        dtr_n        // Data Terminal Ready (Active low)
);

    //==========================================================================
    // Internal Registers (16550 Architecture)
    //==========================================================================
    reg [7:0] dll;       // Divisor Latch LSB (Addr 0, DLAB=1)
    reg [7:0] dlm;       // Divisor Latch MSB (Addr 1, DLAB=1)
    reg [7:0] ier;       // Interrupt Enable Register (Addr 1, DLAB=0)
    reg [7:0] fcr;       // FIFO Control Register (Addr 2, Write)
    reg [7:0] lcr;       // Line Control Register (Addr 3, R/W)
    reg [7:0] mcr;       // Modem Control Register (Addr 4, R/W)
    reg [7:0] scr;       // Scratchpad Register (Addr 7, R/W)

    // Sticky Error & Line Status Flags
    reg       lsr_oe;    // Overrun Error
    reg       lsr_pe;    // Parity Error
    reg       lsr_fe;    // Framing Error
    reg       lsr_bi;    // Break Indicator

    // Modem Status & Delta Flags
    reg       msr_dcts;
    reg       msr_ddsr;
    reg       msr_dcd;
    reg       msr_ri;

    // FIFO Control signals
    reg       rx_fifo_flush;
    reg       tx_fifo_flush;

    // LCR Bitfield Decoding
    wire [1:0] data_bits_cfg   = lcr[1:0]; // 00=5b, 01=6b, 10=7b, 11=8b
    wire       stop_bits_cfg   = lcr[2];   // 0=1 stop bit, 1=2 stop bits (1.5 for 5-bit)
    wire       parity_en_cfg   = lcr[3];   // 0=Disable, 1=Enable
    wire       even_parity_cfg = lcr[4];   // 0=Odd, 1=Even
    wire       stick_parity    = lcr[5];   // Stick Parity
    wire       break_ctrl_cfg  = lcr[6];   // 1=Force TX spacing (0)
    wire       dlab_cfg        = lcr[7];   // Divisor Latch Access Bit

    // Parity Type: 00=Odd, 01=Even, 10=Mark(1), 11=Space(0)
    wire [1:0] parity_type_cfg = stick_parity ? {1'b1, even_parity_cfg} : {1'b0, even_parity_cfg};

    // 16-bit Divisor
    wire [15:0] baud_divisor = {dlm, dll};
    wire        baud_gen_en  = (baud_divisor != 16'd0);

    // Loopback Multiplexing
    wire tx_out;
    wire rx_in  = mcr[4] ? tx_out : rx;
    wire cts_in = mcr[4] ? ~mcr[1] : cts_n; // In loopback, RTS -> CTS
    wire dsr_in = mcr[4] ? ~mcr[0] : dsr_n; // In loopback, DTR -> DSR

    assign tx    = mcr[4] ? 1'b1 : tx_out; // In loopback, external TX is kept marking (1)
    assign rts_n = ~mcr[1];
    assign dtr_n = ~mcr[0];

    //==========================================================================
    // Baud Rate Generator Instance
    //==========================================================================
    wire baud_tick_16x;
    uart_baud_gen u_baud_gen (
        .clk       (clk),
        .rst_n     (rst_n),
        .enable    (baud_gen_en),
        .divisor   (baud_divisor),
        .baud_tick (baud_tick_16x)
    );

    //==========================================================================
    // TX FIFO & Transmitter
    //==========================================================================
    wire [7:0] tx_fifo_rdata;
    wire       tx_fifo_full;
    wire       tx_fifo_empty;
    wire [4:0] tx_fifo_count;
    reg        tx_fifo_rd_en;
    wire       tx_fifo_wr_en = cs && wr_en && (addr == 3'd0) && !dlab_cfg;

    uart_fifo #(
        .DATA_WIDTH (8),
        .FIFO_DEPTH (16),
        .ADDR_WIDTH (4)
    ) u_tx_fifo (
        .clk          (clk),
        .rst_n        (rst_n),
        .flush        (tx_fifo_flush),
        .wr_en        (tx_fifo_wr_en),
        .wr_data      (wdata),
        .rd_en        (tx_fifo_rd_en),
        .rd_data      (tx_fifo_rdata),
        .full         (tx_fifo_full),
        .empty        (tx_fifo_empty),
        .almost_full  (),
        .almost_empty (),
        .count        (tx_fifo_count),
        .overrun_err  ()
    );

    // Transmitter Controller Logic
    reg        tx_start;
    reg  [7:0] tx_byte_reg;
    wire       tx_busy;
    wire       tx_done;

    uart_tx u_uart_tx (
        .clk         (clk),
        .rst_n       (rst_n),
        .baud_tick   (baud_tick_16x),
        .tx_data     (tx_byte_reg),
        .tx_start    (tx_start),
        .data_bits   (data_bits_cfg),
        .stop_bits   (stop_bits_cfg),
        .parity_en   (parity_en_cfg),
        .parity_type (parity_type_cfg),
        .break_ctrl  (break_ctrl_cfg),
        .tx          (tx_out),
        .tx_busy     (tx_busy),
        .tx_done     (tx_done)
    );

    // TX Pop and Start state machine
    reg tx_fetch_state;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_fetch_state <= 1'b0;
            tx_start       <= 1'b0;
            tx_fifo_rd_en  <= 1'b0;
            tx_byte_reg    <= 8'd0;
        end else begin
            tx_start      <= 1'b0;
            tx_fifo_rd_en <= 1'b0;

            case (tx_fetch_state)
                1'b0: begin
                    if (!tx_fifo_empty && !tx_busy && !tx_start) begin
                        tx_fifo_rd_en  <= 1'b1;
                        tx_fetch_state <= 1'b1;
                    end
                end
                1'b1: begin
                    tx_byte_reg    <= tx_fifo_rdata;
                    tx_start       <= 1'b1;
                    tx_fetch_state <= 1'b0;
                end
            endcase
        end
    end

    //==========================================================================
    // Receiver & RX FIFO
    //==========================================================================
    wire [7:0] rx_byte;
    wire       rx_done_pulse;
    wire       rx_busy;
    wire       rx_pe;
    wire       rx_fe;
    wire       rx_bi;

    uart_rx u_uart_rx (
        .clk         (clk),
        .rst_n       (rst_n),
        .baud_tick   (baud_tick_16x),
        .rx          (rx_in),
        .data_bits   (data_bits_cfg),
        .stop_bits   (stop_bits_cfg),
        .parity_en   (parity_en_cfg),
        .parity_type (parity_type_cfg),
        .rx_data     (rx_byte),
        .rx_done     (rx_done_pulse),
        .rx_busy     (rx_busy),
        .parity_err  (rx_pe),
        .framing_err (rx_fe),
        .break_cond  (rx_bi)
    );

    // RX FIFO with 11-bit width: [10]=BI, [9]=FE, [8]=PE, [7:0]=Data
    wire [10:0] rx_fifo_rdata;
    wire        rx_fifo_full;
    wire        rx_fifo_empty;
    wire [4:0]  rx_fifo_count;
    wire        rx_fifo_overrun_pulse;
    wire        rx_fifo_rd_en = cs && rd_en && (addr == 3'd0) && !dlab_cfg;

    uart_fifo #(
        .DATA_WIDTH (11),
        .FIFO_DEPTH (16),
        .ADDR_WIDTH (4)
    ) u_rx_fifo (
        .clk          (clk),
        .rst_n        (rst_n),
        .flush        (rx_fifo_flush),
        .wr_en        (rx_done_pulse),
        .wr_data      ({rx_bi, rx_fe, rx_pe, rx_byte}),
        .rd_en        (rx_fifo_rd_en),
        .rd_data      (rx_fifo_rdata),
        .full         (rx_fifo_full),
        .empty        (rx_fifo_empty),
        .almost_full  (),
        .almost_empty (),
        .count        (rx_fifo_count),
        .overrun_err  (rx_fifo_overrun_pulse)
    );

    // Extract top of RX FIFO error flags
    wire top_bi = !rx_fifo_empty ? rx_fifo_rdata[10] : 1'b0;
    wire top_fe = !rx_fifo_empty ? rx_fifo_rdata[9]  : 1'b0;
    wire top_pe = !rx_fifo_empty ? rx_fifo_rdata[8]  : 1'b0;

    // Line Status Register (LSR) Composition
    wire lsr_dr    = !rx_fifo_empty;
    wire lsr_thre  = tx_fifo_empty;
    wire lsr_temt  = tx_fifo_empty && !tx_busy && !tx_start;
    wire lsr_error = lsr_pe | lsr_fe | lsr_bi | top_pe | top_fe | top_bi;

    wire [7:0] lsr = {
        lsr_error,
        lsr_temt,
        lsr_thre,
        lsr_bi | top_bi,
        lsr_fe | top_fe,
        lsr_pe | top_pe,
        lsr_oe,
        lsr_dr
    };

    // Modem Status Register (MSR) Composition
    wire [7:0] msr = {
        ~dsr_in,     // DCD
        1'b0,        // RI
        ~dsr_in,     // DSR
        ~cts_in,     // CTS
        msr_dcd,
        msr_ri,
        msr_ddsr,
        msr_dcts
    };

    // Interrupt Identification Register (IIR) Decoding
    // Trigger levels: 00=1B, 01=4B, 10=8B, 11=14B
    reg [4:0] rx_trigger_level;
    always @(*) begin
        case (fcr[7:6])
            2'b00: rx_trigger_level = 5'd1;
            2'b01: rx_trigger_level = 5'd4;
            2'b10: rx_trigger_level = 5'd8;
            2'b11: rx_trigger_level = 5'd14;
        endcase
    end

    wire int_line_status = ier[2] && (lsr[1] || lsr[2] || lsr[3] || lsr[4]);
    wire int_rx_data     = ier[0] && (rx_fifo_count >= rx_trigger_level);
    wire int_tx_empty    = ier[1] && tx_fifo_empty;
    wire int_modem       = ier[3] && (msr[0] || msr[1] || msr[2] || msr[3]);

    reg [3:0] iir_status;
    always @(*) begin
        if (int_line_status) begin
            iir_status = 4'b0110; // Line Status Interrupt (Priority 1)
        end else if (int_rx_data) begin
            iir_status = 4'b0100; // Received Data Available (Priority 2)
        end else if (int_tx_empty) begin
            iir_status = 4'b0010; // THR Empty (Priority 3)
        end else if (int_modem) begin
            iir_status = 4'b0000; // Modem Status (Priority 4)
        end else begin
            iir_status = 4'b0001; // No interrupt pending
        end
    end

    wire [7:0] iir = {2'b11, 2'b00, iir_status};
    assign interrupt = (int_line_status || int_rx_data || int_tx_empty || int_modem);

    //==========================================================================
    // Host Register Read Bus Mux
    //==========================================================================
    always @(*) begin
        if (cs && rd_en) begin
            case (addr)
                3'd0: rdata = dlab_cfg ? dll : rx_fifo_rdata[7:0]; // RBR / DLL
                3'd1: rdata = dlab_cfg ? dlm : ier;               // IER / DLM
                3'd2: rdata = iir;                                // IIR
                3'd3: rdata = lcr;                                // LCR
                3'd4: rdata = mcr;                                // MCR
                3'd5: rdata = lsr;                                // LSR
                3'd6: rdata = msr;                                // MSR
                3'd7: rdata = scr;                                // SCR
            endcase
        end else begin
            rdata = 8'd0;
        end
    end

    //==========================================================================
    // Host Register Write & Status Management
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dll           <= 8'd0;
            dlm           <= 8'd0;
            ier           <= 8'd0;
            fcr           <= 8'd0;
            lcr           <= 8'd0;
            mcr           <= 8'd0;
            scr           <= 8'd0;
            lsr_oe        <= 1'b0;
            lsr_pe        <= 1'b0;
            lsr_fe        <= 1'b0;
            lsr_bi        <= 1'b0;
            msr_dcts      <= 1'b0;
            msr_ddsr      <= 1'b0;
            msr_dcd       <= 1'b0;
            msr_ri        <= 1'b0;
            rx_fifo_flush <= 1'b0;
            tx_fifo_flush <= 1'b0;
        end else begin
            rx_fifo_flush <= 1'b0;
            tx_fifo_flush <= 1'b0;

            // Track incoming errors from receiver
            if (rx_fifo_overrun_pulse) lsr_oe <= 1'b1;
            if (rx_done_pulse && rx_pe) lsr_pe <= 1'b1;
            if (rx_done_pulse && rx_fe) lsr_fe <= 1'b1;
            if (rx_done_pulse && rx_bi) lsr_bi <= 1'b1;

            // Clear status flags on reading LSR
            if (cs && rd_en && (addr == 3'd5)) begin
                lsr_oe <= 1'b0;
                lsr_pe <= 1'b0;
                lsr_fe <= 1'b0;
                lsr_bi <= 1'b0;
            end

            // Clear modem status deltas on reading MSR
            if (cs && rd_en && (addr == 3'd6)) begin
                msr_dcts <= 1'b0;
                msr_ddsr <= 1'b0;
                msr_dcd  <= 1'b0;
                msr_ri   <= 1'b0;
            end

            // Host Register Writes
            if (cs && wr_en) begin
                case (addr)
                    3'd0: begin
                        if (dlab_cfg) dll <= wdata;
                        // Else write into THR handled by tx_fifo
                    end
                    3'd1: begin
                        if (dlab_cfg) dlm <= wdata;
                        else          ier <= wdata;
                    end
                    3'd2: begin // FCR
                        fcr <= wdata;
                        if (wdata[1]) rx_fifo_flush <= 1'b1;
                        if (wdata[2]) tx_fifo_flush <= 1'b1;
                    end
                    3'd3: begin // LCR
                        lcr <= wdata;
                    end
                    3'd4: begin // MCR
                        mcr <= wdata;
                    end
                    3'd7: begin // SCR
                        scr <= wdata;
                    end
                    default: ;
                endcase
            end
        end
    end

endmodule
