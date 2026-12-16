//==============================================================================
// Module  : uart
// Project : SPARK-X1000 Mini SoC (IP #11: UART Controller)
// Desc    : Full-Duplex UART on APB2 (16 MHz, PSEL[3], Base: 0x4000_3000)
//           - Q12.4 Fractional Baud (16x Oversampling), 16-Deep TX/RX FIFOs
//           - Internal Full-Duplex Loopback (TX->RX & RTS->CTS, Ext Pads=1)
//           - RTS/CTS Flow Control, RX Idle Timeout, DMA[0..1] & INTC IRQ[11]
//==============================================================================
`timescale 1ns/1ps

module uart (
    input  wire        pclk,
    input  wire        preset_n,

    // AMBA 3/4 APB2 Slave Interface (PSEL[3])
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [11:0] paddr,
    input  wire [31:0] pwdata,
    input  wire [3:0]  pstrb,
    output wire [31:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // Serial I/O Pins (Routed via GPIO ALT[3:0])
    input  wire        uart_rx,
    output wire        uart_tx,
    input  wire        uart_cts_n,
    output wire        uart_rts_n,

    // Dual-Channel DMA Handshake (DMA REQ/ACK[0]=TX, [1]=RX)
    output wire        uart_tx_dma_req,
    input  wire        uart_tx_dma_ack,
    output wire        uart_rx_dma_req,
    input  wire        uart_rx_dma_ack,

    // Aggregated Interrupt Output (-> INTC IRQ[11])
    output wire        uart_irq
);

    //--------------------------------------------------------------------------
    // Internal Interconnect Wires
    //--------------------------------------------------------------------------
    wire [11:0] ibrd;
    wire [3:0]  fbrd;
    wire [1:0]  wlen;
    wire        stp2, pen, eps, sps, tx_brk;
    wire        uart_en, tx_en, rx_en, loopback_en;
    wire        rts_en, cts_en, rts_sw;
    wire [3:0]  rts_trig;
    wire [7:0]  rto_bits;

    wire        os16_tick;

    wire        tx_fifo_push, tx_fifo_pop, tx_fifo_flush;
    wire [7:0]  tx_fifo_din,  tx_fifo_dout;
    wire        tx_fifo_full, tx_fifo_empty;
    wire [4:0]  tx_fifo_cnt;

    wire        rx_fifo_push, rx_fifo_pop, rx_fifo_flush;
    wire [10:0] rx_fifo_din,  rx_fifo_dout;
    wire        rx_fifo_full, rx_fifo_empty;
    wire [4:0]  rx_fifo_cnt;

    wire        tx_int, rts_int;
    wire        rx_eff, cts_n_eff;
    wire        tx_busy, rx_busy;
    wire        tc_pulse, rto_pulse, pe_pulse, fe_pulse, be_pulse, oe_pulse;

    // Reference unused DMA acks cleanly (FIFO level reqs clear via DR push/pop)
    wire        dma_ack_unused;
    assign      dma_ack_unused = uart_tx_dma_ack ^ uart_rx_dma_ack;

    //--------------------------------------------------------------------------
    // 1. 2-FF Input Synchronizers (Reset to 1'b1 = Mark Idle & Inactive CTS_N)
    //--------------------------------------------------------------------------
    reg rx_sync_ff1,  rx_sync_ff2;
    reg cts_sync_ff1, cts_sync_ff2;

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            rx_sync_ff1  <= 1'b1;
            rx_sync_ff2  <= 1'b1;
            cts_sync_ff1 <= 1'b1;
            cts_sync_ff2 <= 1'b1;
        end else begin
            rx_sync_ff1  <= uart_rx;
            rx_sync_ff2  <= rx_sync_ff1;
            cts_sync_ff1 <= uart_cts_n;
            cts_sync_ff2 <= cts_sync_ff1;
        end
    end

    //--------------------------------------------------------------------------
    // 2. Internal Full-Duplex Loopback Mux & Safe External Pad Isolation
    //--------------------------------------------------------------------------
    assign rx_eff     = loopback_en ? tx_int  : rx_sync_ff2;
    assign cts_n_eff  = loopback_en ? rts_int : cts_sync_ff2;

    assign uart_tx    = loopback_en ? 1'b1 : tx_int;
    assign uart_rts_n = loopback_en ? 1'b1 : rts_int;

    //--------------------------------------------------------------------------
    // 3. APB4 Slave Interface & 10-CSR Bank
    //--------------------------------------------------------------------------
    uart_apb_if u_apb_if (
        .pclk              (pclk),
        .preset_n          (preset_n),
        .psel              (psel),
        .penable           (penable),
        .pwrite            (pwrite),
        .paddr             (paddr),
        .pwdata            (pwdata),
        .pstrb             (pstrb),
        .prdata            (prdata),
        .pready            (pready),
        .pslverr           (pslverr),
        .ibrd_o            (ibrd),
        .fbrd_o            (fbrd),
        .wlen_o            (wlen),
        .stp2_o            (stp2),
        .pen_o             (pen),
        .eps_o             (eps),
        .sps_o             (sps),
        .tx_brk_o          (tx_brk),
        .uart_en_o         (uart_en),
        .tx_en_o           (tx_en),
        .rx_en_o           (rx_en),
        .loopback_en_o     (loopback_en),
        .rts_en_o          (rts_en),
        .cts_en_o          (cts_en),
        .rts_sw_o          (rts_sw),
        .rts_trig_o        (rts_trig),
        .rto_bits_o        (rto_bits),
        .tx_fifo_push_o    (tx_fifo_push),
        .tx_fifo_din_o     (tx_fifo_din),
        .tx_fifo_flush_o   (tx_fifo_flush),
        .tx_fifo_full_i    (tx_fifo_full),
        .tx_fifo_empty_i   (tx_fifo_empty),
        .tx_fifo_cnt_i     (tx_fifo_cnt),
        .rx_fifo_pop_o     (rx_fifo_pop),
        .rx_fifo_flush_o   (rx_fifo_flush),
        .rx_fifo_dout_i    (rx_fifo_dout),
        .rx_fifo_full_i    (rx_fifo_full),
        .rx_fifo_empty_i   (rx_fifo_empty),
        .rx_fifo_cnt_i     (rx_fifo_cnt),
        .tx_busy_i         (tx_busy),
        .rx_busy_i         (rx_busy),
        .cts_n_eff_i       (cts_n_eff),
        .tc_pulse_i        (tc_pulse),
        .rto_pulse_i       (rto_pulse),
        .pe_pulse_i        (pe_pulse),
        .fe_pulse_i        (fe_pulse),
        .be_pulse_i        (be_pulse),
        .oe_pulse_i        (oe_pulse),
        .uart_tx_dma_req_o (uart_tx_dma_req),
        .uart_rx_dma_req_o (uart_rx_dma_req),
        .uart_irq_o        (uart_irq)
    );

    //--------------------------------------------------------------------------
    // 4. Q12.4 Fractional Baud Rate Generator (16x Oversampling)
    //--------------------------------------------------------------------------
    uart_baud_gen u_baud (
        .pclk        (pclk),
        .preset_n    (preset_n),
        .en_i        (uart_en),
        .ibrd_i      (ibrd),
        .fbrd_i      (fbrd),
        .os16_tick_o (os16_tick)
    );

    //--------------------------------------------------------------------------
    // 5. 16-Deep TX FIFO (8-Bit) & RX FIFO (11-Bit w/ {BE, FE, PE} Tag)
    //--------------------------------------------------------------------------
    uart_fifo #(
        .WIDTH (8)
    ) u_tx_fifo (
        .pclk     (pclk),
        .preset_n (preset_n),
        .flush_i  (tx_fifo_flush),
        .push_i   (tx_fifo_push),
        .din_i    (tx_fifo_din),
        .pop_i    (tx_fifo_pop),
        .dout_o   (tx_fifo_dout),
        .full_o   (tx_fifo_full),
        .empty_o  (tx_fifo_empty),
        .cnt_o    (tx_fifo_cnt)
    );

    uart_fifo #(
        .WIDTH (11)
    ) u_rx_fifo (
        .pclk     (pclk),
        .preset_n (preset_n),
        .flush_i  (rx_fifo_flush),
        .push_i   (rx_fifo_push),
        .din_i    (rx_fifo_din),
        .pop_i    (rx_fifo_pop),
        .dout_o   (rx_fifo_dout),
        .full_o   (rx_fifo_full),
        .empty_o  (rx_fifo_empty),
        .cnt_o    (rx_fifo_cnt)
    );

    //--------------------------------------------------------------------------
    // 6. TX Serializer & RX 16x Oversampling Receiver Engines
    //--------------------------------------------------------------------------
    uart_tx u_tx (
        .pclk         (pclk),
        .preset_n     (preset_n),
        .os16_tick_i  (os16_tick),
        .uart_en_i    (uart_en),
        .tx_en_i      (tx_en),
        .wlen_i       (wlen),
        .stp2_i       (stp2),
        .pen_i        (pen),
        .eps_i        (eps),
        .sps_i        (sps),
        .tx_brk_i     (tx_brk),
        .cts_en_i     (cts_en),
        .cts_n_eff_i  (cts_n_eff),
        .fifo_empty_i (tx_fifo_empty),
        .fifo_dout_i  (tx_fifo_dout),
        .fifo_pop_o   (tx_fifo_pop),
        .tx_int_o     (tx_int),
        .tx_busy_o    (tx_busy),
        .tc_pulse_o   (tc_pulse)
    );

    uart_rx u_rx (
        .pclk         (pclk),
        .preset_n     (preset_n),
        .os16_tick_i  (os16_tick),
        .rx_eff_i     (rx_eff),
        .uart_en_i    (uart_en),
        .rx_en_i      (rx_en),
        .wlen_i       (wlen),
        .pen_i        (pen),
        .eps_i        (eps),
        .sps_i        (sps),
        .rto_bits_i   (rto_bits),
        .rts_en_i     (rts_en),
        .rts_sw_i     (rts_sw),
        .rts_trig_i   (rts_trig),
        .fifo_cnt_i   (rx_fifo_cnt),
        .fifo_full_i  (rx_fifo_full),
        .fifo_empty_i (rx_fifo_empty),
        .fifo_pop_i   (rx_fifo_pop),
        .fifo_flush_i (rx_fifo_flush),
        .fifo_push_o  (rx_fifo_push),
        .fifo_din_o   (rx_fifo_din),
        .rx_busy_o    (rx_busy),
        .rts_int_o    (rts_int),
        .pe_pulse_o   (pe_pulse),
        .fe_pulse_o   (fe_pulse),
        .be_pulse_o   (be_pulse),
        .oe_pulse_o   (oe_pulse),
        .rto_pulse_o  (rto_pulse)
    );

endmodule
