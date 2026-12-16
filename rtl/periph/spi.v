//==============================================================================
// Module  : spi
// Project : SPARK-X1000 Mini SoC (IP #12: SPI Controller)
// Desc    : Full-Duplex Master/Slave SPI on APB1 (32 MHz, PSEL[1], 0x4001_1000)
//           - Dedicated Master Engine (<=16 MHz) & Oversampled Slave (<=4 MHz)
//           - Mode 0..3, 8/16-bit, MSB/LSB-First, 4x CS_N, Loopback, RX_IGNORE
//           - Split Pad Interface (-> GPIO[10:4] ALT), DMA[2..3] & INTC IRQ[10]
//==============================================================================
`timescale 1ns/1ps

module spi (
    input  wire        pclk,
    input  wire        preset_n,

    // AMBA 3/4 APB1 Slave Interface (PSEL[1])
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [11:0] paddr,
    input  wire [31:0] pwdata,
    input  wire [3:0]  pstrb,
    output wire [31:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // Split SPI Bus Interface (-> GPIO ALT[10:4], Zero Internal Tri-State)
    output wire        sclk_out,
    output wire        sclk_oe,
    input  wire        sclk_in,

    output wire        mosi_out,
    output wire        mosi_oe,
    input  wire        mosi_in,

    output wire        miso_out,
    output wire        miso_oe,
    input  wire        miso_in,

    output wire [3:0]  cs_n_out,
    output wire        cs_oe,
    input  wire        cs_n_in,

    // Dual-Channel DMA Handshake (DMA REQ/ACK[2]=TX, [3]=RX)
    output wire        spi_tx_dma_req,
    input  wire        spi_tx_dma_ack,
    output wire        spi_rx_dma_req,
    input  wire        spi_rx_dma_ack,

    // Aggregated Interrupt Output (-> INTC IRQ[10])
    output wire        spi_irq
);

    //--------------------------------------------------------------------------
    // Internal Interconnect Wires
    //--------------------------------------------------------------------------
    wire        spi_en, mstr, cpol, cpha, data16, lsbfirst, loopback_en, rx_ignore;
    wire [7:0]  sck_div;
    wire [1:0]  cs_sel;
    wire        cs_mode, sw_cs_assert;
    wire [3:0]  cs_setup, cs_hold, cs_idle;

    wire        tx_fifo_push, tx_fifo_pop, tx_fifo_flush;
    wire [15:0] tx_fifo_din,  tx_fifo_dout;
    wire        tx_fifo_full, tx_fifo_empty;
    wire [4:0]  tx_fifo_cnt;

    wire        rx_fifo_push, rx_fifo_pop, rx_fifo_flush;
    wire [15:0] rx_fifo_din,  rx_fifo_dout;
    wire        rx_fifo_full, rx_fifo_empty;
    wire [4:0]  rx_fifo_cnt;

    // Master Engine Wires
    wire        tx_pop_m, rx_push_m;
    wire [15:0] rx_din_m;
    wire        sclk_m, mosi_m, cs_active_m, busy_m, tc_m, rx_ovr_m;

    // Slave Engine Wires
    wire        tx_pop_s, rx_push_s;
    wire [15:0] rx_din_s;
    wire        miso_s, miso_oe_s, busy_s, cs_n_sync_s, tc_s, rx_ovr_s, tx_ur_s;

    // Reference unused DMA acks cleanly (level reqs clear via DR push/pop)
    wire        dma_ack_unused;
    assign      dma_ack_unused = spi_tx_dma_ack ^ spi_rx_dma_ack;

    //--------------------------------------------------------------------------
    // 1. Role (MSTR) & Internal Loopback Muxing
    //--------------------------------------------------------------------------
    wire        miso_eff_m;
    wire [3:0]  cs_onehot_low;

    assign miso_eff_m    = loopback_en ? mosi_m : miso_in;
    assign cs_onehot_low = ~(4'b0001 << cs_sel);

    // External Pad Outputs (Safe Idle when Loopback=1 in Master Mode)
    assign sclk_out      = (mstr && (!loopback_en)) ? sclk_m : cpol;
    assign sclk_oe       = mstr;

    assign mosi_out      = (mstr && (!loopback_en)) ? mosi_m : 1'b0;
    assign mosi_oe       = mstr;

    assign miso_out      = miso_s;
    assign miso_oe       = (!mstr) && miso_oe_s;

    assign cs_n_out      = (mstr && (!loopback_en) && spi_en && cs_active_m) ?
                           cs_onehot_low : 4'hF;
    assign cs_oe         = mstr;

    // Shared TX/RX FIFO & Status Mux between Master and Slave Engines
    assign tx_fifo_pop   = mstr ? tx_pop_m  : tx_pop_s;
    assign rx_fifo_push  = mstr ? rx_push_m : rx_push_s;
    assign rx_fifo_din   = mstr ? rx_din_m  : rx_din_s;

    wire   busy_eff      = mstr ? busy_m    : busy_s;
    wire   tc_eff        = mstr ? tc_m      : tc_s;
    wire   rx_ovr_eff    = mstr ? rx_ovr_m  : rx_ovr_s;
    wire   tx_ur_eff     = (!mstr) && tx_ur_s;

    //--------------------------------------------------------------------------
    // 2. APB4 Slave Interface & 8-CSR Register Bank
    //--------------------------------------------------------------------------
    spi_apb_if u_apb_if (
        .pclk             (pclk),
        .preset_n         (preset_n),
        .psel             (psel),
        .penable          (penable),
        .pwrite           (pwrite),
        .paddr            (paddr),
        .pwdata           (pwdata),
        .pstrb            (pstrb),
        .prdata           (prdata),
        .pready           (pready),
        .pslverr          (pslverr),
        .spi_en_o         (spi_en),
        .mstr_o           (mstr),
        .cpol_o           (cpol),
        .cpha_o           (cpha),
        .data16_o         (data16),
        .lsbfirst_o       (lsbfirst),
        .loopback_en_o    (loopback_en),
        .rx_ignore_o      (rx_ignore),
        .sck_div_o        (sck_div),
        .cs_sel_o         (cs_sel),
        .cs_mode_o        (cs_mode),
        .sw_cs_assert_o   (sw_cs_assert),
        .cs_setup_o       (cs_setup),
        .cs_hold_o        (cs_hold),
        .cs_idle_o        (cs_idle),
        .tx_fifo_push_o   (tx_fifo_push),
        .tx_fifo_din_o    (tx_fifo_din),
        .tx_fifo_flush_o  (tx_fifo_flush),
        .tx_fifo_full_i   (tx_fifo_full),
        .tx_fifo_empty_i  (tx_fifo_empty),
        .tx_fifo_cnt_i    (tx_fifo_cnt),
        .rx_fifo_pop_o    (rx_fifo_pop),
        .rx_fifo_flush_o  (rx_fifo_flush),
        .rx_fifo_dout_i   (rx_fifo_dout),
        .rx_fifo_full_i   (rx_fifo_full),
        .rx_fifo_empty_i  (rx_fifo_empty),
        .rx_fifo_cnt_i    (rx_fifo_cnt),
        .busy_i           (busy_eff),
        .tc_pulse_i       (tc_eff),
        .rx_ovr_pulse_i   (rx_ovr_eff),
        .tx_ur_pulse_i    (tx_ur_eff),
        .spi_tx_dma_req_o (spi_tx_dma_req),
        .spi_rx_dma_req_o (spi_rx_dma_req),
        .spi_irq_o        (spi_irq)
    );

    //--------------------------------------------------------------------------
    // 3. 16-Deep x 16-Bit TX & RX FWFT FIFOs
    //--------------------------------------------------------------------------
    spi_fifo #(
        .WIDTH (16)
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

    spi_fifo #(
        .WIDTH (16)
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
    // 4. Dedicated SPI Master Engine (<= 16 MHz)
    //--------------------------------------------------------------------------
    spi_master_engine u_master (
        .pclk            (pclk),
        .preset_n        (preset_n),
        .spi_en_i        (spi_en),
        .mstr_i          (mstr),
        .cpol_i          (cpol),
        .cpha_i          (cpha),
        .data16_i        (data16),
        .lsbfirst_i      (lsbfirst),
        .rx_ignore_i     (rx_ignore),
        .sck_div_i       (sck_div),
        .cs_mode_i       (cs_mode),
        .sw_cs_assert_i  (sw_cs_assert),
        .cs_setup_i      (cs_setup),
        .cs_hold_i       (cs_hold),
        .cs_idle_i       (cs_idle),
        .tx_fifo_empty_i (tx_fifo_empty),
        .tx_fifo_dout_i  (tx_fifo_dout),
        .tx_fifo_pop_o   (tx_pop_m),
        .rx_fifo_full_i  (rx_fifo_full),
        .rx_fifo_pop_i   (rx_fifo_pop),
        .rx_fifo_push_o  (rx_push_m),
        .rx_fifo_din_o   (rx_din_m),
        .sclk_m_o        (sclk_m),
        .mosi_m_o        (mosi_m),
        .miso_eff_i      (miso_eff_m),
        .cs_active_m_o   (cs_active_m),
        .busy_m_o        (busy_m),
        .tc_pulse_o      (tc_m),
        .rx_ovr_pulse_o  (rx_ovr_m)
    );

    //--------------------------------------------------------------------------
    // 5. Synchronous 2-FF Oversampled SPI Slave Engine (<= 4 MHz)
    //--------------------------------------------------------------------------
    spi_slave_engine u_slave (
        .pclk            (pclk),
        .preset_n        (preset_n),
        .spi_en_i        (spi_en),
        .mstr_i          (mstr),
        .cpol_i          (cpol),
        .cpha_i          (cpha),
        .data16_i        (data16),
        .lsbfirst_i      (lsbfirst),
        .rx_ignore_i     (rx_ignore),
        .sclk_in_i       (sclk_in),
        .cs_n_in_i       (cs_n_in),
        .mosi_in_i       (mosi_in),
        .miso_s_o        (miso_s),
        .miso_oe_s_o     (miso_oe_s),
        .tx_fifo_empty_i (tx_fifo_empty),
        .tx_fifo_dout_i  (tx_fifo_dout),
        .tx_fifo_pop_o   (tx_pop_s),
        .rx_fifo_full_i  (rx_fifo_full),
        .rx_fifo_pop_i   (rx_fifo_pop),
        .rx_fifo_push_o  (rx_push_s),
        .rx_fifo_din_o   (rx_din_s),
        .busy_s_o        (busy_s),
        .cs_n_sync_o     (cs_n_sync_s),
        .tc_pulse_o      (tc_s),
        .rx_ovr_pulse_o  (rx_ovr_s),
        .tx_ur_pulse_o   (tx_ur_s)
    );

endmodule
