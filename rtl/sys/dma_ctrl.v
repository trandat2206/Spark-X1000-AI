//==============================================================================
// Module  : dma_ctrl
// Project : SPARK-X1000 Mini SoC (IP #7: DMA Controller)
// Desc    : 4-Channel AHB-Lite DMA Controller (Master M1 + CSR Slave S4)
//           - Supports M2M, M2P, P2M; 8/16/32-bit; SINGLE/INCR4/INCR8 Bursts
//           - Circular Mode, Half-Transfer IRQ, Priority/RR Channel Arbiter
//           - CSR Base: 0x4002_2000 | 8x Req/Ack | 4x IRQ (-> INTC IRQ[7:4])
//==============================================================================
`timescale 1ns/1ps

module dma_ctrl (
    input  wire        hclk,
    input  wire        hreset_n,

    // AMBA 3 AHB-Lite Slave S4 Interface (CPU Configuration: 0x4002_2000)
    input  wire        hsel_s,
    input  wire        hready_in_s,
    input  wire [11:0] haddr_s,
    input  wire [1:0]  htrans_s,
    input  wire        hwrite_s,
    input  wire [2:0]  hsize_s,
    input  wire [31:0] hwdata_s,
    output wire [31:0] hrdata_s,
    output wire        hreadyout_s,
    output wire        hresp_s,

    // AMBA 3 AHB-Lite Master M1 Interface (Data Movement)
    output wire [31:0] haddr_m,
    output wire [1:0]  htrans_m,
    output wire        hwrite_m,
    output wire [2:0]  hsize_m,
    output wire [2:0]  hburst_m,
    output wire [3:0]  hprot_m,
    output wire        hmastlock_m,
    output wire [31:0] hwdata_m,
    input  wire [31:0] hrdata_m,
    input  wire        hready_m,
    input  wire        hresp_m,

    // 8-Channel Peripheral Hardware Handshake
    input  wire [7:0]  dma_req,
    output wire [7:0]  dma_ack,

    // 4 Independent Channel Interrupt Outputs (-> INTC IRQ[7:4])
    output wire [3:0]  dma_irq
);

    //--------------------------------------------------------------------------
    // Internal Interconnect Wires
    //--------------------------------------------------------------------------
    wire         dma_en;
    wire         arb_mode;
    wire [3:0]   ch_en;
    wire [3:0]   ch_rem_nz;
    wire [7:0]   ch_dir;
    wire [7:0]   ch_size;
    wire [3:0]   ch_src_inc;
    wire [3:0]   ch_dst_inc;
    wire [7:0]   ch_burst;
    wire [7:0]   ch_prio;
    wire [11:0]  ch_req_sel;
    wire [127:0] ch_cur_src;
    wire [127:0] ch_cur_dst;
    wire [63:0]  ch_rem_cnt;

    wire         master_idle;
    wire         grant_valid;
    wire [1:0]   grant_ch;

    wire         upd_en;
    wire [1:0]   upd_ch;
    wire [31:0]  upd_src;
    wire [31:0]  upd_dst;
    wire [3:0]   upd_beats;
    wire         err_pulse;
    wire [1:0]   err_ch;
    wire [3:0]   ch_busy;

    //--------------------------------------------------------------------------
    // 1. AHB-Lite Slave S4 & 4-Channel CSR / Shadow Register Bank
    //--------------------------------------------------------------------------
    dma_ahb_slave u_ahb_slave (
        .hclk         (hclk),
        .hreset_n     (hreset_n),
        .hsel_s       (hsel_s),
        .hready_in_s  (hready_in_s),
        .haddr_s      (haddr_s),
        .htrans_s     (htrans_s),
        .hwrite_s     (hwrite_s),
        .hsize_s      (hsize_s),
        .hwdata_s     (hwdata_s),
        .hrdata_s     (hrdata_s),
        .hreadyout_s  (hreadyout_s),
        .hresp_s      (hresp_s),
        .dma_req_i    (dma_req),
        .dma_en_o     (dma_en),
        .arb_mode_o   (arb_mode),
        .ch_en_o      (ch_en),
        .ch_rem_nz_o  (ch_rem_nz),
        .ch_dir_o     (ch_dir),
        .ch_size_o    (ch_size),
        .ch_src_inc_o (ch_src_inc),
        .ch_dst_inc_o (ch_dst_inc),
        .ch_burst_o   (ch_burst),
        .ch_prio_o    (ch_prio),
        .ch_req_sel_o (ch_req_sel),
        .ch_cur_src_o (ch_cur_src),
        .ch_cur_dst_o (ch_cur_dst),
        .ch_rem_cnt_o (ch_rem_cnt),
        .upd_en_i     (upd_en),
        .upd_ch_i     (upd_ch),
        .upd_src_i    (upd_src),
        .upd_dst_i    (upd_dst),
        .upd_beats_i  (upd_beats),
        .err_pulse_i  (err_pulse),
        .err_ch_i     (err_ch),
        .ch_busy_i    (ch_busy),
        .dma_irq_o    (dma_irq)
    );

    //--------------------------------------------------------------------------
    // 2. 4-Channel Request Qualifier & Priority / Round-Robin Arbiter
    //--------------------------------------------------------------------------
    dma_ch_arbiter u_ch_arb (
        .hclk          (hclk),
        .hreset_n      (hreset_n),
        .dma_en_i      (dma_en),
        .arb_mode_i    (arb_mode),
        .master_idle_i (master_idle),
        .ch_en_i       (ch_en),
        .ch_rem_nz_i   (ch_rem_nz),
        .ch_dir_i      (ch_dir),
        .ch_prio_i     (ch_prio),
        .ch_req_sel_i  (ch_req_sel),
        .dma_req_i     (dma_req),
        .grant_valid_o (grant_valid),
        .grant_ch_o    (grant_ch)
    );

    //--------------------------------------------------------------------------
    // 3. Pipelined AHB-Lite Master M1 & 8-Deep Burst Staging Engine
    //--------------------------------------------------------------------------
    dma_ahb_master u_ahb_master (
        .hclk          (hclk),
        .hreset_n      (hreset_n),
        .grant_valid_i (grant_valid),
        .grant_ch_i    (grant_ch),
        .master_idle_o (master_idle),
        .ch_cur_src_i  (ch_cur_src),
        .ch_cur_dst_i  (ch_cur_dst),
        .ch_rem_cnt_i  (ch_rem_cnt),
        .ch_dir_i      (ch_dir),
        .ch_size_i     (ch_size),
        .ch_src_inc_i  (ch_src_inc),
        .ch_dst_inc_i  (ch_dst_inc),
        .ch_burst_i    (ch_burst),
        .ch_req_sel_i  (ch_req_sel),
        .upd_en_o      (upd_en),
        .upd_ch_o      (upd_ch),
        .upd_src_o     (upd_src),
        .upd_dst_o     (upd_dst),
        .upd_beats_o   (upd_beats),
        .err_pulse_o   (err_pulse),
        .err_ch_o      (err_ch),
        .ch_busy_o     (ch_busy),
        .dma_ack_o     (dma_ack),
        .haddr_m       (haddr_m),
        .htrans_m      (htrans_m),
        .hwrite_m      (hwrite_m),
        .hsize_m       (hsize_m),
        .hburst_m      (hburst_m),
        .hprot_m       (hprot_m),
        .hmastlock_m   (hmastlock_m),
        .hwdata_m      (hwdata_m),
        .hrdata_m      (hrdata_m),
        .hready_m      (hready_m),
        .hresp_m       (hresp_m)
    );

endmodule
