//==============================================================================
// Module  : btim
// Project : SPARK-X1000 Mini SoC (IP #9: BTIM — 32-Bit Basic Timer)
// Desc    : 32-Bit Basic Timer with 16-Bit Prescaler on APB2 (16 MHz, PSEL[1])
//           - Up/Down Counting, ARPE Preload Shadow, One-Pulse Mode (OPM)
//           - Base Address: 0x4000_1000 | INTC IRQ[9] | DMA REQ[6]/ACK[6]
//==============================================================================
`timescale 1ns/1ps

module btim (
    input  wire        pclk,
    input  wire        preset_n,

    // AMBA 3/4 APB2 Slave Interface (PSEL[1])
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [11:0] paddr,
    input  wire [31:0] pwdata,
    input  wire [3:0]  pstrb,
    output wire [31:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // Interrupt, DMA Handshake & Trigger Outputs
    output wire        btim_irq,
    output wire        btim_dma_req,
    input  wire        btim_dma_ack,
    output wire        btim_trgo
);

    //--------------------------------------------------------------------------
    // Internal Interconnect Wires
    //--------------------------------------------------------------------------
    wire        cen;
    wire        udis;
    wire        urs;
    wire        opm;
    wire        dir;
    wire        arpe;
    wire        uie;
    wire        ude;
    wire        ug_pulse;

    wire        cnt_wr_en;
    wire [31:0] cnt_wr_data;
    wire [31:0] cnt_wr_mask;
    wire [15:0] psc_reg;
    wire [31:0] arr_reg;
    wire        sr_w1c_en;
    wire [31:0] sr_w1c_mask;
    wire        uev_cnt_wr_en;
    wire [31:0] uev_cnt_wr_data;
    wire [31:0] uev_cnt_wr_mask;

    wire        opm_stop;
    wire [31:0] cnt_val;
    wire [31:0] arr_shadow;
    wire [15:0] psc_shadow;
    wire [15:0] psc_cnt;
    wire        uif;
    wire        dma_ovf;
    wire [31:0] uev_cnt;

    //--------------------------------------------------------------------------
    // 1. APB4 Slave Interface & 10-CSR Register Bank
    //--------------------------------------------------------------------------
    btim_apb_if u_apb_if (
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
        .cen_o             (cen),
        .udis_o            (udis),
        .urs_o             (urs),
        .opm_o             (opm),
        .dir_o             (dir),
        .arpe_o            (arpe),
        .uie_o             (uie),
        .ude_o             (ude),
        .ug_pulse_o        (ug_pulse),
        .cnt_wr_en_o       (cnt_wr_en),
        .cnt_wr_data_o     (cnt_wr_data),
        .cnt_wr_mask_o     (cnt_wr_mask),
        .psc_reg_o         (psc_reg),
        .arr_reg_o         (arr_reg),
        .sr_w1c_en_o       (sr_w1c_en),
        .sr_w1c_mask_o     (sr_w1c_mask),
        .uev_cnt_wr_en_o   (uev_cnt_wr_en),
        .uev_cnt_wr_data_o (uev_cnt_wr_data),
        .uev_cnt_wr_mask_o (uev_cnt_wr_mask),
        .opm_stop_i        (opm_stop),
        .dma_req_stat_i    (btim_dma_req),
        .cnt_i             (cnt_val),
        .arr_shadow_i      (arr_shadow),
        .psc_shadow_i      (psc_shadow),
        .psc_cnt_i         (psc_cnt),
        .uif_i             (uif),
        .dma_ovf_i         (dma_ovf),
        .uev_cnt_i         (uev_cnt)
    );

    //--------------------------------------------------------------------------
    // 2. 16-Bit Prescaler, 32-Bit Up/Down Counter & DMA/IRQ Engine
    //--------------------------------------------------------------------------
    btim_core u_core (
        .pclk              (pclk),
        .preset_n          (preset_n),
        .cen_i             (cen),
        .udis_i            (udis),
        .urs_i             (urs),
        .opm_i             (opm),
        .dir_i             (dir),
        .arpe_i            (arpe),
        .uie_i             (uie),
        .ude_i             (ude),
        .ug_pulse_i        (ug_pulse),
        .cnt_wr_en_i       (cnt_wr_en),
        .cnt_wr_data_i     (cnt_wr_data),
        .cnt_wr_mask_i     (cnt_wr_mask),
        .psc_reg_i         (psc_reg),
        .arr_reg_i         (arr_reg),
        .sr_w1c_en_i       (sr_w1c_en),
        .sr_w1c_mask_i     (sr_w1c_mask),
        .uev_cnt_wr_en_i   (uev_cnt_wr_en),
        .uev_cnt_wr_data_i (uev_cnt_wr_data),
        .uev_cnt_wr_mask_i (uev_cnt_wr_mask),
        .btim_dma_req_o    (btim_dma_req),
        .btim_dma_ack_i    (btim_dma_ack),
        .btim_irq_o        (btim_irq),
        .btim_trgo_o       (btim_trgo),
        .opm_stop_o        (opm_stop),
        .cnt_o             (cnt_val),
        .arr_shadow_o      (arr_shadow),
        .psc_shadow_o      (psc_shadow),
        .psc_cnt_o         (psc_cnt),
        .uif_o             (uif),
        .dma_ovf_o         (dma_ovf),
        .uev_cnt_o         (uev_cnt)
    );

endmodule
