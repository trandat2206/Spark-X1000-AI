//==============================================================================
// Module  : atim
// Project : SPARK-X1000 Mini SoC (IP #13: ATIM — Advanced-Control Timer)
// Desc    : 16-Bit Advanced-Control PWM / Motor Timer on APB1 (32 MHz, PSEL[0])
//           - Up/Down/Center-Aligned (CMS 1..3), 8-Bit Repetition Counter (RCR)
//           - 4-Ch Capture/Compare/PWM, 3-Pair Complementary + Dead-Time (DTG)
//           - Zero-Latency Break Safety (BKIN -> MOE=0), DMA[4..5] & INTC[8]
//           Base Address: 0x4001_0000 | Pins: GPIO ALT[19:12]
//==============================================================================
`timescale 1ns/1ps

module atim (
    input  wire        pclk,
    input  wire        preset_n,

    // AMBA 3/4 APB1 Slave Interface (PSEL[0], 32 MHz)
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [11:0] paddr,
    input  wire [31:0] pwdata,
    input  wire [3:0]  pstrb,
    output wire [31:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // Split PWM / Input Capture / Break Interface (-> GPIO ALT[19:12])
    output wire [3:0]  ch_out,
    output wire [3:0]  ch_oe,
    input  wire [3:0]  ch_in,

    output wire [2:0]  chn_out,
    output wire [2:0]  chn_oe,

    input  wire        bkin_in,

    // Dual-Channel DMA Handshake (DMA REQ/ACK[4]=UP, [5]=CC1)
    output wire        atim_up_dma_req,
    input  wire        atim_up_dma_ack,
    output wire        atim_cc1_dma_req,
    input  wire        atim_cc1_dma_ack,

    // Aggregated Interrupt Output (-> INTC IRQ[8])
    output wire        atim_irq
);

    //--------------------------------------------------------------------------
    // Internal Interconnect Wires
    //--------------------------------------------------------------------------
    wire        cen, udis, urs, opm, dir, arpe, ug_pulse;
    wire [1:0]  cms;
    wire        cnt_wr_en;
    wire [15:0] cnt_wr_data, cnt_wr_mask;
    wire [15:0] psc_reg, arr_reg;
    wire [7:0]  rcr_reg;

    wire [15:0] cnt_val;
    wire        dir_cur, psc_tick, uev_hw, uev_sw, uev_any, uev_irq_dma, opm_stop;

    wire [15:0] ccmr1, ccmr2, ccer;
    wire [3:0]  ccr_wr_en, cc_g, cc_if_cur;
    wire [15:0] ccr_wr_data, ccr_wr_mask;

    wire [63:0] ccr_packed;
    wire [3:0]  oc_ref, cc_if_set, cc_of_set, cc_s, cc_e, cc_p;
    wire [2:0]  cc_ne, cc_np;

    wire [3:0]  ois_ch;
    wire [2:0]  ois_chn;
    wire [7:0]  dtg;
    wire        ossi, bke, bkp, moe, bg_pulse;
    wire        bkin_active, brk_event;

    //--------------------------------------------------------------------------
    // 1. APB4 Slave Interface & 17-CSR Register Bank
    //--------------------------------------------------------------------------
    atim_apb_if u_apb_if (
        .pclk               (pclk),
        .preset_n           (preset_n),
        .psel               (psel),
        .penable            (penable),
        .pwrite             (pwrite),
        .paddr              (paddr),
        .pwdata             (pwdata),
        .pstrb              (pstrb),
        .prdata             (prdata),
        .pready             (pready),
        .pslverr            (pslverr),
        .cen_o              (cen),
        .udis_o             (udis),
        .urs_o              (urs),
        .opm_o              (opm),
        .dir_o              (dir),
        .cms_o              (cms),
        .arpe_o             (arpe),
        .ug_pulse_o         (ug_pulse),
        .cnt_wr_en_o        (cnt_wr_en),
        .cnt_wr_data_o      (cnt_wr_data),
        .cnt_wr_mask_o      (cnt_wr_mask),
        .psc_reg_o          (psc_reg),
        .arr_reg_o          (arr_reg),
        .rcr_reg_o          (rcr_reg),
        .ccmr1_o            (ccmr1),
        .ccmr2_o            (ccmr2),
        .ccer_o             (ccer),
        .ccr_wr_en_o        (ccr_wr_en),
        .ccr_wr_data_o      (ccr_wr_data),
        .ccr_wr_mask_o      (ccr_wr_mask),
        .cc_g_o             (cc_g),
        .cc_if_cur_o        (cc_if_cur),
        .ois_ch_o           (ois_ch),
        .ois_chn_o          (ois_chn),
        .dtg_o              (dtg),
        .ossi_o             (ossi),
        .bke_o              (bke),
        .bkp_o              (bkp),
        .moe_o              (moe),
        .bg_pulse_o         (bg_pulse),
        .cnt_i              (cnt_val),
        .dir_cur_i          (dir_cur),
        .uev_any_i          (uev_any),
        .uev_irq_dma_i      (uev_irq_dma),
        .opm_stop_i         (opm_stop),
        .ccr_packed_i       (ccr_packed),
        .cc_if_set_i        (cc_if_set),
        .cc_of_set_i        (cc_of_set),
        .bkin_active_i      (bkin_active),
        .brk_event_i        (brk_event),
        .atim_up_dma_req_o  (atim_up_dma_req),
        .atim_up_dma_ack_i  (atim_up_dma_ack),
        .atim_cc1_dma_req_o (atim_cc1_dma_req),
        .atim_cc1_dma_ack_i (atim_cc1_dma_ack),
        .atim_irq_o         (atim_irq)
    );

    //--------------------------------------------------------------------------
    // 2. 16-Bit Prescaler, Edge/Center-Aligned Counter & 8-Bit RCR
    //--------------------------------------------------------------------------
    atim_timebase u_timebase (
        .pclk          (pclk),
        .preset_n      (preset_n),
        .cen_i         (cen),
        .udis_i        (udis),
        .urs_i         (urs),
        .opm_i         (opm),
        .dir_i         (dir),
        .cms_i         (cms),
        .arpe_i        (arpe),
        .ug_pulse_i    (ug_pulse),
        .cnt_wr_en_i   (cnt_wr_en),
        .cnt_wr_data_i (cnt_wr_data),
        .cnt_wr_mask_i (cnt_wr_mask),
        .psc_reg_i     (psc_reg),
        .arr_reg_i     (arr_reg),
        .rcr_reg_i     (rcr_reg),
        .cnt_o         (cnt_val),
        .dir_cur_o     (dir_cur),
        .psc_tick_o    (psc_tick),
        .uev_hw_o      (uev_hw),
        .uev_sw_o      (uev_sw),
        .uev_any_o     (uev_any),
        .uev_irq_dma_o (uev_irq_dma),
        .opm_stop_o    (opm_stop)
    );

    //--------------------------------------------------------------------------
    // 3. 4-Channel Independent Capture / Compare / PWM Unit
    //--------------------------------------------------------------------------
    atim_cc_unit u_cc_unit (
        .pclk          (pclk),
        .preset_n      (preset_n),
        .cen_i         (cen),
        .cms_i         (cms),
        .dir_cur_i     (dir_cur),
        .psc_tick_i    (psc_tick),
        .cnt_i         (cnt_val),
        .uev_any_i     (uev_any),
        .ccmr1_i       (ccmr1),
        .ccmr2_i       (ccmr2),
        .ccer_i        (ccer),
        .ccr_wr_en_i   (ccr_wr_en),
        .ccr_wr_data_i (ccr_wr_data),
        .ccr_wr_mask_i (ccr_wr_mask),
        .cc_g_i        (cc_g),
        .cc_if_cur_i   (cc_if_cur),
        .ch_in_i       (ch_in),
        .ccr_packed_o  (ccr_packed),
        .oc_ref_o      (oc_ref),
        .cc_if_set_o   (cc_if_set),
        .cc_of_set_o   (cc_of_set),
        .cc_s_o        (cc_s),
        .cc_e_o        (cc_e),
        .cc_p_o        (cc_p),
        .cc_ne_o       (cc_ne),
        .cc_np_o       (cc_np)
    );

    //--------------------------------------------------------------------------
    // 4. Safety-Critical Dead-Time Generator & Hardware Break Output Stage
    //--------------------------------------------------------------------------
    atim_dtg_break u_dtg_brk (
        .pclk          (pclk),
        .preset_n      (preset_n),
        .oc_ref_i      (oc_ref),
        .cc_s_i        (cc_s),
        .cc_e_i        (cc_e),
        .cc_p_i        (cc_p),
        .cc_ne_i       (cc_ne),
        .cc_np_i       (cc_np),
        .ois_ch_i      (ois_ch),
        .ois_chn_i     (ois_chn),
        .dtg_i         (dtg),
        .ossi_i        (ossi),
        .bke_i         (bke),
        .bkp_i         (bkp),
        .moe_i         (moe),
        .bg_pulse_i    (bg_pulse),
        .bkin_in_i     (bkin_in),
        .bkin_active_o (bkin_active),
        .brk_event_o   (brk_event),
        .ch_out_o      (ch_out),
        .ch_oe_o       (ch_oe),
        .chn_out_o     (chn_out),
        .chn_oe_o      (chn_oe)
    );

endmodule
