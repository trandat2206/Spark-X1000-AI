//==============================================================================
// Module  : sysctrl
// Project : SPARK-X1000 Mini SoC
// Desc    : System Controller Top-Level Wrapper (AHB Slave S2: 0x4002_0000)
//           Integrates: sysctrl_ahb_if, sysctrl_clk_gen,
//                       sysctrl_rst_ctrl, sysctrl_clk_mon
//==============================================================================
`timescale 1ns/1ps

module sysctrl (
    // Root Clocks & Reset Sources
    input  wire        clk_64m_in,
    input  wire        lsi_clk_in,
    input  wire        por_rst_n,
    input  wire        iwdg_rst_req,

    // AHB-Lite Slave Interface (S2)
    input  wire        hsel,
    input  wire [11:0] haddr,
    input  wire [1:0]  htrans,
    input  wire        hwrite,
    input  wire [2:0]  hsize,
    input  wire [31:0] hwdata,
    input  wire        hready_in,
    output wire [31:0] hrdata,
    output wire        hreadyout,
    output wire        hresp,

    // System & Peripheral Clock Outputs
    output wire        hclk,
    output wire        pclk1,
    output wire        pclk2,
    output wire        pclk1_en,
    output wire        pclk2_en,
    output wire [11:0] gated_clks,

    // System & Peripheral Reset Outputs
    output wire        hreset_n,
    output wire        preset1_n,
    output wire        preset2_n,
    output wire        lsi_rst_n,
    output wire [11:0] periph_rst_n,

    // System Control & Interrupt Outputs
    output wire        boot_remap,
    output wire [1:0]  arb_mode,
    output wire        sysctrl_irq
);

    //--------------------------------------------------------------------------
    // Internal Interconnect Wires
    //--------------------------------------------------------------------------
    wire        por_sync_h_rst_n;

    // AHB IF <-> Clock Gen
    wire [11:0] clk_en_req;
    wire [11:0] clk_status;

    // AHB IF <-> Reset Ctrl
    wire [11:0] sw_periph_rst_req;
    wire        sw_sys_rst_trig;
    wire [2:0]  rst_cause_clr;
    wire [2:0]  rst_cause;

    // AHB IF <-> Clock Mon
    wire        clk_mon_en;
    wire [15:0] clk_mon_thresh;
    wire [1:0]  irq_en;
    wire [1:0]  irq_status_clr;
    wire        lock_viol_pulse;
    wire [1:0]  irq_status;

    //--------------------------------------------------------------------------
    // 1. AHB-Lite Slave Interface & CSR Bank
    //--------------------------------------------------------------------------
    sysctrl_ahb_if u_ahb_if (
        .hclk              (hclk),
        .hreset_n          (hreset_n),
        .por_sync_h_rst_n  (por_sync_h_rst_n),
        .hsel              (hsel),
        .haddr             (haddr),
        .htrans            (htrans),
        .hwrite            (hwrite),
        .hsize             (hsize),
        .hwdata            (hwdata),
        .hready_in         (hready_in),
        .hrdata            (hrdata),
        .hreadyout         (hreadyout),
        .hresp             (hresp),
        .clk_en_req        (clk_en_req),
        .clk_status        (clk_status),
        .sw_periph_rst_req (sw_periph_rst_req),
        .sw_sys_rst_trig   (sw_sys_rst_trig),
        .rst_cause_clr     (rst_cause_clr),
        .rst_cause         (rst_cause),
        .clk_mon_en        (clk_mon_en),
        .clk_mon_thresh    (clk_mon_thresh),
        .irq_en            (irq_en),
        .irq_status_clr    (irq_status_clr),
        .lock_viol_pulse   (lock_viol_pulse),
        .irq_status        (irq_status),
        .boot_remap        (boot_remap),
        .arb_mode          (arb_mode)
    );

    //--------------------------------------------------------------------------
    // 2. Synchronous Clock Generator & 12x Glitch-Free ICG Bank
    //--------------------------------------------------------------------------
    sysctrl_clk_gen u_clk_gen (
        .clk_64m_in       (clk_64m_in),
        .por_sync_h_rst_n (por_sync_h_rst_n),
        .clk_en_req       (clk_en_req),
        .clk_status       (clk_status),
        .hclk             (hclk),
        .pclk1            (pclk1),
        .pclk2            (pclk2),
        .pclk1_en         (pclk1_en),
        .pclk2_en         (pclk2_en),
        .gated_clks       (gated_clks)
    );

    //--------------------------------------------------------------------------
    // 3. Reset Controller, CDC Sync, 8-Cycle Stretcher & Sticky RST_CAUSE
    //--------------------------------------------------------------------------
    sysctrl_rst_ctrl u_rst_ctrl (
        .clk_64m_in        (clk_64m_in),
        .pclk1             (pclk1),
        .pclk2             (pclk2),
        .lsi_clk_in        (lsi_clk_in),
        .por_rst_n         (por_rst_n),
        .iwdg_rst_req      (iwdg_rst_req),
        .sw_periph_rst_req (sw_periph_rst_req),
        .sw_sys_rst_trig   (sw_sys_rst_trig),
        .rst_cause_clr     (rst_cause_clr),
        .rst_cause         (rst_cause),
        .por_sync_h_rst_n  (por_sync_h_rst_n),
        .hreset_n          (hreset_n),
        .preset1_n         (preset1_n),
        .preset2_n         (preset2_n),
        .lsi_rst_n         (lsi_rst_n),
        .periph_rst_n      (periph_rst_n)
    );

    //--------------------------------------------------------------------------
    // 4. LSI 32 kHz Clock Monitor & Interrupt Aggregation
    //--------------------------------------------------------------------------
    sysctrl_clk_mon u_clk_mon (
        .hclk            (hclk),
        .hreset_n        (hreset_n),
        .lsi_clk_in      (lsi_clk_in),
        .clk_mon_en      (clk_mon_en),
        .clk_mon_thresh  (clk_mon_thresh),
        .irq_en          (irq_en),
        .irq_status_clr  (irq_status_clr),
        .lock_viol_pulse (lock_viol_pulse),
        .irq_status      (irq_status),
        .sysctrl_irq     (sysctrl_irq)
    );

endmodule
