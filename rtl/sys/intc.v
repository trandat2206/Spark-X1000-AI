//==============================================================================
// Module  : intc
// Project : SPARK-X1000 Mini SoC (IP #6: INTC — Interrupt Controller)
// Desc    : 32-Source Priority Interrupt Controller (PLIC Claim/Complete +
//           4-Deep NVIC-Style Hardware Priority Nesting Stack)
//           Base Address: 0x4002_1000 (AHB Slave S3, 64 MHz, 0-WS)
//==============================================================================
`timescale 1ns/1ps

module intc (
    input  wire        hclk,
    input  wire        hreset_n,

    // AMBA 3 AHB-Lite Slave Interface (Slave S3)
    input  wire        hsel,
    input  wire        hready_in,
    input  wire [11:0] haddr,
    input  wire [1:0]  htrans,
    input  wire        hwrite,
    input  wire [2:0]  hsize,
    input  wire [31:0] hwdata,
    output wire [31:0] hrdata,
    output wire        hreadyout,
    output wire        hresp,

    // 32 Interrupt Source Inputs from SoC Peripherals & Subsystems
    input  wire [31:0] irq_in,

    // CPU Core Interrupt Outputs (to Master M0)
    output wire        cpu_irq,
    output wire [4:0]  cpu_irq_id,
    output wire [1:0]  cpu_irq_prio
);

    //--------------------------------------------------------------------------
    // Internal Interconnect Wires
    //--------------------------------------------------------------------------
    wire        global_en;
    wire        nest_en;
    wire        auto_clr_edge;
    wire [2:0]  sw_thresh;
    wire [31:0] ier;
    wire [31:0] trig_mode;
    wire [31:0] sw_force;
    wire [63:0] prio_packed;

    wire        pend_w1c_en;
    wire [31:0] pend_w1c_mask;
    wire        claim_fire;
    wire        comp_fire;
    wire [4:0]  comp_id;

    wire [31:0] eff_pend;
    wire [31:0] active_mask;
    wire        win_valid;
    wire [4:0]  win_id;
    wire [1:0]  win_prio;
    wire [2:0]  eff_thresh;
    wire [2:0]  nest_depth;
    wire        nest_err_pulse;

    //--------------------------------------------------------------------------
    // 1. AHB-Lite Slave & 14-CSR Register Bank
    //--------------------------------------------------------------------------
    intc_ahb_if u_ahb_if (
        .hclk             (hclk),
        .hreset_n         (hreset_n),
        .hsel             (hsel),
        .hready_in        (hready_in),
        .haddr            (haddr),
        .htrans           (htrans),
        .hwrite           (hwrite),
        .hsize            (hsize),
        .hwdata           (hwdata),
        .hrdata           (hrdata),
        .hreadyout        (hreadyout),
        .hresp            (hresp),
        .global_en_o      (global_en),
        .nest_en_o        (nest_en),
        .auto_clr_edge_o  (auto_clr_edge),
        .sw_thresh_o      (sw_thresh),
        .ier_o            (ier),
        .trig_mode_o      (trig_mode),
        .sw_force_o       (sw_force),
        .prio_packed_o    (prio_packed),
        .pend_w1c_en_o    (pend_w1c_en),
        .pend_w1c_mask_o  (pend_w1c_mask),
        .claim_fire_o     (claim_fire),
        .comp_fire_o      (comp_fire),
        .comp_id_o        (comp_id),
        .eff_pend_i       (eff_pend),
        .active_mask_i    (active_mask),
        .win_valid_i      (win_valid),
        .win_id_i         (win_id),
        .win_prio_i       (win_prio),
        .eff_thresh_i     (eff_thresh),
        .nest_depth_i     (nest_depth),
        .nest_err_pulse_i (nest_err_pulse)
    );

    //--------------------------------------------------------------------------
    // 2. 32-Channel Level/Edge Trigger Conditioner & SW Force
    //--------------------------------------------------------------------------
    intc_trigger u_trigger (
        .hclk            (hclk),
        .hreset_n        (hreset_n),
        .irq_in          (irq_in),
        .trig_mode_i     (trig_mode),
        .sw_force_i      (sw_force),
        .pend_w1c_en_i   (pend_w1c_en),
        .pend_w1c_mask_i (pend_w1c_mask),
        .auto_clr_edge_i (auto_clr_edge),
        .claim_fire_i    (claim_fire),
        .claim_id_i      (win_id),
        .eff_pend_o      (eff_pend)
    );

    //--------------------------------------------------------------------------
    // 3. 5-Stage Priority Arbiter Tree & 4-Deep Hardware Nesting Stack
    //--------------------------------------------------------------------------
    intc_prio_arb u_prio_arb (
        .hclk             (hclk),
        .hreset_n         (hreset_n),
        .global_en_i      (global_en),
        .nest_en_i        (nest_en),
        .sw_thresh_i      (sw_thresh),
        .ier_i            (ier),
        .prio_packed_i    (prio_packed),
        .eff_pend_i       (eff_pend),
        .claim_fire_i     (claim_fire),
        .comp_fire_i      (comp_fire),
        .comp_id_i        (comp_id),
        .win_valid_o      (win_valid),
        .win_id_o         (win_id),
        .win_prio_o       (win_prio),
        .eff_thresh_o     (eff_thresh),
        .active_mask_o    (active_mask),
        .nest_depth_o     (nest_depth),
        .nest_err_pulse_o (nest_err_pulse),
        .cpu_irq_o        (cpu_irq),
        .cpu_irq_id_o     (cpu_irq_id),
        .cpu_irq_prio_o   (cpu_irq_prio)
    );

endmodule
