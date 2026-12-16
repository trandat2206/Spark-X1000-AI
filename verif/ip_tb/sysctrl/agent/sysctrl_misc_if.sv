//==============================================================================
// Interface : sysctrl_misc_if
// Project   : SPARK-X1000 Mini SoC
// Desc      : Sideband Clocks, Resets, Control & IRQ Interface for SYSCTRL
//==============================================================================
`timescale 1ns/1ps

interface sysctrl_misc_if (
    input logic clk_64m_in
);
    // Root / Sideband Inputs to DUT (driven in UT, snooped in ST)
    logic        lsi_clk_in;
    logic        por_rst_n;
    logic        iwdg_rst_req;

    // Clock & Phase Outputs from DUT
    logic        hclk;
    logic        pclk1;
    logic        pclk2;
    logic        pclk1_en;
    logic        pclk2_en;
    logic [11:0] gated_clks;

    // Reset Outputs from DUT
    logic        hreset_n;
    logic        preset1_n;
    logic        preset2_n;
    logic        lsi_rst_n;
    logic [11:0] periph_rst_n;

    // System Config & IRQ Outputs from DUT
    logic        boot_remap;
    logic [1:0]  arb_mode;
    logic        sysctrl_irq;

    // Optional internal phase probe for Coverage (connected in tb_top)
    logic [1:0]  div_cnt_obs;

    // UT LSI Clock Generator controls (used only by Active Driver in UT)
    bit          ut_mode          = 1'b0;
    bit [1:0]    lsi_mode         = 2'd0;    // 0: RUN, 1: STUCK_0, 2: STUCK_1
    real         lsi_half_per_ns  = 156.25;  // Default scaled 3.2MHz (20:1) for fast sim

    // Programmable LSI Clock Generator (Active only when ut_mode == 1)
    initial begin
        lsi_clk_in = 1'b0;
        wait (ut_mode == 1'b1);
        forever begin
            case (lsi_mode)
                2'd0: begin
                    #(lsi_half_per_ns);
                    if (lsi_mode == 2'd0) lsi_clk_in = ~lsi_clk_in;
                end
                2'd1: begin
                    lsi_clk_in = 1'b0;
                    @(lsi_mode);
                end
                2'd2: begin
                    lsi_clk_in = 1'b1;
                    @(lsi_mode);
                end
                default: begin
                    lsi_clk_in = 1'b0;
                    @(lsi_mode);
                end
            endcase
        end
    end

endinterface : sysctrl_misc_if
