//==============================================================================
// Module  : tb_sysctrl_top
// Project : SPARK-X1000 Mini SoC (UT Top-Level for IP #1: SYSCTRL)
//==============================================================================
`timescale 1ns/1ps

module tb_sysctrl_top;
    import uvm_pkg::*;
    `include "uvm_macros.svh"
    import ahb_vip_pkg::*;
    import sysctrl_tb_pkg::*;

    //--------------------------------------------------------------------------
    // 1. Root 64 MHz Clock Generator (T = 15.625 ns -> Half-period = 7.8125 ns)
    //--------------------------------------------------------------------------
    logic clk_64m_in;
    initial begin
        clk_64m_in = 1'b0;
        forever #7.8125 clk_64m_in = ~clk_64m_in;
    end

    //--------------------------------------------------------------------------
    // 2. Virtual Interfaces
    //--------------------------------------------------------------------------
    sysctrl_misc_if u_misc_if (.clk_64m_in(clk_64m_in));
    ahb_if          u_ahb_if  (.hclk(u_misc_if.hclk), .hreset_n(u_misc_if.hreset_n));

    // Combine slave hreadyout with UT-only external bus stall injector (TC_SYS_020)
    assign u_ahb_if.hready_in = u_ahb_if.hreadyout & (~u_ahb_if.ext_hready_stall);

    // Passive white-box phase probe for 4-phase ICG coverage & TC_SYS_007
    assign u_misc_if.div_cnt_obs = u_dut.u_clk_gen.div_cnt;

    //--------------------------------------------------------------------------
    // 3. DUT Instantiation (sysctrl.v)
    //--------------------------------------------------------------------------
    sysctrl u_dut (
        .clk_64m_in   (clk_64m_in),
        .lsi_clk_in   (u_misc_if.lsi_clk_in),
        .por_rst_n    (u_misc_if.por_rst_n),
        .iwdg_rst_req (u_misc_if.iwdg_rst_req),

        .hsel         (u_ahb_if.hsel),
        .haddr        (u_ahb_if.haddr[11:0]),
        .htrans       (u_ahb_if.htrans),
        .hwrite       (u_ahb_if.hwrite),
        .hsize        (u_ahb_if.hsize),
        .hwdata       (u_ahb_if.hwdata),
        .hready_in    (u_ahb_if.hready_in),
        .hrdata       (u_ahb_if.hrdata),
        .hreadyout    (u_ahb_if.hreadyout),
        .hresp        (u_ahb_if.hresp),

        .hclk         (u_misc_if.hclk),
        .pclk1        (u_misc_if.pclk1),
        .pclk2        (u_misc_if.pclk2),
        .pclk1_en     (u_misc_if.pclk1_en),
        .pclk2_en     (u_misc_if.pclk2_en),
        .gated_clks   (u_misc_if.gated_clks),

        .hreset_n     (u_misc_if.hreset_n),
        .preset1_n    (u_misc_if.preset1_n),
        .preset2_n    (u_misc_if.preset2_n),
        .lsi_rst_n    (u_misc_if.lsi_rst_n),
        .periph_rst_n (u_misc_if.periph_rst_n),

        .boot_remap   (u_misc_if.boot_remap),
        .arb_mode     (u_misc_if.arb_mode),
        .sysctrl_irq  (u_misc_if.sysctrl_irq)
    );

    //--------------------------------------------------------------------------
    // 4. Bind SVA Assertions (Identical bind line reused verbatim in SoC ST!)
    //--------------------------------------------------------------------------
    bind sysctrl sysctrl_sva u_sysctrl_sva (
        .clk_64m_in        (clk_64m_in),
        .lsi_clk_in        (lsi_clk_in),
        .por_rst_n         (por_rst_n),
        .hclk              (hclk),
        .pclk1             (pclk1),
        .pclk2             (pclk2),
        .pclk1_en          (pclk1_en),
        .pclk2_en          (pclk2_en),
        .gated_clks        (gated_clks),
        .hreset_n          (hreset_n),
        .preset1_n         (preset1_n),
        .preset2_n         (preset2_n),
        .lsi_rst_n         (lsi_rst_n),
        .periph_rst_n      (periph_rst_n),
        .hreadyout         (hreadyout),
        .hresp             (hresp),
        .boot_remap        (boot_remap),
        .arb_mode          (arb_mode),
        .sysctrl_irq       (sysctrl_irq),
        .por_sync_h_rst_n  (por_sync_h_rst_n),
        .sys_rst_n_reg     (u_rst_ctrl.sys_rst_n_reg),
        .sys_rst_raw_n     (u_rst_ctrl.sys_rst_raw_n),
        .reg_lock          (u_ahb_if.reg_lock),
        .clk_en_reg        (u_ahb_if.clk_en_reg),
        .sw_periph_rst_reg (u_ahb_if.sw_periph_rst_reg),
        .boot_remap_reg    (u_ahb_if.boot_remap_reg),
        .arb_mode_reg      (u_ahb_if.arb_mode_reg),
        .sw_sys_rst_trig   (u_ahb_if.sw_sys_rst_trig),
        .scratch1_reg      (u_ahb_if.scratch1_reg),
        .irq_status        (u_clk_mon.irq_status),
        .irq_en            (u_clk_mon.irq_en)
    );

    //--------------------------------------------------------------------------
    // 5. UVM Boot & Global Watchdog Timeout
    //--------------------------------------------------------------------------
    initial begin
        uvm_config_db#(virtual ahb_if)::set(null, "uvm_test_top", "ahb_vif", u_ahb_if);
        uvm_config_db#(virtual sysctrl_misc_if)::set(null, "uvm_test_top", "misc_vif", u_misc_if);
        run_test();
    end

    initial begin
        #5ms;
        `uvm_fatal("SIM_TIMEOUT", "Global UT simulation watchdog (5ms) expired!")
    end

endmodule : tb_sysctrl_top
