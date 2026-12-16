//==============================================================================
// Module  : iwdg
// Project : SPARK-X1000 Mini SoC (IP #10: IWDG — Independent Watchdog)
// Desc    : Dual-Clock Independent Watchdog Timer (APB2 16 MHz <-> LSI 32 kHz)
//           - Isolated CDC Boundary (iwdg_cdc_bridge), Window Mode, Early Warn
//           - Base: 0x4000_2000 (PSEL[2]) | INTC IRQ[0] | SYSCTRL iwdg_rst_req
//==============================================================================
`timescale 1ns/1ps

module iwdg (
    // APB2 Domain (16 MHz, gated_clks[10] / periph_rst_n[10])
    input  wire        pclk,
    input  wire        preset_n,
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [11:0] paddr,
    input  wire [31:0] pwdata,
    input  wire [3:0]  pstrb,
    output wire [31:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // Independent Always-On LSI Domain (32 kHz, lsi_clk_in / lsi_rst_n)
    input  wire        lsi_clk,
    input  wire        lsi_rst_n,
    output wire        iwdg_rst_req,

    // Early Warning Interrupt (-> INTC IRQ[0]) & Debug Halt Input
    output wire        iwdg_ewi_irq,
    input  wire        dbg_freeze
);

    //--------------------------------------------------------------------------
    // Internal Interconnect Wires (Explicitly Named by Clock Domain: _p / _l)
    //--------------------------------------------------------------------------
    wire [2:0]  pr_hold_p;
    wire [11:0] rlr_hold_p;
    wire [11:0] winr_hold_p;
    wire [11:0] ew_hold_p;

    wire        pr_trig_p,   rlr_trig_p,   winr_trig_p,   ew_trig_p,   kick_trig_p;
    wire        pvu_p,       rvu_p,        wvu_p,         ewu_p,       ku_p;
    wire        pr_fire_l,   rlr_fire_l,   winr_fire_l,   ew_fire_l,   kick_fire_l;

    wire        start_p,     start_l;
    wire        dbg_req_p,   dbg_freeze_l;
    wire        wdg_active_l, wdg_run_p;
    wire        ewi_tog_l,   ewi_pulse_p;
    wire [11:0] cnt_gray_l,  cnt_obs_p;

    //--------------------------------------------------------------------------
    // 1. APB2 Slave Interface & Key/CSR Staging Bank (pclk 16 MHz)
    //--------------------------------------------------------------------------
    iwdg_apb_if u_apb_if (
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
        .dbg_freeze_i     (dbg_freeze),
        .iwdg_ewi_irq_o   (iwdg_ewi_irq),
        .pr_hold_o        (pr_hold_p),
        .rlr_hold_o       (rlr_hold_p),
        .winr_hold_o      (winr_hold_p),
        .ew_hold_o        (ew_hold_p),
        .pr_trig_o        (pr_trig_p),
        .rlr_trig_o       (rlr_trig_p),
        .winr_trig_o      (winr_trig_p),
        .ew_trig_o        (ew_trig_p),
        .kick_trig_o      (kick_trig_p),
        .start_o          (start_p),
        .dbg_freeze_req_o (dbg_req_p),
        .pvu_i            (pvu_p),
        .rvu_i            (rvu_p),
        .wvu_i            (wvu_p),
        .ewu_i            (ewu_p),
        .ku_i             (ku_p),
        .wdg_run_i        (wdg_run_p),
        .ewi_pulse_i      (ewi_pulse_p),
        .cnt_obs_i        (cnt_obs_p)
    );

    //--------------------------------------------------------------------------
    // 2. Isolated Dual-Clock CDC Bridge (16 MHz <-> 32 kHz)
    //--------------------------------------------------------------------------
    iwdg_cdc_bridge u_cdc (
        .pclk         (pclk),
        .preset_n     (preset_n),
        .lsi_clk      (lsi_clk),
        .lsi_rst_n    (lsi_rst_n),
        .pr_trig_p    (pr_trig_p),
        .rlr_trig_p   (rlr_trig_p),
        .winr_trig_p  (winr_trig_p),
        .ew_trig_p    (ew_trig_p),
        .kick_trig_p  (kick_trig_p),
        .pvu_p        (pvu_p),
        .rvu_p        (rvu_p),
        .wvu_p        (wvu_p),
        .ewu_p        (ewu_p),
        .ku_p         (ku_p),
        .pr_fire_l    (pr_fire_l),
        .rlr_fire_l   (rlr_fire_l),
        .winr_fire_l  (winr_fire_l),
        .ew_fire_l    (ew_fire_l),
        .kick_fire_l  (kick_fire_l),
        .start_p      (start_p),
        .start_l      (start_l),
        .dbg_freeze_p (dbg_req_p),
        .dbg_freeze_l (dbg_freeze_l),
        .wdg_active_l (wdg_active_l),
        .wdg_run_p    (wdg_run_p),
        .ewi_tog_l    (ewi_tog_l),
        .ewi_pulse_p  (ewi_pulse_p),
        .cnt_gray_l   (cnt_gray_l),
        .cnt_obs_p    (cnt_obs_p)
    );

    //--------------------------------------------------------------------------
    // 3. Independent Always-On Watchdog Core (lsi_clk 32 kHz)
    //--------------------------------------------------------------------------
    iwdg_lsi_core u_lsi_core (
        .lsi_clk        (lsi_clk),
        .lsi_rst_n      (lsi_rst_n),
        .pr_hold_i      (pr_hold_p),
        .rlr_hold_i     (rlr_hold_p),
        .winr_hold_i    (winr_hold_p),
        .ew_hold_i      (ew_hold_p),
        .pr_fire_i      (pr_fire_l),
        .rlr_fire_i     (rlr_fire_l),
        .winr_fire_i    (winr_fire_l),
        .ew_fire_i      (ew_fire_l),
        .kick_fire_i    (kick_fire_l),
        .start_i        (start_l),
        .dbg_freeze_i   (dbg_freeze_l),
        .wdg_active_o   (wdg_active_l),
        .ewi_tog_o      (ewi_tog_l),
        .cnt_gray_o     (cnt_gray_l),
        .iwdg_rst_req_o (iwdg_rst_req)
    );

endmodule
