//==============================================================================
// Module  : sysctrl_sva
// Project : SPARK-X1000 Mini SoC (100% Reused in UT & SoC ST via `bind`)
// Desc    : 11 Concurrent & Realtime Assertions (SVA_001 .. SVA_011)
//==============================================================================
`timescale 1ns/1ps

module sysctrl_sva (
    input logic        clk_64m_in,
    input logic        lsi_clk_in,
    input logic        por_rst_n,
    input logic        hclk,
    input logic        pclk1,
    input logic        pclk2,
    input logic        pclk1_en,
    input logic        pclk2_en,
    input logic [11:0] gated_clks,
    input logic        hreset_n,
    input logic        preset1_n,
    input logic        preset2_n,
    input logic        lsi_rst_n,
    input logic [11:0] periph_rst_n,
    input logic        hreadyout,
    input logic        hresp,
    input logic        boot_remap,
    input logic [1:0]  arb_mode,
    input logic        sysctrl_irq,

    // White-box internal probes from sysctrl sub-modules
    input logic        por_sync_h_rst_n,
    input logic        sys_rst_n_reg,
    input logic        sys_rst_raw_n,
    input logic        reg_lock,
    input logic [11:0] clk_en_reg,
    input logic [11:0] sw_periph_rst_reg,
    input logic        boot_remap_reg,
    input logic [1:0]  arb_mode_reg,
    input logic        sw_sys_rst_trig,
    input logic [31:0] scratch1_reg,
    input logic [1:0]  irq_status,
    input logic [1:0]  irq_en
);

    // Delay POR-done by 4 hclk cycles so $past() pipelines are clean
    logic [3:0] por_pipe;
    wire        por_stable;
    assign      por_stable = por_pipe[3];

    always_ff @(posedge clk_64m_in or negedge por_sync_h_rst_n) begin
        if (!por_sync_h_rst_n) begin
            por_pipe <= 4'b0000;
        end else begin
            por_pipe <= {por_pipe[2:0], 1'b1};
        end
    end

    //--------------------------------------------------------------------------
    // SVA_001: pclk1 toggles every hclk (exact 2:1, 50% duty, alive in SW rst)
    //--------------------------------------------------------------------------
    property p_pclk1_ratio;
        @(posedge clk_64m_in) disable iff (!por_stable)
        pclk1 |=> !pclk1 ##1 pclk1;
    endproperty
    AST_PCLK1_RATIO: assert property (p_pclk1_ratio)
        else $error("[SVA_001] AST_PCLK1_RATIO failed: pclk1 broke 2:1 ratio!");

    //--------------------------------------------------------------------------
    // SVA_002: pclk2 stays HIGH 2 hclk, LOW 2 hclk (exact 4:1, 50% duty)
    //--------------------------------------------------------------------------
    property p_pclk2_ratio;
        @(posedge clk_64m_in) disable iff (!por_stable)
        $rose(pclk2) |-> (pclk2)[*2] ##1 (!pclk2)[*2] ##1 pclk2;
    endproperty
    AST_PCLK2_RATIO: assert property (p_pclk2_ratio)
        else $error("[SVA_002] AST_PCLK2_RATIO failed: pclk2 broke 4:1 ratio!");

    //--------------------------------------------------------------------------
    // SVA_003: pclk1_en / pclk2_en phase alignment (1 hclk before falling edge)
    //--------------------------------------------------------------------------
    property p_pclk1_en_phase;
        @(posedge clk_64m_in) disable iff (!por_stable)
        pclk1_en |-> (pclk1 == 1'b1) ##1 (pclk1 == 1'b0);
    endproperty
    AST_PCLK1_EN_PHASE: assert property (p_pclk1_en_phase)
        else $error("[SVA_003] pclk1_en not aligned 1 hclk before pclk1 falling edge!");

    property p_pclk2_en_phase;
        @(posedge clk_64m_in) disable iff (!por_stable)
        pclk2_en |-> (pclk2 == 1'b1) ##1 (pclk2 == 1'b0);
    endproperty
    AST_PCLK2_EN_PHASE: assert property (p_pclk2_en_phase)
        else $error("[SVA_003] pclk2_en not aligned 1 hclk before pclk2 falling edge!");

    //--------------------------------------------------------------------------
    // SVA_004: Zero Glitch / Zero Runt Pulse on all 12 gated_clks[11:0]
    //          Expected high-pulse widths @64MHz: AHB=7.8125ns, APB1=15.625ns, APB2=31.25ns
    //--------------------------------------------------------------------------
    genvar g1;
    generate
        for (g1 = 0; g1 < 12; g1 = g1 + 1) begin : gen_glitch_chk
            localparam real MIN_HIGH_NS = (g1 < 4) ? 7.0 : ((g1 < 7) ? 14.5 : 30.0);
            realtime t_rise;
            realtime pw;
            bit      armed;

            always @(gated_clks[g1] or negedge por_stable) begin
                if (!por_stable) begin
                    armed = 1'b0;
                end else if (gated_clks[g1] === 1'b1) begin
                    t_rise = $realtime;
                    armed  = 1'b1;
                end else if (gated_clks[g1] === 1'b0 && armed) begin
                    pw    = $realtime - t_rise;
                    armed = 1'b0;
                    AST_NO_GLITCH_GATED_CLK: assert (pw >= MIN_HIGH_NS)
                        else $fatal(1, "[SVA_004] GLITCH on gated_clks[%0d]: pulse=%0.3fns < min %0.3fns!",
                                    g1, pw, MIN_HIGH_NS);
                end
            end
        end
    endgenerate

    //--------------------------------------------------------------------------
    // SVA_005: 8-Cycle System Reset Stretcher duration check
    //--------------------------------------------------------------------------
    property p_rst_stretch_min8;
        @(posedge clk_64m_in) disable iff (!por_sync_h_rst_n)
        $fell(sys_rst_n_reg) |-> (!sys_rst_n_reg)[*8];
    endproperty
    AST_RST_STRETCH_MIN8: assert property (p_rst_stretch_min8)
        else $error("[SVA_005] sys_rst_n_reg stretch shorter than 8 hclk cycles!");

    //--------------------------------------------------------------------------
    // SVA_006: Synchronous Deassertion for all 4 Reset Domains
    //--------------------------------------------------------------------------
    always @(posedge hreset_n) begin
        if ($time > 0) begin
            AST_HRESET_SYNC_DEASSERT: assert (sys_rst_raw_n === 1'b1 && clk_64m_in === 1'b1)
                else $error("[SVA_006] hreset_n deasserted asynchronously!");
        end
    end

    always @(posedge preset1_n) begin
        if ($time > 0) begin
            AST_PRESET1_SYNC_DEASSERT: assert (sys_rst_raw_n === 1'b1 && pclk1 === 1'b1)
                else $error("[SVA_006] preset1_n deasserted asynchronously!");
        end
    end

    always @(posedge preset2_n) begin
        if ($time > 0) begin
            AST_PRESET2_SYNC_DEASSERT: assert (sys_rst_raw_n === 1'b1 && pclk2 === 1'b1)
                else $error("[SVA_006] preset2_n deasserted asynchronously!");
        end
    end

    always @(posedge lsi_rst_n) begin
        if ($time > 0) begin
            AST_LSIRST_SYNC_DEASSERT: assert (sys_rst_raw_n === 1'b1 && lsi_clk_in === 1'b1)
                else $error("[SVA_006] lsi_rst_n deasserted asynchronously!");
        end
    end

    //--------------------------------------------------------------------------
    // SVA_007: Synchronous Deassertion for all 12 periph_rst_n[11:0]
    //--------------------------------------------------------------------------
    genvar g2;
    generate
        for (g2 = 0; g2 < 12; g2 = g2 + 1) begin : gen_prst_chk
            wire dom_clk;
            assign dom_clk = (g2 < 4) ? clk_64m_in : ((g2 < 7) ? pclk1 : pclk2);

            always @(posedge periph_rst_n[g2]) begin
                if ($time > 0) begin
                    AST_PERIPH_RST_SYNC: assert (dom_clk === 1'b1)
                        else $error("[SVA_007] periph_rst_n[%0d] deasserted off clock edge!", g2);
                end
            end
        end
    endgenerate

    //--------------------------------------------------------------------------
    // SVA_008: Strict AMBA 3 AHB-Lite 2-Cycle Error Response
    //--------------------------------------------------------------------------
    property p_ahb_err_start;
        @(posedge hclk) disable iff (!hreset_n)
        $rose(hresp) |-> (hreadyout == 1'b0);
    endproperty
    AST_AHB_ERR_CYCLE1: assert property (p_ahb_err_start)
        else $fatal(1, "[SVA_008] AHB Error Cycle 1 violated: hreadyout != 0 on $rose(hresp)!");

    property p_ahb_err_2cycle;
        @(posedge hclk) disable iff (!hreset_n)
        (hresp && !hreadyout) |=> (hresp && hreadyout);
    endproperty
    AST_AHB_ERR_2CYCLE: assert property (p_ahb_err_2cycle)
        else $fatal(1, "[SVA_008] AHB Error Cycle 2 violated: expected hresp=1 && hreadyout=1!");

    //--------------------------------------------------------------------------
    // SVA_009: REG_LOCK Hardware Protection Invariant
    //--------------------------------------------------------------------------
    property p_lock_protect;
        @(posedge hclk) disable iff (!hreset_n)
        (reg_lock && $past(reg_lock) && $past(hreset_n)) |->
            ($stable(clk_en_reg) && $stable(sw_periph_rst_reg) &&
             $stable(boot_remap_reg) && $stable(arb_mode_reg) && !sw_sys_rst_trig);
    endproperty
    AST_LOCK_PROTECT: assert property (p_lock_protect)
        else $error("[SVA_009] Protected register mutated while REG_LOCK==1!");

    //--------------------------------------------------------------------------
    // SVA_010: SCRATCH1 Sticky Retention across SW / IWDG Reset
    //--------------------------------------------------------------------------
    property p_scratch1_sticky;
        @(posedge clk_64m_in) disable iff (!por_sync_h_rst_n)
        (!hreset_n && $past(por_sync_h_rst_n)) |-> $stable(scratch1_reg);
    endproperty
    AST_SCRATCH1_STICKY: assert property (p_scratch1_sticky)
        else $error("[SVA_010] Sticky SCRATCH1 changed during soft/IWDG reset!");

    //--------------------------------------------------------------------------
    // SVA_011: IRQ Masking & X-Free Outputs after Reset
    //--------------------------------------------------------------------------
    property p_irq_masking;
        @(posedge hclk) disable iff (!hreset_n)
        (sysctrl_irq === |(irq_status & irq_en)) &&
        !$isunknown({sysctrl_irq, boot_remap, arb_mode, hreadyout, hresp});
    endproperty
    AST_IRQ_MASKING: assert property (p_irq_masking)
        else $error("[SVA_011] sysctrl_irq masking mismatch or X/Z on outputs!");

endmodule : sysctrl_sva
