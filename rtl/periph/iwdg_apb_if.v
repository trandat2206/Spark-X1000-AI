//==============================================================================
// Module  : iwdg_apb_if
// Project : SPARK-X1000 Mini SoC (IP #10: IWDG — Independent Watchdog)
// Desc    : AMBA 3/4 APB2 Slave Interface (PSEL[2], Base: 0x4000_2000, 0-WS)
//           - Magic Key Unlock (0x5555), Kick (0xAAAA), Start (0xCCCC)
//           - MCP Write-Protection while CDC Busy Flags (*VU) are asserted
//           - Early Warning Interrupt Flag (EWIF: HW Set > SW W1C) -> INTC[0]
//==============================================================================
`timescale 1ns/1ps

module iwdg_apb_if (
    input  wire        pclk,
    input  wire        preset_n,

    // AMBA 3/4 APB2 Slave Interface (PSEL[2])
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [11:0] paddr,
    input  wire [31:0] pwdata,
    input  wire [3:0]  pstrb,
    output reg  [31:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // External Debug Freeze Input & Interrupt Output (-> INTC IRQ[0])
    input  wire        dbg_freeze_i,
    output wire        iwdg_ewi_irq_o,

    // MCP-Stable Holding Registers & Triggers to iwdg_cdc_bridge / iwdg_lsi_core
    output reg  [2:0]  pr_hold_o,
    output reg  [11:0] rlr_hold_o,
    output reg  [11:0] winr_hold_o,
    output reg  [11:0] ew_hold_o,

    output wire        pr_trig_o,
    output wire        rlr_trig_o,
    output wire        winr_trig_o,
    output wire        ew_trig_o,
    output wire        kick_trig_o,
    output reg         start_o,
    output reg         dbg_freeze_req_o,

    // Synchronized Status & Observation Inputs from iwdg_cdc_bridge
    input  wire        pvu_i,
    input  wire        rvu_i,
    input  wire        wvu_i,
    input  wire        ewu_i,
    input  wire        ku_i,
    input  wire        wdg_run_i,
    input  wire        ewi_pulse_i,
    input  wire [11:0] cnt_obs_i
);

    //--------------------------------------------------------------------------
    // Register Word Indices (paddr[11:2]) & Magic Keys
    //--------------------------------------------------------------------------
    localparam [9:0]  REG_KR       = 10'd0; // 0x000 WO
    localparam [9:0]  REG_PR       = 10'd1; // 0x004 R/W*
    localparam [9:0]  REG_RLR      = 10'd2; // 0x008 R/W*
    localparam [9:0]  REG_SR       = 10'd3; // 0x00C RO/W1C
    localparam [9:0]  REG_WINR     = 10'd4; // 0x010 R/W*
    localparam [9:0]  REG_EWCR     = 10'd5; // 0x014 R/W*
    localparam [9:0]  REG_CNT      = 10'd6; // 0x018 RO
    localparam [9:0]  REG_DBG_CTRL = 10'd7; // 0x01C R/W*

    localparam [15:0] KEY_UNLOCK   = 16'h5555;
    localparam [15:0] KEY_KICK     = 16'hAAAA;
    localparam [15:0] KEY_START    = 16'hCCCC;

    wire [9:0]  word_idx;
    wire        addr_oor;
    wire        apb_access;
    wire        apb_wr_valid;
    wire [31:0] wmask;

    reg         unlocked_reg;
    reg         ewie_reg;
    reg         ewif_reg;
    reg         dbg_freeze_en_reg;

    assign word_idx       = paddr[11:2];
    assign addr_oor       = (word_idx > REG_DBG_CTRL);
    assign apb_access     = psel && penable;
    assign apb_wr_valid   = apb_access && pwrite && (!addr_oor);

    assign pready         = 1'b1; // 0-Wait-State APB2 Slave
    assign pslverr        = apb_access && addr_oor;
    assign wmask          = {{8{pstrb[3]}}, {8{pstrb[2]}}, {8{pstrb[1]}}, {8{pstrb[0]}}};

    assign iwdg_ewi_irq_o = ewif_reg && ewie_reg;

    //--------------------------------------------------------------------------
    // 1. Combinational 1-Cycle CDC Handshake Launch Qualifiers (MCP-Safe)
    //--------------------------------------------------------------------------
    wire kr_wr_valid;
    wire pr_wr_ok;
    wire rlr_wr_ok;
    wire winr_wr_ok;
    wire ew_thresh_wr_ok;

    // Magic Key requires both lower byte strobes enabled (pstrb[1:0] == 2'b11)
    assign kr_wr_valid     = apb_wr_valid && (word_idx == REG_KR) && (pstrb[1:0] == 2'b11);

    assign pr_wr_ok        = apb_wr_valid && (word_idx == REG_PR)   && unlocked_reg && (!pvu_i) && pstrb[0];
    assign rlr_wr_ok       = apb_wr_valid && (word_idx == REG_RLR)  && unlocked_reg && (!rvu_i) && (|pstrb[1:0]);
    assign winr_wr_ok      = apb_wr_valid && (word_idx == REG_WINR) && unlocked_reg && (!wvu_i) && (|pstrb[1:0]);
    assign ew_thresh_wr_ok = apb_wr_valid && (word_idx == REG_EWCR) && unlocked_reg && (!ewu_i) && (|pstrb[1:0]);

    assign pr_trig_o       = pr_wr_ok;
    assign rlr_trig_o      = rlr_wr_ok;
    assign winr_trig_o     = winr_wr_ok;
    assign ew_trig_o       = ew_thresh_wr_ok;
    assign kick_trig_o     = kr_wr_valid && (pwdata[15:0] == KEY_KICK) && (!ku_i);

    //--------------------------------------------------------------------------
    // 2. Sequential APB2 CSR & Holding Register Logic
    //--------------------------------------------------------------------------
    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            unlocked_reg      <= 1'b0;
            start_o           <= 1'b0;
            pr_hold_o         <= 3'd0;
            rlr_hold_o        <= 12'hFFF;
            winr_hold_o       <= 12'hFFF;
            ew_hold_o         <= 12'h000;
            ewie_reg          <= 1'b0;
            ewif_reg          <= 1'b0;
            dbg_freeze_en_reg <= 1'b0;
            dbg_freeze_req_o  <= 1'b0;
        end else begin
            // Registered glitch-free debug freeze control crossing to lsi_clk
            dbg_freeze_req_o <= dbg_freeze_en_reg && dbg_freeze_i;

            // 2A. Magic Key Decoder (IWDG_KR)
            if (kr_wr_valid) begin
                if (pwdata[15:0] == KEY_UNLOCK) begin
                    unlocked_reg <= 1'b1;
                end else if (pwdata[15:0] == KEY_START) begin
                    unlocked_reg <= 1'b0;
                    start_o      <= 1'b1; // Sticky in pclk; sticky in lsi_clk too
                end else begin
                    // KEY_KICK (0xAAAA) or any other key immediately re-locks
                    unlocked_reg <= 1'b0;
                end
            end

            // 2B. MCP-Protected Holding Registers (Never written while *VU==1)
            if (pr_wr_ok) begin
                pr_hold_o <= pwdata[2:0];
            end
            if (rlr_wr_ok) begin
                rlr_hold_o <= (rlr_hold_o & (~wmask[11:0])) | (pwdata[11:0] & wmask[11:0]);
            end
            if (winr_wr_ok) begin
                winr_hold_o <= (winr_hold_o & (~wmask[11:0])) | (pwdata[11:0] & wmask[11:0]);
            end
            if (ew_thresh_wr_ok) begin
                ew_hold_o <= (ew_hold_o & (~wmask[11:0])) | (pwdata[11:0] & wmask[11:0]);
            end

            // 2C. EWIE (Always writable regardless of lock/EWU) & DBG_FREEZE_EN (Locked)
            if (apb_wr_valid && (word_idx == REG_EWCR) && pstrb[1]) begin
                ewie_reg <= pwdata[15];
            end
            if (apb_wr_valid && (word_idx == REG_DBG_CTRL) && unlocked_reg && pstrb[0]) begin
                dbg_freeze_en_reg <= pwdata[0];
            end

            // 2D. Early Warning Interrupt Flag (Priority: HW Set > SW W1C)
            if (ewi_pulse_i) begin
                ewif_reg <= 1'b1;
            end else if (apb_wr_valid && (word_idx == REG_SR) && pstrb[2] && pwdata[16]) begin
                ewif_reg <= 1'b0;
            end
        end
    end

    //--------------------------------------------------------------------------
    // 3. Combinational APB Read Multiplexer
    //--------------------------------------------------------------------------
    always @(*) begin
        prdata = 32'h0000_0000;
        if (psel && (!pwrite) && (!addr_oor)) begin
            case (word_idx)
                REG_KR:       prdata = 32'h0000_0000; // WO reads 0
                REG_PR:       prdata = {29'd0, pr_hold_o};
                REG_RLR:      prdata = {20'd0, rlr_hold_o};
                REG_SR:       prdata = {15'd0, ewif_reg, 6'd0, unlocked_reg, wdg_run_i,
                                        3'd0, ku_i, ewu_i, wvu_i, rvu_i, pvu_i};
                REG_WINR:     prdata = {20'd0, winr_hold_o};
                REG_EWCR:     prdata = {16'd0, ewie_reg, 3'd0, ew_hold_o};
                REG_CNT:      prdata = {20'd0, cnt_obs_i};
                REG_DBG_CTRL: prdata = {31'd0, dbg_freeze_en_reg};
                default:      prdata = 32'h0000_0000;
            endcase
        end
    end

endmodule
