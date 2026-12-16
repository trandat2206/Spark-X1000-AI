//==============================================================================
// Module  : iwdg_lsi_core
// Project : SPARK-X1000 Mini SoC (IP #10: IWDG — Independent Watchdog)
// Desc    : Independent 32 kHz Watchdog Core (Reset ONLY by System lsi_rst_n)
//           - Irreversible Sticky Activation (0xCCCC -> wdg_active_l = 1)
//           - 8-Bit Prescaler (/4, /8, /16, /32, /64, /128, /256)
//           - 12-Bit Down-Counter + Window Violation Guard + Early Warning
//           - Sticky iwdg_rst_req -> SYSCTRL Reset Stretcher
//==============================================================================
`timescale 1ns/1ps

module iwdg_lsi_core (
    input  wire        lsi_clk,
    input  wire        lsi_rst_n,

    // MCP-Stable Holding Registers from pclk domain (sampled ONLY on *_fire_l)
    input  wire [2:0]  pr_hold_i,
    input  wire [11:0] rlr_hold_i,
    input  wire [11:0] winr_hold_i,
    input  wire [11:0] ew_hold_i,

    // Single-Cycle Synchronized Capture Strobes from iwdg_cdc_bridge
    input  wire        pr_fire_i,
    input  wire        rlr_fire_i,
    input  wire        winr_fire_i,
    input  wire        ew_fire_i,
    input  wire        kick_fire_i,

    // Synchronized Level Controls from iwdg_cdc_bridge
    input  wire        start_i,
    input  wire        dbg_freeze_i,

    // Outputs back to iwdg_cdc_bridge & SYSCTRL
    output reg         wdg_active_o,
    output reg         ewi_tog_o,
    output reg  [11:0] cnt_gray_o,
    output reg         iwdg_rst_req_o
);

    //--------------------------------------------------------------------------
    // 1. Active LSI-Domain Registers
    //--------------------------------------------------------------------------
    reg [2:0]  pr_l;
    reg [11:0] rlr_l;
    reg [11:0] winr_l;
    reg [11:0] ew_thresh_l;

    reg [7:0]  psc_cnt_l;
    reg [11:0] cnt_l;
    reg        ewi_armed_l;

    //--------------------------------------------------------------------------
    // 2. Prescaler Threshold Decode (Div 4..256; PR=7 clamped to 256)
    //--------------------------------------------------------------------------
    reg [7:0] psc_max;
    always @(*) begin
        case (pr_l)
            3'd0:    psc_max = 8'd3;   // /4
            3'd1:    psc_max = 8'd7;   // /8
            3'd2:    psc_max = 8'd15;  // /16
            3'd3:    psc_max = 8'd31;  // /32
            3'd4:    psc_max = 8'd63;  // /64
            3'd5:    psc_max = 8'd127; // /128
            default: psc_max = 8'd255; // /256 (PR=6 and PR=7)
        endcase
    end

    //--------------------------------------------------------------------------
    // 3. Combinational Next-State Calculation (Keeps cnt_l & cnt_gray_o Aligned)
    //--------------------------------------------------------------------------
    wire        start_rising;
    wire [11:0] eff_rlr;
    wire        psc_tick;
    wire        win_viol_now;
    wire        timeout_now;
    wire        kick_reload_ok;
    wire        reload_now;
    reg  [11:0] next_cnt_l;

    assign start_rising   = start_i && (!wdg_active_o);
    assign eff_rlr        = rlr_fire_i ? rlr_hold_i : rlr_l;

    assign psc_tick       = wdg_active_o && (!dbg_freeze_i) && (!iwdg_rst_req_o) &&
                            (psc_cnt_l >= psc_max);

    // Window violation: Kick arrives while active & cnt_l > winr_l (unless WINR update)
    assign win_viol_now   = wdg_active_o && (!iwdg_rst_req_o) &&
                            kick_fire_i && (!winr_fire_i) && (cnt_l > winr_l);

    // Normal Kick reload (or Kick before start)
    assign kick_reload_ok = kick_fire_i && (!win_viol_now);
    assign reload_now     = winr_fire_i || kick_reload_ok;

    // Timeout underflow: counter at 0 receives a prescaler tick without reload
    assign timeout_now    = psc_tick && (cnt_l == 12'd0) && (!reload_now);

    always @(*) begin
        next_cnt_l = cnt_l;
        if (iwdg_rst_req_o || win_viol_now || timeout_now) begin
            next_cnt_l = cnt_l; // Hold counter frozen once reset request asserts
        end else if (start_rising) begin
            next_cnt_l = eff_rlr;
        end else if (!wdg_active_o) begin
            if (rlr_fire_i) begin
                next_cnt_l = rlr_hold_i;
            end else if (reload_now) begin
                next_cnt_l = eff_rlr;
            end
        end else if (reload_now) begin
            next_cnt_l = eff_rlr;
        end else if (psc_tick) begin
            next_cnt_l = cnt_l - 12'd1;
        end
    end

    //--------------------------------------------------------------------------
    // 4. Sequential Independent 32 kHz Watchdog Logic
    //--------------------------------------------------------------------------
    always @(posedge lsi_clk or negedge lsi_rst_n) begin
        if (!lsi_rst_n) begin
            pr_l           <= 3'd0;
            rlr_l          <= 12'hFFF;
            winr_l         <= 12'hFFF;
            ew_thresh_l    <= 12'h000;
            wdg_active_o   <= 1'b0;
            psc_cnt_l      <= 8'd0;
            cnt_l          <= 12'hFFF;
            cnt_gray_o     <= 12'h800; // Gray(12'hFFF) == 12'h800
            ewi_armed_l    <= 1'b1;
            ewi_tog_o      <= 1'b0;
            iwdg_rst_req_o <= 1'b0;
        end else begin
            // 4A. MCP-Safe Configuration Register Updates
            if (pr_fire_i)   pr_l        <= pr_hold_i;
            if (rlr_fire_i)  rlr_l       <= rlr_hold_i;
            if (winr_fire_i) winr_l      <= winr_hold_i;
            if (ew_fire_i)   ew_thresh_l <= ew_hold_i;

            // 4B. Irreversible Watchdog Start Latch (Cleared ONLY by !lsi_rst_n)
            if (start_i) begin
                wdg_active_o <= 1'b1;
            end

            // 4C. Sticky Watchdog Reset Request (Cleared ONLY by !lsi_rst_n)
            if (win_viol_now || timeout_now) begin
                iwdg_rst_req_o <= 1'b1;
            end

            // 4D. 8-Bit Prescaler Counter
            if (start_rising || reload_now || psc_tick) begin
                psc_cnt_l <= 8'd0;
            end else if (wdg_active_o && (!dbg_freeze_i) && (!iwdg_rst_req_o)) begin
                psc_cnt_l <= psc_cnt_l + 8'd1;
            end

            // 4E. 12-Bit Down-Counter & Aligned Glitch-Free Registered Gray Output
            cnt_l      <= next_cnt_l;
            cnt_gray_o <= next_cnt_l ^ {1'b0, next_cnt_l[11:1]};

            // 4F. Early Warning One-Per-Cycle Armed Toggle Generator
            if (start_rising || reload_now) begin
                ewi_armed_l <= 1'b1;
            end else if (ew_fire_i && (next_cnt_l > ew_hold_i)) begin
                ewi_armed_l <= 1'b1;
            end else if (wdg_active_o && (!dbg_freeze_i) && (!iwdg_rst_req_o) &&
                         ewi_armed_l && (cnt_l <= ew_thresh_l)) begin
                ewi_tog_o   <= ~ewi_tog_o;
                ewi_armed_l <= 1'b0;
            end
        end
    end

endmodule
