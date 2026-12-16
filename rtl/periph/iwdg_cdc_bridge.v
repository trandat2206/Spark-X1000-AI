//==============================================================================
// Module  : iwdg_cdc_bridge
// Project : SPARK-X1000 Mini SoC (IP #10: IWDG — Independent Watchdog)
// Desc    : Dedicated Clock-Domain Crossing Boundary (pclk 16MHz <-> lsi_clk 32kHz)
//           - 5x 4-Phase Level Req/Ack Handshakes (PR, RLR, WINR, EW, KICK)
//           - 3x Level 2-FF Synchronizers (start, dbg_freeze, wdg_active)
//           - 1x Toggle Event Synchronizer with Post-Reset Arming Guard (EWI)
//           - 12-Bit Gray-Code Counter Synchronizer (Reset=12'h800 -> Bin 12'hFFF)
//==============================================================================
`timescale 1ns/1ps

module iwdg_cdc_bridge (
    // Domain A: APB2 (16 MHz)
    input  wire        pclk,
    input  wire        preset_n,

    // Domain B: Independent Always-On LSI (32 kHz)
    input  wire        lsi_clk,
    input  wire        lsi_rst_n,

    // 5x 4-Phase Handshake Triggers from iwdg_apb_if (pclk domain)
    input  wire        pr_trig_p,
    input  wire        rlr_trig_p,
    input  wire        winr_trig_p,
    input  wire        ew_trig_p,
    input  wire        kick_trig_p,

    // 5x CDC Busy Status Flags back to iwdg_apb_if (pclk domain)
    output wire        pvu_p,
    output wire        rvu_p,
    output wire        wvu_p,
    output wire        ewu_p,
    output wire        ku_p,

    // 5x Single-Cycle Capture Pulses to iwdg_lsi_core (lsi_clk domain)
    output wire        pr_fire_l,
    output wire        rlr_fire_l,
    output wire        winr_fire_l,
    output wire        ew_fire_l,
    output wire        kick_fire_l,

    // Level Control Crossings (pclk <-> lsi_clk)
    input  wire        start_p,
    output wire        start_l,
    input  wire        dbg_freeze_p,
    output wire        dbg_freeze_l,
    input  wire        wdg_active_l,
    output wire        wdg_run_p,

    // Early Warning Toggle Event Crossing (lsi_clk -> pclk)
    input  wire        ewi_tog_l,
    output wire        ewi_pulse_p,

    // 12-Bit Gray-Code Counter Observation Crossing (lsi_clk -> pclk)
    input  wire [11:0] cnt_gray_l,
    output wire [11:0] cnt_obs_p
);

    //--------------------------------------------------------------------------
    // 1. Five 4-Phase Level Req/Ack Handshakes (pclk -> lsi_clk -> pclk)
    //    Vector bit map: [0]=PR, [1]=RLR, [2]=WINR, [3]=EW, [4]=KICK
    //    Idle state is strictly (req_p=0, ack_l=0) -> immune to local preset_n!
    //--------------------------------------------------------------------------
    wire [4:0] trig_p;
    reg  [4:0] req_p;
    reg  [4:0] req_l_ff1;
    reg  [4:0] req_l_ff2;
    reg  [4:0] ack_l;
    reg  [4:0] ack_p_ff1;
    reg  [4:0] ack_p_ff2;

    wire [4:0] busy_p;
    wire [4:0] fire_l;
    integer    k;

    assign trig_p = {kick_trig_p, ew_trig_p, winr_trig_p, rlr_trig_p, pr_trig_p};
    assign busy_p = req_p | ack_p_ff2;

    assign {ku_p, ewu_p, wvu_p, rvu_p, pvu_p} = busy_p;

    // pclk side: launch req_p on trigger (when idle), drop req_p when ack returns
    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            req_p     <= 5'b00000;
            ack_p_ff1 <= 5'b00000;
            ack_p_ff2 <= 5'b00000;
        end else begin
            ack_p_ff1 <= ack_l;
            ack_p_ff2 <= ack_p_ff1;

            for (k = 0; k < 5; k = k + 1) begin
                if (req_p[k] && ack_p_ff2[k]) begin
                    req_p[k] <= 1'b0;
                end else if (trig_p[k] && (!busy_p[k])) begin
                    req_p[k] <= 1'b1;
                end
            end
        end
    end

    // lsi_clk side: 2-FF sync of req_p, 1-cycle fire_l on rising edge, drive ack_l
    always @(posedge lsi_clk or negedge lsi_rst_n) begin
        if (!lsi_rst_n) begin
            req_l_ff1 <= 5'b00000;
            req_l_ff2 <= 5'b00000;
            ack_l     <= 5'b00000;
        end else begin
            req_l_ff1 <= req_p;
            req_l_ff2 <= req_l_ff1;
            ack_l     <= req_l_ff2;
        end
    end

    assign fire_l = req_l_ff2 & (~ack_l);
    assign {kick_fire_l, ew_fire_l, winr_fire_l, rlr_fire_l, pr_fire_l} = fire_l;

    //--------------------------------------------------------------------------
    // 2. Three Level 2-FF Synchronizers (start, dbg_freeze, wdg_active)
    //--------------------------------------------------------------------------
    reg start_l_ff1, start_l_ff2;
    reg dbg_l_ff1,   dbg_l_ff2;
    reg run_p_ff1,   run_p_ff2;

    always @(posedge lsi_clk or negedge lsi_rst_n) begin
        if (!lsi_rst_n) begin
            start_l_ff1 <= 1'b0;
            start_l_ff2 <= 1'b0;
            dbg_l_ff1   <= 1'b0;
            dbg_l_ff2   <= 1'b0;
        end else begin
            start_l_ff1 <= start_p;
            start_l_ff2 <= start_l_ff1;
            dbg_l_ff1   <= dbg_freeze_p;
            dbg_l_ff2   <= dbg_l_ff1;
        end
    end

    assign start_l      = start_l_ff2;
    assign dbg_freeze_l = dbg_l_ff2;

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            run_p_ff1 <= 1'b0;
            run_p_ff2 <= 1'b0;
        end else begin
            run_p_ff1 <= wdg_active_l;
            run_p_ff2 <= run_p_ff1;
        end
    end

    assign wdg_run_p = run_p_ff2;

    //--------------------------------------------------------------------------
    // 3. Early Warning Toggle Event Synchronizer (lsi_clk -> pclk)
    //    Post-reset 3-cycle arming guard prevents spurious pulse after local preset_n
    //--------------------------------------------------------------------------
    reg       ewi_p_ff1;
    reg       ewi_p_ff2;
    reg       ewi_p_d1;
    reg [1:0] ewi_arm_cnt;

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            ewi_p_ff1   <= 1'b0;
            ewi_p_ff2   <= 1'b0;
            ewi_p_d1    <= 1'b0;
            ewi_arm_cnt <= 2'd0;
        end else begin
            ewi_p_ff1 <= ewi_tog_l;
            ewi_p_ff2 <= ewi_p_ff1;
            ewi_p_d1  <= ewi_p_ff2;

            if (ewi_arm_cnt != 2'd3) begin
                ewi_arm_cnt <= ewi_arm_cnt + 2'd1;
            end
        end
    end

    assign ewi_pulse_p = (ewi_arm_cnt == 2'd3) && (ewi_p_ff2 ^ ewi_p_d1);

    //--------------------------------------------------------------------------
    // 4. 12-Bit Gray-Code Counter Synchronizer (lsi_clk -> pclk)
    //    Gray(12'hFFF) == 12'h800 -> clean reset value 12'hFFF on IWDG_CNT
    //--------------------------------------------------------------------------
    reg  [11:0] gray_p_ff1;
    reg  [11:0] gray_p_ff2;
    reg  [11:0] bin_obs;
    integer     b;

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            gray_p_ff1 <= 12'h800;
            gray_p_ff2 <= 12'h800;
        end else begin
            gray_p_ff1 <= cnt_gray_l;
            gray_p_ff2 <= gray_p_ff1;
        end
    end

    // Gray-to-Binary Combinational Conversion
    always @(*) begin
        bin_obs[11] = gray_p_ff2[11];
        for (b = 10; b >= 0; b = b - 1) begin
            bin_obs[b] = bin_obs[b + 1] ^ gray_p_ff2[b];
        end
    end

    assign cnt_obs_p = bin_obs;

endmodule
