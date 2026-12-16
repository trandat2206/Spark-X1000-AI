//==============================================================================
// Module  : atim_dtg_break
// Project : SPARK-X1000 Mini SoC (IP #13: ATIM — Advanced-Control Timer)
// Desc    : Safety-Critical Output Stage — 3-Pair Non-Overlapping Dead-Time
//           Generators (CH1/1N, CH2/2N, CH3/3N), Hardware Break Fault (BKIN),
//           Polarity Inversion & Safe Off-State Mux (MOE / OSSI / OIS)
//           Guaranteed Invariants:
//             1. !(ch_act[k] && chn_act[k]) ALWAYS (Zero Shoot-Through)
//             2. >= DTG pclk1 cycles off-gap before opposite turn-on
//==============================================================================
`timescale 1ns/1ps

module atim_dtg_break (
    input  wire       pclk,
    input  wire       preset_n,

    // Raw OC Reference & Channel Controls from atim_cc_unit
    input  wire [3:0] oc_ref_i,
    input  wire [3:0] cc_s_i,       // 1 = Input Capture -> Force ch_oe=0
    input  wire [3:0] cc_e_i,
    input  wire [3:0] cc_p_i,
    input  wire [2:0] cc_ne_i,
    input  wire [2:0] cc_np_i,

    // Break & Dead-Time Configuration from atim_apb_if
    input  wire [3:0] ois_ch_i,     // {OIS4, OIS3, OIS2, OIS1}
    input  wire [2:0] ois_chn_i,    // {OIS3N, OIS2N, OIS1N}
    input  wire [7:0] dtg_i,        // 0..255 pclk1 cycles (0..7.97 us @ 32 MHz)
    input  wire       ossi_i,       // 1 = Drive OIS when MOE=0, 0 = Hi-Z
    input  wire       bke_i,        // Break Input Enable
    input  wire       bkp_i,        // Break Polarity (0=Active-Low, 1=Active-High)
    input  wire       moe_i,        // Main Output Enable
    input  wire       bg_pulse_i,   // Software Break strobe (ATIM_EGR.BG)
    input  wire       bkin_in_i,    // Hardware Break Fault pin (GPIO[19])

    // Break Status Feedback to atim_apb_if
    output wire       bkin_active_o,
    output wire       brk_event_o,

    // Split Power Outputs (-> GPIO ALT[18:12], Zero Internal Tri-State)
    output reg  [3:0] ch_out_o,
    output reg  [3:0] ch_oe_o,
    output reg  [2:0] chn_out_o,
    output reg  [2:0] chn_oe_o
);

    //--------------------------------------------------------------------------
    // 1. Zero-Latency Break Fault Qualification
    //--------------------------------------------------------------------------
    assign bkin_active_o = bke_i && (bkp_i ? bkin_in_i : (~bkin_in_i));
    assign brk_event_o   = bkin_active_o || bg_pulse_i;

    //--------------------------------------------------------------------------
    // 2. Three Independent Symmetric Dead-Time Generators (Pairs 0..2)
    //    - 0-cycle turn-off, DTG-cycle turn-on delay, narrow-pulse safe
    //--------------------------------------------------------------------------
    reg  [7:0] dt_wait_hi [0:2];
    reg  [7:0] dt_wait_lo [0:2];
    wire [2:0] ch_act;
    wire [2:0] chn_act;

    genvar k;
    generate
        for (k = 0; k < 3; k = k + 1) begin : gen_dtg
            assign ch_act[k]  = (dtg_i == 8'd0) ? oc_ref_i[k] :
                                (oc_ref_i[k] && (dt_wait_hi[k] == 8'd0));
            assign chn_act[k] = (dtg_i == 8'd0) ? (~oc_ref_i[k]) :
                                ((~oc_ref_i[k]) && (dt_wait_lo[k] == 8'd0));
        end
    endgenerate

    integer p;
    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            for (p = 0; p < 3; p = p + 1) begin
                dt_wait_hi[p] <= 8'd0;
                dt_wait_lo[p] <= 8'd0;
            end
        end else begin
            for (p = 0; p < 3; p = p + 1) begin
                // Whenever low-side is active, arm high-side dead-time lockout
                if (chn_act[p]) begin
                    dt_wait_hi[p] <= dtg_i;
                end else if (dt_wait_hi[p] != 8'd0) begin
                    dt_wait_hi[p] <= dt_wait_hi[p] - 8'd1;
                end

                // Whenever high-side is active, arm low-side dead-time lockout
                if (ch_act[p]) begin
                    dt_wait_lo[p] <= dtg_i;
                end else if (dt_wait_lo[p] != 8'd0) begin
                    dt_wait_lo[p] <= dt_wait_lo[p] - 8'd1;
                end
            end
        end
    end

    //--------------------------------------------------------------------------
    // 3. Output Polarity, Safe Off-State (MOE/OSSI/OIS) & IC Tri-State Mux
    //--------------------------------------------------------------------------
    wire [3:0] main_act;
    assign main_act = {oc_ref_i[3], ch_act[2:0]};

    integer i;
    always @(*) begin
        // Main Channels CH1..CH4
        for (i = 0; i < 4; i = i + 1) begin
            if (cc_s_i[i]) begin
                // Input Capture Mode: strictly disable output driver (SVA_A06)
                ch_oe_o[i]  = 1'b0;
                ch_out_o[i] = 1'b0;
            end else if (moe_i) begin
                ch_oe_o[i]  = cc_e_i[i];
                ch_out_o[i] = cc_e_i[i] ? (main_act[i] ^ cc_p_i[i]) : ois_ch_i[i];
            end else begin
                // Safe Off-State (MOE == 0 -> SVA_A05)
                ch_oe_o[i]  = ossi_i && cc_e_i[i];
                ch_out_o[i] = ois_ch_i[i];
            end
        end

        // Complementary Channels CH1N..CH3N
        for (i = 0; i < 3; i = i + 1) begin
            if (cc_s_i[i]) begin
                chn_oe_o[i]  = 1'b0;
                chn_out_o[i] = 1'b0;
            end else if (moe_i) begin
                chn_oe_o[i]  = cc_ne_i[i];
                chn_out_o[i] = cc_ne_i[i] ? (chn_act[i] ^ cc_np_i[i]) : ois_chn_i[i];
            end else begin
                chn_oe_o[i]  = ossi_i && cc_ne_i[i];
                chn_out_o[i] = ois_chn_i[i];
            end
        end
    end

endmodule
