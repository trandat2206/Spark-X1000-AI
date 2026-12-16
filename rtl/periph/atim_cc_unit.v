//==============================================================================
// Module  : atim_cc_unit
// Project : SPARK-X1000 Mini SoC (IP #13: ATIM — Advanced-Control Timer)
// Desc    : 4 Independent Capture / Compare / PWM Channels (CH1..CH4)
//           - Output Compare: Frozen, Set, Clr, Toggle, Force 0/1, PWM1, PWM2
//           - Per-Channel Shadow Preload (OCxPE) & CMS 1/2/3 Match Filtering
//           - Input Capture: Rise / Fall / Both Edge, CNT Latch & Overcapture
//==============================================================================
`timescale 1ns/1ps

module atim_cc_unit (
    input  wire        pclk,
    input  wire        preset_n,

    // Timebase Signals from atim_timebase
    input  wire        cen_i,
    input  wire [1:0]  cms_i,
    input  wire        dir_cur_i,
    input  wire        psc_tick_i,
    input  wire [15:0] cnt_i,
    input  wire        uev_any_i,

    // Channel Configuration from atim_apb_if
    input  wire [15:0] ccmr1_i,
    input  wire [15:0] ccmr2_i,
    input  wire [15:0] ccer_i,

    // APB CCR1..4 Writes & Software Event Strobes
    input  wire [3:0]  ccr_wr_en_i,
    input  wire [15:0] ccr_wr_data_i,
    input  wire [15:0] ccr_wr_mask_i,
    input  wire [3:0]  cc_g_i,
    input  wire [3:0]  cc_if_cur_i,

    // External Input Capture Pins (from GPIO ALT[15:12])
    input  wire [3:0]  ch_in_i,

    // Outputs to atim_dtg_break & atim_apb_if
    output wire [63:0] ccr_packed_o,   // Flattened {CCR4, CCR3, CCR2, CCR1}
    output wire [3:0]  oc_ref_o,
    output wire [3:0]  cc_if_set_o,
    output wire [3:0]  cc_of_set_o,
    output wire [3:0]  cc_s_o,
    output wire [3:0]  cc_e_o,
    output wire [3:0]  cc_p_o,
    output wire [2:0]  cc_ne_o,
    output wire [2:0]  cc_np_o
);

    //--------------------------------------------------------------------------
    // 1. Unpack Per-Channel Configuration Fields
    //--------------------------------------------------------------------------
    wire [7:0] ccmr_ch [0:3];
    wire [3:0] ccer_ch [0:3];

    assign ccmr_ch[0] = ccmr1_i[7:0];
    assign ccmr_ch[1] = ccmr1_i[15:8];
    assign ccmr_ch[2] = ccmr2_i[7:0];
    assign ccmr_ch[3] = ccmr2_i[15:8];

    assign ccer_ch[0] = ccer_i[3:0];
    assign ccer_ch[1] = ccer_i[7:4];
    assign ccer_ch[2] = ccer_i[11:8];
    assign ccer_ch[3] = ccer_i[15:12];

    wire       oc_pe   [0:3];
    wire [2:0] oc_m    [0:3];
    wire [1:0] ic_edge [0:3];

    genvar g;
    generate
        for (g = 0; g < 4; g = g + 1) begin : gen_cfg
            assign cc_s_o[g]  = ccmr_ch[g][0];
            assign oc_pe[g]   = ccmr_ch[g][2];
            assign oc_m[g]    = ccmr_ch[g][5:3];
            assign ic_edge[g] = ccmr_ch[g][7:6];

            assign cc_e_o[g]  = ccer_ch[g][0];
            assign cc_p_o[g]  = ccer_ch[g][1];
        end
    endgenerate

    assign cc_ne_o = {ccer_ch[2][2], ccer_ch[1][2], ccer_ch[0][2]};
    assign cc_np_o = {ccer_ch[2][3], ccer_ch[1][3], ccer_ch[0][3]};

    //--------------------------------------------------------------------------
    // 2. Per-Channel CCR, Shadow Preload, OC Reference & Input Capture
    //--------------------------------------------------------------------------
    reg [15:0] ccr_reg    [0:3];
    reg [15:0] ccr_shadow [0:3];
    reg [3:0]  oc_reg;
    reg [3:0]  ch_in_d1;

    wire       cms_if_allow;
    assign cms_if_allow = (cms_i == 2'b00) ? 1'b1 :
                          (cms_i == 2'b01) ? dir_cur_i :
                          (cms_i == 2'b10) ? (~dir_cur_i) :
                                             1'b1;

    wire [15:0] ccr_eff    [0:3];
    wire [3:0]  raw_match;
    wire [3:0]  ic_cap_evt;

    generate
        for (g = 0; g < 4; g = g + 1) begin : gen_ch
            wire ic_rise     = ch_in_i[g] && (!ch_in_d1[g]);
            wire ic_fall     = (!ch_in_i[g]) && ch_in_d1[g];
            wire ic_edge_hit = (ic_edge[g] == 2'b00) ? ic_rise :
                               (ic_edge[g] == 2'b01) ? ic_fall :
                                                       (ic_rise || ic_fall);

            wire lt_ccr;
            reg  oc_mux;

            assign ccr_packed_o[g*16 +: 16] = ccr_reg[g];
            assign ccr_eff[g] = oc_pe[g] ? ccr_shadow[g] : ccr_reg[g];
            assign lt_ccr     = (cnt_i < ccr_eff[g]);

            // Compare match qualified on active counter tick
            assign raw_match[g] = cen_i && psc_tick_i && (!cc_s_o[g]) &&
                                  (cnt_i == ccr_eff[g]);

            // Input capture event (External edge when enabled, or SW EGR.CCxG)
            assign ic_cap_evt[g] = cc_s_o[g] && ((cc_e_o[g] && ic_edge_hit) || cc_g_i[g]);

            // Interrupt & Overcapture Event Pulses
            assign cc_if_set_o[g] = cc_s_o[g] ? ic_cap_evt[g] :
                                    ((raw_match[g] && cms_if_allow) || cc_g_i[g]);
            assign cc_of_set_o[g] = ic_cap_evt[g] && cc_if_cur_i[g];

            // 8 Output Compare / PWM Modes
            always @(*) begin
                case (oc_m[g])
                    3'b100:  oc_mux = 1'b0;       // Force Inactive
                    3'b101:  oc_mux = 1'b1;       // Force Active
                    3'b110:  oc_mux = lt_ccr;     // PWM Mode 1 (Active if CNT < CCR)
                    3'b111:  oc_mux = ~lt_ccr;    // PWM Mode 2 (Active if CNT >= CCR)
                    default: oc_mux = oc_reg[g];  // Frozen / Set / Clr / Toggle
                endcase
            end

            assign oc_ref_o[g] = oc_mux;
        end
    endgenerate

    //--------------------------------------------------------------------------
    // 3. Sequential Update for CCRx, Shadow Preload, OC Reg & Edge Memory
    //--------------------------------------------------------------------------
    integer i;
    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            oc_reg   <= 4'b0000;
            ch_in_d1 <= 4'b0000;
            for (i = 0; i < 4; i = i + 1) begin
                ccr_reg[i]    <= 16'd0;
                ccr_shadow[i] <= 16'd0;
            end
        end else begin
            ch_in_d1 <= ch_in_i;

            for (i = 0; i < 4; i = i + 1) begin
                // CCR Register: HW Input Capture > APB Write
                if (ic_cap_evt[i]) begin
                    ccr_reg[i] <= cnt_i;
                end else if (ccr_wr_en_i[i]) begin
                    ccr_reg[i] <= (ccr_reg[i] & (~ccr_wr_mask_i)) |
                                  (ccr_wr_data_i & ccr_wr_mask_i);
                end

                // CCR Shadow Preload Register
                if ((!oc_pe[i]) || uev_any_i) begin
                    ccr_shadow[i] <= ccr_reg[i];
                end

                // Non-PWM Output Compare Registered State (Set / Clr / Toggle)
                if (raw_match[i]) begin
                    case (oc_m[i])
                        3'b001:  oc_reg[i] <= 1'b1;
                        3'b010:  oc_reg[i] <= 1'b0;
                        3'b011:  oc_reg[i] <= ~oc_reg[i];
                        default: ;
                    endcase
                end else if (oc_m[i] == 3'b100) begin
                    oc_reg[i] <= 1'b0;
                end else if (oc_m[i] == 3'b101) begin
                    oc_reg[i] <= 1'b1;
                end
            end
        end
    end

endmodule
