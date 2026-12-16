//==============================================================================
// Module  : intc_prio_arb
// Project : SPARK-X1000 Mini SoC (IP #6: INTC)
// Desc    : 5-Stage Balanced 32->1 Priority Arbiter (4 Levels, Lowest-ID Tie-Break)
//           + 4-Deep Hardware Priority Nesting Stack (LIFO) & Dynamic Threshold
//==============================================================================
`timescale 1ns/1ps

module intc_prio_arb (
    input  wire        hclk,
    input  wire        hreset_n,

    // Control & Configuration from intc_ahb_if
    input  wire        global_en_i,
    input  wire        nest_en_i,
    input  wire [2:0]  sw_thresh_i,      // 0..4 (>4 clamped to 4)
    input  wire [31:0] ier_i,
    input  wire [63:0] prio_packed_i,    // 32 x 2-bit priorities (0..3)
    input  wire [31:0] eff_pend_i,

    // Atomic Claim / Complete Strobes from intc_ahb_if
    input  wire        claim_fire_i,
    input  wire        comp_fire_i,
    input  wire [4:0]  comp_id_i,

    // Status & Winner Outputs
    output wire        win_valid_o,
    output wire [4:0]  win_id_o,
    output wire [1:0]  win_prio_o,
    output wire [2:0]  eff_thresh_o,
    output reg  [31:0] active_mask_o,
    output reg  [2:0]  nest_depth_o,
    output wire        nest_err_pulse_o,

    // CPU Core Interrupt Outputs
    output wire        cpu_irq_o,
    output wire [4:0]  cpu_irq_id_o,
    output wire [1:0]  cpu_irq_prio_o
);

    //--------------------------------------------------------------------------
    // 1. 4-Deep Hardware Nesting Stack (LIFO) & Effective Threshold
    //--------------------------------------------------------------------------
    reg [4:0] stack_id   [0:3];
    reg [1:0] stack_prio [0:3];

    reg [4:0] top_id;
    reg [1:0] top_prio;
    reg [2:0] active_min;
    wire [2:0] sw_thresh_clamped;

    always @(*) begin
        case (nest_depth_o)
            3'd1:    begin top_id = stack_id[0]; top_prio = stack_prio[0]; end
            3'd2:    begin top_id = stack_id[1]; top_prio = stack_prio[1]; end
            3'd3:    begin top_id = stack_id[2]; top_prio = stack_prio[2]; end
            3'd4:    begin top_id = stack_id[3]; top_prio = stack_prio[3]; end
            default: begin top_id = 5'd0;        top_prio = 2'd0;          end
        endcase
    end

    always @(*) begin
        if (nest_depth_o == 3'd0) begin
            active_min = 3'd0;
        end else if ((!nest_en_i) || (nest_depth_o >= 3'd4)) begin
            // Nesting disabled OR stack full (depth==4) -> mask all incoming IRQs
            active_min = 3'd4;
        end else begin
            active_min = {1'b0, top_prio} + 3'd1;
        end
    end

    assign sw_thresh_clamped = (sw_thresh_i > 3'd4) ? 3'd4 : sw_thresh_i;
    assign eff_thresh_o      = (sw_thresh_clamped > active_min) ? sw_thresh_clamped : active_min;

    //--------------------------------------------------------------------------
    // 2. Stage 0: 32-Source Eligibility Vector
    //--------------------------------------------------------------------------
    wire       s0_v  [0:31];
    wire [1:0] s0_p  [0:31];
    wire [4:0] s0_id [0:31];

    genvar g;
    generate
        for (g = 0; g < 32; g = g + 1) begin : gen_s0
            localparam [4:0] IRQ_IDX = g;
            wire [1:0] ch_prio;
            assign ch_prio = prio_packed_i[g*2 +: 2];
            assign s0_v[g] = eff_pend_i[g] && ier_i[g] && (!active_mask_o[g]) &&
                             ({1'b0, ch_prio} >= eff_thresh_o);
            assign s0_p[g]  = ch_prio;
            assign s0_id[g] = IRQ_IDX;
        end
    endgenerate

    //--------------------------------------------------------------------------
    // 3. Balanced 5-Stage Binary Priority Tree (32 -> 16 -> 8 -> 4 -> 2 -> 1)
    //    Left child always has smaller ID -> wins on (L_valid && (!R_valid || L_p >= R_p))
    //--------------------------------------------------------------------------
    wire       s1_v  [0:15]; wire [1:0] s1_p  [0:15]; wire [4:0] s1_id [0:15];
    wire       s2_v  [0:7];  wire [1:0] s2_p  [0:7];  wire [4:0] s2_id [0:7];
    wire       s3_v  [0:3];  wire [1:0] s3_p  [0:3];  wire [4:0] s3_id [0:3];
    wire       s4_v  [0:1];  wire [1:0] s4_p  [0:1];  wire [4:0] s4_id [0:1];

    generate
        for (g = 0; g < 16; g = g + 1) begin : gen_s1
            wire l_win = s0_v[2*g] && ((!s0_v[2*g+1]) || (s0_p[2*g] >= s0_p[2*g+1]));
            assign s1_v[g]  = s0_v[2*g] || s0_v[2*g+1];
            assign s1_p[g]  = l_win ? s0_p[2*g]  : s0_p[2*g+1];
            assign s1_id[g] = l_win ? s0_id[2*g] : s0_id[2*g+1];
        end

        for (g = 0; g < 8; g = g + 1) begin : gen_s2
            wire l_win = s1_v[2*g] && ((!s1_v[2*g+1]) || (s1_p[2*g] >= s1_p[2*g+1]));
            assign s2_v[g]  = s1_v[2*g] || s1_v[2*g+1];
            assign s2_p[g]  = l_win ? s1_p[2*g]  : s1_p[2*g+1];
            assign s2_id[g] = l_win ? s1_id[2*g] : s1_id[2*g+1];
        end

        for (g = 0; g < 4; g = g + 1) begin : gen_s3
            wire l_win = s2_v[2*g] && ((!s2_v[2*g+1]) || (s2_p[2*g] >= s2_p[2*g+1]));
            assign s3_v[g]  = s2_v[2*g] || s2_v[2*g+1];
            assign s3_p[g]  = l_win ? s2_p[2*g]  : s2_p[2*g+1];
            assign s3_id[g] = l_win ? s2_id[2*g] : s2_id[2*g+1];
        end

        for (g = 0; g < 2; g = g + 1) begin : gen_s4
            wire l_win = s3_v[2*g] && ((!s3_v[2*g+1]) || (s3_p[2*g] >= s3_p[2*g+1]));
            assign s4_v[g]  = s3_v[2*g] || s3_v[2*g+1];
            assign s4_p[g]  = l_win ? s3_p[2*g]  : s3_p[2*g+1];
            assign s4_id[g] = l_win ? s3_id[2*g] : s3_id[2*g+1];
        end
    endgenerate

    wire       s5_l_win;
    wire       s5_v;
    wire [1:0] s5_p;
    wire [4:0] s5_id;

    assign s5_l_win = s4_v[0] && ((!s4_v[1]) || (s4_p[0] >= s4_p[1]));
    assign s5_v     = s4_v[0] || s4_v[1];
    assign s5_p     = s5_l_win ? s4_p[0]  : s4_p[1];
    assign s5_id    = s5_l_win ? s4_id[0] : s4_id[1];

    assign win_valid_o    = s5_v;
    assign win_id_o       = s5_v ? s5_id : 5'd0;
    assign win_prio_o     = s5_v ? s5_p  : 2'd0;

    assign cpu_irq_o      = global_en_i && s5_v;
    assign cpu_irq_id_o   = cpu_irq_o ? s5_id : 5'd0;
    assign cpu_irq_prio_o = cpu_irq_o ? s5_p  : 2'd0;

    //--------------------------------------------------------------------------
    // 4. Sequential LIFO Stack Push (Claim) / Pop (Complete) & Error Detection
    //--------------------------------------------------------------------------
    wire comp_match;
    assign comp_match       = (nest_depth_o != 3'd0) && (comp_id_i == top_id);
    assign nest_err_pulse_o = comp_fire_i && (!comp_match);

    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            active_mask_o <= 32'h0000_0000;
            nest_depth_o  <= 3'd0;
            stack_id[0]   <= 5'd0; stack_prio[0] <= 2'd0;
            stack_id[1]   <= 5'd0; stack_prio[1] <= 2'd0;
            stack_id[2]   <= 5'd0; stack_prio[2] <= 2'd0;
            stack_id[3]   <= 5'd0; stack_prio[3] <= 2'd0;
        end else begin
            if (claim_fire_i && (nest_depth_o < 3'd4)) begin
                stack_id[nest_depth_o[1:0]]   <= win_id_o;
                stack_prio[nest_depth_o[1:0]] <= win_prio_o;
                active_mask_o[win_id_o]       <= 1'b1;
                nest_depth_o                  <= nest_depth_o + 3'd1;
            end else if (comp_fire_i && comp_match) begin
                active_mask_o[comp_id_i] <= 1'b0;
                nest_depth_o             <= nest_depth_o - 3'd1;
            end
        end
    end

endmodule
