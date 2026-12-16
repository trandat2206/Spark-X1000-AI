//==============================================================================
// Module  : dma_ch_arbiter
// Project : SPARK-X1000 Mini SoC (IP #7: DMA Controller)
// Desc    : 4-Channel Request Qualifier & Dual-Mode Arbiter
//           - ARB_MODE=0: 2-bit Priority (3>0) with Fixed Tie-Break (Ch0>Ch1>Ch2>Ch3)
//           - ARB_MODE=1: Fair Round-Robin across active eligible channels
//==============================================================================
`timescale 1ns/1ps

module dma_ch_arbiter (
    input  wire        hclk,
    input  wire        hreset_n,

    // Global & Master Handshake Controls
    input  wire        dma_en_i,
    input  wire        arb_mode_i,      // 0 = Priority+ID, 1 = Round-Robin
    input  wire        master_idle_i,   // 1 = Master ready to start a new chunk

    // Per-Channel Status & Config (Flattened 4 Channels)
    input  wire [3:0]  ch_en_i,
    input  wire [3:0]  ch_rem_nz_i,     // 1 = rem_cnt != 0
    input  wire [7:0]  ch_dir_i,        // 4 x 2-bit: 00=M2M, 01=M2P, 10=P2M
    input  wire [7:0]  ch_prio_i,       // 4 x 2-bit: 0..3 (3 highest)
    input  wire [11:0] ch_req_sel_i,    // 4 x 3-bit: peripheral req index 0..7

    // External Peripheral DMA Requests
    input  wire [7:0]  dma_req_i,

    // Arbitration Result to dma_ahb_master
    output wire        grant_valid_o,
    output wire [1:0]  grant_ch_o
);

    //--------------------------------------------------------------------------
    // 1. Per-Channel Eligibility Qualification
    //--------------------------------------------------------------------------
    wire [3:0] elig;
    wire [1:0] p0, p1, p2, p3;

    assign p0 = ch_prio_i[1:0];
    assign p1 = ch_prio_i[3:2];
    assign p2 = ch_prio_i[5:4];
    assign p3 = ch_prio_i[7:6];

    genvar g;
    generate
        for (g = 0; g < 4; g = g + 1) begin : gen_elig
            wire [1:0] dir_g = ch_dir_i[g*2 +: 2];
            wire [2:0] req_g = ch_req_sel_i[g*3 +: 3];
            wire       req_ok;

            assign req_ok  = (dir_g == 2'b00) ? 1'b1 :
                             (dir_g == 2'b11) ? 1'b0 :
                                                dma_req_i[req_g];
            assign elig[g] = dma_en_i && ch_en_i[g] && ch_rem_nz_i[g] && req_ok;
        end
    endgenerate

    //--------------------------------------------------------------------------
    // 2. Mode 0: 2-Stage Balanced Priority Tree (Tie-Break: Ch0 > Ch1 > Ch2 > Ch3)
    //--------------------------------------------------------------------------
    wire       l01_win;
    wire       v01;
    wire [1:0] p01;
    wire [1:0] id01;

    wire       l23_win;
    wire       v23;
    wire [1:0] p23;
    wire [1:0] id23;

    wire       top_l_win;
    wire       prio_valid;
    wire [1:0] prio_ch;

    assign l01_win    = elig[0] && ((!elig[1]) || (p0 >= p1));
    assign v01        = elig[0] || elig[1];
    assign p01        = l01_win ? p0    : p1;
    assign id01       = l01_win ? 2'd0  : 2'd1;

    assign l23_win    = elig[2] && ((!elig[3]) || (p2 >= p3));
    assign v23        = elig[2] || elig[3];
    assign p23        = l23_win ? p2    : p3;
    assign id23       = l23_win ? 2'd2  : 2'd3;

    assign top_l_win  = v01 && ((!v23) || (p01 >= p23));
    assign prio_valid = v01 || v23;
    assign prio_ch    = top_l_win ? id01 : id23;

    //--------------------------------------------------------------------------
    // 3. Mode 1: Fair Round-Robin Arbiter (Rotated by rr_ptr[1:0])
    //--------------------------------------------------------------------------
    reg  [1:0] rr_ptr;
    reg        rr_valid;
    reg  [1:0] rr_ch;

    always @(*) begin
        rr_valid = 1'b0;
        rr_ch    = 2'd0;
        case (rr_ptr)
            2'd0: begin
                if      (elig[0]) begin rr_valid = 1'b1; rr_ch = 2'd0; end
                else if (elig[1]) begin rr_valid = 1'b1; rr_ch = 2'd1; end
                else if (elig[2]) begin rr_valid = 1'b1; rr_ch = 2'd2; end
                else if (elig[3]) begin rr_valid = 1'b1; rr_ch = 2'd3; end
            end
            2'd1: begin
                if      (elig[1]) begin rr_valid = 1'b1; rr_ch = 2'd1; end
                else if (elig[2]) begin rr_valid = 1'b1; rr_ch = 2'd2; end
                else if (elig[3]) begin rr_valid = 1'b1; rr_ch = 2'd3; end
                else if (elig[0]) begin rr_valid = 1'b1; rr_ch = 2'd0; end
            end
            2'd2: begin
                if      (elig[2]) begin rr_valid = 1'b1; rr_ch = 2'd2; end
                else if (elig[3]) begin rr_valid = 1'b1; rr_ch = 2'd3; end
                else if (elig[0]) begin rr_valid = 1'b1; rr_ch = 2'd0; end
                else if (elig[1]) begin rr_valid = 1'b1; rr_ch = 2'd1; end
            end
            default: begin
                if      (elig[3]) begin rr_valid = 1'b1; rr_ch = 2'd3; end
                else if (elig[0]) begin rr_valid = 1'b1; rr_ch = 2'd0; end
                else if (elig[1]) begin rr_valid = 1'b1; rr_ch = 2'd1; end
                else if (elig[2]) begin rr_valid = 1'b1; rr_ch = 2'd2; end
            end
        endcase
    end

    assign grant_valid_o = master_idle_i && (arb_mode_i ? rr_valid : prio_valid);
    assign grant_ch_o    = arb_mode_i ? rr_ch : prio_ch;

    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            rr_ptr <= 2'd0;
        end else if (grant_valid_o) begin
            rr_ptr <= grant_ch_o + 2'd1;
        end
    end

endmodule
