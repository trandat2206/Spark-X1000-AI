//==============================================================================
// Module  : sram_ecc_codec
// Project : SPARK-X1000 Mini SoC (IP #4: SRAM Controller)
// Desc    : Pure Combinational Extended Hamming (39, 32) SECDED ECC Codec
//           + Optional 39-bit XOR Fault Injector
//           Codeword = {c[6:0], d[31:0]}, where 39'h0 is a valid codeword.
//==============================================================================
`timescale 1ns/1ps

module sram_ecc_codec (
    // Encode + Fault Injection Path
    input  wire [31:0] wr_data_i,
    input  wire        inj_en_i,
    input  wire [31:0] inj_data_mask_i,
    input  wire [6:0]  inj_ecc_mask_i,
    output wire [38:0] enc_cw_o,

    // Decode + Single-Bit Correction Path
    input  wire [38:0] raw_cw_i,
    input  wire        ecc_en_i,
    output reg  [31:0] corr_data_o,
    output wire        sbe_det_o,
    output wire        dbe_det_o,
    output wire [6:0]  syndrome_o,
    output reg  [7:0]  err_pos_o
);

    //--------------------------------------------------------------------------
    // 1. Parity Generation Masks (Data bits mapped to positions 1..38 != 2^k)
    //--------------------------------------------------------------------------
    localparam [31:0] MASK_C0 = 32'h56AA_AD5B; // Pos  1 (bit 0)
    localparam [31:0] MASK_C1 = 32'h9B33_366D; // Pos  2 (bit 1)
    localparam [31:0] MASK_C2 = 32'hE3C3_C78E; // Pos  4 (bit 2)
    localparam [31:0] MASK_C3 = 32'h03FC_07F0; // Pos  8 (bit 3)
    localparam [31:0] MASK_C4 = 32'h03FF_F800; // Pos 16 (bit 4)
    localparam [31:0] MASK_C5 = 32'hFC00_0000; // Pos 32 (bit 5)

    //--------------------------------------------------------------------------
    // 2. SECDED Encoder + Fault Injector
    //--------------------------------------------------------------------------
    wire [6:0] enc_c;
    wire [38:0] clean_cw;

    assign enc_c[0] = ^(wr_data_i & MASK_C0);
    assign enc_c[1] = ^(wr_data_i & MASK_C1);
    assign enc_c[2] = ^(wr_data_i & MASK_C2);
    assign enc_c[3] = ^(wr_data_i & MASK_C3);
    assign enc_c[4] = ^(wr_data_i & MASK_C4);
    assign enc_c[5] = ^(wr_data_i & MASK_C5);
    assign enc_c[6] = ^({enc_c[5:0], wr_data_i}); // Overall even parity

    assign clean_cw = {enc_c, wr_data_i};
    assign enc_cw_o = inj_en_i ? (clean_cw ^ {inj_ecc_mask_i, inj_data_mask_i}) : clean_cw;

    //--------------------------------------------------------------------------
    // 3. SECDED Decoder & Single-Bit Error Locator / Corrector
    //--------------------------------------------------------------------------
    wire [31:0] raw_d;
    wire [6:0]  raw_c;
    wire [5:0]  syn_h;
    wire        syn_all;
    wire        raw_sbe;
    wire        raw_dbe;
    reg  [31:0] flip_mask;

    assign raw_d = raw_cw_i[31:0];
    assign raw_c = raw_cw_i[38:32];

    assign syn_h[0] = (^(raw_d & MASK_C0)) ^ raw_c[0];
    assign syn_h[1] = (^(raw_d & MASK_C1)) ^ raw_c[1];
    assign syn_h[2] = (^(raw_d & MASK_C2)) ^ raw_c[2];
    assign syn_h[3] = (^(raw_d & MASK_C3)) ^ raw_c[3];
    assign syn_h[4] = (^(raw_d & MASK_C4)) ^ raw_c[4];
    assign syn_h[5] = (^(raw_d & MASK_C5)) ^ raw_c[5];
    assign syn_all  = ^raw_cw_i;

    assign raw_sbe    = (syn_all == 1'b1);
    assign raw_dbe    = (syn_all == 1'b0) && (syn_h != 6'd0);
    assign syndrome_o = {syn_all, syn_h};

    assign sbe_det_o  = ecc_en_i && raw_sbe;
    assign dbe_det_o  = ecc_en_i && raw_dbe;

    // Map 6-bit Hamming syndrome (positions 3..38 excluding powers of 2) to data bit
    always @(*) begin
        flip_mask = 32'h0000_0000;
        case (syn_h)
            6'd3:    flip_mask[0]  = 1'b1;
            6'd5:    flip_mask[1]  = 1'b1;
            6'd6:    flip_mask[2]  = 1'b1;
            6'd7:    flip_mask[3]  = 1'b1;
            6'd9:    flip_mask[4]  = 1'b1;
            6'd10:   flip_mask[5]  = 1'b1;
            6'd11:   flip_mask[6]  = 1'b1;
            6'd12:   flip_mask[7]  = 1'b1;
            6'd13:   flip_mask[8]  = 1'b1;
            6'd14:   flip_mask[9]  = 1'b1;
            6'd15:   flip_mask[10] = 1'b1;
            6'd17:   flip_mask[11] = 1'b1;
            6'd18:   flip_mask[12] = 1'b1;
            6'd19:   flip_mask[13] = 1'b1;
            6'd20:   flip_mask[14] = 1'b1;
            6'd21:   flip_mask[15] = 1'b1;
            6'd22:   flip_mask[16] = 1'b1;
            6'd23:   flip_mask[17] = 1'b1;
            6'd24:   flip_mask[18] = 1'b1;
            6'd25:   flip_mask[19] = 1'b1;
            6'd26:   flip_mask[20] = 1'b1;
            6'd27:   flip_mask[21] = 1'b1;
            6'd28:   flip_mask[22] = 1'b1;
            6'd29:   flip_mask[23] = 1'b1;
            6'd30:   flip_mask[24] = 1'b1;
            6'd31:   flip_mask[25] = 1'b1;
            6'd33:   flip_mask[26] = 1'b1;
            6'd34:   flip_mask[27] = 1'b1;
            6'd35:   flip_mask[28] = 1'b1;
            6'd36:   flip_mask[29] = 1'b1;
            6'd37:   flip_mask[30] = 1'b1;
            6'd38:   flip_mask[31] = 1'b1;
            default: flip_mask     = 32'h0000_0000;
        endcase
    end

    always @(*) begin
        if (!ecc_en_i) begin
            corr_data_o = raw_d;
            err_pos_o   = 8'd0;
        end else if (raw_sbe) begin
            corr_data_o = raw_d ^ flip_mask;
            err_pos_o   = (syn_h == 6'd0) ? 8'd39 : {2'b00, syn_h};
        end else if (raw_dbe) begin
            corr_data_o = raw_d;
            err_pos_o   = 8'hFF;
        end else begin
            corr_data_o = raw_d;
            err_pos_o   = 8'd0;
        end
    end

endmodule
