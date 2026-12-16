//==============================================================================
// Module  : btim_apb_if
// Project : SPARK-X1000 Mini SoC (IP #9: BTIM — 32-Bit Basic Timer)
// Desc    : AMBA 3/4 APB2 Slave Interface (0-WS, PSTRB[3:0], PSLVERR on OOR)
//           + 10-Register Timer CSR Bank (Base: 0x4000_1000, Offsets 0x000..0x024)
//==============================================================================
`timescale 1ns/1ps

module btim_apb_if (
    input  wire        pclk,
    input  wire        preset_n,

    // AMBA 3/4 APB2 Slave Interface (PSEL[1])
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [11:0] paddr,
    input  wire [31:0] pwdata,
    input  wire [3:0]  pstrb,
    output reg  [31:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // Control Outputs to btim_core
    output reg         cen_o,
    output reg         udis_o,
    output reg         urs_o,
    output reg         opm_o,
    output reg         dir_o,
    output reg         arpe_o,
    output reg         uie_o,
    output reg         ude_o,
    output wire        ug_pulse_o,

    output wire        cnt_wr_en_o,
    output wire [31:0] cnt_wr_data_o,
    output wire [31:0] cnt_wr_mask_o,

    output reg  [15:0] psc_reg_o,
    output reg  [31:0] arr_reg_o,

    output wire        sr_w1c_en_o,
    output wire [31:0] sr_w1c_mask_o,

    output wire        uev_cnt_wr_en_o,
    output wire [31:0] uev_cnt_wr_data_o,
    output wire [31:0] uev_cnt_wr_mask_o,

    // Status & Feedback Inputs from btim_core
    input  wire        opm_stop_i,
    input  wire        dma_req_stat_i,
    input  wire [31:0] cnt_i,
    input  wire [31:0] arr_shadow_i,
    input  wire [15:0] psc_shadow_i,
    input  wire [15:0] psc_cnt_i,
    input  wire        uif_i,
    input  wire        dma_ovf_i,
    input  wire [31:0] uev_cnt_i
);

    //--------------------------------------------------------------------------
    // Register Word Indices (paddr[11:2])
    //--------------------------------------------------------------------------
    localparam [9:0] REG_CR1     = 10'd0; // 0x000 R/W
    localparam [9:0] REG_DIER    = 10'd1; // 0x004 R/W
    localparam [9:0] REG_SR      = 10'd2; // 0x008 R/W1C
    localparam [9:0] REG_EGR     = 10'd3; // 0x00C WO
    localparam [9:0] REG_CNT     = 10'd4; // 0x010 R/W
    localparam [9:0] REG_PSC     = 10'd5; // 0x014 R/W
    localparam [9:0] REG_ARR     = 10'd6; // 0x018 R/W
    localparam [9:0] REG_ARR_ACT = 10'd7; // 0x01C RO
    localparam [9:0] REG_PSC_ACT = 10'd8; // 0x020 RO
    localparam [9:0] REG_UEV_CNT = 10'd9; // 0x024 R/W

    wire [9:0]  word_idx;
    wire        addr_oor;
    wire        apb_access;
    wire        apb_wr_valid;
    wire [31:0] wmask;

    assign word_idx          = paddr[11:2];
    assign addr_oor          = (word_idx > REG_UEV_CNT);
    assign apb_access        = psel && penable;
    assign apb_wr_valid      = apb_access && pwrite && (!addr_oor);

    assign pready            = 1'b1; // 0-Wait-State APB2 Slave
    assign pslverr           = apb_access && addr_oor;
    assign wmask             = {{8{pstrb[3]}}, {8{pstrb[2]}}, {8{pstrb[1]}}, {8{pstrb[0]}}};

    // Single-cycle action strobes to btim_core
    assign ug_pulse_o        = apb_wr_valid && (word_idx == REG_EGR) && pstrb[0] && pwdata[0];

    assign cnt_wr_en_o       = apb_wr_valid && (word_idx == REG_CNT);
    assign cnt_wr_data_o     = pwdata;
    assign cnt_wr_mask_o     = wmask;

    assign sr_w1c_en_o       = apb_wr_valid && (word_idx == REG_SR);
    assign sr_w1c_mask_o     = pwdata & wmask;

    assign uev_cnt_wr_en_o   = apb_wr_valid && (word_idx == REG_UEV_CNT);
    assign uev_cnt_wr_data_o = pwdata;
    assign uev_cnt_wr_mask_o = wmask;

    //--------------------------------------------------------------------------
    // 1. Sequential CSR Register Updates
    //--------------------------------------------------------------------------
    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            cen_o     <= 1'b0;
            udis_o    <= 1'b0;
            urs_o     <= 1'b0;
            opm_o     <= 1'b0;
            dir_o     <= 1'b0;
            arpe_o    <= 1'b0;
            uie_o     <= 1'b0;
            ude_o     <= 1'b0;
            psc_reg_o <= 16'd0;
            arr_reg_o <= 32'hFFFF_FFFF; // Safe free-running default
        end else begin
            // One-Pulse Mode auto-stop (SW write CEN=1 on same cycle takes priority)
            if (opm_stop_i) begin
                cen_o <= 1'b0;
            end

            if (apb_wr_valid) begin
                case (word_idx)
                    REG_CR1: begin
                        if (pstrb[0]) begin
                            cen_o  <= pwdata[0];
                            udis_o <= pwdata[1];
                            urs_o  <= pwdata[2];
                            opm_o  <= pwdata[3];
                            dir_o  <= pwdata[4];
                            arpe_o <= pwdata[7];
                        end
                    end
                    REG_DIER: begin
                        if (pstrb[0]) uie_o <= pwdata[0];
                        if (pstrb[1]) ude_o <= pwdata[8];
                    end
                    REG_PSC: begin
                        psc_reg_o <= (psc_reg_o & (~wmask[15:0])) | (pwdata[15:0] & wmask[15:0]);
                    end
                    REG_ARR: begin
                        arr_reg_o <= (arr_reg_o & (~wmask)) | (pwdata & wmask);
                    end
                    default: ; // EGR/SR/CNT/UEV_CNT handled in u_core; ACT regs are RO
                endcase
            end
        end
    end

    //--------------------------------------------------------------------------
    // 2. Combinational APB Read Multiplexer
    //--------------------------------------------------------------------------
    always @(*) begin
        prdata = 32'h0000_0000;
        if (psel && (!pwrite) && (!addr_oor)) begin
            case (word_idx)
                REG_CR1:     prdata = {24'd0, arpe_o, 2'b00, dir_o, opm_o, urs_o, udis_o, cen_o};
                REG_DIER:    prdata = {23'd0, ude_o, 7'd0, uie_o};
                REG_SR:      prdata = {23'd0, dma_req_stat_i, 6'd0, dma_ovf_i, uif_i};
                REG_EGR:     prdata = 32'h0000_0000; // WO reads 0
                REG_CNT:     prdata = cnt_i;
                REG_PSC:     prdata = {16'd0, psc_reg_o};
                REG_ARR:     prdata = arr_reg_o;
                REG_ARR_ACT: prdata = arr_shadow_i;
                REG_PSC_ACT: prdata = {psc_cnt_i, psc_shadow_i};
                REG_UEV_CNT: prdata = uev_cnt_i;
                default:     prdata = 32'h0000_0000;
            endcase
        end
    end

endmodule
