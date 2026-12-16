//==============================================================================
// Module  : atim_apb_if
// Project : SPARK-X1000 Mini SoC (IP #13: ATIM — Advanced-Control Timer)
// Desc    : AMBA 3/4 APB1 Slave Interface (PSEL[0], Base: 0x4001_0000, 0-WS)
//           + 17-CSR Register Bank, MOE Break Lockout, Dual DMA & 6-Src IRQ
//==============================================================================
`timescale 1ns/1ps

module atim_apb_if (
    input  wire        pclk,
    input  wire        preset_n,

    // AMBA 3/4 APB1 Slave Interface (PSEL[0], 32 MHz)
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [11:0] paddr,
    input  wire [31:0] pwdata,
    input  wire [3:0]  pstrb,
    output reg  [31:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // Timebase Control Outputs
    output reg         cen_o,
    output reg         udis_o,
    output reg         urs_o,
    output reg         opm_o,
    output reg         dir_o,
    output reg  [1:0]  cms_o,
    output reg         arpe_o,
    output wire        ug_pulse_o,
    output wire        cnt_wr_en_o,
    output wire [15:0] cnt_wr_data_o,
    output wire [15:0] cnt_wr_mask_o,
    output reg  [15:0] psc_reg_o,
    output reg  [15:0] arr_reg_o,
    output reg  [7:0]  rcr_reg_o,

    // Capture/Compare Control Outputs
    output reg  [15:0] ccmr1_o,
    output reg  [15:0] ccmr2_o,
    output reg  [15:0] ccer_o,
    output wire [3:0]  ccr_wr_en_o,
    output wire [15:0] ccr_wr_data_o,
    output wire [15:0] ccr_wr_mask_o,
    output wire [3:0]  cc_g_o,
    output wire [3:0]  cc_if_cur_o,

    // Dead-Time & Break Control Outputs
    output wire [3:0]  ois_ch_o,
    output wire [2:0]  ois_chn_o,
    output reg  [7:0]  dtg_o,
    output reg         ossi_o,
    output reg         bke_o,
    output reg         bkp_o,
    output reg         moe_o,
    output wire        bg_pulse_o,

    // Feedback Inputs from Timebase, CC Unit & Break Stage
    input  wire [15:0] cnt_i,
    input  wire        dir_cur_i,
    input  wire        uev_any_i,
    input  wire        uev_irq_dma_i,
    input  wire        opm_stop_i,
    input  wire [63:0] ccr_packed_i,
    input  wire [3:0]  cc_if_set_i,
    input  wire [3:0]  cc_of_set_i,
    input  wire        bkin_active_i,
    input  wire        brk_event_i,

    // Dual-Channel DMA Handshake & Interrupt Output
    output reg         atim_up_dma_req_o,
    input  wire        atim_up_dma_ack_i,
    output reg         atim_cc1_dma_req_o,
    input  wire        atim_cc1_dma_ack_i,
    output wire        atim_irq_o
);

    //--------------------------------------------------------------------------
    // Register Word Indices (paddr[11:2], 17 CSRs: 0x000..0x040)
    //--------------------------------------------------------------------------
    localparam [9:0] REG_CR1   = 10'd0;  // 0x000 R/W
    localparam [9:0] REG_CR2   = 10'd1;  // 0x004 R/W
    localparam [9:0] REG_DIER  = 10'd2;  // 0x008 R/W
    localparam [9:0] REG_SR    = 10'd3;  // 0x00C R/W1C
    localparam [9:0] REG_EGR   = 10'd4;  // 0x010 WO
    localparam [9:0] REG_CCMR1 = 10'd5;  // 0x014 R/W
    localparam [9:0] REG_CCMR2 = 10'd6;  // 0x018 R/W
    localparam [9:0] REG_CCER  = 10'd7;  // 0x01C R/W
    localparam [9:0] REG_CNT   = 10'd8;  // 0x020 R/W
    localparam [9:0] REG_PSC   = 10'd9;  // 0x024 R/W
    localparam [9:0] REG_ARR   = 10'd10; // 0x028 R/W
    localparam [9:0] REG_RCR   = 10'd11; // 0x02C R/W
    localparam [9:0] REG_CCR1  = 10'd12; // 0x030 R/W
    localparam [9:0] REG_CCR2  = 10'd13; // 0x034 R/W
    localparam [9:0] REG_CCR3  = 10'd14; // 0x038 R/W
    localparam [9:0] REG_CCR4  = 10'd15; // 0x03C R/W
    localparam [9:0] REG_BDTR  = 10'd16; // 0x040 R/W

    wire [9:0]  word_idx;
    wire        addr_oor;
    wire        apb_access;
    wire        apb_wr_valid;
    wire [15:0] wmask16;

    reg  [6:0]  cr2_ois_reg;
    reg         uie_reg;
    reg  [3:0]  ccie_reg;
    reg         bie_reg;
    reg         ude_reg;
    reg         cc1de_reg;
    reg         aoe_reg;

    reg         uif_flag;
    reg  [3:0]  ccif_flag;
    reg         bif_flag;
    reg  [3:0]  ccof_flag;

    assign word_idx      = paddr[11:2];
    assign addr_oor      = (word_idx > REG_BDTR);
    assign apb_access    = psel && penable;
    assign apb_wr_valid  = apb_access && pwrite && (!addr_oor);

    assign pready        = 1'b1;
    assign pslverr       = apb_access && addr_oor;
    assign wmask16       = {{8{pstrb[1]}}, {8{pstrb[0]}}};

    // Unpack CR2 safe idle outputs: {OIS4, OIS3N, OIS3, OIS2N, OIS2, OIS1N, OIS1}
    assign ois_ch_o      = {cr2_ois_reg[6], cr2_ois_reg[4], cr2_ois_reg[2], cr2_ois_reg[0]};
    assign ois_chn_o     = {cr2_ois_reg[5], cr2_ois_reg[3], cr2_ois_reg[1]};

    // Single-cycle action strobes
    assign ug_pulse_o    = apb_wr_valid && (word_idx == REG_EGR) && pstrb[0] && pwdata[0];
    assign cc_g_o        = (apb_wr_valid && (word_idx == REG_EGR) && pstrb[0]) ? pwdata[4:1] : 4'b0000;
    assign bg_pulse_o    = apb_wr_valid && (word_idx == REG_EGR) && pstrb[0] && pwdata[7];

    assign cnt_wr_en_o   = apb_wr_valid && (word_idx == REG_CNT) && (|pstrb[1:0]);
    assign cnt_wr_data_o = pwdata[15:0];
    assign cnt_wr_mask_o = wmask16;

    assign ccr_wr_en_o[0] = apb_wr_valid && (word_idx == REG_CCR1) && (|pstrb[1:0]);
    assign ccr_wr_en_o[1] = apb_wr_valid && (word_idx == REG_CCR2) && (|pstrb[1:0]);
    assign ccr_wr_en_o[2] = apb_wr_valid && (word_idx == REG_CCR3) && (|pstrb[1:0]);
    assign ccr_wr_en_o[3] = apb_wr_valid && (word_idx == REG_CCR4) && (|pstrb[1:0]);
    assign ccr_wr_data_o  = pwdata[15:0];
    assign ccr_wr_mask_o  = wmask16;

    assign cc_if_cur_o    = ccif_flag;

    // 6-Source Aggregated Interrupt (-> INTC IRQ[8], SVA_A07)
    assign atim_irq_o     = (uif_flag && uie_reg) ||
                            (|(ccif_flag & ccie_reg)) ||
                            (bif_flag && bie_reg);

    //--------------------------------------------------------------------------
    // 1. Sequential CSR Writes, Break MOE Lockout, SR Flags & DMA Handshake
    //--------------------------------------------------------------------------
    integer c;

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            cen_o              <= 1'b0;
            udis_o             <= 1'b0;
            urs_o              <= 1'b0;
            opm_o              <= 1'b0;
            dir_o              <= 1'b0;
            cms_o              <= 2'b00;
            arpe_o             <= 1'b0;
            cr2_ois_reg        <= 7'd0;
            uie_reg            <= 1'b0;
            ccie_reg           <= 4'd0;
            bie_reg            <= 1'b0;
            ude_reg            <= 1'b0;
            cc1de_reg          <= 1'b0;
            ccmr1_o            <= 16'h0000;
            ccmr2_o            <= 16'h0000;
            ccer_o             <= 16'h0000;
            psc_reg_o          <= 16'h0000;
            arr_reg_o          <= 16'hFFFF;
            rcr_reg_o          <= 8'h00;
            dtg_o              <= 8'h00;
            ossi_o             <= 1'b0;
            bke_o              <= 1'b0;
            bkp_o              <= 1'b0;
            aoe_reg            <= 1'b0;
            moe_o              <= 1'b0;
            uif_flag           <= 1'b0;
            ccif_flag          <= 4'd0;
            bif_flag           <= 1'b0;
            ccof_flag          <= 4'd0;
            atim_up_dma_req_o  <= 1'b0;
            atim_cc1_dma_req_o <= 1'b0;
        end else begin
            // 1A. OPM Auto-Stop (SW write CEN=1 on same cycle overrides)
            if (opm_stop_i) begin
                cen_o <= 1'b0;
            end

            // 1B. APB CSR Writes (Applied before HW Set & Break MOE Lockout)
            if (apb_wr_valid) begin
                case (word_idx)
                    REG_CR1: begin
                        if (pstrb[0]) begin
                            cen_o  <= pwdata[0];
                            udis_o <= pwdata[1];
                            urs_o  <= pwdata[2];
                            opm_o  <= pwdata[3];
                            dir_o  <= pwdata[4];
                            cms_o  <= pwdata[6:5];
                            arpe_o <= pwdata[7];
                        end
                    end
                    REG_CR2: begin
                        if (pstrb[0]) cr2_ois_reg <= pwdata[6:0];
                    end
                    REG_DIER: begin
                        if (pstrb[0]) begin
                            uie_reg  <= pwdata[0];
                            ccie_reg <= pwdata[4:1];
                            bie_reg  <= pwdata[7];
                        end
                        if (pstrb[1]) begin
                            ude_reg   <= pwdata[8];
                            cc1de_reg <= pwdata[9];
                        end
                    end
                    REG_SR: begin
                        if (pstrb[0]) begin
                            if (pwdata[0]) uif_flag <= 1'b0;
                            ccif_flag <= ccif_flag & (~pwdata[4:1]);
                            if (pwdata[7]) bif_flag <= 1'b0;
                        end
                        if (pstrb[1]) begin
                            ccof_flag <= ccof_flag & (~pwdata[12:9]);
                        end
                    end
                    REG_CCMR1: begin
                        ccmr1_o <= (ccmr1_o & (~wmask16)) | (pwdata[15:0] & wmask16);
                    end
                    REG_CCMR2: begin
                        ccmr2_o <= (ccmr2_o & (~wmask16)) | (pwdata[15:0] & wmask16);
                    end
                    REG_CCER: begin
                        ccer_o <= (ccer_o & (~wmask16)) |
                                  ({2'b00, pwdata[13:12], pwdata[11:0]} & wmask16);
                    end
                    REG_PSC: begin
                        psc_reg_o <= (psc_reg_o & (~wmask16)) | (pwdata[15:0] & wmask16);
                    end
                    REG_ARR: begin
                        arr_reg_o <= (arr_reg_o & (~wmask16)) | (pwdata[15:0] & wmask16);
                    end
                    REG_RCR: begin
                        if (pstrb[0]) rcr_reg_o <= pwdata[7:0];
                    end
                    REG_BDTR: begin
                        if (pstrb[0]) dtg_o <= pwdata[7:0];
                        if (pstrb[1]) begin
                            ossi_o  <= pwdata[10];
                            bke_o   <= pwdata[12];
                            bkp_o   <= pwdata[13];
                            aoe_reg <= pwdata[14];
                            if (!bkin_active_i) begin
                                moe_o <= pwdata[15];
                            end
                        end
                    end
                    default: ; // EGR/CNT/CCR1..4 handled in core submodules
                endcase
            end

            // 1C. MOE Break Safety Lockout & AOE Recovery (SVA_A03 & SVA_A04)
            if (brk_event_i) begin
                moe_o <= 1'b0;
            end else if (aoe_reg && uev_any_i && (!bkin_active_i)) begin
                moe_o <= 1'b1;
            end

            // 1D. Hardware Status Flag Sets (Priority: HW Set > SW W1C)
            if (uev_irq_dma_i) uif_flag <= 1'b1;
            if (brk_event_i)   bif_flag <= 1'b1;
            for (c = 0; c < 4; c = c + 1) begin
                if (cc_if_set_i[c]) ccif_flag[c] <= 1'b1;
                if (cc_of_set_i[c]) ccof_flag[c] <= 1'b1;
            end

            // 1E. Dual-Channel DMA Handshake (REQ[4] UP & REQ[5] CC1)
            if (!ude_reg) begin
                atim_up_dma_req_o <= 1'b0;
            end else if (uev_irq_dma_i) begin
                atim_up_dma_req_o <= 1'b1;
            end else if (atim_up_dma_ack_i) begin
                atim_up_dma_req_o <= 1'b0;
            end

            if (!cc1de_reg) begin
                atim_cc1_dma_req_o <= 1'b0;
            end else if (cc_if_set_i[0]) begin
                atim_cc1_dma_req_o <= 1'b1;
            end else if (atim_cc1_dma_ack_i) begin
                atim_cc1_dma_req_o <= 1'b0;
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
                REG_CR1:   prdata = {24'd0, arpe_o, cms_o, dir_o, opm_o, urs_o, udis_o, cen_o};
                REG_CR2:   prdata = {25'd0, cr2_ois_reg};
                REG_DIER:  prdata = {22'd0, cc1de_reg, ude_reg, bie_reg, 2'b00, ccie_reg, uie_reg};
                REG_SR:    prdata = {14'd0, bkin_active_i, dir_cur_i, 3'd0,
                                     ccof_flag, 1'b0, bif_flag, 2'b00, ccif_flag, uif_flag};
                REG_EGR:   prdata = 32'h0000_0000; // WO reads 0
                REG_CCMR1: prdata = {16'd0, ccmr1_o};
                REG_CCMR2: prdata = {16'd0, ccmr2_o};
                REG_CCER:  prdata = {16'd0, ccer_o};
                REG_CNT:   prdata = {16'd0, cnt_i};
                REG_PSC:   prdata = {16'd0, psc_reg_o};
                REG_ARR:   prdata = {16'd0, arr_reg_o};
                REG_RCR:   prdata = {24'd0, rcr_reg_o};
                REG_CCR1:  prdata = {16'd0, ccr_packed_i[15:0]};
                REG_CCR2:  prdata = {16'd0, ccr_packed_i[31:16]};
                REG_CCR3:  prdata = {16'd0, ccr_packed_i[47:32]};
                REG_CCR4:  prdata = {16'd0, ccr_packed_i[63:48]};
                REG_BDTR:  prdata = {16'd0, moe_o, aoe_reg, bkp_o, bke_o,
                                     1'b0, ossi_o, 2'b00, dtg_o};
                default:   prdata = 32'h0000_0000;
            endcase
        end
    end

endmodule
