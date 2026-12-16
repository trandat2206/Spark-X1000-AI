//==============================================================================
// Module  : dma_ahb_slave
// Project : SPARK-X1000 Mini SoC (IP #7: DMA Controller)
// Desc    : AMBA 3 AHB-Lite Slave S4 (0-WS, 2-Cycle Error on Illegal Access)
//           + Global CSRs (0x000..0x00C) + 4x Channel CSRs (0x020..0x098)
//           + Shadow Working Registers, Circular Reload & Per-Ch IRQ Generation
//==============================================================================
`timescale 1ns/1ps

module dma_ahb_slave (
    input  wire         hclk,
    input  wire         hreset_n,

    // AMBA 3 AHB-Lite Slave S4 Interface (Base: 0x4002_2000)
    input  wire         hsel_s,
    input  wire         hready_in_s,
    input  wire [11:0]  haddr_s,
    input  wire [1:0]   htrans_s,
    input  wire         hwrite_s,
    input  wire [2:0]   hsize_s,
    input  wire [31:0]  hwdata_s,
    output reg  [31:0]  hrdata_s,
    output wire         hreadyout_s,
    output wire         hresp_s,

    // Raw Peripheral Request Monitor (for DMA_STATUS.REQ_RAW)
    input  wire [7:0]   dma_req_i,

    // Global & Per-Channel Outputs to Arbiter & Master (Flattened)
    output reg          dma_en_o,
    output reg          arb_mode_o,
    output reg  [3:0]   ch_en_o,
    output wire [3:0]   ch_rem_nz_o,
    output wire [7:0]   ch_dir_o,
    output wire [7:0]   ch_size_o,
    output wire [3:0]   ch_src_inc_o,
    output wire [3:0]   ch_dst_inc_o,
    output wire [7:0]   ch_burst_o,
    output wire [7:0]   ch_prio_o,
    output wire [11:0]  ch_req_sel_o,
    output wire [127:0] ch_cur_src_o,
    output wire [127:0] ch_cur_dst_o,
    output wire [63:0]  ch_rem_cnt_o,

    // Feedback Strobes from dma_ahb_master
    input  wire         upd_en_i,
    input  wire [1:0]   upd_ch_i,
    input  wire [31:0]  upd_src_i,
    input  wire [31:0]  upd_dst_i,
    input  wire [3:0]   upd_beats_i,
    input  wire         err_pulse_i,
    input  wire [1:0]   err_ch_i,
    input  wire [3:0]   ch_busy_i,

    // 4 Independent Channel Interrupt Outputs (-> INTC IRQ[7:4])
    output wire [3:0]   dma_irq_o
);

    //--------------------------------------------------------------------------
    // Constants
    //--------------------------------------------------------------------------
    localparam [1:0] HTRANS_NONSEQ = 2'b10;
    localparam [1:0] HTRANS_SEQ    = 2'b11;
    localparam [2:0] HSIZE_WORD    = 3'b010;

    localparam [1:0] ST_OKAY       = 2'b00;
    localparam [1:0] ST_ERR_C1     = 2'b01;
    localparam [1:0] ST_ERR_C2     = 2'b10;

    //--------------------------------------------------------------------------
    // 1. Per-Channel Configuration & Working Shadow Registers
    //--------------------------------------------------------------------------
    reg [1:0]  cfg_dir     [0:3];
    reg [1:0]  cfg_size    [0:3];
    reg [3:0]  cfg_src_inc;
    reg [3:0]  cfg_dst_inc;
    reg [3:0]  cfg_circ_en;
    reg [1:0]  cfg_burst   [0:3];
    reg [1:0]  cfg_prio    [0:3];
    reg [2:0]  cfg_req_sel [0:3];
    reg [3:0]  cfg_tc_ie;
    reg [3:0]  cfg_ht_ie;
    reg [3:0]  cfg_err_ie;

    reg [31:0] cfg_src     [0:3];
    reg [31:0] cfg_dst     [0:3];
    reg [15:0] cfg_cnt     [0:3];

    reg [31:0] cur_src     [0:3];
    reg [31:0] cur_dst     [0:3];
    reg [15:0] rem_cnt     [0:3];
    reg [3:0]  ht_fired;

    reg [3:0]  tc_flag;
    reg [3:0]  ht_flag;
    reg [3:0]  err_flag;

    // Flatten channel arrays onto Verilog-2001 module ports
    genvar g;
    generate
        for (g = 0; g < 4; g = g + 1) begin : gen_pack
            assign ch_rem_nz_o[g]           = (rem_cnt[g] != 16'd0);
            assign ch_dir_o[g*2 +: 2]       = cfg_dir[g];
            assign ch_size_o[g*2 +: 2]      = cfg_size[g];
            assign ch_src_inc_o[g]          = cfg_src_inc[g];
            assign ch_dst_inc_o[g]          = cfg_dst_inc[g];
            assign ch_burst_o[g*2 +: 2]     = cfg_burst[g];
            assign ch_prio_o[g*2 +: 2]      = cfg_prio[g];
            assign ch_req_sel_o[g*3 +: 3]   = cfg_req_sel[g];
            assign ch_cur_src_o[g*32 +: 32] = cur_src[g];
            assign ch_cur_dst_o[g*32 +: 32] = cur_dst[g];
            assign ch_rem_cnt_o[g*16 +: 16] = rem_cnt[g];
            assign dma_irq_o[g]             = (tc_flag[g]  && cfg_tc_ie[g]) ||
                                              (ht_flag[g]  && cfg_ht_ie[g]) ||
                                              (err_flag[g] && cfg_err_ie[g]);
        end
    endgenerate

    wire [3:0] tc_masked  = tc_flag  & cfg_tc_ie;
    wire [3:0] ht_masked  = ht_flag  & cfg_ht_ie;
    wire [3:0] err_masked = err_flag & cfg_err_ie;

    //--------------------------------------------------------------------------
    // 2. AHB-Lite Slave Address Decode & 2-Cycle Error FSM
    //--------------------------------------------------------------------------
    reg [1:0]  err_state;
    reg        dp_valid;
    reg        dp_write;
    reg [11:0] dp_addr;

    wire       ahb_req;
    wire       addr_is_global;
    wire       addr_is_ch;
    wire       req_illegal;

    assign ahb_req        = hsel_s && hready_in_s &&
                            ((htrans_s == HTRANS_NONSEQ) || (htrans_s == HTRANS_SEQ));
    assign addr_is_global = (haddr_s[11:4] == 8'h00);
    assign addr_is_ch     = (haddr_s[11:5] >= 7'd1) && (haddr_s[11:5] <= 7'd4) &&
                            (haddr_s[4:2] <= 3'd6);
    assign req_illegal    = (hsize_s != HSIZE_WORD) || (haddr_s[1:0] != 2'b00) ||
                            (!(addr_is_global || addr_is_ch));

    assign hreadyout_s    = (err_state != ST_ERR_C1);
    assign hresp_s        = (err_state == ST_ERR_C1) || (err_state == ST_ERR_C2);

    wire       csr_wr_fire;
    wire       dp_is_global;
    wire [1:0] dp_ch_idx;
    wire [2:0] dp_ch_reg;

    assign csr_wr_fire  = dp_valid && dp_write && hready_in_s && hreadyout_s;
    assign dp_is_global = (dp_addr[11:4] == 8'h00);
    assign dp_ch_idx    = dp_addr[7:5] - 3'd1;
    assign dp_ch_reg    = dp_addr[4:2];

    //--------------------------------------------------------------------------
    // 3. Combinational CSR Read Multiplexer
    //--------------------------------------------------------------------------
    always @(*) begin
        hrdata_s = 32'h0000_0000;
        if (dp_valid && (!dp_write)) begin
            if (dp_is_global) begin
                case (dp_addr[3:2])
                    2'd0: hrdata_s = {30'd0, arb_mode_o, dma_en_o};
                    2'd1: hrdata_s = {16'd0, dma_req_i, ch_busy_i, ch_en_o};
                    2'd2: hrdata_s = {20'd0, err_flag, ht_flag, tc_flag};
                    2'd3: hrdata_s = {12'd0, dma_irq_o, 4'd0, err_masked, ht_masked, tc_masked};
                endcase
            end else begin
                case (dp_ch_reg)
                    3'd0: hrdata_s = {13'd0, cfg_err_ie[dp_ch_idx], cfg_ht_ie[dp_ch_idx],
                                      cfg_tc_ie[dp_ch_idx], 1'b0, cfg_req_sel[dp_ch_idx],
                                      cfg_prio[dp_ch_idx], cfg_burst[dp_ch_idx],
                                      cfg_circ_en[dp_ch_idx], cfg_dst_inc[dp_ch_idx],
                                      cfg_src_inc[dp_ch_idx], cfg_size[dp_ch_idx],
                                      cfg_dir[dp_ch_idx], ch_en_o[dp_ch_idx]};
                    3'd1: hrdata_s = cfg_src[dp_ch_idx];
                    3'd2: hrdata_s = cfg_dst[dp_ch_idx];
                    3'd3: hrdata_s = {16'd0, cfg_cnt[dp_ch_idx]};
                    3'd4: hrdata_s = cur_src[dp_ch_idx];
                    3'd5: hrdata_s = cur_dst[dp_ch_idx];
                    3'd6: hrdata_s = {16'd0, rem_cnt[dp_ch_idx]};
                    default: hrdata_s = 32'h0000_0000;
                endcase
            end
        end
    end

    //--------------------------------------------------------------------------
    // 4. Sequential CSR Writes, Shadow Reloads & Master Completion Updates
    //--------------------------------------------------------------------------
    integer c;
    reg [15:0] next_rem_calc;

    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            err_state   <= ST_OKAY;
            dp_valid    <= 1'b0;
            dp_write    <= 1'b0;
            dp_addr     <= 12'h000;

            dma_en_o    <= 1'b0;
            arb_mode_o  <= 1'b0;
            ch_en_o     <= 4'h0;
            cfg_src_inc <= 4'h0;
            cfg_dst_inc <= 4'h0;
            cfg_circ_en <= 4'h0;
            cfg_tc_ie   <= 4'h0;
            cfg_ht_ie   <= 4'h0;
            cfg_err_ie  <= 4'h0;
            ht_fired    <= 4'h0;
            tc_flag     <= 4'h0;
            ht_flag     <= 4'h0;
            err_flag    <= 4'h0;

            for (c = 0; c < 4; c = c + 1) begin
                cfg_dir[c]     <= 2'd0;
                cfg_size[c]    <= 2'd0;
                cfg_burst[c]   <= 2'd0;
                cfg_prio[c]    <= 2'd0;
                cfg_req_sel[c] <= 3'd0;
                cfg_src[c]     <= 32'h0000_0000;
                cfg_dst[c]     <= 32'h0000_0000;
                cfg_cnt[c]     <= 16'd0;
                cur_src[c]     <= 32'h0000_0000;
                cur_dst[c]     <= 32'h0000_0000;
                rem_cnt[c]     <= 16'd0;
            end
        end else begin
            // 4A. AHB Slave Pipeline & Error FSM
            if (err_state == ST_ERR_C1) begin
                err_state <= ST_ERR_C2;
                dp_valid  <= 1'b0;
            end else if (hready_in_s) begin
                if (ahb_req) begin
                    if (req_illegal) begin
                        err_state <= ST_ERR_C1;
                        dp_valid  <= 1'b0;
                    end else begin
                        err_state <= ST_OKAY;
                        dp_valid  <= 1'b1;
                        dp_write  <= hwrite_s;
                        dp_addr   <= haddr_s;
                    end
                end else begin
                    err_state <= ST_OKAY;
                    dp_valid  <= 1'b0;
                end
            end

            // 4B. CPU CSR Writes (Applied before HW Set so HW Set > SW W1C)
            if (csr_wr_fire) begin
                if (dp_is_global) begin
                    case (dp_addr[3:2])
                        2'd0: begin
                            dma_en_o   <= hwdata_s[0];
                            arb_mode_o <= hwdata_s[1];
                        end
                        2'd2: begin
                            tc_flag  <= tc_flag  & (~hwdata_s[3:0]);
                            ht_flag  <= ht_flag  & (~hwdata_s[7:4]);
                            err_flag <= err_flag & (~hwdata_s[11:8]);
                        end
                        default: ; // RO regs
                    endcase
                end else begin
                    case (dp_ch_reg)
                        3'd0: begin
                            // Always allow interrupt enables & graceful disable
                            cfg_tc_ie[dp_ch_idx]  <= hwdata_s[16];
                            cfg_ht_ie[dp_ch_idx]  <= hwdata_s[17];
                            cfg_err_ie[dp_ch_idx] <= hwdata_s[18];

                            if (!ch_en_o[dp_ch_idx]) begin
                                // Channel idle -> allow full mode update
                                cfg_dir[dp_ch_idx]     <= hwdata_s[2:1];
                                cfg_size[dp_ch_idx]    <= hwdata_s[4:3];
                                cfg_src_inc[dp_ch_idx] <= hwdata_s[5];
                                cfg_dst_inc[dp_ch_idx] <= hwdata_s[6];
                                cfg_circ_en[dp_ch_idx] <= hwdata_s[7];
                                cfg_burst[dp_ch_idx]   <= hwdata_s[9:8];
                                cfg_prio[dp_ch_idx]    <= hwdata_s[11:10];
                                cfg_req_sel[dp_ch_idx] <= hwdata_s[14:12];

                                // Zero-Count Guard: only arm if cfg_cnt != 0
                                if (hwdata_s[0] && (cfg_cnt[dp_ch_idx] != 16'd0)) begin
                                    ch_en_o[dp_ch_idx]  <= 1'b1;
                                    cur_src[dp_ch_idx]  <= cfg_src[dp_ch_idx];
                                    cur_dst[dp_ch_idx]  <= cfg_dst[dp_ch_idx];
                                    rem_cnt[dp_ch_idx]  <= cfg_cnt[dp_ch_idx];
                                    ht_fired[dp_ch_idx] <= 1'b0;
                                end else begin
                                    ch_en_o[dp_ch_idx]  <= 1'b0;
                                end
                            end else if (!hwdata_s[0]) begin
                                // Graceful Stop while active
                                ch_en_o[dp_ch_idx] <= 1'b0;
                            end
                        end
                        3'd1: if (!ch_en_o[dp_ch_idx]) cfg_src[dp_ch_idx] <= hwdata_s;
                        3'd2: if (!ch_en_o[dp_ch_idx]) cfg_dst[dp_ch_idx] <= hwdata_s;
                        3'd3: if (!ch_en_o[dp_ch_idx]) cfg_cnt[dp_ch_idx] <= hwdata_s[15:0];
                        default: ; // RO working registers
                    endcase
                end
            end

            // 4C. Master Chunk Completion Update (HT / TC / Circular Reload)
            if (upd_en_i) begin
                next_rem_calc = (rem_cnt[upd_ch_i] > {12'd0, upd_beats_i}) ?
                                (rem_cnt[upd_ch_i] - {12'd0, upd_beats_i}) : 16'd0;

                // Half-Transfer Detection (50% mark, once per pass)
                if (!ht_fired[upd_ch_i] && (next_rem_calc <= (cfg_cnt[upd_ch_i] >> 1))) begin
                    ht_flag[upd_ch_i]  <= 1'b1;
                    ht_fired[upd_ch_i] <= 1'b1;
                end

                // Terminal Count & Circular Auto-Reload
                if (next_rem_calc == 16'd0) begin
                    tc_flag[upd_ch_i] <= 1'b1;
                    if (cfg_circ_en[upd_ch_i] && ch_en_o[upd_ch_i]) begin
                        cur_src[upd_ch_i]  <= cfg_src[upd_ch_i];
                        cur_dst[upd_ch_i]  <= cfg_dst[upd_ch_i];
                        rem_cnt[upd_ch_i]  <= cfg_cnt[upd_ch_i];
                        ht_fired[upd_ch_i] <= 1'b0;
                    end else begin
                        cur_src[upd_ch_i]  <= upd_src_i;
                        cur_dst[upd_ch_i]  <= upd_dst_i;
                        rem_cnt[upd_ch_i]  <= 16'd0;
                        ch_en_o[upd_ch_i]  <= 1'b0;
                        ht_fired[upd_ch_i] <= 1'b0;
                    end
                end else begin
                    cur_src[upd_ch_i] <= upd_src_i;
                    cur_dst[upd_ch_i] <= upd_dst_i;
                    rem_cnt[upd_ch_i] <= next_rem_calc;
                end
            end

            // 4D. Master Bus Error: Auto-Disable Faulting Channel & Set ERR_FLAG
            if (err_pulse_i) begin
                err_flag[err_ch_i] <= 1'b1;
                ch_en_o[err_ch_i]  <= 1'b0;
            end
        end
    end

endmodule
