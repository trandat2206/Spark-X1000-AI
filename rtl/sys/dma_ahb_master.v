//==============================================================================
// Module  : dma_ahb_master
// Project : SPARK-X1000 Mini SoC (IP #7: DMA Controller)
// Desc    : Pipelined AMBA 3 AHB-Lite Master (M1) with 8-Deep x 32-bit Buffer
//           - Supports SINGLE / INCR4 / INCR8 Bursts (Auto 1 KB & INC=0 Guard)
//           - Supports 8/16/32-bit Misaligned Sub-word Lane Extract & Replicate
//           - Emits 1-cycle glitch-free dma_ack[7:0] on M2P/P2M chunk complete
//           - Immediate HTRANS=IDLE Abort on HRESP=1 (AMBA 3 Error Cancel)
//==============================================================================
`timescale 1ns/1ps

module dma_ahb_master (
    input  wire         hclk,
    input  wire         hreset_n,

    // Arbitration Grant from dma_ch_arbiter
    input  wire         grant_valid_i,
    input  wire [1:0]   grant_ch_i,
    output wire         master_idle_o,

    // Flattened Per-Channel Working State from dma_ahb_slave
    input  wire [127:0] ch_cur_src_i,
    input  wire [127:0] ch_cur_dst_i,
    input  wire [63:0]  ch_rem_cnt_i,
    input  wire [7:0]   ch_dir_i,
    input  wire [7:0]   ch_size_i,
    input  wire [3:0]   ch_src_inc_i,
    input  wire [3:0]   ch_dst_inc_i,
    input  wire [7:0]   ch_burst_i,
    input  wire [11:0]  ch_req_sel_i,

    // Update & Error Feedback to dma_ahb_slave
    output reg          upd_en_o,
    output reg  [1:0]   upd_ch_o,
    output reg  [31:0]  upd_src_o,
    output reg  [31:0]  upd_dst_o,
    output reg  [3:0]   upd_beats_o,
    output reg          err_pulse_o,
    output reg  [1:0]   err_ch_o,
    output wire [3:0]   ch_busy_o,

    // Peripheral DMA Acknowledge Outputs (1-cycle One-Hot Pulse)
    output reg  [7:0]   dma_ack_o,

    // AMBA 3 AHB-Lite Master M1 Interface
    output reg  [31:0]  haddr_m,
    output reg  [1:0]   htrans_m,
    output reg          hwrite_m,
    output reg  [2:0]   hsize_m,
    output reg  [2:0]   hburst_m,
    output wire [3:0]   hprot_m,
    output wire         hmastlock_m,
    output reg  [31:0]  hwdata_m,
    input  wire [31:0]  hrdata_m,
    input  wire         hready_m,
    input  wire         hresp_m
);

    //--------------------------------------------------------------------------
    // Constants & FSM States
    //--------------------------------------------------------------------------
    localparam [1:0] HTRANS_IDLE   = 2'b00;
    localparam [1:0] HTRANS_NONSEQ = 2'b10;
    localparam [1:0] HTRANS_SEQ    = 2'b11;

    localparam [2:0] HBURST_SINGLE = 3'b000;
    localparam [2:0] HBURST_INCR4  = 3'b011;
    localparam [2:0] HBURST_INCR8  = 3'b101;

    localparam [2:0] M_IDLE        = 3'd0;
    localparam [2:0] M_RD_RUN      = 3'd1;
    localparam [2:0] M_WR_RUN      = 3'd2;
    localparam [2:0] M_ACK         = 3'd3;
    localparam [2:0] M_ERR_C2      = 3'd4;

    //--------------------------------------------------------------------------
    // 1. Selected Channel Mux (at Grant Cycle)
    //--------------------------------------------------------------------------
    reg [31:0] sel_src;
    reg [31:0] sel_dst;
    reg [15:0] sel_rem;
    reg [1:0]  sel_dir;
    reg [1:0]  sel_size_raw;
    reg        sel_src_inc;
    reg        sel_dst_inc;
    reg [1:0]  sel_burst;
    reg [2:0]  sel_req;

    always @(*) begin
        case (grant_ch_i)
            2'd0: begin
                sel_src      = ch_cur_src_i[31:0];
                sel_dst      = ch_cur_dst_i[31:0];
                sel_rem      = ch_rem_cnt_i[15:0];
                sel_dir      = ch_dir_i[1:0];
                sel_size_raw = ch_size_i[1:0];
                sel_src_inc  = ch_src_inc_i[0];
                sel_dst_inc  = ch_dst_inc_i[0];
                sel_burst    = ch_burst_i[1:0];
                sel_req      = ch_req_sel_i[2:0];
            end
            2'd1: begin
                sel_src      = ch_cur_src_i[63:32];
                sel_dst      = ch_cur_dst_i[63:32];
                sel_rem      = ch_rem_cnt_i[31:16];
                sel_dir      = ch_dir_i[3:2];
                sel_size_raw = ch_size_i[3:2];
                sel_src_inc  = ch_src_inc_i[1];
                sel_dst_inc  = ch_dst_inc_i[1];
                sel_burst    = ch_burst_i[3:2];
                sel_req      = ch_req_sel_i[5:3];
            end
            2'd2: begin
                sel_src      = ch_cur_src_i[95:64];
                sel_dst      = ch_cur_dst_i[95:64];
                sel_rem      = ch_rem_cnt_i[47:32];
                sel_dir      = ch_dir_i[5:4];
                sel_size_raw = ch_size_i[5:4];
                sel_src_inc  = ch_src_inc_i[2];
                sel_dst_inc  = ch_dst_inc_i[2];
                sel_burst    = ch_burst_i[5:4];
                sel_req      = ch_req_sel_i[8:6];
            end
            default: begin
                sel_src      = ch_cur_src_i[127:96];
                sel_dst      = ch_cur_dst_i[127:96];
                sel_rem      = ch_rem_cnt_i[63:48];
                sel_dir      = ch_dir_i[7:6];
                sel_size_raw = ch_size_i[7:6];
                sel_src_inc  = ch_src_inc_i[3];
                sel_dst_inc  = ch_dst_inc_i[3];
                sel_burst    = ch_burst_i[7:6];
                sel_req      = ch_req_sel_i[11:9];
            end
        endcase
    end

    // Clamp reserved SIZE=2'b11 safely to 32-bit Word (2'b10)
    wire [1:0]  sel_size;
    reg  [3:0]  sel_chunk_len;
    wire [5:0]  sel_chunk_bytes;
    wire        sel_rd_1kb_ok;
    wire        sel_wr_1kb_ok;
    wire        sel_rd_burst_en;
    wire        sel_wr_burst_en;

    assign sel_size = (sel_size_raw == 2'b11) ? 2'b10 : sel_size_raw;

    always @(*) begin
        if ((sel_burst == 2'b10) && (sel_rem >= 16'd8)) begin
            sel_chunk_len = 4'd8;
        end else if ((sel_burst == 2'b01) && (sel_rem >= 16'd4)) begin
            sel_chunk_len = 4'd4;
        end else begin
            sel_chunk_len = 4'd1;
        end
    end

    assign sel_chunk_bytes = ({2'b00, sel_chunk_len} << sel_size);
    assign sel_rd_1kb_ok   = ({1'b0, sel_src[9:0]} + {5'd0, sel_chunk_bytes}) <= 11'd1024;
    assign sel_wr_1kb_ok   = ({1'b0, sel_dst[9:0]} + {5'd0, sel_chunk_bytes}) <= 11'd1024;

    assign sel_rd_burst_en = (sel_chunk_len > 4'd1) && sel_src_inc && sel_rd_1kb_ok;
    assign sel_wr_burst_en = (sel_chunk_len > 4'd1) && sel_dst_inc && sel_wr_1kb_ok;

    //--------------------------------------------------------------------------
    // 2. Active Transaction Context & 8-Deep x 32-bit Staging Buffer
    //--------------------------------------------------------------------------
    reg [2:0]  state;
    reg [1:0]  act_ch;
    reg [1:0]  act_dir;
    reg [1:0]  act_size;
    reg        act_src_inc;
    reg        act_dst_inc;
    reg [2:0]  act_req_sel;
    reg [3:0]  chunk_len;
    reg        rd_is_burst;
    reg        wr_is_burst;
    reg [2:0]  rd_hburst_cfg;
    reg [2:0]  wr_hburst_cfg;

    reg [31:0] rd_cur_addr;
    reg [31:0] wr_cur_addr;
    reg [3:0]  addr_idx;
    reg [3:0]  data_idx;
    reg        dp_active;
    reg [1:0]  rd_dp_lane;

    reg [31:0] buf_mem [0:7];

    wire [31:0] beat_stride;
    assign beat_stride   = (act_size == 2'b00) ? 32'd1 :
                           (act_size == 2'b01) ? 32'd2 : 32'd4;

    assign master_idle_o = (state == M_IDLE);
    assign hprot_m       = 4'b0011; // Non-cacheable, non-bufferable, Privileged, Data
    assign hmastlock_m   = 1'b0;

    assign ch_busy_o[0]  = (state != M_IDLE) && (act_ch == 2'd0);
    assign ch_busy_o[1]  = (state != M_IDLE) && (act_ch == 2'd1);
    assign ch_busy_o[2]  = (state != M_IDLE) && (act_ch == 2'd2);
    assign ch_busy_o[3]  = (state != M_IDLE) && (act_ch == 2'd3);

    //--------------------------------------------------------------------------
    // 3. Sub-Word Lane Extract (Read) & Lane Replicate (Write)
    //--------------------------------------------------------------------------
    reg [31:0] extracted_rd_data;
    always @(*) begin
        case (act_size)
            2'b00: begin
                case (rd_dp_lane)
                    2'b00:   extracted_rd_data = {24'd0, hrdata_m[7:0]};
                    2'b01:   extracted_rd_data = {24'd0, hrdata_m[15:8]};
                    2'b10:   extracted_rd_data = {24'd0, hrdata_m[23:16]};
                    default: extracted_rd_data = {24'd0, hrdata_m[31:24]};
                endcase
            end
            2'b01: begin
                extracted_rd_data = rd_dp_lane[1] ? {16'd0, hrdata_m[31:16]}
                                                  : {16'd0, hrdata_m[15:0]};
            end
            default: begin
                extracted_rd_data = hrdata_m;
            end
        endcase
    end

    wire [31:0] cur_buf_word;
    assign cur_buf_word = buf_mem[data_idx[2:0]];

    //--------------------------------------------------------------------------
    // 4. Combinational AHB-Lite Master Outputs
    //--------------------------------------------------------------------------
    always @(*) begin
        haddr_m  = 32'h0000_0000;
        htrans_m = HTRANS_IDLE;
        hwrite_m = 1'b0;
        hsize_m  = {1'b0, act_size};
        hburst_m = HBURST_SINGLE;
        hwdata_m = 32'h0000_0000;

        if (state == M_RD_RUN) begin
            if (addr_idx < chunk_len) begin
                haddr_m  = rd_cur_addr;
                htrans_m = (rd_is_burst && (addr_idx != 4'd0)) ? HTRANS_SEQ : HTRANS_NONSEQ;
                hwrite_m = 1'b0;
                hsize_m  = {1'b0, act_size};
                hburst_m = rd_hburst_cfg;
            end
        end else if (state == M_WR_RUN) begin
            if (addr_idx < chunk_len) begin
                haddr_m  = wr_cur_addr;
                htrans_m = (wr_is_burst && (addr_idx != 4'd0)) ? HTRANS_SEQ : HTRANS_NONSEQ;
                hwrite_m = 1'b1;
                hsize_m  = {1'b0, act_size};
                hburst_m = wr_hburst_cfg;
            end

            if (dp_active) begin
                case (act_size)
                    2'b00:   hwdata_m = {4{cur_buf_word[7:0]}};
                    2'b01:   hwdata_m = {2{cur_buf_word[15:0]}};
                    default: hwdata_m = cur_buf_word;
                endcase
            end
        end
    end

    //--------------------------------------------------------------------------
    // 5. Sequential AHB-Lite Master FSM (Read-Burst -> Write-Burst -> Ack/Err)
    //--------------------------------------------------------------------------
    integer k;

    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            state         <= M_IDLE;
            act_ch        <= 2'd0;
            act_dir       <= 2'd0;
            act_size      <= 2'd0;
            act_src_inc   <= 1'b0;
            act_dst_inc   <= 1'b0;
            act_req_sel   <= 3'd0;
            chunk_len     <= 4'd1;
            rd_is_burst   <= 1'b0;
            wr_is_burst   <= 1'b0;
            rd_hburst_cfg <= HBURST_SINGLE;
            wr_hburst_cfg <= HBURST_SINGLE;
            rd_cur_addr   <= 32'h0000_0000;
            wr_cur_addr   <= 32'h0000_0000;
            addr_idx      <= 4'd0;
            data_idx      <= 4'd0;
            dp_active     <= 1'b0;
            rd_dp_lane    <= 2'b00;
            upd_en_o      <= 1'b0;
            upd_ch_o      <= 2'd0;
            upd_src_o     <= 32'h0000_0000;
            upd_dst_o     <= 32'h0000_0000;
            upd_beats_o   <= 4'd0;
            err_pulse_o   <= 1'b0;
            err_ch_o      <= 2'd0;
            dma_ack_o     <= 8'h00;
            for (k = 0; k < 8; k = k + 1) begin
                buf_mem[k] <= 32'h0000_0000;
            end
        end else begin
            // Default 1-cycle strobes
            upd_en_o    <= 1'b0;
            err_pulse_o <= 1'b0;
            dma_ack_o   <= 8'h00;

            case (state)
                //--------------------------------------------------------------
                // M_IDLE: Wait for Arbiter Grant
                //--------------------------------------------------------------
                M_IDLE: begin
                    if (grant_valid_i) begin
                        act_ch        <= grant_ch_i;
                        act_dir       <= sel_dir;
                        act_size      <= sel_size;
                        act_src_inc   <= sel_src_inc;
                        act_dst_inc   <= sel_dst_inc;
                        act_req_sel   <= sel_req;
                        chunk_len     <= sel_chunk_len;
                        rd_is_burst   <= sel_rd_burst_en;
                        wr_is_burst   <= sel_wr_burst_en;
                        rd_hburst_cfg <= sel_rd_burst_en ?
                                         ((sel_chunk_len == 4'd8) ? HBURST_INCR8 : HBURST_INCR4) :
                                         HBURST_SINGLE;
                        wr_hburst_cfg <= sel_wr_burst_en ?
                                         ((sel_chunk_len == 4'd8) ? HBURST_INCR8 : HBURST_INCR4) :
                                         HBURST_SINGLE;
                        rd_cur_addr   <= sel_src;
                        wr_cur_addr   <= sel_dst;
                        addr_idx      <= 4'd0;
                        data_idx      <= 4'd0;
                        dp_active     <= 1'b0;
                        rd_dp_lane    <= 2'b00;
                        state         <= M_RD_RUN;
                    end
                end

                //--------------------------------------------------------------
                // M_RD_RUN: Pipelined Read Phase into 8-Deep Staging Buffer
                //--------------------------------------------------------------
                M_RD_RUN: begin
                    if (dp_active && hresp_m) begin
                        // AMBA 3 Error Cancel: move to M_ERR_C2 -> htrans_m = IDLE
                        dp_active <= 1'b0;
                        if (!hready_m) begin
                            state <= M_ERR_C2;
                        end else begin
                            err_pulse_o <= 1'b1;
                            err_ch_o    <= act_ch;
                            state       <= M_IDLE;
                        end
                    end else if (hready_m) begin
                        // 1. Capture completed Read Data Phase
                        if (dp_active) begin
                            buf_mem[data_idx[2:0]] <= extracted_rd_data;
                            data_idx               <= data_idx + 4'd1;
                        end

                        // 2. Advance Read Address Phase or transition to Write Phase
                        if (addr_idx < chunk_len) begin
                            dp_active  <= 1'b1;
                            rd_dp_lane <= rd_cur_addr[1:0];
                            addr_idx   <= addr_idx + 4'd1;
                            if (act_src_inc) begin
                                rd_cur_addr <= rd_cur_addr + beat_stride;
                            end
                        end else begin
                            // All chunk_len read beats captured -> launch Write Phase
                            dp_active <= 1'b0;
                            addr_idx  <= 4'd0;
                            data_idx  <= 4'd0;
                            state     <= M_WR_RUN;
                        end
                    end
                end

                //--------------------------------------------------------------
                // M_WR_RUN: Pipelined Write Phase from Staging Buffer to Dst
                //--------------------------------------------------------------
                M_WR_RUN: begin
                    if (dp_active && hresp_m) begin
                        // AMBA 3 Error Cancel: move to M_ERR_C2 -> htrans_m = IDLE
                        dp_active <= 1'b0;
                        if (!hready_m) begin
                            state <= M_ERR_C2;
                        end else begin
                            err_pulse_o <= 1'b1;
                            err_ch_o    <= act_ch;
                            state       <= M_IDLE;
                        end
                    end else if (hready_m) begin
                        // 1. Advance Write Data Phase pointer
                        if (dp_active) begin
                            data_idx <= data_idx + 4'd1;
                        end

                        // 2. Advance Write Address Phase or complete chunk
                        if (addr_idx < chunk_len) begin
                            dp_active <= 1'b1;
                            addr_idx  <= addr_idx + 4'd1;
                            if (act_dst_inc) begin
                                wr_cur_addr <= wr_cur_addr + beat_stride;
                            end
                        end else begin
                            // Last write Data Phase completed cleanly!
                            dp_active   <= 1'b0;
                            upd_en_o    <= 1'b1;
                            upd_ch_o    <= act_ch;
                            upd_src_o   <= rd_cur_addr;
                            upd_dst_o   <= wr_cur_addr;
                            upd_beats_o <= chunk_len;

                            if (act_dir != 2'b00) begin
                                // Emit 1-cycle glitch-free peripheral acknowledge
                                dma_ack_o[act_req_sel] <= 1'b1;
                                state                  <= M_ACK;
                            end else begin
                                state <= M_IDLE;
                            end
                        end
                    end
                end

                //--------------------------------------------------------------
                // M_ACK: 1-Cycle Hold While dma_ack[req_sel]==1 to Avoid Re-Grant
                //--------------------------------------------------------------
                M_ACK: begin
                    state <= M_IDLE;
                end

                //--------------------------------------------------------------
                // M_ERR_C2: Error Cycle 2 with HTRANS=IDLE -> Flag Error & Stop
                //--------------------------------------------------------------
                M_ERR_C2: begin
                    if (hready_m) begin
                        err_pulse_o <= 1'b1;
                        err_ch_o    <= act_ch;
                        state       <= M_IDLE;
                    end
                end

                default: begin
                    state <= M_IDLE;
                end
            endcase
        end
    end

endmodule
