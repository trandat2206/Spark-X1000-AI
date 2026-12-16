//==============================================================================
// Module  : flash_ahb_if
// Project : SPARK-X1000 Mini SoC (IP #5: Flash Controller)
// Desc    : AMBA 3 AHB-Lite Slave S0, Programmable Wait-State (0..7),
//           64-bit Line Buffer + Speculative Next-Line Prefetch Engine,
//           Dual-Key Unlock, and 9-Register Flash CSR Bank (0x4002_3000)
//==============================================================================
`timescale 1ns/1ps

module flash_ahb_if #(
    parameter LINE_ADDR_W = 15 // 2^15 lines x 8 bytes = 256 KB
) (
    input  wire                   hclk,
    input  wire                   hreset_n,

    // AMBA 3 AHB-Lite Slave Interface (Slave S0)
    input  wire                   hsel,
    input  wire                   hready_in,
    input  wire [31:0]            haddr,
    input  wire [1:0]             htrans,
    input  wire                   hwrite,
    input  wire [2:0]             hsize,
    input  wire [31:0]            hwdata,
    output reg  [31:0]            hrdata,
    output reg                    hreadyout,
    output reg                    hresp,

    // Interrupt Output (-> INTC IRQ[2])
    output wire                   flash_irq,

    // Read Port to flash_array_64x32k (when pe_bsy_i == 0)
    output reg                    ahb_rd_en_o,
    output reg  [LINE_ADDR_W-1:0] ahb_rd_addr_o,
    input  wire [63:0]            mem_rd_dout_i,

    // Control / Status Interface to flash_pe_fsm
    output wire                   cmd_start_o,
    output wire                   cmd_pg_o,
    output wire                   cmd_ser_o,
    output wire                   cmd_mer_o,
    output wire                   lock_o,
    output wire [17:0]            ar_o,
    output wire [31:0]            dr_o,
    output wire [31:0]            wrpr_o,
    output wire [15:0]            t_prog_o,
    output wire [15:0]            t_erase_step_o,
    input  wire                   pe_bsy_i,
    input  wire                   pe_eop_pulse_i,
    input  wire                   pe_pgerr_pulse_i,
    input  wire                   pe_wrperr_pulse_i,
    input  wire                   pe_operr_pulse_i
);

    //--------------------------------------------------------------------------
    // Constants, Keys & Offsets
    //--------------------------------------------------------------------------
    localparam [LINE_ADDR_W-1:0] MAX_LINE_ADDR = {LINE_ADDR_W{1'b1}};

    localparam [1:0]  HTRANS_NONSEQ = 2'b10;
    localparam [1:0]  HTRANS_SEQ    = 2'b11;

    localparam [2:0]  HSIZE_HALF    = 3'b001;
    localparam [2:0]  HSIZE_WORD    = 3'b010;

    localparam [31:0] FLASH_KEY1    = 32'h4567_0123;
    localparam [31:0] FLASH_KEY2    = 32'hCDEF_89AB;

    localparam [11:0] OFF_FLASH_ACR      = 12'h000;
    localparam [11:0] OFF_FLASH_KEYR     = 12'h004;
    localparam [11:0] OFF_FLASH_CR       = 12'h008;
    localparam [11:0] OFF_FLASH_SR       = 12'h00C;
    localparam [11:0] OFF_FLASH_AR       = 12'h010;
    localparam [11:0] OFF_FLASH_DR       = 12'h014;
    localparam [11:0] OFF_FLASH_WRPR     = 12'h018;
    localparam [11:0] OFF_FLASH_TIMING   = 12'h01C;
    localparam [11:0] OFF_FLASH_STAT_CNT = 12'h020;

    localparam [2:0]  AHB_IDLE     = 3'd0;
    localparam [2:0]  AHB_RD_HIT   = 3'd1;
    localparam [2:0]  AHB_RD_WAIT  = 3'd2;
    localparam [2:0]  AHB_CSR_DATA = 3'd3;
    localparam [2:0]  AHB_ERR_C1   = 3'd4;
    localparam [2:0]  AHB_ERR_C2   = 3'd5;

    //--------------------------------------------------------------------------
    // 1. CSR Registers
    //--------------------------------------------------------------------------
    reg [2:0]  latency_reg;
    reg        prefetch_en_reg;
    reg        buf_en_reg;

    reg        pg_reg;
    reg        ser_reg;
    reg        mer_reg;
    reg        lock_reg;
    reg        eop_ie_reg;
    reg        err_ie_reg;

    reg        eop_flag;
    reg        pgerr_flag;
    reg        wrperr_flag;
    reg        operr_flag;
    reg        key_seq_reg;

    reg [17:0] ar_reg;
    reg [31:0] dr_reg;
    reg [31:0] wrpr_reg;
    reg [15:0] t_prog_reg;
    reg [15:0] t_erase_step_reg;
    reg [15:0] hit_cnt_reg;
    reg [15:0] miss_cnt_reg;

    assign lock_o         = lock_reg;
    assign ar_o           = ar_reg;
    assign dr_o           = dr_reg;
    assign wrpr_o         = wrpr_reg;
    assign t_prog_o       = t_prog_reg;
    assign t_erase_step_o = t_erase_step_reg;

    assign flash_irq      = (eop_flag && eop_ie_reg) ||
                            ((pgerr_flag || wrperr_flag || operr_flag) && err_ie_reg);

    //--------------------------------------------------------------------------
    // 2. 64-bit Line Buffer, Speculative Prefetch Buffer & AHB Tracking State
    //--------------------------------------------------------------------------
    reg [2:0]             ahb_state;
    reg [LINE_ADDR_W-1:0] dp_line_addr;
    reg                   dp_word_hi;
    reg                   dp_csr_wr;
    reg [11:0]            dp_csr_off;
    reg [2:0]             rd_ws_cnt;
    reg [63:0]            hit_line_reg;

    reg                   cur_valid;
    reg [LINE_ADDR_W-1:0] cur_tag;
    reg [63:0]            cur_buf;

    reg                   pf_valid;
    reg [LINE_ADDR_W-1:0] pf_tag;
    reg [63:0]            pf_buf;

    reg                   pf_busy;
    reg [LINE_ADDR_W-1:0] pf_fetch_tag;
    reg [2:0]             pf_ws_cnt;

    //--------------------------------------------------------------------------
    // 3. Combinational CSR Write Events & AHB Address-Phase Decode
    //--------------------------------------------------------------------------
    wire                   csr_wr_active;
    wire                   buf_flush_now;
    wire                   cmd_start_now;
    wire                   invalidate_bufs;

    wire                   ahb_valid_req;
    wire                   is_csr_req;
    wire                   is_mem_req;
    wire                   csr_illegal;
    wire                   mem_align_err;
    wire                   mem_direct_wr;
    wire                   mem_rww_err;
    wire                   mem_valid_rd;
    wire                   req_err_now;
    wire [LINE_ADDR_W-1:0] req_tag;
    wire                   req_word_hi;

    assign csr_wr_active = (ahb_state == AHB_CSR_DATA) && dp_csr_wr;
    assign buf_flush_now = csr_wr_active && (dp_csr_off == OFF_FLASH_ACR) && hwdata[8];

    // PE command trigger: fire immediately using written PG/SER/MER values
    assign cmd_start_now = csr_wr_active && (dp_csr_off == OFF_FLASH_CR) &&
                           hwdata[6] && (!pe_bsy_i);
    assign cmd_start_o   = cmd_start_now;
    assign cmd_pg_o      = hwdata[0];
    assign cmd_ser_o     = hwdata[1];
    assign cmd_mer_o     = hwdata[2];

    assign invalidate_bufs = pe_bsy_i || cmd_start_now || buf_flush_now;

    assign ahb_valid_req = hsel && hready_in &&
                           ((htrans == HTRANS_NONSEQ) || (htrans == HTRANS_SEQ));
    assign is_csr_req    = haddr[30];
    assign is_mem_req    = !haddr[30];

    assign csr_illegal   = is_csr_req &&
                           ((hsize != HSIZE_WORD) || (haddr[1:0] != 2'b00) ||
                            (haddr[11:0] > OFF_FLASH_STAT_CNT));

    assign mem_align_err = is_mem_req &&
                           ((hsize > HSIZE_WORD) ||
                            ((hsize == HSIZE_HALF) && (haddr[0] != 1'b0)) ||
                            ((hsize == HSIZE_WORD) && (haddr[1:0] != 2'b00)));

    assign mem_direct_wr = is_mem_req && hwrite;
    assign mem_rww_err   = is_mem_req && (!hwrite) && (pe_bsy_i || cmd_start_now);
    assign req_err_now   = csr_illegal || mem_align_err || mem_direct_wr || mem_rww_err;
    assign mem_valid_rd  = is_mem_req && (!hwrite) && (!mem_align_err) && (!pe_bsy_i) && (!cmd_start_now);

    assign req_tag       = haddr[LINE_ADDR_W+2:3];
    assign req_word_hi   = haddr[2];

    //--------------------------------------------------------------------------
    // 4. Buffer Hit Detection (Current Line, Freshly-Completed Line, Prefetch)
    //--------------------------------------------------------------------------
    wire rd_miss_done_now;
    wire fresh_line_hit;
    wire cur_buf_hit;
    wire pf_buf_hit;
    wire pf_inflight_done_hit;
    wire pf_inflight_wait_hit;

    assign rd_miss_done_now     = (ahb_state == AHB_RD_WAIT) && (rd_ws_cnt == 3'd0);
    assign fresh_line_hit       = rd_miss_done_now && buf_en_reg && (!invalidate_bufs) &&
                                  (req_tag == dp_line_addr);
    assign cur_buf_hit          = cur_valid && buf_en_reg && (!invalidate_bufs) &&
                                  (req_tag == cur_tag);
    assign pf_buf_hit           = pf_valid && prefetch_en_reg && (!invalidate_bufs) &&
                                  (req_tag == pf_tag);
    assign pf_inflight_done_hit = pf_busy && prefetch_en_reg && (!invalidate_bufs) &&
                                  (pf_ws_cnt == 3'd0) && (req_tag == pf_fetch_tag);
    assign pf_inflight_wait_hit = pf_busy && prefetch_en_reg && (!invalidate_bufs) &&
                                  (pf_ws_cnt != 3'd0) && (req_tag == pf_fetch_tag);

    //--------------------------------------------------------------------------
    // 5. Combinational CSR Read Mux & AHB Response Outputs (Loop-Free)
    //--------------------------------------------------------------------------
    reg [31:0] csr_rdata_mux;
    always @(*) begin
        case (dp_csr_off)
            OFF_FLASH_ACR:      csr_rdata_mux = {26'd0, buf_en_reg, prefetch_en_reg, 1'b0, latency_reg};
            OFF_FLASH_KEYR:     csr_rdata_mux = 32'h0000_0000; // WO reads 0
            OFF_FLASH_CR:       csr_rdata_mux = {22'd0, err_ie_reg, eop_ie_reg, lock_reg, 4'd0, mer_reg, ser_reg, pg_reg};
            OFF_FLASH_SR:       csr_rdata_mux = {26'd0, key_seq_reg, operr_flag, wrperr_flag, pgerr_flag, eop_flag, pe_bsy_i};
            OFF_FLASH_AR:       csr_rdata_mux = {14'd0, ar_reg};
            OFF_FLASH_DR:       csr_rdata_mux = dr_reg;
            OFF_FLASH_WRPR:     csr_rdata_mux = wrpr_reg;
            OFF_FLASH_TIMING:   csr_rdata_mux = {t_erase_step_reg, t_prog_reg};
            OFF_FLASH_STAT_CNT: csr_rdata_mux = {miss_cnt_reg, hit_cnt_reg};
            default:            csr_rdata_mux = 32'h0000_0000;
        endcase
    end

    always @(*) begin
        hrdata    = 32'h0000_0000;
        hreadyout = 1'b1;
        hresp     = 1'b0;

        case (ahb_state)
            AHB_IDLE: begin
                hreadyout = 1'b1;
                hresp     = 1'b0;
            end
            AHB_RD_HIT: begin
                hrdata    = dp_word_hi ? hit_line_reg[63:32] : hit_line_reg[31:0];
                hreadyout = 1'b1;
                hresp     = 1'b0;
            end
            AHB_RD_WAIT: begin
                hrdata    = dp_word_hi ? mem_rd_dout_i[63:32] : mem_rd_dout_i[31:0];
                hreadyout = (rd_ws_cnt == 3'd0);
                hresp     = 1'b0;
            end
            AHB_CSR_DATA: begin
                hrdata    = csr_rdata_mux;
                hreadyout = 1'b1;
                hresp     = 1'b0;
            end
            AHB_ERR_C1: begin
                hreadyout = 1'b0;
                hresp     = 1'b1;
            end
            AHB_ERR_C2: begin
                hreadyout = 1'b1;
                hresp     = 1'b1;
            end
            default: begin
                hreadyout = 1'b1;
                hresp     = 1'b0;
            end
        endcase
    end

    //--------------------------------------------------------------------------
    // 6. Combinational eFlash Read & Speculative Next-Line Prefetch Launcher
    //--------------------------------------------------------------------------
    wire                   ahb_accept_now;
    wire                   ahb_need_miss_rd;
    wire                   pf_launch_on_promote;
    wire                   pf_launch_on_miss_done;
    wire [LINE_ADDR_W-1:0] next_line_from_req;
    wire [LINE_ADDR_W-1:0] next_line_from_dp;

    assign ahb_accept_now    = hreadyout && ahb_valid_req;
    assign next_line_from_req = req_tag + {{(LINE_ADDR_W-1){1'b0}}, 1'b1};
    assign next_line_from_dp  = dp_line_addr + {{(LINE_ADDR_W-1){1'b0}}, 1'b1};

    // Demand miss requires immediate array read (cancels any conflicting prefetch)
    assign ahb_need_miss_rd = ahb_accept_now && mem_valid_rd &&
                              (!fresh_line_hit) && (!cur_buf_hit) &&
                              (!pf_buf_hit) && (!pf_inflight_done_hit) &&
                              (!pf_inflight_wait_hit);

    // Launch next-line prefetch when promoting pf_buf (or finished in-flight pf) to cur_buf
    assign pf_launch_on_promote = ahb_accept_now && mem_valid_rd &&
                                  (pf_buf_hit || pf_inflight_done_hit) &&
                                  prefetch_en_reg && (!invalidate_bufs) &&
                                  (req_tag != MAX_LINE_ADDR);

    // Launch next-line prefetch right when a demand miss finishes (provided no new miss)
    assign pf_launch_on_miss_done = rd_miss_done_now && (!ahb_need_miss_rd) &&
                                    (!pf_launch_on_promote) &&
                                    prefetch_en_reg && (!invalidate_bufs) &&
                                    (!pf_busy) &&
                                    (dp_line_addr != MAX_LINE_ADDR) &&
                                    (!(pf_valid && (pf_tag == next_line_from_dp)));

    always @(*) begin
        ahb_rd_en_o   = 1'b0;
        ahb_rd_addr_o = {LINE_ADDR_W{1'b0}};

        if (!invalidate_bufs) begin
            if (ahb_need_miss_rd) begin
                ahb_rd_en_o   = 1'b1;
                ahb_rd_addr_o = req_tag;
            end else if (pf_launch_on_promote) begin
                ahb_rd_en_o   = 1'b1;
                ahb_rd_addr_o = next_line_from_req;
            end else if (pf_launch_on_miss_done) begin
                ahb_rd_en_o   = 1'b1;
                ahb_rd_addr_o = next_line_from_dp;
            end
        end
    end

    //--------------------------------------------------------------------------
    // 7. Main Sequential Logic: CSRs, Dual-Key, Buffers, Prefetch & AHB FSM
    //--------------------------------------------------------------------------
    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            latency_reg      <= 3'd2;
            prefetch_en_reg  <= 1'b0;
            buf_en_reg       <= 1'b1;
            pg_reg           <= 1'b0;
            ser_reg          <= 1'b0;
            mer_reg          <= 1'b0;
            lock_reg         <= 1'b1; // Locked by default
            eop_ie_reg       <= 1'b0;
            err_ie_reg       <= 1'b0;
            eop_flag         <= 1'b0;
            pgerr_flag       <= 1'b0;
            wrperr_flag      <= 1'b0;
            operr_flag       <= 1'b0;
            key_seq_reg      <= 1'b0;
            ar_reg           <= 18'd0;
            dr_reg           <= 32'hFFFF_FFFF;
            wrpr_reg         <= 32'h0000_0000;
            t_prog_reg       <= 16'd16;
            t_erase_step_reg <= 16'd1;
            hit_cnt_reg      <= 16'd0;
            miss_cnt_reg     <= 16'd0;

            ahb_state        <= AHB_IDLE;
            dp_line_addr     <= {LINE_ADDR_W{1'b0}};
            dp_word_hi       <= 1'b0;
            dp_csr_wr        <= 1'b0;
            dp_csr_off       <= 12'h000;
            rd_ws_cnt        <= 3'd0;
            hit_line_reg     <= 64'h0;

            cur_valid        <= 1'b0;
            cur_tag          <= {LINE_ADDR_W{1'b0}};
            cur_buf          <= 64'h0;
            pf_valid         <= 1'b0;
            pf_tag           <= {LINE_ADDR_W{1'b0}};
            pf_buf           <= 64'h0;
            pf_busy          <= 1'b0;
            pf_fetch_tag     <= {LINE_ADDR_W{1'b0}};
            pf_ws_cnt        <= 3'd0;
        end else begin
            //------------------------------------------------------------------
            // 7A. CSR Register Writes (Before HW Set so HW Set > SW W1C)
            //------------------------------------------------------------------
            if (csr_wr_active) begin
                case (dp_csr_off)
                    OFF_FLASH_ACR: begin
                        latency_reg     <= hwdata[2:0];
                        prefetch_en_reg <= hwdata[4];
                        buf_en_reg      <= hwdata[5];
                    end

                    OFF_FLASH_KEYR: begin
                        if (!key_seq_reg) begin
                            key_seq_reg <= (hwdata == FLASH_KEY1);
                        end else begin
                            if (hwdata == FLASH_KEY2) begin
                                lock_reg <= 1'b0;
                            end
                            key_seq_reg <= 1'b0;
                        end
                    end

                    OFF_FLASH_CR: begin
                        if (!pe_bsy_i) begin
                            pg_reg  <= hwdata[0];
                            ser_reg <= hwdata[1];
                            mer_reg <= hwdata[2];
                        end
                        if (hwdata[7]) begin
                            lock_reg    <= 1'b1; // Software can only re-lock (1)
                            key_seq_reg <= 1'b0;
                        end
                        eop_ie_reg <= hwdata[8];
                        err_ie_reg <= hwdata[9];
                    end

                    OFF_FLASH_SR: begin
                        if (hwdata[1]) eop_flag    <= 1'b0;
                        if (hwdata[2]) pgerr_flag  <= 1'b0;
                        if (hwdata[3]) wrperr_flag <= 1'b0;
                        if (hwdata[4]) operr_flag  <= 1'b0;
                    end

                    OFF_FLASH_AR: begin
                        if (!pe_bsy_i) ar_reg <= hwdata[17:0];
                    end

                    OFF_FLASH_DR: begin
                        if (!pe_bsy_i) dr_reg <= hwdata;
                    end

                    OFF_FLASH_WRPR: begin
                        if (!lock_reg && !pe_bsy_i) begin
                            wrpr_reg <= hwdata;
                        end else if (lock_reg) begin
                            wrperr_flag <= 1'b1;
                        end
                    end

                    OFF_FLASH_TIMING: begin
                        if (!pe_bsy_i) begin
                            t_prog_reg       <= hwdata[15:0];
                            t_erase_step_reg <= hwdata[31:16];
                        end
                    end

                    OFF_FLASH_STAT_CNT: begin
                        hit_cnt_reg  <= hwdata[15:0];
                        miss_cnt_reg <= hwdata[31:16];
                    end

                    default: ;
                endcase
            end

            //------------------------------------------------------------------
            // 7B. Status Flag Sets from PE FSM (HW Set > SW W1C)
            //------------------------------------------------------------------
            if (pe_eop_pulse_i)    eop_flag    <= 1'b1;
            if (pe_pgerr_pulse_i)  pgerr_flag  <= 1'b1;
            if (pe_wrperr_pulse_i) wrperr_flag <= 1'b1;
            if (pe_operr_pulse_i)  operr_flag  <= 1'b1;

            //------------------------------------------------------------------
            // 7C. Buffer & Background Prefetch Progression
            //------------------------------------------------------------------
            if (invalidate_bufs) begin
                cur_valid <= 1'b0;
                pf_valid  <= 1'b0;
                pf_busy   <= 1'b0;
            end else begin
                // Capture completed demand miss into Current Line Buffer
                if (rd_miss_done_now && buf_en_reg) begin
                    cur_valid <= 1'b1;
                    cur_tag   <= dp_line_addr;
                    cur_buf   <= mem_rd_dout_i;
                end

                // Background Prefetch countdown / completion
                if (pf_busy) begin
                    if (pf_ws_cnt == 3'd0) begin
                        pf_valid <= 1'b1;
                        pf_tag   <= pf_fetch_tag;
                        pf_buf   <= mem_rd_dout_i;
                        pf_busy  <= 1'b0;
                    end else begin
                        pf_ws_cnt <= pf_ws_cnt - 3'd1;
                    end
                end

                // Launch next-line prefetch after demand miss completion
                if (pf_launch_on_miss_done) begin
                    pf_busy      <= 1'b1;
                    pf_fetch_tag <= next_line_from_dp;
                    pf_ws_cnt    <= latency_reg;
                end
            end

            //------------------------------------------------------------------
            // 7D. AHB-Lite Slave FSM Transitions
            //------------------------------------------------------------------
            if (ahb_state == AHB_ERR_C1) begin
                ahb_state <= AHB_ERR_C2;
            end else if ((ahb_state == AHB_RD_WAIT) && (rd_ws_cnt != 3'd0)) begin
                rd_ws_cnt <= rd_ws_cnt - 3'd1;
            end else begin
                // Ready states (hreadyout == 1): accept next AHB transfer
                if (ahb_valid_req) begin
                    if (req_err_now) begin
                        ahb_state <= AHB_ERR_C1;
                        if (mem_direct_wr) wrperr_flag <= 1'b1;
                        if (mem_rww_err)   operr_flag  <= 1'b1;
                    end else if (is_csr_req) begin
                        dp_csr_wr  <= hwrite;
                        dp_csr_off <= haddr[11:0];
                        ahb_state  <= AHB_CSR_DATA;
                    end else begin
                        // Valid eFlash Memory Read (8/16/32-bit)
                        dp_line_addr <= req_tag;
                        dp_word_hi   <= req_word_hi;

                        if (fresh_line_hit) begin
                            // 0-WS Hit on line completing in this exact cycle
                            hit_line_reg <= mem_rd_dout_i;
                            ahb_state    <= AHB_RD_HIT;
                            if (hit_cnt_reg != 16'hFFFF) hit_cnt_reg <= hit_cnt_reg + 16'd1;
                        end else if (cur_buf_hit) begin
                            // 0-WS Hit in Current Line Buffer
                            hit_line_reg <= cur_buf;
                            ahb_state    <= AHB_RD_HIT;
                            if (hit_cnt_reg != 16'hFFFF) hit_cnt_reg <= hit_cnt_reg + 16'd1;
                        end else if (pf_buf_hit) begin
                            // 0-WS Hit in Prefetch Buffer -> Promote to cur_buf
                            hit_line_reg <= pf_buf;
                            cur_valid    <= buf_en_reg;
                            cur_tag      <= pf_tag;
                            cur_buf      <= pf_buf;
                            pf_valid     <= 1'b0;
                            ahb_state    <= AHB_RD_HIT;
                            if (hit_cnt_reg != 16'hFFFF) hit_cnt_reg <= hit_cnt_reg + 16'd1;
                            if (pf_launch_on_promote) begin
                                pf_busy      <= 1'b1;
                                pf_fetch_tag <= next_line_from_req;
                                pf_ws_cnt    <= latency_reg;
                            end
                        end else if (pf_inflight_done_hit) begin
                            // 0-WS Hit on Prefetch completing in this exact cycle
                            hit_line_reg <= mem_rd_dout_i;
                            cur_valid    <= buf_en_reg;
                            cur_tag      <= pf_fetch_tag;
                            cur_buf      <= mem_rd_dout_i;
                            pf_valid     <= 1'b0;
                            pf_busy      <= 1'b0;
                            ahb_state    <= AHB_RD_HIT;
                            if (hit_cnt_reg != 16'hFFFF) hit_cnt_reg <= hit_cnt_reg + 16'd1;
                            if (pf_launch_on_promote) begin
                                pf_busy      <= 1'b1;
                                pf_fetch_tag <= next_line_from_req;
                                pf_ws_cnt    <= latency_reg;
                            end
                        end else if (pf_inflight_wait_hit) begin
                            // In-Flight Prefetch Hit -> Take over remaining wait-states
                            pf_busy   <= 1'b0;
                            rd_ws_cnt <= pf_ws_cnt - 3'd1;
                            ahb_state <= AHB_RD_WAIT;
                            if (hit_cnt_reg != 16'hFFFF) hit_cnt_reg <= hit_cnt_reg + 16'd1;
                        end else begin
                            // Demand Read Miss -> Cancel conflicting prefetch & read array
                            pf_busy   <= 1'b0;
                            rd_ws_cnt <= latency_reg;
                            ahb_state <= AHB_RD_WAIT;
                            if (miss_cnt_reg != 16'hFFFF) miss_cnt_reg <= miss_cnt_reg + 16'd1;
                        end
                    end
                end else begin
                    ahb_state <= AHB_IDLE;
                end
            end
        end
    end

endmodule
