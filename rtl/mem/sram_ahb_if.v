//==============================================================================
// Module  : sram_ahb_if
// Project : SPARK-X1000 Mini SoC (IP #4: SRAM Controller)
// Desc    : AMBA 3 AHB-Lite Slave, 0-WS Word Read/Write, 1-Cyc W->R Flush,
//           Atomic Sub-word RMW, SBE Auto-Scrubbing, HW Zero-Init Engine,
//           and 9-Register ECC CSR Bank (Base: 0x4002_4000)
//==============================================================================
`timescale 1ns/1ps

module sram_ahb_if #(
    parameter ADDR_W = 14 // 2^14 = 16,384 words = 64 KB
) (
    input  wire              hclk,
    input  wire              hreset_n,

    // AMBA 3 AHB-Lite Slave Interface (Slave S1)
    input  wire              hsel,
    input  wire              hready_in,
    input  wire [31:0]       haddr,
    input  wire [1:0]        htrans,
    input  wire              hwrite,
    input  wire [2:0]        hsize,
    input  wire [31:0]       hwdata,
    output reg  [31:0]       hrdata,
    output reg               hreadyout,
    output reg               hresp,

    // Interrupt Output to INTC IRQ[3]
    output wire              sram_irq,

    // Interface to sram_ecc_codec
    output reg  [31:0]       ecc_wr_data_o,
    output reg               ecc_inj_en_o,
    output wire [31:0]       ecc_inj_data_mask_o,
    output wire [6:0]        ecc_inj_ecc_mask_o,
    input  wire [38:0]       ecc_enc_cw_i,
    output wire              ecc_en_o,
    input  wire [31:0]       ecc_corr_data_i,
    input  wire              ecc_sbe_det_i,
    input  wire              ecc_dbe_det_i,
    input  wire [6:0]        ecc_syndrome_i,
    input  wire [7:0]        ecc_err_pos_i,

    // Interface to Single-Port SRAM Array (sram_array_39x16k)
    output reg               mem_cs_o,
    output reg               mem_we_o,
    output reg  [ADDR_W-1:0] mem_addr_o,
    output reg  [38:0]       mem_din_o
);

    //--------------------------------------------------------------------------
    // Constants & FSM States
    //--------------------------------------------------------------------------
    localparam [ADDR_W-1:0] MAX_WORD_ADDR = {ADDR_W{1'b1}};

    localparam [1:0] HTRANS_NONSEQ = 2'b10;
    localparam [1:0] HTRANS_SEQ    = 2'b11;

    localparam [2:0] HSIZE_BYTE    = 3'b000;
    localparam [2:0] HSIZE_HALF    = 3'b001;
    localparam [2:0] HSIZE_WORD    = 3'b010;

    localparam [11:0] OFF_SRAM_CTRL         = 12'h000;
    localparam [11:0] OFF_SRAM_STATUS       = 12'h004;
    localparam [11:0] OFF_SRAM_IRQ_EN       = 12'h008;
    localparam [11:0] OFF_SRAM_ERR_ADDR     = 12'h00C;
    localparam [11:0] OFF_SRAM_ERR_SYND     = 12'h010;
    localparam [11:0] OFF_SRAM_SBE_CNT      = 12'h014;
    localparam [11:0] OFF_SRAM_DBE_CNT      = 12'h018;
    localparam [11:0] OFF_SRAM_ERR_INJ_DATA = 12'h01C;
    localparam [11:0] OFF_SRAM_ERR_INJ_CTRL = 12'h020;

    localparam [3:0] ST_IDLE         = 4'd0;
    localparam [3:0] ST_RD_DATA      = 4'd1;
    localparam [3:0] ST_WR_DATA      = 4'd2;
    localparam [3:0] ST_FLUSH_RD     = 4'd3;
    localparam [3:0] ST_FLUSH_RMW    = 4'd4;
    localparam [3:0] ST_RMW_MERGE    = 4'd5;
    localparam [3:0] ST_RMW_COMMIT   = 4'd6;
    localparam [3:0] ST_SCRUB_WR     = 4'd7;
    localparam [3:0] ST_CSR_DATA     = 4'd8;
    localparam [3:0] ST_ERR_C1       = 4'd9;
    localparam [3:0] ST_ERR_C2       = 4'd10;
    localparam [3:0] ST_INIT_WAIT_WR = 4'd11;

    //--------------------------------------------------------------------------
    // 1. CSR Registers
    //--------------------------------------------------------------------------
    reg        ecc_en_reg;
    reg        dbe_hresp_en_reg;
    reg        sbe_scrub_en_reg;

    reg        sbe_flag;
    reg        dbe_flag;
    reg        err_addr_ovf;
    reg        init_busy;
    reg        init_done;

    reg [2:0]  irq_en_reg;
    reg [31:0] err_addr_reg;
    reg [15:0] err_synd_reg;      // [15:8]=err_pos, [6:0]=syndrome
    reg [15:0] sbe_cnt_reg;
    reg [15:0] dbe_cnt_reg;
    reg [31:0] err_inj_data_reg;
    reg [6:0]  err_inj_ecc_reg;
    reg        inj_en_reg;
    reg        inj_oneshot_reg;

    reg [ADDR_W-1:0] init_addr_reg;

    assign ecc_en_o            = ecc_en_reg;
    assign ecc_inj_data_mask_o = err_inj_data_reg;
    assign ecc_inj_ecc_mask_o  = err_inj_ecc_reg;
    assign sram_irq            = (sbe_flag  && irq_en_reg[0]) ||
                                 (dbe_flag  && irq_en_reg[1]) ||
                                 (init_done && irq_en_reg[2]);

    //--------------------------------------------------------------------------
    // 2. FSM & Data-Phase Tracking Registers
    //--------------------------------------------------------------------------
    reg [3:0]        state;
    reg [ADDR_W-1:0] dp_word_addr;
    reg [31:0]       dp_full_addr;
    reg [3:0]        dp_byte_en;
    reg              dp_csr_wr;
    reg [11:0]       dp_csr_off;
    reg [31:0]       hold_data_reg; // Holds scrub_data or rmw_merged_data

    //--------------------------------------------------------------------------
    // 3. Incoming AHB Address-Phase Decode & Validation
    //--------------------------------------------------------------------------
    wire        ahb_valid_req;
    wire        is_csr_req;
    wire        is_mem_req;
    wire        csr_illegal;
    wire        mem_illegal;
    wire        req_illegal;
    wire        is_word_wr_req;
    wire        is_sub_wr_req;
    wire        is_mem_rd_req;
    reg  [3:0]  byte_en_calc;

    assign ahb_valid_req  = hsel && hready_in &&
                            ((htrans == HTRANS_NONSEQ) || (htrans == HTRANS_SEQ));
    assign is_csr_req     = haddr[30];
    assign is_mem_req     = !haddr[30];

    assign csr_illegal    = is_csr_req &&
                            ((hsize != HSIZE_WORD) || (haddr[1:0] != 2'b00) ||
                             (haddr[11:0] > OFF_SRAM_ERR_INJ_CTRL));

    assign mem_illegal    = is_mem_req &&
                            ((hsize > HSIZE_WORD) ||
                             ((hsize == HSIZE_HALF) && (haddr[0] != 1'b0)) ||
                             ((hsize == HSIZE_WORD) && (haddr[1:0] != 2'b00)));

    assign req_illegal    = csr_illegal || mem_illegal;
    assign is_word_wr_req = is_mem_req && (!mem_illegal) && hwrite  && (hsize == HSIZE_WORD);
    assign is_sub_wr_req  = is_mem_req && (!mem_illegal) && hwrite  && (hsize != HSIZE_WORD);
    assign is_mem_rd_req  = is_mem_req && (!mem_illegal) && (!hwrite);

    always @(*) begin
        case (hsize)
            HSIZE_BYTE: begin
                case (haddr[1:0])
                    2'b00:   byte_en_calc = 4'b0001;
                    2'b01:   byte_en_calc = 4'b0010;
                    2'b10:   byte_en_calc = 4'b0100;
                    default: byte_en_calc = 4'b1000;
                endcase
            end
            HSIZE_HALF: begin
                byte_en_calc = haddr[1] ? 4'b1100 : 4'b0011;
            end
            default: begin
                byte_en_calc = 4'b1111;
            end
        endcase
    end

    //--------------------------------------------------------------------------
    // 4. Combinational CSR Read Mux, RMW Byte Merge & Active-Cycle Flags
    //--------------------------------------------------------------------------
    reg [31:0] csr_rdata_mux;
    always @(*) begin
        case (dp_csr_off)
            OFF_SRAM_CTRL:         csr_rdata_mux = {29'd0, sbe_scrub_en_reg, dbe_hresp_en_reg, ecc_en_reg};
            OFF_SRAM_STATUS:       csr_rdata_mux = {27'd0, init_done, init_busy, err_addr_ovf, dbe_flag, sbe_flag};
            OFF_SRAM_IRQ_EN:       csr_rdata_mux = {29'd0, irq_en_reg};
            OFF_SRAM_ERR_ADDR:     csr_rdata_mux = err_addr_reg;
            OFF_SRAM_ERR_SYND:     csr_rdata_mux = {16'd0, err_synd_reg};
            OFF_SRAM_SBE_CNT:      csr_rdata_mux = {16'd0, sbe_cnt_reg};
            OFF_SRAM_DBE_CNT:      csr_rdata_mux = {16'd0, dbe_cnt_reg};
            OFF_SRAM_ERR_INJ_DATA: csr_rdata_mux = err_inj_data_reg;
            OFF_SRAM_ERR_INJ_CTRL: csr_rdata_mux = {22'd0, inj_oneshot_reg, inj_en_reg, 1'b0, err_inj_ecc_reg};
            default:               csr_rdata_mux = 32'h0000_0000;
        endcase
    end

    wire [31:0] rmw_merged_data;
    assign rmw_merged_data[7:0]   = dp_byte_en[0] ? hwdata[7:0]   : ecc_corr_data_i[7:0];
    assign rmw_merged_data[15:8]  = dp_byte_en[1] ? hwdata[15:8]  : ecc_corr_data_i[15:8];
    assign rmw_merged_data[23:16] = dp_byte_en[2] ? hwdata[23:16] : ecc_corr_data_i[23:16];
    assign rmw_merged_data[31:24] = dp_byte_en[3] ? hwdata[31:24] : ecc_corr_data_i[31:24];

    wire csr_wr_active;
    wire init_start_now;
    wire sram_wr_now;
    wire sram_user_wr_now;
    wire log_sbe_now;
    wire log_dbe_now;

    assign csr_wr_active    = (state == ST_CSR_DATA) && dp_csr_wr;
    assign init_start_now   = csr_wr_active && (dp_csr_off == OFF_SRAM_CTRL) &&
                              hwdata[3] && (!init_busy);
    assign sram_user_wr_now = (!init_busy) &&
                              ((state == ST_WR_DATA) || (state == ST_RMW_COMMIT));
    assign sram_wr_now      = init_busy || sram_user_wr_now || (state == ST_SCRUB_WR);

    // Strictly 1-cycle error-logging strobes
    assign log_sbe_now      = ((state == ST_RD_DATA) || (state == ST_RMW_MERGE)) && ecc_sbe_det_i;
    assign log_dbe_now      = ((state == ST_RD_DATA) || (state == ST_RMW_MERGE)) && ecc_dbe_det_i;

    //--------------------------------------------------------------------------
    // 5. Combinational AHB Response Outputs (Loop-Free: Depend Only on FFs)
    //--------------------------------------------------------------------------
    always @(*) begin
        hrdata    = 32'h0000_0000;
        hreadyout = 1'b1;
        hresp     = 1'b0;

        case (state)
            ST_IDLE,
            ST_WR_DATA,
            ST_RMW_COMMIT: begin
                hreadyout = 1'b1;
                hresp     = 1'b0;
            end

            ST_RD_DATA: begin
                hrdata = ecc_corr_data_i;
                if (ecc_dbe_det_i && dbe_hresp_en_reg) begin
                    hreadyout = 1'b0; // Error Cycle 1
                    hresp     = 1'b1;
                end else if (ecc_sbe_det_i && sbe_scrub_en_reg) begin
                    hreadyout = 1'b0; // 1-cycle stall for Auto-Scrub write-back
                    hresp     = 1'b0;
                end else begin
                    hreadyout = 1'b1;
                    hresp     = 1'b0;
                end
            end

            ST_SCRUB_WR: begin
                hrdata    = hold_data_reg; // Return saved corrected 32-bit word
                hreadyout = 1'b1;
                hresp     = 1'b0;
            end

            ST_RMW_MERGE: begin
                if (ecc_dbe_det_i && dbe_hresp_en_reg) begin
                    hreadyout = 1'b0; // Abort RMW + Error Cycle 1
                    hresp     = 1'b1;
                end else if (ecc_dbe_det_i && !dbe_hresp_en_reg) begin
                    hreadyout = 1'b1; // Abort RMW silently (DBE logged in CSR)
                    hresp     = 1'b0;
                end else begin
                    hreadyout = 1'b0; // 1-cycle wait-state before ST_RMW_COMMIT
                    hresp     = 1'b0;
                end
            end

            ST_FLUSH_RD,
            ST_FLUSH_RMW,
            ST_INIT_WAIT_WR: begin
                hreadyout = 1'b0;
                hresp     = 1'b0;
            end

            ST_CSR_DATA: begin
                hrdata    = csr_rdata_mux;
                hreadyout = 1'b1;
                hresp     = 1'b0;
            end

            ST_ERR_C1: begin
                hreadyout = 1'b0;
                hresp     = 1'b1;
            end

            ST_ERR_C2: begin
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
    // 6. Combinational Single-Port SRAM & ECC Encoder Control Mux
    //--------------------------------------------------------------------------
    always @(*) begin
        mem_cs_o      = 1'b0;
        mem_we_o      = 1'b0;
        mem_addr_o    = {ADDR_W{1'b0}};
        mem_din_o     = 39'd0;
        ecc_wr_data_o = 32'h0000_0000;
        ecc_inj_en_o  = 1'b0;

        if (init_busy) begin
            // Highest Priority: Hardware Zero-Init Engine writes valid 39'h0
            mem_cs_o   = 1'b1;
            mem_we_o   = 1'b1;
            mem_addr_o = init_addr_reg;
            mem_din_o  = 39'd0;
        end else if (state == ST_WR_DATA) begin
            // Full 32-bit Word Write (Data Phase)
            ecc_wr_data_o = hwdata;
            ecc_inj_en_o  = inj_en_reg;
            mem_cs_o      = 1'b1;
            mem_we_o      = 1'b1;
            mem_addr_o    = dp_word_addr;
            mem_din_o     = ecc_enc_cw_i;
        end else if (state == ST_RMW_COMMIT) begin
            // Sub-word RMW Write Commit
            ecc_wr_data_o = hold_data_reg;
            ecc_inj_en_o  = inj_en_reg;
            mem_cs_o      = 1'b1;
            mem_we_o      = 1'b1;
            mem_addr_o    = dp_word_addr;
            mem_din_o     = ecc_enc_cw_i;
        end else if (state == ST_SCRUB_WR) begin
            // SBE Auto-Scrub Clean Write-Back (Injection STRICTLY disabled!)
            ecc_wr_data_o = hold_data_reg;
            ecc_inj_en_o  = 1'b0;
            mem_cs_o      = 1'b1;
            mem_we_o      = 1'b1;
            mem_addr_o    = dp_word_addr;
            mem_din_o     = ecc_enc_cw_i;
        end else if ((state == ST_FLUSH_RD) || (state == ST_FLUSH_RMW)) begin
            // Delayed Read after Write-Flush or Zero-Init completion
            mem_cs_o   = 1'b1;
            mem_we_o   = 1'b0;
            mem_addr_o = dp_word_addr;
        end else if (hreadyout && ahb_valid_req && (is_mem_rd_req || is_sub_wr_req) && !init_start_now) begin
            // Direct 0-Wait-State Address-Phase SRAM Read Launch
            mem_cs_o   = 1'b1;
            mem_we_o   = 1'b0;
            mem_addr_o = haddr[ADDR_W+1:2];
        end
    end

    //--------------------------------------------------------------------------
    // 7. Main Sequential FSM, Hardware Zero-Init & CSR Update Logic
    //--------------------------------------------------------------------------
    wire sram_port_busy_next;
    assign sram_port_busy_next = sram_wr_now || init_start_now;

    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            state            <= ST_IDLE;
            dp_word_addr     <= {ADDR_W{1'b0}};
            dp_full_addr     <= 32'h0000_0000;
            dp_byte_en       <= 4'b0000;
            dp_csr_wr        <= 1'b0;
            dp_csr_off       <= 12'h000;
            hold_data_reg    <= 32'h0000_0000;

            ecc_en_reg       <= 1'b1; // ECC enabled by default
            dbe_hresp_en_reg <= 1'b0;
            sbe_scrub_en_reg <= 1'b0;
            sbe_flag         <= 1'b0;
            dbe_flag         <= 1'b0;
            err_addr_ovf     <= 1'b0;
            init_busy        <= 1'b0;
            init_done        <= 1'b0;
            init_addr_reg    <= {ADDR_W{1'b0}};
            irq_en_reg       <= 3'b000;
            err_addr_reg     <= 32'h0000_0000;
            err_synd_reg     <= 16'h0000;
            sbe_cnt_reg      <= 16'h0000;
            dbe_cnt_reg      <= 16'h0000;
            err_inj_data_reg <= 32'h0000_0000;
            err_inj_ecc_reg  <= 7'h00;
            inj_en_reg       <= 1'b0;
            inj_oneshot_reg  <= 1'b0;
        end else begin
            //------------------------------------------------------------------
            // 7A. Hardware Zero-Init Engine Progression
            //------------------------------------------------------------------
            if (init_busy) begin
                if (init_addr_reg == MAX_WORD_ADDR) begin
                    init_busy     <= 1'b0;
                    init_done     <= 1'b1;
                    init_addr_reg <= {ADDR_W{1'b0}};
                end else begin
                    init_addr_reg <= init_addr_reg + {{(ADDR_W-1){1'b0}}, 1'b1};
                end
            end

            //------------------------------------------------------------------
            // 7B. CSR Register Writes (Applied Before HW Set so HW > SW W1C)
            //------------------------------------------------------------------
            if (csr_wr_active) begin
                case (dp_csr_off)
                    OFF_SRAM_CTRL: begin
                        ecc_en_reg       <= hwdata[0];
                        dbe_hresp_en_reg <= hwdata[1];
                        sbe_scrub_en_reg <= hwdata[2];
                        if (hwdata[3] && !init_busy) begin
                            init_busy     <= 1'b1;
                            init_done     <= 1'b0;
                            init_addr_reg <= {ADDR_W{1'b0}};
                        end
                    end
                    OFF_SRAM_STATUS: begin
                        if (hwdata[0]) sbe_flag     <= 1'b0;
                        if (hwdata[1]) dbe_flag     <= 1'b0;
                        if (hwdata[2]) err_addr_ovf <= 1'b0;
                        if (hwdata[4]) init_done    <= 1'b0;
                    end
                    OFF_SRAM_IRQ_EN: begin
                        irq_en_reg <= hwdata[2:0];
                    end
                    OFF_SRAM_SBE_CNT: begin
                        sbe_cnt_reg <= hwdata[15:0];
                    end
                    OFF_SRAM_DBE_CNT: begin
                        dbe_cnt_reg <= hwdata[15:0];
                    end
                    OFF_SRAM_ERR_INJ_DATA: begin
                        err_inj_data_reg <= hwdata;
                    end
                    OFF_SRAM_ERR_INJ_CTRL: begin
                        err_inj_ecc_reg <= hwdata[6:0];
                        inj_en_reg      <= hwdata[8];
                        inj_oneshot_reg <= hwdata[9];
                    end
                    default: ; // RO regs silently ignore writes
                endcase
            end

            //------------------------------------------------------------------
            // 7C. Error Injection One-Shot Auto-Clear on Actual User SRAM Write
            //------------------------------------------------------------------
            if (sram_user_wr_now && inj_en_reg && inj_oneshot_reg) begin
                inj_en_reg <= 1'b0;
            end

            //------------------------------------------------------------------
            // 7D. ECC Error Logging (Priority: DBE > SBE; HW Set > SW W1C)
            //------------------------------------------------------------------
            if (log_dbe_now) begin
                dbe_flag <= 1'b1;
                if (dbe_cnt_reg != 16'hFFFF) begin
                    dbe_cnt_reg <= dbe_cnt_reg + 16'd1;
                end
                if (!dbe_flag) begin
                    err_addr_reg <= {dp_full_addr[31:2], 2'b00};
                    err_synd_reg <= {ecc_err_pos_i, 1'b0, ecc_syndrome_i};
                    if (sbe_flag) begin
                        err_addr_ovf <= 1'b1; // DBE overrode prior SBE log
                    end
                end else begin
                    err_addr_ovf <= 1'b1;
                end
            end else if (log_sbe_now) begin
                sbe_flag <= 1'b1;
                if (sbe_cnt_reg != 16'hFFFF) begin
                    sbe_cnt_reg <= sbe_cnt_reg + 16'd1;
                end
                if (!sbe_flag && !dbe_flag) begin
                    err_addr_reg <= {dp_full_addr[31:2], 2'b00};
                    err_synd_reg <= {ecc_err_pos_i, 1'b0, ecc_syndrome_i};
                end else begin
                    err_addr_ovf <= 1'b1;
                end
            end

            //------------------------------------------------------------------
            // 7E. Main Controller State Transitions
            //------------------------------------------------------------------
            if (state == ST_ERR_C1) begin
                state <= ST_ERR_C2;
            end else if (state == ST_RD_DATA && ecc_dbe_det_i && dbe_hresp_en_reg) begin
                state <= ST_ERR_C2;
            end else if (state == ST_RD_DATA && ecc_sbe_det_i && sbe_scrub_en_reg) begin
                hold_data_reg <= ecc_corr_data_i;
                state         <= ST_SCRUB_WR;
            end else if (state == ST_RMW_MERGE && ecc_dbe_det_i && dbe_hresp_en_reg) begin
                state <= ST_ERR_C2;
            end else if (state == ST_RMW_MERGE && !ecc_dbe_det_i) begin
                hold_data_reg <= rmw_merged_data;
                state         <= ST_RMW_COMMIT;
            end else if (state == ST_FLUSH_RD) begin
                if (!init_busy) begin
                    state <= ST_RD_DATA;
                end
            end else if (state == ST_FLUSH_RMW) begin
                if (!init_busy) begin
                    state <= ST_RMW_MERGE;
                end
            end else if (state == ST_INIT_WAIT_WR) begin
                if (!init_busy) begin
                    state <= ST_WR_DATA;
                end
            end else begin
                // Ready states (hreadyout == 1): accept next AHB transfer
                if (ahb_valid_req) begin
                    if (req_illegal) begin
                        state <= ST_ERR_C1;
                    end else if (is_csr_req) begin
                        dp_csr_wr  <= hwrite;
                        dp_csr_off <= haddr[11:0];
                        state      <= ST_CSR_DATA;
                    end else if (is_word_wr_req) begin
                        dp_word_addr <= haddr[ADDR_W+1:2];
                        dp_full_addr <= haddr;
                        dp_byte_en   <= 4'b1111;
                        if (init_busy || init_start_now) begin
                            state <= ST_INIT_WAIT_WR;
                        end else begin
                            state <= ST_WR_DATA;
                        end
                    end else if (is_sub_wr_req) begin
                        dp_word_addr <= haddr[ADDR_W+1:2];
                        dp_full_addr <= haddr;
                        dp_byte_en   <= byte_en_calc;
                        if (sram_port_busy_next) begin
                            state <= ST_FLUSH_RMW;
                        end else begin
                            state <= ST_RMW_MERGE;
                        end
                    end else begin
                        // is_mem_rd_req
                        dp_word_addr <= haddr[ADDR_W+1:2];
                        dp_full_addr <= haddr;
                        if (sram_port_busy_next) begin
                            state <= ST_FLUSH_RD;
                        end else begin
                            state <= ST_RD_DATA;
                        end
                    end
                end else begin
                    state <= ST_IDLE;
                end
            end
        end
    end

endmodule
