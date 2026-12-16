//==============================================================================
// Module  : flash_pe_fsm
// Project : SPARK-X1000 Mini SoC (IP #5: Flash Controller)
// Desc    : eFlash Program / Sector Erase / Mass Erase Engine
//           - Enforces Dual-Key LOCK & 32 x 8 KB FLASH_WRPR protection
//           - PG pre-checks erased state (0xFFFF_FFFF), sets PGERR otherwise
//           - SER sweeps 512 x 64-bit lines (4 KB); MER skips protected regions
//==============================================================================
`timescale 1ns/1ps

module flash_pe_fsm #(
    parameter LINE_ADDR_W = 15, // 32,768 lines (256 KB)
    parameter SEC_LINES_W = 9,  // 512 lines per 4 KB sector
    parameter WRP_LINES_W = 10  // 1,024 lines per 8 KB WRPR region (32 regions)
) (
    input  wire                   hclk,
    input  wire                   hreset_n,

    // Command Interface from flash_ahb_if
    input  wire                   cmd_start_i,
    input  wire                   cmd_pg_i,
    input  wire                   cmd_ser_i,
    input  wire                   cmd_mer_i,
    input  wire                   lock_i,
    input  wire [17:0]            ar_i,
    input  wire [31:0]            dr_i,
    input  wire [31:0]            wrpr_i,
    input  wire [15:0]            t_prog_i,
    input  wire [15:0]            t_erase_step_i,

    // Status & 1-Cycle Event Pulses back to flash_ahb_if
    output wire                   bsy_o,
    output reg                    eop_pulse_o,
    output reg                    pgerr_pulse_o,
    output reg                    wrperr_pulse_o,
    output reg                    operr_pulse_o,

    // Array Interface to flash_array_64x32k
    output wire                   pe_rd_en_o,
    output wire [LINE_ADDR_W-1:0] pe_rd_addr_o,
    input  wire [63:0]            mem_rd_dout_i,
    output reg                    pe_prog_en_o,
    output reg                    pe_erase_en_o,
    output wire [LINE_ADDR_W-1:0] pe_addr_o,
    output reg                    pe_word_hi_o,
    output reg  [31:0]            pe_prog_data_o
);

    //--------------------------------------------------------------------------
    // Constants & FSM States
    //--------------------------------------------------------------------------
    localparam [LINE_ADDR_W-1:0] MAX_LINE_ADDR = {LINE_ADDR_W{1'b1}};
    localparam [SEC_LINES_W-1:0] MAX_SEC_LINE  = {SEC_LINES_W{1'b1}};

    localparam [2:0] PE_IDLE    = 3'd0;
    localparam [2:0] PE_PG_RD   = 3'd1;
    localparam [2:0] PE_PG_CHK  = 3'd2;
    localparam [2:0] PE_PG_WAIT = 3'd3;
    localparam [2:0] PE_PG_WR   = 3'd4;
    localparam [2:0] PE_SER_RUN = 3'd5;
    localparam [2:0] PE_MER_RUN = 3'd6;

    reg [2:0]             state;
    reg [LINE_ADDR_W-1:0] cur_line_addr;
    reg [SEC_LINES_W-1:0] erase_cnt;
    reg [15:0]            timer_cnt;

    //--------------------------------------------------------------------------
    // Command Validation & WRPR Region Index Decoding
    //--------------------------------------------------------------------------
    wire [1:0]             cmd_sum;
    wire [LINE_ADDR_W-1:0] req_line_addr;
    wire [LINE_ADDR_W-1:0] req_sec_base;
    wire [4:0]             req_wrp_idx;
    wire [4:0]             cur_wrp_idx;
    wire                   req_wrp_prot;
    wire                   cur_wrp_prot;
    wire [15:0]            erase_reload;
    wire [15:0]            prog_reload;
    wire [31:0]            prechk_old_word;

    assign cmd_sum       = {1'b0, cmd_pg_i} + {1'b0, cmd_ser_i} + {1'b0, cmd_mer_i};
    assign req_line_addr = ar_i[LINE_ADDR_W+2:3];
    assign req_sec_base  = {req_line_addr[LINE_ADDR_W-1:SEC_LINES_W], {SEC_LINES_W{1'b0}}};

    // Map line address to 32-bit WRPR bit index (supports parameterized UT sizing)
    assign req_wrp_idx   = (req_line_addr >> WRP_LINES_W);
    assign cur_wrp_idx   = (cur_line_addr >> WRP_LINES_W);
    assign req_wrp_prot  = wrpr_i[req_wrp_idx];
    assign cur_wrp_prot  = wrpr_i[cur_wrp_idx];

    assign erase_reload  = (t_erase_step_i > 16'd1) ? (t_erase_step_i - 16'd1) : 16'd0;
    assign prog_reload   = (t_prog_i > 16'd1)       ? (t_prog_i - 16'd1)       : 16'd0;
    assign prechk_old_word = pe_word_hi_o ? mem_rd_dout_i[63:32] : mem_rd_dout_i[31:0];

    assign bsy_o         = (state != PE_IDLE);
    assign pe_rd_en_o    = (state == PE_PG_RD);
    assign pe_rd_addr_o  = cur_line_addr;
    assign pe_addr_o     = cur_line_addr;

    //--------------------------------------------------------------------------
    // Combinational Array Write / Erase Strobes (Guaranteed WRPR & LOCK Safe)
    //--------------------------------------------------------------------------
    always @(*) begin
        pe_prog_en_o  = 1'b0;
        pe_erase_en_o = 1'b0;

        if (!lock_i) begin
            if (state == PE_PG_WR) begin
                pe_prog_en_o = !cur_wrp_prot;
            end else if (state == PE_SER_RUN) begin
                pe_erase_en_o = (timer_cnt == 16'd0) && (!cur_wrp_prot);
            end else if (state == PE_MER_RUN) begin
                pe_erase_en_o = (timer_cnt == 16'd0) && (!cur_wrp_prot);
            end
        end
    end

    //--------------------------------------------------------------------------
    // Sequential Program / Erase FSM
    //--------------------------------------------------------------------------
    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            state          <= PE_IDLE;
            cur_line_addr  <= {LINE_ADDR_W{1'b0}};
            erase_cnt      <= {SEC_LINES_W{1'b0}};
            timer_cnt      <= 16'd0;
            pe_word_hi_o   <= 1'b0;
            pe_prog_data_o <= 32'hFFFF_FFFF;
            eop_pulse_o    <= 1'b0;
            pgerr_pulse_o  <= 1'b0;
            wrperr_pulse_o <= 1'b0;
            operr_pulse_o  <= 1'b0;
        end else begin
            // Default 1-cycle event pulses
            eop_pulse_o    <= 1'b0;
            pgerr_pulse_o  <= 1'b0;
            wrperr_pulse_o <= 1'b0;
            operr_pulse_o  <= 1'b0;

            case (state)
                //--------------------------------------------------------------
                // PE_IDLE: Validate Command, Lock, Alignment & WRPR
                //--------------------------------------------------------------
                PE_IDLE: begin
                    if (cmd_start_i) begin
                        if (lock_i) begin
                            wrperr_pulse_o <= 1'b1;
                        end else if (cmd_sum != 2'd1) begin
                            // 0 or >1 operation bits selected -> invalid command
                            operr_pulse_o <= 1'b1;
                        end else if (cmd_pg_i) begin
                            if (ar_i[1:0] != 2'b00) begin
                                operr_pulse_o <= 1'b1;
                            end else if (req_wrp_prot) begin
                                wrperr_pulse_o <= 1'b1;
                            end else begin
                                cur_line_addr  <= req_line_addr;
                                pe_word_hi_o   <= ar_i[2];
                                pe_prog_data_o <= dr_i;
                                state          <= PE_PG_RD;
                            end
                        end else if (cmd_ser_i) begin
                            if (req_wrp_prot) begin
                                wrperr_pulse_o <= 1'b1;
                            end else begin
                                cur_line_addr <= req_sec_base;
                                erase_cnt     <= {SEC_LINES_W{1'b0}};
                                timer_cnt     <= erase_reload;
                                state         <= PE_SER_RUN;
                            end
                        end else begin
                            // cmd_mer_i: Mass Erase sweeps all lines, skipping WRPR=1
                            cur_line_addr <= {LINE_ADDR_W{1'b0}};
                            timer_cnt     <= erase_reload;
                            state         <= PE_MER_RUN;
                        end
                    end
                end

                //--------------------------------------------------------------
                // Word Program Pipeline: RD -> Pre-Check 0xFFFF_FFFF -> WAIT -> WR
                //--------------------------------------------------------------
                PE_PG_RD: begin
                    state <= PE_PG_CHK;
                end

                PE_PG_CHK: begin
                    if (prechk_old_word != 32'hFFFF_FFFF) begin
                        pgerr_pulse_o <= 1'b1;
                        state         <= PE_IDLE;
                    end else if (t_prog_i <= 16'd1) begin
                        state <= PE_PG_WR;
                    end else begin
                        timer_cnt <= prog_reload;
                        state     <= PE_PG_WAIT;
                    end
                end

                PE_PG_WAIT: begin
                    if (timer_cnt <= 16'd1) begin
                        state <= PE_PG_WR;
                    end else begin
                        timer_cnt <= timer_cnt - 16'd1;
                    end
                end

                PE_PG_WR: begin
                    eop_pulse_o <= 1'b1;
                    state       <= PE_IDLE;
                end

                //--------------------------------------------------------------
                // Sector Erase (4 KB = 512 x 64-bit lines)
                //--------------------------------------------------------------
                PE_SER_RUN: begin
                    if (timer_cnt != 16'd0) begin
                        timer_cnt <= timer_cnt - 16'd1;
                    end else if (erase_cnt == MAX_SEC_LINE) begin
                        eop_pulse_o <= 1'b1;
                        state       <= PE_IDLE;
                    end else begin
                        erase_cnt     <= erase_cnt + {{(SEC_LINES_W-1){1'b0}}, 1'b1};
                        cur_line_addr <= cur_line_addr + {{(LINE_ADDR_W-1){1'b0}}, 1'b1};
                        timer_cnt     <= erase_reload;
                    end
                end

                //--------------------------------------------------------------
                // Mass Erase (256 KB; automatically skips protected WRPR regions)
                //--------------------------------------------------------------
                PE_MER_RUN: begin
                    if (cur_wrp_prot) begin
                        // Skip protected line immediately without erasing
                        if (cur_line_addr == MAX_LINE_ADDR) begin
                            eop_pulse_o <= 1'b1;
                            state       <= PE_IDLE;
                        end else begin
                            cur_line_addr <= cur_line_addr + {{(LINE_ADDR_W-1){1'b0}}, 1'b1};
                            timer_cnt     <= erase_reload;
                        end
                    end else if (timer_cnt != 16'd0) begin
                        timer_cnt <= timer_cnt - 16'd1;
                    end else if (cur_line_addr == MAX_LINE_ADDR) begin
                        eop_pulse_o <= 1'b1;
                        state       <= PE_IDLE;
                    end else begin
                        cur_line_addr <= cur_line_addr + {{(LINE_ADDR_W-1){1'b0}}, 1'b1};
                        timer_cnt     <= erase_reload;
                    end
                end

                default: begin
                    state <= PE_IDLE;
                end
            endcase
        end
    end

endmodule
