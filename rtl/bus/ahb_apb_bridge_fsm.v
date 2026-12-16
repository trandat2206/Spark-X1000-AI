//==============================================================================
// Module  : ahb_apb_bridge_fsm
// Project : SPARK-X1000 Mini SoC (IP #3: AHB-to-APB Synchronous Bridge)
// Desc    : Parameterized Synchronous AHB-Lite to APB3/APB4 Protocol FSM
//           - Supports CLK_RATIO = 2 (APB1 32MHz) & CLK_RATIO = 4 (APB2 16MHz)
//           - Zero Async FIFO, Zero Delta-Cycle Race, 100% Registered APB Out
//           - Early 2-Cycle AHB ERROR for unmapped slots (Zero PSEL toggle)
//==============================================================================
`timescale 1ns/1ps

module ahb_apb_bridge_fsm #(
    parameter CLK_RATIO  = 2, // 2 = APB1 (32MHz), 4 = APB2 (16MHz)
    parameter NUM_SLAVES = 2  // 2 = APB1 (ATIM,SPI), 4 = APB2 (GPIO..UART)
) (
    input  wire        hclk,
    input  wire        hreset_n,
    input  wire        pclk_en,       // Phase strobe from SYSCTRL (pclk falling)

    // AHB-Lite Slave Interface
    input  wire        hsel,
    input  wire        hready_in,
    input  wire [15:0] haddr,
    input  wire [1:0]  htrans,
    input  wire        hwrite,
    input  wire [2:0]  hsize,
    input  wire [3:0]  hprot,
    input  wire [31:0] hwdata,
    output wire [31:0] hrdata,
    output wire        hreadyout,
    output wire        hresp,

    // Control Interface to apb_decoder_mux
    output reg         psel_req_o,
    output reg  [3:0]  paddr_slot_o,

    // Shared Registered APB3/APB4 Master Bus
    output reg         penable_o,
    output reg         pwrite_o,
    output reg  [11:0] paddr_o,
    output reg  [31:0] pwdata_o,
    output reg  [3:0]  pstrb_o,
    output reg  [2:0]  pprot_o,

    // Multiplexed Response from apb_decoder_mux
    input  wire [31:0] prdata_i,
    input  wire        pready_i,
    input  wire        pslverr_i
);

    //--------------------------------------------------------------------------
    // Constants & FSM State Encoding
    //--------------------------------------------------------------------------
    localparam integer HALF_RATIO    = (CLK_RATIO >= 2) ? (CLK_RATIO / 2) : 1;

    localparam [1:0]   HTRANS_NONSEQ = 2'b10;
    localparam [1:0]   HTRANS_SEQ    = 2'b11;

    localparam [2:0]   HSIZE_BYTE    = 3'b000;
    localparam [2:0]   HSIZE_HALF    = 3'b001;

    localparam [2:0]   ST_IDLE       = 3'd0;
    localparam [2:0]   ST_WDATA      = 3'd1;
    localparam [2:0]   ST_WAIT_SETUP = 3'd2;
    localparam [2:0]   ST_SETUP      = 3'd3;
    localparam [2:0]   ST_ACCESS     = 3'd4;
    localparam [2:0]   ST_FINISH_OK  = 3'd5;
    localparam [2:0]   ST_FINISH_ERR = 3'd6;
    localparam [2:0]   ST_ERR_C1     = 3'd7; // Unmapped early error Cycle 1

    // Dedicated 1-bit flag for Error Cycle 2 (keeps state vector strictly 3-bit)
    reg [2:0] state;
    reg       err_c2_active;

    //--------------------------------------------------------------------------
    // 1. Phase-Strobe Shift Pipeline -> Generates Exact pclk Rising-Edge Strobe
    //    pclk_en      = 1 on hclk cycle immediately before pclk falling edge
    //    pclk_rise_en = 1 on hclk cycle immediately before pclk rising edge
    //--------------------------------------------------------------------------
    wire pclk_rise_en;

    generate
        if (HALF_RATIO == 1) begin : gen_ratio2_pipe
            reg pclk_en_d1;
            always @(posedge hclk or negedge hreset_n) begin
                if (!hreset_n) begin
                    pclk_en_d1 <= 1'b0;
                end else begin
                    pclk_en_d1 <= pclk_en;
                end
            end
            assign pclk_rise_en = pclk_en_d1;
        end else begin : gen_ratioN_pipe
            reg [HALF_RATIO-1:0] pclk_en_pipe;
            always @(posedge hclk or negedge hreset_n) begin
                if (!hreset_n) begin
                    pclk_en_pipe <= {HALF_RATIO{1'b0}};
                end else begin
                    pclk_en_pipe <= {pclk_en_pipe[HALF_RATIO-2:0], pclk_en};
                end
            end
            assign pclk_rise_en = pclk_en_pipe[HALF_RATIO-1];
        end
    endgenerate

    //--------------------------------------------------------------------------
    // 2. AHB Address-Phase Decode, PSTRB & PPROT Combinational Calculation
    //--------------------------------------------------------------------------
    wire       ahb_valid_req;
    wire [3:0] addr_slot_w;
    wire       addr_unmapped;
    reg  [3:0] pstrb_calc;
    wire [2:0] pprot_calc;

    assign ahb_valid_req = hsel && hready_in &&
                           ((htrans == HTRANS_NONSEQ) || (htrans == HTRANS_SEQ));
    assign addr_slot_w   = haddr[15:12];
    assign addr_unmapped = ({28'd0, addr_slot_w} >= NUM_SLAVES);

    // APB4 Write Strobes (strictly 4'b0000 on Read transfers)
    always @(*) begin
        if (!hwrite) begin
            pstrb_calc = 4'b0000;
        end else begin
            case (hsize)
                HSIZE_BYTE: begin
                    case (haddr[1:0])
                        2'b00:   pstrb_calc = 4'b0001;
                        2'b01:   pstrb_calc = 4'b0010;
                        2'b10:   pstrb_calc = 4'b0100;
                        default: pstrb_calc = 4'b1000;
                    endcase
                end
                HSIZE_HALF: begin
                    pstrb_calc = haddr[1] ? 4'b1100 : 4'b0011;
                end
                default: begin
                    pstrb_calc = 4'b1111; // 32-bit Word
                end
            endcase
        end
    end

    // APB4 Protection Mapping: [2]=Instr(~Data), [1]=NonSecure(0), [0]=Priv
    assign pprot_calc = {~hprot[0], 1'b0, hprot[1]};

    //--------------------------------------------------------------------------
    // 3. Holding Registers for Pending AHB Request & Captured Read Data
    //--------------------------------------------------------------------------
    reg [3:0]  hold_slot;
    reg [11:0] hold_addr;
    reg        hold_write;
    reg [31:0] hold_wdata;
    reg [3:0]  hold_strb;
    reg [2:0]  hold_prot;
    reg [31:0] hrdata_reg;

    //--------------------------------------------------------------------------
    // 4. Unified Synchronous Bridge FSM (All APB Outputs Updated @ pclk_en)
    //--------------------------------------------------------------------------
    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            state         <= ST_IDLE;
            err_c2_active <= 1'b0;
            psel_req_o    <= 1'b0;
            paddr_slot_o  <= 4'h0;
            penable_o     <= 1'b0;
            pwrite_o      <= 1'b0;
            paddr_o       <= 12'h000;
            pwdata_o      <= 32'h0000_0000;
            pstrb_o       <= 4'b0000;
            pprot_o       <= 3'b000;
            hold_slot     <= 4'h0;
            hold_addr     <= 12'h000;
            hold_write    <= 1'b0;
            hold_wdata    <= 32'h0000_0000;
            hold_strb     <= 4'b0000;
            hold_prot     <= 3'b000;
            hrdata_reg    <= 32'h0000_0000;
        end else begin
            // Default clear of Error Cycle 2 flag unless explicitly re-armed
            err_c2_active <= 1'b0;

            case (state)
                //--------------------------------------------------------------
                // ST_IDLE (also serves Error Cycle 2 when err_c2_active==1)
                //--------------------------------------------------------------
                ST_IDLE: begin
                    if (ahb_valid_req) begin
                        if (addr_unmapped) begin
                            // Early 2-cycle ERROR: zero PSEL toggle on APB
                            state <= ST_ERR_C1;
                        end else if (hwrite) begin
                            // Latch Addr/Ctrl, capture HWDATA on next cycle
                            hold_slot  <= addr_slot_w;
                            hold_addr  <= haddr[11:0];
                            hold_write <= 1'b1;
                            hold_strb  <= pstrb_calc;
                            hold_prot  <= pprot_calc;
                            state      <= ST_WDATA;
                        end else if (pclk_en) begin
                            // Fast-Launch Read directly into APB SETUP phase!
                            psel_req_o   <= 1'b1;
                            paddr_slot_o <= addr_slot_w;
                            penable_o    <= 1'b0;
                            pwrite_o     <= 1'b0;
                            paddr_o      <= haddr[11:0];
                            pstrb_o      <= 4'b0000;
                            pprot_o      <= pprot_calc;
                            state        <= ST_SETUP;
                        end else begin
                            // Wait for next pclk falling edge (pclk_en)
                            hold_slot  <= addr_slot_w;
                            hold_addr  <= haddr[11:0];
                            hold_write <= 1'b0;
                            hold_strb  <= 4'b0000;
                            hold_prot  <= pprot_calc;
                            state      <= ST_WAIT_SETUP;
                        end
                    end
                end

                //--------------------------------------------------------------
                // ST_WDATA: Capture AHB Write Data Phase (HWDATA valid here)
                //--------------------------------------------------------------
                ST_WDATA: begin
                    if (pclk_en) begin
                        // Launch Write directly into APB SETUP phase
                        psel_req_o   <= 1'b1;
                        paddr_slot_o <= hold_slot;
                        penable_o    <= 1'b0;
                        pwrite_o     <= 1'b1;
                        paddr_o      <= hold_addr;
                        pwdata_o     <= hwdata;
                        pstrb_o      <= hold_strb;
                        pprot_o      <= hold_prot;
                        state        <= ST_SETUP;
                    end else begin
                        hold_wdata <= hwdata;
                        state      <= ST_WAIT_SETUP;
                    end
                end

                //--------------------------------------------------------------
                // ST_WAIT_SETUP: Align APB launch strictly to pclk falling edge
                //--------------------------------------------------------------
                ST_WAIT_SETUP: begin
                    if (pclk_en) begin
                        psel_req_o   <= 1'b1;
                        paddr_slot_o <= hold_slot;
                        penable_o    <= 1'b0;
                        pwrite_o     <= hold_write;
                        paddr_o      <= hold_addr;
                        pwdata_o     <= hold_wdata;
                        pstrb_o      <= hold_strb;
                        pprot_o      <= hold_prot;
                        state        <= ST_SETUP;
                    end
                end

                //--------------------------------------------------------------
                // ST_SETUP: Hold PSEL=1, PENABLE=0 across 1 full pclk period
                //--------------------------------------------------------------
                ST_SETUP: begin
                    if (pclk_en) begin
                        penable_o <= 1'b1;
                        state     <= ST_ACCESS;
                    end
                end

                //--------------------------------------------------------------
                // ST_ACCESS: Sample PREADY/PRDATA/PSLVERR at pclk rising edge
                //--------------------------------------------------------------
                ST_ACCESS: begin
                    if (pclk_rise_en && pready_i) begin
                        if (!pwrite_o) begin
                            hrdata_reg <= prdata_i;
                        end
                        if (pslverr_i) begin
                            state <= ST_FINISH_ERR;
                        end else begin
                            state <= ST_FINISH_OK;
                        end
                    end
                end

                //--------------------------------------------------------------
                // ST_FINISH_OK: Complete AHB OKAY & deassert APB @ pclk_en
                //               Supports seamless back-to-back AHB transfers!
                //--------------------------------------------------------------
                ST_FINISH_OK: begin
                    if (pclk_en) begin
                        if (ahb_valid_req) begin
                            if (addr_unmapped) begin
                                psel_req_o <= 1'b0;
                                penable_o  <= 1'b0;
                                state      <= ST_ERR_C1;
                            end else if (hwrite) begin
                                psel_req_o <= 1'b0;
                                penable_o  <= 1'b0;
                                hold_slot  <= addr_slot_w;
                                hold_addr  <= haddr[11:0];
                                hold_write <= 1'b1;
                                hold_strb  <= pstrb_calc;
                                hold_prot  <= pprot_calc;
                                state      <= ST_WDATA;
                            end else begin
                                // Back-to-back Read directly into new APB SETUP
                                psel_req_o   <= 1'b1;
                                paddr_slot_o <= addr_slot_w;
                                penable_o    <= 1'b0;
                                pwrite_o     <= 1'b0;
                                paddr_o      <= haddr[11:0];
                                pstrb_o      <= 4'b0000;
                                pprot_o      <= pprot_calc;
                                state        <= ST_SETUP;
                            end
                        end else begin
                            psel_req_o <= 1'b0;
                            penable_o  <= 1'b0;
                            state      <= ST_IDLE;
                        end
                    end
                end

                //--------------------------------------------------------------
                // ST_FINISH_ERR: APB PSLVERR -> Error Cycle 1 @ pclk_en,
                //                deassert APB cleanly, then Error Cycle 2
                //--------------------------------------------------------------
                ST_FINISH_ERR: begin
                    if (pclk_en) begin
                        psel_req_o    <= 1'b0;
                        penable_o     <= 1'b0;
                        err_c2_active <= 1'b1;
                        state         <= ST_IDLE;
                    end
                end

                //--------------------------------------------------------------
                // ST_ERR_C1: Early Unmapped Error Cycle 1 -> Error Cycle 2
                //--------------------------------------------------------------
                ST_ERR_C1: begin
                    err_c2_active <= 1'b1;
                    state         <= ST_IDLE;
                end

                default: begin
                    psel_req_o <= 1'b0;
                    penable_o  <= 1'b0;
                    state      <= ST_IDLE;
                end
            endcase
        end
    end

    //--------------------------------------------------------------------------
    // 5. AHB-Lite Slave Response Outputs
    //--------------------------------------------------------------------------
    assign hrdata    = hrdata_reg;

    assign hreadyout = (state == ST_IDLE) ||
                       ((state == ST_FINISH_OK) && pclk_en);

    assign hresp     = (state == ST_ERR_C1) ||
                       ((state == ST_FINISH_ERR) && pclk_en) ||
                       err_c2_active;

endmodule
