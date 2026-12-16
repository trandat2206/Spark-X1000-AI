//==============================================================================
// Module  : ahb_input_stage
// Project : SPARK-X1000 Mini SoC (IP #2: AHB Bus Matrix)
// Desc    : Per-Master Input Stage with 1-Deep Holding Register
//           - Latches Address/Control when Master loses Slave arbitration
//           - Drives glitch-free / loop-free hready_m back to Master
//           - Supports AMBA 3 Error Cancel & multi-slave wait-state isolation
//==============================================================================
`timescale 1ns/1ps

module ahb_input_stage (
    input  wire        hclk,
    input  wire        hreset_n,

    // Master AHB-Lite Address/Control Inputs
    input  wire [31:0] haddr_m,
    input  wire [1:0]  htrans_m,
    input  wire        hwrite_m,
    input  wire [2:0]  hsize_m,
    input  wire [2:0]  hburst_m,
    input  wire [3:0]  hprot_m,
    input  wire        hmastlock_m,

    // Master AHB-Lite Response Outputs
    output wire [31:0] hrdata_m,
    output wire        hready_m,
    output wire        hresp_m,

    // Data-Phase Response Inputs from ahb_decoder
    input  wire [31:0] data_hrdata_i,
    input  wire        data_hready_i,
    input  wire        data_hresp_i,

    // Acceptance Feedback from Selected Slave / Default Slave
    input  wire        addr_accept_i,

    // Active (Live or Held) Address/Control Outputs to Decoder & Output Stages
    output wire        pend_valid_o,
    output wire        req_valid_o,
    output wire [31:0] addr_o,
    output wire [1:0]  trans_o,
    output wire        write_o,
    output wire [2:0]  size_o,
    output wire [2:0]  burst_o,
    output wire [3:0]  prot_o,
    output wire        mastlock_o
);

    localparam [1:0] HTRANS_NONSEQ = 2'b10;
    localparam [1:0] HTRANS_SEQ    = 2'b11;

    //--------------------------------------------------------------------------
    // 1-Deep Holding Register
    //--------------------------------------------------------------------------
    reg        pend_valid;
    reg [31:0] pend_addr;
    reg [1:0]  pend_trans;
    reg        pend_write;
    reg [2:0]  pend_size;
    reg [2:0]  pend_burst;
    reg [3:0]  pend_prot;
    reg        pend_mastlock;

    wire live_transfer;
    wire latch_to_hold;

    assign live_transfer = (htrans_m == HTRANS_NONSEQ) || (htrans_m == HTRANS_SEQ);

    // Master is ready only when no held request exists AND Data Phase is ready
    assign hready_m = (!pend_valid) && data_hready_i;
    assign hrdata_m = data_hrdata_i;
    assign hresp_m  = (!pend_valid) ? data_hresp_i : 1'b0;

    // Latch live Address/Control into holding register if Master advances
    // (hready_m==1) with a valid transfer that was NOT accepted by target Slave
    assign latch_to_hold = hready_m && live_transfer && (!addr_accept_i);

    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            pend_valid    <= 1'b0;
            pend_addr     <= 32'h0000_0000;
            pend_trans    <= 2'b00;
            pend_write    <= 1'b0;
            pend_size     <= 3'b000;
            pend_burst    <= 3'b000;
            pend_prot     <= 4'b0000;
            pend_mastlock <= 1'b0;
        end else if (pend_valid) begin
            // Clear holding register as soon as target Slave accepts it
            if (addr_accept_i) begin
                pend_valid <= 1'b0;
            end
        end else if (latch_to_hold) begin
            pend_valid    <= 1'b1;
            pend_addr     <= haddr_m;
            pend_trans    <= htrans_m;
            pend_write    <= hwrite_m;
            pend_size     <= hsize_m;
            pend_burst    <= hburst_m;
            pend_prot     <= hprot_m;
            pend_mastlock <= hmastlock_m;
        end
    end

    //--------------------------------------------------------------------------
    // Live / Held Multiplexer toward Decoder & Crossbar
    //--------------------------------------------------------------------------
    assign pend_valid_o = pend_valid;
    assign req_valid_o  = pend_valid || (data_hready_i && live_transfer);

    assign addr_o     = pend_valid ? pend_addr     : haddr_m;
    assign trans_o    = pend_valid ? pend_trans    : htrans_m;
    assign write_o    = pend_valid ? pend_write    : hwrite_m;
    assign size_o     = pend_valid ? pend_size     : hsize_m;
    assign burst_o    = pend_valid ? pend_burst    : hburst_m;
    assign prot_o     = pend_valid ? pend_prot     : hprot_m;
    assign mastlock_o = pend_valid ? pend_mastlock : hmastlock_m;

endmodule
