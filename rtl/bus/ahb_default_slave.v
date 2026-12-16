//==============================================================================
// Module  : ahb_default_slave
// Project : SPARK-X1000 Mini SoC (IP #2: AHB Bus Matrix)
// Desc    : Per-Master Default Slave returning AMBA 3 2-Cycle ERROR Response
//           on any unmapped NONSEQ/SEQ transfer; OKAY on IDLE/BUSY
//==============================================================================
`timescale 1ns/1ps

module ahb_default_slave (
    input  wire        hclk,
    input  wire        hreset_n,

    input  wire        hsel,
    input  wire [1:0]  htrans,
    output wire [31:0] hrdata,
    output wire        hreadyout,
    output wire        hresp,
    output wire        accept_o
);

    localparam [1:0] HTRANS_NONSEQ = 2'b10;
    localparam [1:0] HTRANS_SEQ    = 2'b11;

    localparam [1:0] ST_OKAY   = 2'b00;
    localparam [1:0] ST_ERR_C1 = 2'b01;
    localparam [1:0] ST_ERR_C2 = 2'b10;

    reg [1:0] state;
    wire      valid_err_req;

    assign valid_err_req = hsel && ((htrans == HTRANS_NONSEQ) || (htrans == HTRANS_SEQ));

    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            state <= ST_OKAY;
        end else begin
            case (state)
                ST_ERR_C1: begin
                    state <= ST_ERR_C2;
                end
                ST_OKAY,
                ST_ERR_C2: begin
                    if (valid_err_req) begin
                        state <= ST_ERR_C1;
                    end else begin
                        state <= ST_OKAY;
                    end
                end
                default: begin
                    state <= ST_OKAY;
                end
            endcase
        end
    end

    assign hrdata    = 32'h0000_0000;
    assign hreadyout = (state != ST_ERR_C1);
    assign hresp     = (state == ST_ERR_C1) || (state == ST_ERR_C2);
    assign accept_o  = valid_err_req && hreadyout;

endmodule
