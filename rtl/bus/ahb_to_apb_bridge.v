//==============================================================================
// Module  : ahb_to_apb_bridge
// Project : SPARK-X1000 Mini SoC (IP #3: AHB-to-APB Synchronous Bridge)
// Desc    : Reusable Top Wrapper Instantiated Twice in spark_x1000_top.v:
//           - u_apb1_bridge #(.CLK_RATIO(2), .NUM_SLAVES(2)) -> 32 MHz (ATIM, SPI)
//           - u_apb2_bridge #(.CLK_RATIO(4), .NUM_SLAVES(4)) -> 16 MHz (GPIO..UART)
//==============================================================================
`timescale 1ns/1ps

module ahb_to_apb_bridge #(
    parameter CLK_RATIO  = 2,
    parameter NUM_SLAVES = 2
) (
    input  wire                     hclk,
    input  wire                     hreset_n,
    input  wire                     pclk_en,

    // AHB-Lite Slave Interface (S5 for APB1, S6 for APB2)
    input  wire                     hsel,
    input  wire                     hready_in,
    input  wire [15:0]              haddr,
    input  wire [1:0]               htrans,
    input  wire                     hwrite,
    input  wire [2:0]               hsize,
    input  wire [3:0]               hprot,
    input  wire [31:0]              hwdata,
    output wire [31:0]              hrdata,
    output wire                     hreadyout,
    output wire                     hresp,

    // APB3 / APB4 Master Bus Outputs
    output wire [NUM_SLAVES-1:0]    psel_o,
    output wire                     penable_o,
    output wire                     pwrite_o,
    output wire [11:0]              paddr_o,
    output wire [31:0]              pwdata_o,
    output wire [3:0]               pstrb_o,
    output wire [2:0]               pprot_o,

    // Flattened APB Slave Response Inputs
    input  wire [NUM_SLAVES*32-1:0] prdata_s_i,
    input  wire [NUM_SLAVES-1:0]    pready_s_i,
    input  wire [NUM_SLAVES-1:0]    pslverr_s_i
);

    //--------------------------------------------------------------------------
    // Internal Interconnect Wires between FSM & Decoder/Mux
    //--------------------------------------------------------------------------
    wire        psel_req;
    wire [3:0]  paddr_slot;
    wire [31:0] mux_prdata;
    wire        mux_pready;
    wire        mux_pslverr;

    //--------------------------------------------------------------------------
    // 1. Synchronous AHB-to-APB Protocol FSM
    //--------------------------------------------------------------------------
    ahb_apb_bridge_fsm #(
        .CLK_RATIO  (CLK_RATIO),
        .NUM_SLAVES (NUM_SLAVES)
    ) u_bridge_fsm (
        .hclk         (hclk),
        .hreset_n     (hreset_n),
        .pclk_en      (pclk_en),
        .hsel         (hsel),
        .hready_in    (hready_in),
        .haddr        (haddr),
        .htrans       (htrans),
        .hwrite       (hwrite),
        .hsize        (hsize),
        .hprot        (hprot),
        .hwdata       (hwdata),
        .hrdata       (hrdata),
        .hreadyout    (hreadyout),
        .hresp        (hresp),
        .psel_req_o   (psel_req),
        .paddr_slot_o (paddr_slot),
        .penable_o    (penable_o),
        .pwrite_o     (pwrite_o),
        .paddr_o      (paddr_o),
        .pwdata_o     (pwdata_o),
        .pstrb_o      (pstrb_o),
        .pprot_o      (pprot_o),
        .prdata_i     (mux_prdata),
        .pready_i     (mux_pready),
        .pslverr_i    (mux_pslverr)
    );

    //--------------------------------------------------------------------------
    // 2. 4 KB Slot One-Hot Decoder & Slave Response Mux
    //--------------------------------------------------------------------------
    apb_decoder_mux #(
        .NUM_SLAVES (NUM_SLAVES)
    ) u_apb_dec (
        .psel_req_i   (psel_req),
        .paddr_slot_i (paddr_slot),
        .psel_o       (psel_o),
        .prdata_s_i   (prdata_s_i),
        .pready_s_i   (pready_s_i),
        .pslverr_s_i  (pslverr_s_i),
        .prdata_o     (mux_prdata),
        .pready_o     (mux_pready),
        .pslverr_o    (mux_pslverr)
    );

endmodule
