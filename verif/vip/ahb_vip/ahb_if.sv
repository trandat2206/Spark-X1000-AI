//==============================================================================
// Interface : ahb_if
// Project   : SPARK-X1000 Mini SoC (Reusable VIP for UT & ST)
// Desc      : AMBA 3 AHB-Lite Interface with Master & Monitor Clocking Blocks
//==============================================================================
`timescale 1ns/1ps

interface ahb_if (
    input logic hclk,
    input logic hreset_n
);
    // AHB-Lite Master -> Slave signals
    logic        hsel;
    logic [31:0] haddr;
    logic [1:0]  htrans;
    logic        hwrite;
    logic [2:0]  hsize;
    logic [2:0]  hburst;
    logic [31:0] hwdata;
    logic        hready_in;

    // AHB-Lite Slave -> Master signals
    logic [31:0] hrdata;
    logic        hreadyout;
    logic        hresp;

    // UT-only optional external bus stall injector (0 in normal/ST mode)
    logic        ext_hready_stall;

    // Clocking block for Active Master Driver
    clocking cb_mst @(posedge hclk);
        default input #1step output #1ns;
        output hsel, haddr, htrans, hwrite, hsize, hburst, hwdata, ext_hready_stall;
        input  hrdata, hreadyout, hready_in, hresp;
    endclocking

    // Clocking block for Passive Monitor (samples preponed values -> 0 race)
    clocking cb_mon @(posedge hclk);
        default input #1step;
        input hsel, haddr, htrans, hwrite, hsize, hburst, hwdata;
        input hrdata, hreadyout, hready_in, hresp;
    endclocking

    // Helper task to safely initialize bus to IDLE
    task automatic drive_idle();
        hsel             <= 1'b0;
        haddr            <= 32'h0;
        htrans           <= 2'b00; // IDLE
        hwrite           <= 1'b0;
        hsize            <= 3'b010;
        hburst           <= 3'b000;
        hwdata           <= 32'h0;
        ext_hready_stall <= 1'b0;
    endtask

endinterface : ahb_if
