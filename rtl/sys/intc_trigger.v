//==============================================================================
// Module  : intc_trigger
// Project : SPARK-X1000 Mini SoC (IP #6: INTC)
// Desc    : 32-Channel Interrupt Trigger Conditioner (Level-High / Rising-Edge),
//           Software Force Injection & Auto-Clear on Claim (HW Rise > SW Clear)
//==============================================================================
`timescale 1ns/1ps

module intc_trigger (
    input  wire        hclk,
    input  wire        hreset_n,

    // Raw 32-Source Interrupt Inputs from SoC IPs
    input  wire [31:0] irq_in,

    // Control & Clear Inputs from intc_ahb_if
    input  wire [31:0] trig_mode_i,     // 0 = Level-High, 1 = Rising-Edge
    input  wire [31:0] sw_force_i,      // 1 = Force pending
    input  wire        pend_w1c_en_i,   // 1 = SW write to INTC_PEND
    input  wire [31:0] pend_w1c_mask_i, // W1C bitmask
    input  wire        auto_clr_edge_i, // 1 = Auto-clear edge_pend on Claim
    input  wire        claim_fire_i,    // 1-cycle Claim strobe
    input  wire [4:0]  claim_id_i,      // Claimed IRQ ID (0..31)

    // Effective Pending Vector to Priority Arbiter & CSR Readback
    output wire [31:0] eff_pend_o
);

    reg  [31:0] irq_in_d1;
    reg  [31:0] edge_pend;
    wire [31:0] irq_rise;

    integer i;

    assign irq_rise = irq_in & (~irq_in_d1);

    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            irq_in_d1 <= 32'h0000_0000;
            edge_pend <= 32'h0000_0000;
        end else begin
            irq_in_d1 <= irq_in;

            for (i = 0; i < 32; i = i + 1) begin
                if (!trig_mode_i[i]) begin
                    // Clear edge latch when channel is configured as Level-High
                    edge_pend[i] <= 1'b0;
                end else if (irq_rise[i]) begin
                    // Highest Priority: HW Rising Edge always beats SW W1C / Auto-Clear
                    edge_pend[i] <= 1'b1;
                end else if ((pend_w1c_en_i && pend_w1c_mask_i[i]) ||
                             (auto_clr_edge_i && claim_fire_i && ({27'd0, claim_id_i} == i))) begin
                    edge_pend[i] <= 1'b0;
                end
            end
        end
    end

    assign eff_pend_o = ((~trig_mode_i) & irq_in) |
                        (trig_mode_i & edge_pend) |
                        sw_force_i;

endmodule
