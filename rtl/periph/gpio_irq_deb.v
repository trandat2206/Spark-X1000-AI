//==============================================================================
// Module  : gpio_irq_deb
// Project : SPARK-X1000 Mini SoC (IP #8: GPIO & Pinmux Controller)
// Desc    : 32-Bit 2-FF CDC Input Synchronizer, Shared-Prescaler 2-Sample
//           Digital Debounce Filter, and 5-Mode Dual-Bank External IRQ Engine
//==============================================================================
`timescale 1ns/1ps

module gpio_irq_deb (
    input  wire        pclk,
    input  wire        preset_n,

    // Raw Asynchronous External Pad Inputs
    input  wire [31:0] pad_in_i,

    // Debounce & IRQ Configuration from gpio_apb_if
    input  wire [31:0] deb_en_i,
    input  wire [15:0] deb_div_i,
    input  wire [31:0] irq_en_i,
    input  wire [31:0] irq_type_i,     // 0 = Edge, 1 = Level
    input  wire [31:0] irq_pol_i,      // 0 = Falling/Low, 1 = Rising/High
    input  wire [31:0] irq_both_i,     // 1 = Both Edges (when irq_type==0)
    input  wire        irq_w1c_en_i,
    input  wire [31:0] irq_w1c_mask_i,

    // Outputs to gpio_pin_core, gpio_apb_if & INTC
    output wire [31:0] filt_in_o,
    output wire [31:0] irq_status_o,
    output wire [1:0]  gpio_irq_o      // [0]=Bank A (0..15), [1]=Bank B (16..31)
);

    //--------------------------------------------------------------------------
    // 1. 32-Bit 2-FF CDC Synchronizer (Asynchronous Pad -> 16 MHz pclk2)
    //--------------------------------------------------------------------------
    reg [31:0] sync_ff1;
    reg [31:0] sync_ff2;

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            sync_ff1 <= 32'h0000_0000;
            sync_ff2 <= 32'h0000_0000;
        end else begin
            sync_ff1 <= pad_in_i;
            sync_ff2 <= sync_ff1;
        end
    end

    wire [31:0] sync_in = sync_ff2;

    //--------------------------------------------------------------------------
    // 2. Shared 16-Bit Debounce Prescaler & 2-Sample Stability Filter
    //--------------------------------------------------------------------------
    reg  [15:0] deb_cnt;
    reg  [31:0] deb_prev;
    reg  [31:0] deb_out;
    wire        deb_tick;
    integer     i;

    assign deb_tick = (deb_cnt >= deb_div_i);

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            deb_cnt  <= 16'd0;
            deb_prev <= 32'h0000_0000;
            deb_out  <= 32'h0000_0000;
        end else if (deb_tick) begin
            deb_cnt  <= 16'd0;
            deb_prev <= sync_in;
            for (i = 0; i < 32; i = i + 1) begin
                if (sync_in[i] == deb_prev[i]) begin
                    deb_out[i] <= sync_in[i];
                end
            end
        end else begin
            deb_cnt <= deb_cnt + 16'd1;
        end
    end

    // Per-pin selection between debounced input and raw 2-FF synchronized input
    assign filt_in_o = (deb_en_i & deb_out) | ((~deb_en_i) & sync_in);

    //--------------------------------------------------------------------------
    // 3. 32-Channel 5-Mode External Interrupt Detector (HW Edge Set > SW W1C)
    //--------------------------------------------------------------------------
    reg  [31:0] filt_in_d1;
    reg  [31:0] edge_status;

    wire [31:0] rise_det;
    wire [31:0] fall_det;
    wire [31:0] edge_hit;
    wire [31:0] lvl_hit;

    assign rise_det = filt_in_o & (~filt_in_d1);
    assign fall_det = (~filt_in_o) & filt_in_d1;

    assign edge_hit = (irq_both_i & (rise_det | fall_det)) |
                      ((~irq_both_i) & ((irq_pol_i & rise_det) | ((~irq_pol_i) & fall_det)));
    assign lvl_hit  = (irq_pol_i & filt_in_o) | ((~irq_pol_i) & (~filt_in_o));

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            filt_in_d1  <= 32'h0000_0000;
            edge_status <= 32'h0000_0000;
        end else begin
            filt_in_d1 <= filt_in_o;

            for (i = 0; i < 32; i = i + 1) begin
                if (irq_type_i[i]) begin
                    // Clear stale edge latch when configured as Level-Sensitive
                    edge_status[i] <= 1'b0;
                end else if (edge_hit[i]) begin
                    // Highest Priority: HW Edge Event beats SW W1C
                    edge_status[i] <= 1'b1;
                end else if (irq_w1c_en_i && irq_w1c_mask_i[i]) begin
                    edge_status[i] <= 1'b0;
                end
            end
        end
    end

    // Combine Level (live) & Edge (latched) status -> Dual-Bank INTC outputs
    assign irq_status_o  = (irq_type_i & lvl_hit) | ((~irq_type_i) & edge_status);
    assign gpio_irq_o[0] = |(irq_status_o[15:0]  & irq_en_i[15:0]);
    assign gpio_irq_o[1] = |(irq_status_o[31:16] & irq_en_i[31:16]);

endmodule
