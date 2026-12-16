//==============================================================================
// Module  : sysctrl_clk_mon
// Project : SPARK-X1000 Mini SoC
// Desc    : LSI 32 kHz Clock Monitor (Missing-Clock Detector) & IRQ Controller
//==============================================================================
`timescale 1ns/1ps

module sysctrl_clk_mon (
    input  wire        hclk,
    input  wire        hreset_n,
    input  wire        lsi_clk_in,

    // CSR Control & Event Inputs
    input  wire        clk_mon_en,
    input  wire [15:0] clk_mon_thresh,
    input  wire [1:0]  irq_en,
    input  wire [1:0]  irq_status_clr,
    input  wire        lock_viol_pulse,

    // Status & Interrupt Output
    output reg  [1:0]  irq_status,
    output wire        sysctrl_irq
);

    //--------------------------------------------------------------------------
    // 1. CDC Synchronizer & Rising-Edge Detector for lsi_clk_in (32 kHz -> 64 MHz)
    //--------------------------------------------------------------------------
    wire lsi_sync;
    reg  lsi_sync_d;
    wire lsi_rise;

    sync_2ff #(
        .WIDTH   (1),
        .RST_VAL (0)
    ) u_lsi_clk_sync (
        .clk   (hclk),
        .rst_n (hreset_n),
        .d_in  (lsi_clk_in),
        .q_out (lsi_sync)
    );

    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            lsi_sync_d <= 1'b0;
        end else begin
            lsi_sync_d <= lsi_sync;
        end
    end

    assign lsi_rise = lsi_sync & ~lsi_sync_d;

    //--------------------------------------------------------------------------
    // 2. 16-Bit Saturating Missing-Clock Timeout Counter
    //    Safely handles TIMEOUT_THRESH = 0..65535 with single-cycle fail pulse
    //--------------------------------------------------------------------------
    reg  [15:0] mon_cnt;
    reg         timeout_fired;
    wire        thresh_hit_next;
    wire        lsi_fail_pulse;

    assign thresh_hit_next = (clk_mon_thresh == 16'd0) ||
                             (mon_cnt >= (clk_mon_thresh - 16'd1));

    assign lsi_fail_pulse  = clk_mon_en && (!lsi_rise) && (!timeout_fired) && thresh_hit_next;

    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            mon_cnt       <= 16'd0;
            timeout_fired <= 1'b0;
        end else if (!clk_mon_en || lsi_rise) begin
            mon_cnt       <= 16'd0;
            timeout_fired <= 1'b0;
        end else begin
            if (mon_cnt >= clk_mon_thresh) begin
                mon_cnt       <= mon_cnt;
                timeout_fired <= 1'b1;
            end else begin
                mon_cnt <= mon_cnt + 16'd1;
                if (thresh_hit_next) begin
                    timeout_fired <= 1'b1;
                end
            end
        end
    end

    //--------------------------------------------------------------------------
    // 3. Interrupt Status Register (W1C; Priority: HW Set > SW Clear)
    //    [0]: LSI_FAIL, [1]: LOCK_VIOL
    //--------------------------------------------------------------------------
    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            irq_status <= 2'b00;
        end else begin
            if (lsi_fail_pulse) begin
                irq_status[0] <= 1'b1;
            end else if (irq_status_clr[0]) begin
                irq_status[0] <= 1'b0;
            end

            if (lock_viol_pulse) begin
                irq_status[1] <= 1'b1;
            end else if (irq_status_clr[1]) begin
                irq_status[1] <= 1'b0;
            end
        end
    end

    assign sysctrl_irq = |(irq_status & irq_en);

endmodule
