//==============================================================================
// Module  : sysctrl_rst_ctrl
// Project : SPARK-X1000 Mini SoC
// Desc    : Reset Controller: IWDG CDC Sync, 8-Cycle Stretcher FSM,
//           4x Domain Reset Synchronizers, 12x Periph Reset Syncs,
//           and Sticky RST_CAUSE[2:0] Register
//==============================================================================
`timescale 1ns/1ps

module sysctrl_rst_ctrl (
    input  wire        clk_64m_in,
    input  wire        pclk1,
    input  wire        pclk2,
    input  wire        lsi_clk_in,

    // Reset Sources
    input  wire        por_rst_n,
    input  wire        iwdg_rst_req,

    // CSR Interface
    input  wire [11:0] sw_periph_rst_req,
    input  wire        sw_sys_rst_trig,
    input  wire [2:0]  rst_cause_clr,
    output reg  [2:0]  rst_cause,

    // Synchronized Reset Outputs
    output wire        por_sync_h_rst_n,
    output wire        hreset_n,
    output wire        preset1_n,
    output wire        preset2_n,
    output wire        lsi_rst_n,
    output wire [11:0] periph_rst_n
);

    //--------------------------------------------------------------------------
    // 1. POR Synchronizer in 64 MHz Domain (for always-on / sticky logic)
    //--------------------------------------------------------------------------
    reset_sync #(
        .STAGES (2)
    ) u_por_h_sync (
        .clk         (clk_64m_in),
        .async_rst_n (por_rst_n),
        .sync_rst_n  (por_sync_h_rst_n)
    );

    //--------------------------------------------------------------------------
    // 2. CDC Synchronizer & Rising-Edge Detector for iwdg_rst_req (32 kHz -> 64 MHz)
    //--------------------------------------------------------------------------
    wire iwdg_rst_sync;
    reg  iwdg_rst_sync_d;
    wire iwdg_rst_rise;

    sync_2ff #(
        .WIDTH   (1),
        .RST_VAL (0)
    ) u_iwdg_req_sync (
        .clk   (clk_64m_in),
        .rst_n (por_sync_h_rst_n),
        .d_in  (iwdg_rst_req),
        .q_out (iwdg_rst_sync)
    );

    always @(posedge clk_64m_in or negedge por_sync_h_rst_n) begin
        if (!por_sync_h_rst_n) begin
            iwdg_rst_sync_d <= 1'b0;
        end else begin
            iwdg_rst_sync_d <= iwdg_rst_sync;
        end
    end

    assign iwdg_rst_rise = iwdg_rst_sync & ~iwdg_rst_sync_d;

    //--------------------------------------------------------------------------
    // 3. 8-Cycle System Reset Stretcher FSM (Glitch-Free FF Output)
    //    Reloads to 8 cycles if a 2nd trigger arrives while stretching
    //--------------------------------------------------------------------------
    reg       sys_rst_n_reg;
    reg [3:0] rst_stretch_cnt;
    wire      sys_rst_raw_n;

    always @(posedge clk_64m_in or negedge por_sync_h_rst_n) begin
        if (!por_sync_h_rst_n) begin
            sys_rst_n_reg   <= 1'b1;
            rst_stretch_cnt <= 4'd0;
        end else if (iwdg_rst_rise || sw_sys_rst_trig) begin
            sys_rst_n_reg   <= 1'b0;
            rst_stretch_cnt <= 4'd7; // Holds sys_rst_n_reg=0 for exact 8 hclk cycles
        end else if (!sys_rst_n_reg) begin
            if (rst_stretch_cnt == 4'd0) begin
                sys_rst_n_reg <= 1'b1;
            end else begin
                rst_stretch_cnt <= rst_stretch_cnt - 4'd1;
            end
        end
    end

    assign sys_rst_raw_n = por_rst_n & sys_rst_n_reg;

    //--------------------------------------------------------------------------
    // 4. Sticky RST_CAUSE[2:0] Register (POR Reset Only; HW Set > SW W1C)
    //    [0]: POR_FLAG, [1]: IWDG_RST_FLAG, [2]: SW_RST_FLAG
    //--------------------------------------------------------------------------
    always @(posedge clk_64m_in or negedge por_sync_h_rst_n) begin
        if (!por_sync_h_rst_n) begin
            rst_cause <= 3'b001;
        end else begin
            if (rst_cause_clr[0]) begin
                rst_cause[0] <= 1'b0;
            end

            if (iwdg_rst_rise) begin
                rst_cause[1] <= 1'b1;
            end else if (rst_cause_clr[1]) begin
                rst_cause[1] <= 1'b0;
            end

            if (sw_sys_rst_trig) begin
                rst_cause[2] <= 1'b1;
            end else if (rst_cause_clr[2]) begin
                rst_cause[2] <= 1'b0;
            end
        end
    end

    //--------------------------------------------------------------------------
    // 5. Four Domain Reset Synchronizers (Async-Assert, Sync-Deassert)
    //--------------------------------------------------------------------------
    reset_sync #(.STAGES(2)) u_hreset_sync (
        .clk         (clk_64m_in),
        .async_rst_n (sys_rst_raw_n),
        .sync_rst_n  (hreset_n)
    );

    reset_sync #(.STAGES(2)) u_preset1_sync (
        .clk         (pclk1),
        .async_rst_n (sys_rst_raw_n),
        .sync_rst_n  (preset1_n)
    );

    reset_sync #(.STAGES(2)) u_preset2_sync (
        .clk         (pclk2),
        .async_rst_n (sys_rst_raw_n),
        .sync_rst_n  (preset2_n)
    );

    reset_sync #(.STAGES(2)) u_lsi_rst_sync (
        .clk         (lsi_clk_in),
        .async_rst_n (sys_rst_raw_n),
        .sync_rst_n  (lsi_rst_n)
    );

    //--------------------------------------------------------------------------
    // 6. Twelve Per-Peripheral Reset Synchronizers (Uses Ungated Domain Clocks)
    //--------------------------------------------------------------------------
    wire [11:0] periph_rst_raw_n;
    assign periph_rst_raw_n = {12{sys_rst_raw_n}} & (~sw_periph_rst_req);

    genvar i;
    generate
        for (i = 0; i < 4; i = i + 1) begin : gen_prst_ahb
            reset_sync #(.STAGES(2)) u_prst_ahb (
                .clk         (clk_64m_in),
                .async_rst_n (periph_rst_raw_n[i]),
                .sync_rst_n  (periph_rst_n[i])
            );
        end

        for (i = 4; i < 7; i = i + 1) begin : gen_prst_apb1
            reset_sync #(.STAGES(2)) u_prst_apb1 (
                .clk         (pclk1),
                .async_rst_n (periph_rst_raw_n[i]),
                .sync_rst_n  (periph_rst_n[i])
            );
        end

        for (i = 7; i < 12; i = i + 1) begin : gen_prst_apb2
            reset_sync #(.STAGES(2)) u_prst_apb2 (
                .clk         (pclk2),
                .async_rst_n (periph_rst_raw_n[i]),
                .sync_rst_n  (periph_rst_n[i])
            );
        end
    endgenerate

endmodule
