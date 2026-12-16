//==============================================================================
// Module  : sysctrl_clk_gen
// Project : SPARK-X1000 Mini SoC
// Desc    : Synchronous Clock Divider (64/32/16 MHz), Phase-Enable Strobes,
//           and 12-Channel Glitch-Free Clock Gating Bank
//==============================================================================
`timescale 1ns/1ps

module sysctrl_clk_gen (
    input  wire        clk_64m_in,
    input  wire        por_sync_h_rst_n,

    // CSR Control / Status
    input  wire [11:0] clk_en_req,
    output wire [11:0] clk_status,

    // Clock & Phase-Enable Outputs
    output wire        hclk,
    output wire        pclk1,
    output wire        pclk2,
    output wire        pclk1_en,
    output wire        pclk2_en,
    output wire [11:0] gated_clks
);

    localparam [11:0] DEF_CLK_EN = 12'hD97;

    //--------------------------------------------------------------------------
    // 2-Bit Phase Counter & Glitch-Free Registered Divided Clocks
    // Runs continuously across SW/IWDG resets (reset by POR only)
    //--------------------------------------------------------------------------
    reg  [1:0] div_cnt;
    wire [1:0] div_next;

    reg        pclk1_reg;
    reg        pclk2_reg;
    reg        pclk1_en_reg;
    reg        pclk2_en_reg;

    assign div_next = div_cnt + 2'd1;

    always @(posedge clk_64m_in or negedge por_sync_h_rst_n) begin
        if (!por_sync_h_rst_n) begin
            div_cnt      <= 2'b11;
            pclk1_reg    <= 1'b0;
            pclk2_reg    <= 1'b0;
            pclk1_en_reg <= 1'b0;
            pclk2_en_reg <= 1'b0;
        end else begin
            div_cnt      <= div_next;
            pclk1_reg    <= ~div_next[0];
            pclk2_reg    <= ~div_next[1];
            pclk1_en_reg <= (div_next[0] == 1'b0);
            pclk2_en_reg <= (div_next    == 2'b01);
        end
    end

    assign hclk     = clk_64m_in;
    assign pclk1    = pclk1_reg;
    assign pclk2    = pclk2_reg;
    assign pclk1_en = pclk1_en_reg;
    assign pclk2_en = pclk2_en_reg;

    //--------------------------------------------------------------------------
    // Phase-Aligned Clock Enable Synchronizers for APB1 & APB2 ICGs
    //--------------------------------------------------------------------------
    reg [2:0] en_sync_pclk1; // Channels [6:4] : APB1_BR, ATIM, SPI
    reg [4:0] en_sync_pclk2; // Channels [11:7]: APB2_BR, GPIO, BTIM, IWDG, UART

    always @(posedge clk_64m_in or negedge por_sync_h_rst_n) begin
        if (!por_sync_h_rst_n) begin
            en_sync_pclk1 <= DEF_CLK_EN[6:4];
            en_sync_pclk2 <= DEF_CLK_EN[11:7];
        end else begin
            if (pclk1_en_reg) begin
                en_sync_pclk1 <= clk_en_req[6:4];
            end
            if (pclk2_en_reg) begin
                en_sync_pclk2 <= clk_en_req[11:7];
            end
        end
    end

    assign clk_status = {en_sync_pclk2, en_sync_pclk1, clk_en_req[3:0]};

    //--------------------------------------------------------------------------
    // 12-Channel Integrated Clock Gating (ICG) Bank
    //--------------------------------------------------------------------------
    genvar i;
    generate
        for (i = 0; i < 4; i = i + 1) begin : gen_icg_ahb
            icg_cell u_icg_ahb (
                .clk_in  (hclk),
                .en_in   (clk_en_req[i]),
                .test_en (1'b0),
                .clk_out (gated_clks[i])
            );
        end

        for (i = 4; i < 7; i = i + 1) begin : gen_icg_apb1
            icg_cell u_icg_apb1 (
                .clk_in  (pclk1),
                .en_in   (en_sync_pclk1[i-4]),
                .test_en (1'b0),
                .clk_out (gated_clks[i])
            );
        end

        for (i = 7; i < 12; i = i + 1) begin : gen_icg_apb2
            icg_cell u_icg_apb2 (
                .clk_in  (pclk2),
                .en_in   (en_sync_pclk2[i-7]),
                .test_en (1'b0),
                .clk_out (gated_clks[i])
            );
        end
    endgenerate

endmodule
