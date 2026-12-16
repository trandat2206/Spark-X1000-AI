//==============================================================================
// Module  : spark_x1000_top
// Project : SPARK-X1000 Mini SoC — Full-Chip Top-Level Integration (13 IPs)
// Desc    : Synthesizable Verilog-2001 Top-Level Wrapper
//           - AMBA 3 AHB-Lite 2x7 Crossbar @ 64 MHz (M0: CPU/BFM, M1: DMA)
//           - S0: Flash Ctrl | S1: SRAM ECC | S2: SYSCTRL | S3: INTC
//           - S4: DMA CSR | S5: APB1 (32 MHz: ATIM, SPI)
//           - S6: APB2 (16 MHz: GPIO, BTIM, IWDG [16M<->32k CDC], UART)
//           - Zero internal tri-state (Split 32-Pin Pad Ring Interface)
//==============================================================================
`timescale 1ns/1ps

module spark_x1000_top #(
    parameter FLASH_INIT_HEX = ""
) (
    //--------------------------------------------------------------------------
    // 1. Primary Clocks, Resets, Debug & DFT Inputs
    //--------------------------------------------------------------------------
    input  wire        clk_64m_in,
    input  wire        lsi_clk_in,
    input  wire        por_n,
    input  wire        ext_rst_n,
    input  wire        dbg_freeze,
    input  wire        scan_en,

    //--------------------------------------------------------------------------
    // 2. Master M0 AHB-Lite Interface (Phase A: UVM BFM | Phase B: PicoRV32)
    //--------------------------------------------------------------------------
    input  wire [31:0] haddr_m0,
    input  wire [1:0]  htrans_m0,
    input  wire        hwrite_m0,
    input  wire [2:0]  hsize_m0,
    input  wire [2:0]  hburst_m0,
    input  wire [3:0]  hprot_m0,
    input  wire        hmastlock_m0,
    input  wire [31:0] hwdata_m0,
    output wire [31:0] hrdata_m0,
    output wire        hready_m0,
    output wire        hresp_m0,

    //--------------------------------------------------------------------------
    // 3. Synchronized System Clock/Reset & INTC Outputs to CPU Core (M0)
    //--------------------------------------------------------------------------
    output wire        sys_hclk_o,
    output wire        sys_hreset_n_o,
    output wire        cpu_irq_o,
    output wire [4:0]  cpu_irq_id_o,
    output wire [1:0]  cpu_irq_prio_o,

    //--------------------------------------------------------------------------
    // 4. 32-Pin Split Bidirectional Pad Ring Interface (Connect to Top IOBUFs)
    //--------------------------------------------------------------------------
    input  wire [31:0] pad_in,
    output wire [31:0] pad_out,
    output wire [31:0] pad_oe,
    output wire [31:0] pad_pu,
    output wire [31:0] pad_pd
);

    //==========================================================================
    // 1. System Clock, Reset & Control Wires (from SYSCTRL)
    //==========================================================================
    wire        sys_por_rst_n;
    wire        hclk;
    wire        hreset_n;
    wire        pclk1_en;
    wire        pclk2_en;
    wire        lsi_rst_n;
    wire [11:0] gated_clks;
    wire [11:0] periph_rst_n;
    wire        boot_remap;
    wire [1:0]  arb_mode;

    assign sys_por_rst_n  = por_n & ext_rst_n;
    assign sys_hclk_o     = hclk;
    assign sys_hreset_n_o = hreset_n;

    //==========================================================================
    // 2. AHB Master M1 Wires (DMA Controller -> AHB Bus Matrix)
    //==========================================================================
    wire [31:0] haddr_m1;
    wire [1:0]  htrans_m1;
    wire        hwrite_m1;
    wire [2:0]  hsize_m1;
    wire [2:0]  hburst_m1;
    wire [3:0]  hprot_m1;
    wire        hmastlock_m1;
    wire [31:0] hwdata_m1;
    wire [31:0] hrdata_m1;
    wire        hready_m1;
    wire        hresp_m1;

    //==========================================================================
    // 3. AHB Slave S0..S6 Bus Wires (AHB Bus Matrix <-> 7 AHB Slaves)
    //==========================================================================
    // S0: Flash Controller (0x0800_0000 / 0x0000_0000 / 0x4002_3000)
    wire        hsel_s0, hready_s0, hwrite_s0, hreadyout_s0, hresp_s0;
    wire [31:0] haddr_s0, hwdata_s0, hrdata_s0;
    wire [1:0]  htrans_s0;
    wire [2:0]  hsize_s0;

    // S1: On-Chip SRAM Controller with SECDED ECC (0x2000_0000 / 0x4002_4000)
    wire        hsel_s1, hready_s1, hwrite_s1, hreadyout_s1, hresp_s1;
    wire [31:0] haddr_s1, hwdata_s1, hrdata_s1;
    wire [1:0]  htrans_s1;
    wire [2:0]  hsize_s1;

    // S2: SYSCTRL (0x4002_0000)
    wire        hsel_s2, hready_s2, hwrite_s2, hreadyout_s2, hresp_s2;
    wire [31:0] haddr_s2, hwdata_s2, hrdata_s2;
    wire [1:0]  htrans_s2;
    wire [2:0]  hsize_s2;

    // S3: INTC (0x4002_1000)
    wire        hsel_s3, hready_s3, hwrite_s3, hreadyout_s3, hresp_s3;
    wire [31:0] haddr_s3, hwdata_s3, hrdata_s3;
    wire [1:0]  htrans_s3;
    wire [2:0]  hsize_s3;

    // S4: DMA CSR Slave Port (0x4002_2000)
    wire        hsel_s4, hready_s4, hwrite_s4, hreadyout_s4, hresp_s4;
    wire [31:0] haddr_s4, hwdata_s4, hrdata_s4;
    wire [1:0]  htrans_s4;
    wire [2:0]  hsize_s4;

    // S5: AHB-to-APB1 Bridge (0x4001_0000 - 0x4001_FFFF, 32 MHz)
    wire        hsel_s5, hready_s5, hwrite_s5, hreadyout_s5, hresp_s5;
    wire [31:0] haddr_s5, hwdata_s5, hrdata_s5;
    wire [1:0]  htrans_s5;
    wire [2:0]  hsize_s5;
    wire [3:0]  hprot_s5;

    // S6: AHB-to-APB2 Bridge (0x4000_0000 - 0x4000_FFFF, 16 MHz)
    wire        hsel_s6, hready_s6, hwrite_s6, hreadyout_s6, hresp_s6;
    wire [31:0] haddr_s6, hwdata_s6, hrdata_s6;
    wire [1:0]  htrans_s6;
    wire [2:0]  hsize_s6;
    wire [3:0]  hprot_s6;

    //==========================================================================
    // 4. APB1 (32 MHz) & APB2 (16 MHz) Peripheral Bus Wires
    //==========================================================================
    // APB1 Bus (PSEL[0]=ATIM, PSEL[1]=SPI)
    wire [1:0]  apb1_psel;
    wire        apb1_penable, apb1_pwrite;
    wire [11:0] apb1_paddr;
    wire [31:0] apb1_pwdata;
    wire [3:0]  apb1_pstrb;

    wire [31:0] atim_prdata,  spi_prdata;
    wire        atim_pready,  spi_pready;
    wire        atim_pslverr, spi_pslverr;

    // APB2 Bus (PSEL[0]=GPIO, PSEL[1]=BTIM, PSEL[2]=IWDG, PSEL[3]=UART)
    wire [3:0]  apb2_psel;
    wire        apb2_penable, apb2_pwrite;
    wire [11:0] apb2_paddr;
    wire [31:0] apb2_pwdata;
    wire [3:0]  apb2_pstrb;

    wire [31:0] gpio_prdata,  btim_prdata,  iwdg_prdata,  uart_prdata;
    wire        gpio_pready,  btim_pready,  iwdg_pready,  uart_pready;
    wire        gpio_pslverr, btim_pslverr, iwdg_pslverr, uart_pslverr;

    //==========================================================================
    // 5. System Interrupt, DMA Handshake, Watchdog Reset & Pinmux Wires
    //==========================================================================
    wire        iwdg_ewi_irq;
    wire        sysctrl_irq;
    wire        flash_irq;
    wire        sram_irq;
    wire [3:0]  dma_irq;
    wire        atim_irq;
    wire        btim_irq;
    wire        spi_irq;
    wire        uart_irq;
    wire [1:0]  gpio_irq;
    wire [31:0] intc_irq_in;

    assign intc_irq_in = {
        18'd0,          // [31:14] Reserved / Software Force (INTC_SW_FORCE)
        gpio_irq[1],    // [13]    GPIO Bank B (Pins 16..31)
        gpio_irq[0],    // [12]    GPIO Bank A (Pins 0..15)
        uart_irq,       // [11]    UART
        spi_irq,        // [10]    SPI
        btim_irq,       // [9]     BTIM
        atim_irq,       // [8]     ATIM
        dma_irq[3:0],   // [7:4]   DMA Channels 3..0
        sram_irq,       // [3]     SRAM ECC / Zero-Init
        flash_irq,      // [2]     eFlash Controller
        sysctrl_irq,    // [1]     SYSCTRL
        iwdg_ewi_irq    // [0]     IWDG Early Warning (Highest Tie-Break)
    };

    // 8 Peripheral DMA Request/Ack Pairs -> DMA Controller
    wire        uart_tx_dma_req,  uart_tx_dma_ack;
    wire        uart_rx_dma_req,  uart_rx_dma_ack;
    wire        spi_tx_dma_req,   spi_tx_dma_ack;
    wire        spi_rx_dma_req,   spi_rx_dma_ack;
    wire        atim_up_dma_req,  atim_up_dma_ack;
    wire        atim_cc1_dma_req, atim_cc1_dma_ack;
    wire        btim_dma_req,     btim_dma_ack;
    wire [7:0]  dma_req_bus;
    wire [7:0]  dma_ack_bus;

    assign dma_req_bus = {
        1'b0,             // [7] Reserved
        btim_dma_req,     // [6] BTIM Update
        atim_cc1_dma_req, // [5] ATIM CC1
        atim_up_dma_req,  // [4] ATIM Update
        spi_rx_dma_req,   // [3] SPI RX
        spi_tx_dma_req,   // [2] SPI TX
        uart_rx_dma_req,  // [1] UART RX
        uart_tx_dma_req   // [0] UART TX
    };

    assign uart_tx_dma_ack  = dma_ack_bus[0];
    assign uart_rx_dma_ack  = dma_ack_bus[1];
    assign spi_tx_dma_ack   = dma_ack_bus[2];
    assign spi_rx_dma_ack   = dma_ack_bus[3];
    assign atim_up_dma_ack  = dma_ack_bus[4];
    assign atim_cc1_dma_ack = dma_ack_bus[5];
    assign btim_dma_ack     = dma_ack_bus[6];

    // Reference reserved top-level scan_en & unused dma_ack[7] cleanly for lint
    wire unused_top_sig;
    assign unused_top_sig = scan_en ^ dma_ack_bus[7];

    // Closed-Loop Watchdog Reset Request (32 kHz -> SYSCTRL)
    wire        iwdg_rst_req;

    // GPIO Alternate Function Pinmux Interconnects
    wire [31:0] gpio_alt_out;
    wire [31:0] gpio_alt_oe;
    wire [31:0] gpio_alt_in;

    // UART Serial Wires (GPIO[3:0])
    wire        uart_tx, uart_rx, uart_rts_n, uart_cts_n;

    // SPI Split Bus Wires (GPIO[10:4])
    wire        spi_sclk_out, spi_sclk_oe, spi_sclk_in;
    wire        spi_mosi_out, spi_mosi_oe, spi_mosi_in;
    wire        spi_miso_out, spi_miso_oe, spi_miso_in;
    wire [3:0]  spi_cs_n_out;
    wire        spi_cs_oe, spi_cs_n_in;

    // ATIM Split Power/IC/Break Wires (GPIO[19:12])
    wire [3:0]  atim_ch_out, atim_ch_oe, atim_ch_in;
    wire [2:0]  atim_chn_out, atim_chn_oe;
    wire        atim_bkin_in;

    // Pinmux Output Packing (TRM Chapter 7.1)
    assign gpio_alt_out = {
        12'd0,              // [31:20] Pure GPIO
        1'b0,               // [19]    ATIM_BKIN (Input only)
        atim_chn_out[2:0],  // [18:16] ATIM_CH1N..CH3N
        atim_ch_out[3:0],   // [15:12] ATIM_CH1..CH4
        1'b0,               // [11]    Pure GPIO
        spi_cs_n_out[3:1],  // [10:8]  SPI_CS1_N..CS3_N
        spi_cs_n_out[0],    // [7]     SPI_CS0_N
        spi_miso_out,       // [6]     SPI_MISO
        spi_mosi_out,       // [5]     SPI_MOSI
        spi_sclk_out,       // [4]     SPI_SCLK
        1'b0,               // [3]     UART_CTS_N (Input only)
        uart_rts_n,         // [2]     UART_RTS_N
        1'b0,               // [1]     UART_RX (Input only)
        uart_tx             // [0]     UART_TX
    };

    assign gpio_alt_oe = {
        12'd0,              // [31:20] Pure GPIO
        1'b0,               // [19]    ATIM_BKIN
        atim_chn_oe[2:0],   // [18:16] ATIM_CH1N..CH3N
        atim_ch_oe[3:0],    // [15:12] ATIM_CH1..CH4
        1'b0,               // [11]    Pure GPIO
        {3{spi_cs_oe}},     // [10:8]  SPI_CS1_N..CS3_N
        spi_cs_oe,          // [7]     SPI_CS0_N
        spi_miso_oe,        // [6]     SPI_MISO
        spi_mosi_oe,        // [5]     SPI_MOSI
        spi_sclk_oe,        // [4]     SPI_SCLK
        1'b0,               // [3]     UART_CTS_N
        1'b1,               // [2]     UART_RTS_N
        1'b0,               // [1]     UART_RX
        1'b1                // [0]     UART_TX
    };

    // Pinmux Input Routing:
    // - UART & ATIM use synced/debounced gpio_alt_in
    // - SPI 32 MHz inputs connect directly from pad_in[7:4] for full 16M/4M speed
    assign uart_rx      = gpio_alt_in[1];
    assign uart_cts_n   = gpio_alt_in[3];

    assign spi_sclk_in  = pad_in[4];
    assign spi_mosi_in  = pad_in[5];
    assign spi_miso_in  = pad_in[6];
    assign spi_cs_n_in  = pad_in[7];

    assign atim_ch_in   = gpio_alt_in[15:12];
    assign atim_bkin_in = gpio_alt_in[19];

    //==========================================================================
    // 6. SYSTEM SUBSYSTEM: SYSCTRL (S2, 0x4002_0000)
    //==========================================================================
    sysctrl u_sysctrl (
        .clk_64m_in   (clk_64m_in),
        .lsi_clk_in   (lsi_clk_in),
        .por_rst_n    (sys_por_rst_n),
        .iwdg_rst_req (iwdg_rst_req),
        // AHB Slave S2
        .hsel         (hsel_s2),
        .haddr        (haddr_s2[11:0]),
        .htrans       (htrans_s2),
        .hwrite       (hwrite_s2),
        .hsize        (hsize_s2),
        .hwdata       (hwdata_s2),
        .hready_in    (hready_s2),
        .hrdata       (hrdata_s2),
        .hreadyout    (hreadyout_s2),
        .hresp        (hresp_s2),
        // System & Peripheral Clocks
        .hclk         (hclk),
        .pclk1        (),
        .pclk2        (),
        .pclk1_en     (pclk1_en),
        .pclk2_en     (pclk2_en),
        .gated_clks   (gated_clks),
        // System & Peripheral Resets
        .hreset_n     (hreset_n),
        .preset1_n    (),
        .preset2_n    (),
        .lsi_rst_n    (lsi_rst_n),
        .periph_rst_n (periph_rst_n),
        // System Control & Interrupt
        .boot_remap   (boot_remap),
        .arb_mode     (arb_mode),
        .sysctrl_irq  (sysctrl_irq)
    );

    //==========================================================================
    // 7. BUS FABRIC: AMBA 3 AHB-LITE 2x7 BUS MATRIX (64 MHz)
    //==========================================================================
    ahb_bus_matrix u_ahb_matrix (
        .hclk         (hclk),
        .hreset_n     (hreset_n),
        .boot_remap   (boot_remap),
        .arb_mode     (arb_mode),
        // Master M0 (CPU Core / UVM AHB BFM)
        .haddr_m0     (haddr_m0),
        .htrans_m0    (htrans_m0),
        .hwrite_m0    (hwrite_m0),
        .hsize_m0     (hsize_m0),
        .hburst_m0    (hburst_m0),
        .hprot_m0     (hprot_m0),
        .hmastlock_m0 (hmastlock_m0),
        .hwdata_m0    (hwdata_m0),
        .hrdata_m0    (hrdata_m0),
        .hready_m0    (hready_m0),
        .hresp_m0     (hresp_m0),
        // Master M1 (DMA Controller)
        .haddr_m1     (haddr_m1),
        .htrans_m1    (htrans_m1),
        .hwrite_m1    (hwrite_m1),
        .hsize_m1     (hsize_m1),
        .hburst_m1    (hburst_m1),
        .hprot_m1     (hprot_m1),
        .hmastlock_m1 (hmastlock_m1),
        .hwdata_m1    (hwdata_m1),
        .hrdata_m1    (hrdata_m1),
        .hready_m1    (hready_m1),
        .hresp_m1     (hresp_m1),
        // Slave S0: Flash Controller
        .hsel_s0      (hsel_s0),      .hready_s0    (hready_s0),
        .haddr_s0     (haddr_s0),     .htrans_s0    (htrans_s0),
        .hwrite_s0    (hwrite_s0),    .hsize_s0     (hsize_s0),
        .hburst_s0    (),             .hprot_s0     (),
        .hmastlock_s0 (),             .hwdata_s0    (hwdata_s0),
        .hrdata_s0    (hrdata_s0),    .hreadyout_s0 (hreadyout_s0),
        .hresp_s0     (hresp_s0),
        // Slave S1: On-Chip SRAM Controller
        .hsel_s1      (hsel_s1),      .hready_s1    (hready_s1),
        .haddr_s1     (haddr_s1),     .htrans_s1    (htrans_s1),
        .hwrite_s1    (hwrite_s1),    .hsize_s1     (hsize_s1),
        .hburst_s1    (),             .hprot_s1     (),
        .hmastlock_s1 (),             .hwdata_s1    (hwdata_s1),
        .hrdata_s1    (hrdata_s1),    .hreadyout_s1 (hreadyout_s1),
        .hresp_s1     (hresp_s1),
        // Slave S2: SYSCTRL
        .hsel_s2      (hsel_s2),      .hready_s2    (hready_s2),
        .haddr_s2     (haddr_s2),     .htrans_s2    (htrans_s2),
        .hwrite_s2    (hwrite_s2),    .hsize_s2     (hsize_s2),
        .hburst_s2    (),             .hprot_s2     (),
        .hmastlock_s2 (),             .hwdata_s2    (hwdata_s2),
        .hrdata_s2    (hrdata_s2),    .hreadyout_s2 (hreadyout_s2),
        .hresp_s2     (hresp_s2),
        // Slave S3: INTC
        .hsel_s3      (hsel_s3),      .hready_s3    (hready_s3),
        .haddr_s3     (haddr_s3),     .htrans_s3    (htrans_s3),
        .hwrite_s3    (hwrite_s3),    .hsize_s3     (hsize_s3),
        .hburst_s3    (),             .hprot_s3     (),
        .hmastlock_s3 (),             .hwdata_s3    (hwdata_s3),
        .hrdata_s3    (hrdata_s3),    .hreadyout_s3 (hreadyout_s3),
        .hresp_s3     (hresp_s3),
        // Slave S4: DMA CSR
        .hsel_s4      (hsel_s4),      .hready_s4    (hready_s4),
        .haddr_s4     (haddr_s4),     .htrans_s4    (htrans_s4),
        .hwrite_s4    (hwrite_s4),    .hsize_s4     (hsize_s4),
        .hburst_s4    (),             .hprot_s4     (),
        .hmastlock_s4 (),             .hwdata_s4    (hwdata_s4),
        .hrdata_s4    (hrdata_s4),    .hreadyout_s4 (hreadyout_s4),
        .hresp_s4     (hresp_s4),
        // Slave S5: APB1 Bridge
        .hsel_s5      (hsel_s5),      .hready_s5    (hready_s5),
        .haddr_s5     (haddr_s5),     .htrans_s5    (htrans_s5),
        .hwrite_s5    (hwrite_s5),    .hsize_s5     (hsize_s5),
        .hburst_s5    (),             .hprot_s5     (hprot_s5),
        .hmastlock_s5 (),             .hwdata_s5    (hwdata_s5),
        .hrdata_s5    (hrdata_s5),    .hreadyout_s5 (hreadyout_s5),
        .hresp_s5     (hresp_s5),
        // Slave S6: APB2 Bridge
        .hsel_s6      (hsel_s6),      .hready_s6    (hready_s6),
        .haddr_s6     (haddr_s6),     .htrans_s6    (htrans_s6),
        .hwrite_s6    (hwrite_s6),    .hsize_s6     (hsize_s6),
        .hburst_s6    (),             .hprot_s6     (hprot_s6),
        .hmastlock_s6 (),             .hwdata_s6    (hwdata_s6),
        .hrdata_s6    (hrdata_s6),    .hreadyout_s6 (hreadyout_s6),
        .hresp_s6     (hresp_s6)
    );

    //==========================================================================
    // 8. MEMORIES: eFLASH CONTROLLER (S0) & ON-CHIP SRAM WITH ECC (S1)
    //==========================================================================
    flash_ctrl #(
        .LINE_ADDR_W   (15),
        .SEC_LINES_W   (9),
        .WRP_LINES_W   (10),
        .INIT_HEX_FILE (FLASH_INIT_HEX)
    ) u_flash_ctrl (
        .hclk      (gated_clks[0]),
        .hreset_n  (periph_rst_n[0]),
        .hsel      (hsel_s0),
        .hready_in (hready_s0),
        .haddr     (haddr_s0),
        .htrans    (htrans_s0),
        .hwrite    (hwrite_s0),
        .hsize     (hsize_s0),
        .hwdata    (hwdata_s0),
        .hrdata    (hrdata_s0),
        .hreadyout (hreadyout_s0),
        .hresp     (hresp_s0),
        .flash_irq (flash_irq)
    );

    sram_ctrl #(
        .ADDR_W (14)
    ) u_sram_ctrl (
        .hclk      (gated_clks[1]),
        .hreset_n  (periph_rst_n[1]),
        .hsel      (hsel_s1),
        .hready_in (hready_s1),
        .haddr     (haddr_s1),
        .htrans    (htrans_s1),
        .hwrite    (hwrite_s1),
        .hsize     (hsize_s1),
        .hwdata    (hwdata_s1),
        .hrdata    (hrdata_s1),
        .hreadyout (hreadyout_s1),
        .hresp     (hresp_s1),
        .sram_irq  (sram_irq)
    );

    //==========================================================================
    // 9. SYSTEM CONTROLLERS: INTC (S3) & DMA CONTROLLER (M1 + S4)
    //==========================================================================
    intc u_intc (
        .hclk         (gated_clks[2]),
        .hreset_n     (periph_rst_n[2]),
        .hsel         (hsel_s3),
        .hready_in    (hready_s3),
        .haddr        (haddr_s3[11:0]),
        .htrans       (htrans_s3),
        .hwrite       (hwrite_s3),
        .hsize        (hsize_s3),
        .hwdata       (hwdata_s3),
        .hrdata       (hrdata_s3),
        .hreadyout    (hreadyout_s3),
        .hresp        (hresp_s3),
        .irq_in       (intc_irq_in),
        .cpu_irq      (cpu_irq_o),
        .cpu_irq_id   (cpu_irq_id_o),
        .cpu_irq_prio (cpu_irq_prio_o)
    );

    dma_ctrl u_dma_ctrl (
        .hclk        (gated_clks[3]),
        .hreset_n    (periph_rst_n[3]),
        // AHB Slave S4 (CSR Configuration)
        .hsel_s      (hsel_s4),
        .hready_in_s (hready_s4),
        .haddr_s     (haddr_s4[11:0]),
        .htrans_s    (htrans_s4),
        .hwrite_s    (hwrite_s4),
        .hsize_s     (hsize_s4),
        .hwdata_s    (hwdata_s4),
        .hrdata_s    (hrdata_s4),
        .hreadyout_s (hreadyout_s4),
        .hresp_s     (hresp_s4),
        // AHB Master M1 (Data Movement)
        .haddr_m     (haddr_m1),
        .htrans_m    (htrans_m1),
        .hwrite_m    (hwrite_m1),
        .hsize_m     (hsize_m1),
        .hburst_m    (hburst_m1),
        .hprot_m     (hprot_m1),
        .hmastlock_m (hmastlock_m1),
        .hwdata_m    (hwdata_m1),
        .hrdata_m    (hrdata_m1),
        .hready_m    (hready_m1),
        .hresp_m     (hresp_m1),
        // Peripheral Handshake & Interrupts
        .dma_req     (dma_req_bus),
        .dma_ack     (dma_ack_bus),
        .dma_irq     (dma_irq)
    );

    //==========================================================================
    // 10. APB1 SUBSYSTEM (S5: 64 MHz -> 32 MHz): ATIM [0] & SPI [1]
    //==========================================================================
    ahb_to_apb_bridge #(
        .CLK_RATIO  (2),
        .NUM_SLAVES (2)
    ) u_apb1_bridge (
        .hclk        (gated_clks[4]),
        .hreset_n    (periph_rst_n[4]),
        .pclk_en     (pclk1_en),
        // AHB Slave S5
        .hsel        (hsel_s5),
        .hready_in   (hready_s5),
        .haddr       (haddr_s5[15:0]),
        .htrans      (htrans_s5),
        .hwrite      (hwrite_s5),
        .hsize       (hsize_s5),
        .hprot       (hprot_s5),
        .hwdata      (hwdata_s5),
        .hrdata      (hrdata_s5),
        .hreadyout   (hreadyout_s5),
        .hresp       (hresp_s5),
        // APB1 Master Bus
        .psel_o      (apb1_psel),
        .penable_o   (apb1_penable),
        .pwrite_o    (apb1_pwrite),
        .paddr_o     (apb1_paddr),
        .pwdata_o    (apb1_pwdata),
        .pstrb_o     (apb1_pstrb),
        .pprot_o     (),
        // Flattened Slave Responses ({Slot1=SPI, Slot0=ATIM})
        .prdata_s_i  ({spi_prdata,  atim_prdata}),
        .pready_s_i  ({spi_pready,  atim_pready}),
        .pslverr_s_i ({spi_pslverr, atim_pslverr})
    );

    atim u_atim (
        .pclk             (gated_clks[5]),
        .preset_n         (periph_rst_n[5]),
        .psel             (apb1_psel[0]),
        .penable          (apb1_penable),
        .pwrite           (apb1_pwrite),
        .paddr            (apb1_paddr),
        .pwdata           (apb1_pwdata),
        .pstrb            (apb1_pstrb),
        .prdata           (atim_prdata),
        .pready           (atim_pready),
        .pslverr          (atim_pslverr),
        .ch_out           (atim_ch_out),
        .ch_oe            (atim_ch_oe),
        .ch_in            (atim_ch_in),
        .chn_out          (atim_chn_out),
        .chn_oe           (atim_chn_oe),
        .bkin_in          (atim_bkin_in),
        .atim_up_dma_req  (atim_up_dma_req),
        .atim_up_dma_ack  (atim_up_dma_ack),
        .atim_cc1_dma_req (atim_cc1_dma_req),
        .atim_cc1_dma_ack (atim_cc1_dma_ack),
        .atim_irq         (atim_irq)
    );

    spi u_spi (
        .pclk           (gated_clks[6]),
        .preset_n       (periph_rst_n[6]),
        .psel           (apb1_psel[1]),
        .penable        (apb1_penable),
        .pwrite         (apb1_pwrite),
        .paddr          (apb1_paddr),
        .pwdata         (apb1_pwdata),
        .pstrb          (apb1_pstrb),
        .prdata         (spi_prdata),
        .pready         (spi_pready),
        .pslverr        (spi_pslverr),
        .sclk_out       (spi_sclk_out),
        .sclk_oe        (spi_sclk_oe),
        .sclk_in        (spi_sclk_in),
        .mosi_out       (spi_mosi_out),
        .mosi_oe        (spi_mosi_oe),
        .mosi_in        (spi_mosi_in),
        .miso_out       (spi_miso_out),
        .miso_oe        (spi_miso_oe),
        .miso_in        (spi_miso_in),
        .cs_n_out       (spi_cs_n_out),
        .cs_oe          (spi_cs_oe),
        .cs_n_in        (spi_cs_n_in),
        .spi_tx_dma_req (spi_tx_dma_req),
        .spi_tx_dma_ack (spi_tx_dma_ack),
        .spi_rx_dma_req (spi_rx_dma_req),
        .spi_rx_dma_ack (spi_rx_dma_ack),
        .spi_irq        (spi_irq)
    );

    //==========================================================================
    // 11. APB2 SUBSYSTEM (S6: 64 MHz -> 16 MHz): GPIO [0], BTIM [1], IWDG [2], UART [3]
    //==========================================================================
    ahb_to_apb_bridge #(
        .CLK_RATIO  (4),
        .NUM_SLAVES (4)
    ) u_apb2_bridge (
        .hclk        (gated_clks[7]),
        .hreset_n    (periph_rst_n[7]),
        .pclk_en     (pclk2_en),
        // AHB Slave S6
        .hsel        (hsel_s6),
        .hready_in   (hready_s6),
        .haddr       (haddr_s6[15:0]),
        .htrans      (htrans_s6),
        .hwrite      (hwrite_s6),
        .hsize       (hsize_s6),
        .hprot       (hprot_s6),
        .hwdata      (hwdata_s6),
        .hrdata      (hrdata_s6),
        .hreadyout   (hreadyout_s6),
        .hresp       (hresp_s6),
        // APB2 Master Bus
        .psel_o      (apb2_psel),
        .penable_o   (apb2_penable),
        .pwrite_o    (apb2_pwrite),
        .paddr_o     (apb2_paddr),
        .pwdata_o    (apb2_pwdata),
        .pstrb_o     (apb2_pstrb),
        .pprot_o     (),
        // Flattened Slave Responses ({UART, IWDG, BTIM, GPIO})
        .prdata_s_i  ({uart_prdata,  iwdg_prdata,  btim_prdata,  gpio_prdata}),
        .pready_s_i  ({uart_pready,  iwdg_pready,  btim_pready,  gpio_pready}),
        .pslverr_s_i ({uart_pslverr, iwdg_pslverr, btim_pslverr, gpio_pslverr})
    );

    gpio u_gpio (
        .pclk     (gated_clks[8]),
        .preset_n (periph_rst_n[8]),
        .psel     (apb2_psel[0]),
        .penable  (apb2_penable),
        .pwrite   (apb2_pwrite),
        .paddr    (apb2_paddr),
        .pwdata   (apb2_pwdata),
        .pstrb    (apb2_pstrb),
        .prdata   (gpio_prdata),
        .pready   (gpio_pready),
        .pslverr  (gpio_pslverr),
        .pad_in   (pad_in),
        .pad_out  (pad_out),
        .pad_oe   (pad_oe),
        .pad_pu   (pad_pu),
        .pad_pd   (pad_pd),
        .alt_out  (gpio_alt_out),
        .alt_oe   (gpio_alt_oe),
        .alt_in   (gpio_alt_in),
        .gpio_irq (gpio_irq)
    );

    btim u_btim (
        .pclk         (gated_clks[9]),
        .preset_n     (periph_rst_n[9]),
        .psel         (apb2_psel[1]),
        .penable      (apb2_penable),
        .pwrite       (apb2_pwrite),
        .paddr        (apb2_paddr),
        .pwdata       (apb2_pwdata),
        .pstrb        (apb2_pstrb),
        .prdata       (btim_prdata),
        .pready       (btim_pready),
        .pslverr      (btim_pslverr),
        .btim_irq     (btim_irq),
        .btim_dma_req (btim_dma_req),
        .btim_dma_ack (btim_dma_ack),
        .btim_trgo    ()
    );

    iwdg u_iwdg (
        .pclk         (gated_clks[10]),
        .preset_n     (periph_rst_n[10]),
        .psel         (apb2_psel[2]),
        .penable      (apb2_penable),
        .pwrite       (apb2_pwrite),
        .paddr        (apb2_paddr),
        .pwdata       (apb2_pwdata),
        .pstrb        (apb2_pstrb),
        .prdata       (iwdg_prdata),
        .pready       (iwdg_pready),
        .pslverr      (iwdg_pslverr),
        .lsi_clk      (lsi_clk_in),
        .lsi_rst_n    (lsi_rst_n),
        .iwdg_rst_req (iwdg_rst_req),
        .iwdg_ewi_irq (iwdg_ewi_irq),
        .dbg_freeze   (dbg_freeze)
    );

    uart u_uart (
        .pclk            (gated_clks[11]),
        .preset_n        (periph_rst_n[11]),
        .psel            (apb2_psel[3]),
        .penable         (apb2_penable),
        .pwrite          (apb2_pwrite),
        .paddr           (apb2_paddr),
        .pwdata          (apb2_pwdata),
        .pstrb           (apb2_pstrb),
        .prdata          (uart_prdata),
        .pready          (uart_pready),
        .pslverr         (uart_pslverr),
        .uart_rx         (uart_rx),
        .uart_tx         (uart_tx),
        .uart_cts_n      (uart_cts_n),
        .uart_rts_n      (uart_rts_n),
        .uart_tx_dma_req (uart_tx_dma_req),
        .uart_tx_dma_ack (uart_tx_dma_ack),
        .uart_rx_dma_req (uart_rx_dma_req),
        .uart_rx_dma_ack (uart_rx_dma_ack),
        .uart_irq        (uart_irq)
    );

endmodule
