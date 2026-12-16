//==============================================================================
// Module  : ahb_bus_matrix
// Project : SPARK-X1000 Mini SoC (IP #2: AHB Bus Matrix)
// Desc    : True Multi-Layer AMBA 3 AHB-Lite Bus Matrix (64 MHz)
//           2 Masters (M0: CPU, M1: DMA) x 7 Slaves (S0..S6) + 2x Default Slave
//           S0: Flash Ctrl | S1: SRAM Ctrl | S2: SYSCTRL | S3: INTC
//           S4: DMA CSR    | S5: APB1 Br   | S6: APB2 Br
//==============================================================================
`timescale 1ns/1ps

module ahb_bus_matrix (
    input  wire        hclk,
    input  wire        hreset_n,

    // System Control Inputs from SYSCTRL
    input  wire        boot_remap,
    input  wire [1:0]  arb_mode,

    //--------------------------------------------------------------------------
    // Master 0 Port (CPU Core: BFM / RISC-V)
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
    // Master 1 Port (DMA Controller Master)
    //--------------------------------------------------------------------------
    input  wire [31:0] haddr_m1,
    input  wire [1:0]  htrans_m1,
    input  wire        hwrite_m1,
    input  wire [2:0]  hsize_m1,
    input  wire [2:0]  hburst_m1,
    input  wire [3:0]  hprot_m1,
    input  wire        hmastlock_m1,
    input  wire [31:0] hwdata_m1,
    output wire [31:0] hrdata_m1,
    output wire        hready_m1,
    output wire        hresp_m1,

    //--------------------------------------------------------------------------
    // Slave 0 Port (Flash Controller: 0x0800_0000 / 0x0000_0000 / 0x4002_3000)
    //--------------------------------------------------------------------------
    output wire        hsel_s0,
    output wire        hready_s0,
    output wire [31:0] haddr_s0,
    output wire [1:0]  htrans_s0,
    output wire        hwrite_s0,
    output wire [2:0]  hsize_s0,
    output wire [2:0]  hburst_s0,
    output wire [3:0]  hprot_s0,
    output wire        hmastlock_s0,
    output wire [31:0] hwdata_s0,
    input  wire [31:0] hrdata_s0,
    input  wire        hreadyout_s0,
    input  wire        hresp_s0,

    //--------------------------------------------------------------------------
    // Slave 1 Port (SRAM Controller: 0x2000_0000 / 0x0000_0000 / 0x4002_4000)
    //--------------------------------------------------------------------------
    output wire        hsel_s1,
    output wire        hready_s1,
    output wire [31:0] haddr_s1,
    output wire [1:0]  htrans_s1,
    output wire        hwrite_s1,
    output wire [2:0]  hsize_s1,
    output wire [2:0]  hburst_s1,
    output wire [3:0]  hprot_s1,
    output wire        hmastlock_s1,
    output wire [31:0] hwdata_s1,
    input  wire [31:0] hrdata_s1,
    input  wire        hreadyout_s1,
    input  wire        hresp_s1,

    //--------------------------------------------------------------------------
    // Slave 2 Port (SYSCTRL: 0x4002_0000)
    //--------------------------------------------------------------------------
    output wire        hsel_s2,
    output wire        hready_s2,
    output wire [31:0] haddr_s2,
    output wire [1:0]  htrans_s2,
    output wire        hwrite_s2,
    output wire [2:0]  hsize_s2,
    output wire [2:0]  hburst_s2,
    output wire [3:0]  hprot_s2,
    output wire        hmastlock_s2,
    output wire [31:0] hwdata_s2,
    input  wire [31:0] hrdata_s2,
    input  wire        hreadyout_s2,
    input  wire        hresp_s2,

    //--------------------------------------------------------------------------
    // Slave 3 Port (INTC: 0x4002_1000)
    //--------------------------------------------------------------------------
    output wire        hsel_s3,
    output wire        hready_s3,
    output wire [31:0] haddr_s3,
    output wire [1:0]  htrans_s3,
    output wire        hwrite_s3,
    output wire [2:0]  hsize_s3,
    output wire [2:0]  hburst_s3,
    output wire [3:0]  hprot_s3,
    output wire        hmastlock_s3,
    output wire [31:0] hwdata_s3,
    input  wire [31:0] hrdata_s3,
    input  wire        hreadyout_s3,
    input  wire        hresp_s3,

    //--------------------------------------------------------------------------
    // Slave 4 Port (DMA CSR: 0x4002_2000)
    //--------------------------------------------------------------------------
    output wire        hsel_s4,
    output wire        hready_s4,
    output wire [31:0] haddr_s4,
    output wire [1:0]  htrans_s4,
    output wire        hwrite_s4,
    output wire [2:0]  hsize_s4,
    output wire [2:0]  hburst_s4,
    output wire [3:0]  hprot_s4,
    output wire        hmastlock_s4,
    output wire [31:0] hwdata_s4,
    input  wire [31:0] hrdata_s4,
    input  wire        hreadyout_s4,
    input  wire        hresp_s4,

    //--------------------------------------------------------------------------
    // Slave 5 Port (AHB-to-APB1 Bridge: 0x4001_0000 - 0x4001_FFFF)
    //--------------------------------------------------------------------------
    output wire        hsel_s5,
    output wire        hready_s5,
    output wire [31:0] haddr_s5,
    output wire [1:0]  htrans_s5,
    output wire        hwrite_s5,
    output wire [2:0]  hsize_s5,
    output wire [2:0]  hburst_s5,
    output wire [3:0]  hprot_s5,
    output wire        hmastlock_s5,
    output wire [31:0] hwdata_s5,
    input  wire [31:0] hrdata_s5,
    input  wire        hreadyout_s5,
    input  wire        hresp_s5,

    //--------------------------------------------------------------------------
    // Slave 6 Port (AHB-to-APB2 Bridge: 0x4000_0000 - 0x4000_FFFF)
    //--------------------------------------------------------------------------
    output wire        hsel_s6,
    output wire        hready_s6,
    output wire [31:0] haddr_s6,
    output wire [1:0]  htrans_s6,
    output wire        hwrite_s6,
    output wire [2:0]  hsize_s6,
    output wire [2:0]  hburst_s6,
    output wire [3:0]  hprot_s6,
    output wire        hmastlock_s6,
    output wire [31:0] hwdata_s6,
    input  wire [31:0] hrdata_s6,
    input  wire        hreadyout_s6,
    input  wire        hresp_s6
);

    //--------------------------------------------------------------------------
    // Internal Interconnect Wires: Master 0 & Master 1 Pipelines
    //--------------------------------------------------------------------------
    wire        m0_pend_valid, m0_req_valid, m0_addr_accept;
    wire [31:0] m0_addr;
    wire [1:0]  m0_trans;
    wire        m0_write, m0_mastlock;
    wire [2:0]  m0_size, m0_burst;
    wire [3:0]  m0_prot;
    wire [6:0]  m0_sel_s, m0_accept_s;
    wire        m0_sel_def, m0_accept_def;
    wire [31:0] m0_data_hrdata, m0_hrdata_def;
    wire        m0_data_hready, m0_data_hresp;
    wire        m0_hreadyout_def, m0_hresp_def;

    wire        m1_pend_valid, m1_req_valid, m1_addr_accept;
    wire [31:0] m1_addr;
    wire [1:0]  m1_trans;
    wire        m1_write, m1_mastlock;
    wire [2:0]  m1_size, m1_burst;
    wire [3:0]  m1_prot;
    wire [6:0]  m1_sel_s, m1_accept_s;
    wire        m1_sel_def, m1_accept_def;
    wire [31:0] m1_data_hrdata, m1_hrdata_def;
    wire        m1_data_hready, m1_data_hresp;
    wire        m1_hreadyout_def, m1_hresp_def;

    //--------------------------------------------------------------------------
    // 1. Two Input Stages (1-Deep Holding Registers)
    //--------------------------------------------------------------------------
    ahb_input_stage u_in_m0 (
        .hclk          (hclk),
        .hreset_n      (hreset_n),
        .haddr_m       (haddr_m0),
        .htrans_m      (htrans_m0),
        .hwrite_m      (hwrite_m0),
        .hsize_m       (hsize_m0),
        .hburst_m      (hburst_m0),
        .hprot_m       (hprot_m0),
        .hmastlock_m   (hmastlock_m0),
        .hrdata_m      (hrdata_m0),
        .hready_m      (hready_m0),
        .hresp_m       (hresp_m0),
        .data_hrdata_i (m0_data_hrdata),
        .data_hready_i (m0_data_hready),
        .data_hresp_i  (m0_data_hresp),
        .addr_accept_i (m0_addr_accept),
        .pend_valid_o  (m0_pend_valid),
        .req_valid_o   (m0_req_valid),
        .addr_o        (m0_addr),
        .trans_o       (m0_trans),
        .write_o       (m0_write),
        .size_o        (m0_size),
        .burst_o       (m0_burst),
        .prot_o        (m0_prot),
        .mastlock_o    (m0_mastlock)
    );

    ahb_input_stage u_in_m1 (
        .hclk          (hclk),
        .hreset_n      (hreset_n),
        .haddr_m       (haddr_m1),
        .htrans_m      (htrans_m1),
        .hwrite_m      (hwrite_m1),
        .hsize_m       (hsize_m1),
        .hburst_m      (hburst_m1),
        .hprot_m       (hprot_m1),
        .hmastlock_m   (hmastlock_m1),
        .hrdata_m      (hrdata_m1),
        .hready_m      (hready_m1),
        .hresp_m       (hresp_m1),
        .data_hrdata_i (m1_data_hrdata),
        .data_hready_i (m1_data_hready),
        .data_hresp_i  (m1_data_hresp),
        .addr_accept_i (m1_addr_accept),
        .pend_valid_o  (m1_pend_valid),
        .req_valid_o   (m1_req_valid),
        .addr_o        (m1_addr),
        .trans_o       (m1_trans),
        .write_o       (m1_write),
        .size_o        (m1_size),
        .burst_o       (m1_burst),
        .prot_o        (m1_prot),
        .mastlock_o    (m1_mastlock)
    );

    //--------------------------------------------------------------------------
    // 2. Two Decoders & Two Per-Master Default Slaves
    //--------------------------------------------------------------------------
    ahb_decoder u_dec_m0 (
        .hclk            (hclk),
        .hreset_n        (hreset_n),
        .boot_remap      (boot_remap),
        .pend_valid_i    (m0_pend_valid),
        .req_valid_i     (m0_req_valid),
        .addr_i          (m0_addr),
        .sel_s_o         (m0_sel_s),
        .sel_def_o       (m0_sel_def),
        .accept_s_i      (m0_accept_s),
        .accept_def_i    (m0_accept_def),
        .addr_accept_o   (m0_addr_accept),
        .hrdata_s0_i     (hrdata_s0),    .hreadyout_s0_i  (hreadyout_s0),  .hresp_s0_i  (hresp_s0),
        .hrdata_s1_i     (hrdata_s1),    .hreadyout_s1_i  (hreadyout_s1),  .hresp_s1_i  (hresp_s1),
        .hrdata_s2_i     (hrdata_s2),    .hreadyout_s2_i  (hreadyout_s2),  .hresp_s2_i  (hresp_s2),
        .hrdata_s3_i     (hrdata_s3),    .hreadyout_s3_i  (hreadyout_s3),  .hresp_s3_i  (hresp_s3),
        .hrdata_s4_i     (hrdata_s4),    .hreadyout_s4_i  (hreadyout_s4),  .hresp_s4_i  (hresp_s4),
        .hrdata_s5_i     (hrdata_s5),    .hreadyout_s5_i  (hreadyout_s5),  .hresp_s5_i  (hresp_s5),
        .hrdata_s6_i     (hrdata_s6),    .hreadyout_s6_i  (hreadyout_s6),  .hresp_s6_i  (hresp_s6),
        .hrdata_def_i    (m0_hrdata_def),.hreadyout_def_i (m0_hreadyout_def),.hresp_def_i(m0_hresp_def),
        .data_hrdata_o   (m0_data_hrdata),
        .data_hready_o   (m0_data_hready),
        .data_hresp_o    (m0_data_hresp)
    );

    ahb_default_slave u_def_m0 (
        .hclk      (hclk),
        .hreset_n  (hreset_n),
        .hsel      (m0_sel_def),
        .htrans    (m0_trans),
        .hrdata    (m0_hrdata_def),
        .hreadyout (m0_hreadyout_def),
        .hresp     (m0_hresp_def),
        .accept_o  (m0_accept_def)
    );

    ahb_decoder u_dec_m1 (
        .hclk            (hclk),
        .hreset_n        (hreset_n),
        .boot_remap      (boot_remap),
        .pend_valid_i    (m1_pend_valid),
        .req_valid_i     (m1_req_valid),
        .addr_i          (m1_addr),
        .sel_s_o         (m1_sel_s),
        .sel_def_o       (m1_sel_def),
        .accept_s_i      (m1_accept_s),
        .accept_def_i    (m1_accept_def),
        .addr_accept_o   (m1_addr_accept),
        .hrdata_s0_i     (hrdata_s0),    .hreadyout_s0_i  (hreadyout_s0),  .hresp_s0_i  (hresp_s0),
        .hrdata_s1_i     (hrdata_s1),    .hreadyout_s1_i  (hreadyout_s1),  .hresp_s1_i  (hresp_s1),
        .hrdata_s2_i     (hrdata_s2),    .hreadyout_s2_i  (hreadyout_s2),  .hresp_s2_i  (hresp_s2),
        .hrdata_s3_i     (hrdata_s3),    .hreadyout_s3_i  (hreadyout_s3),  .hresp_s3_i  (hresp_s3),
        .hrdata_s4_i     (hrdata_s4),    .hreadyout_s4_i  (hreadyout_s4),  .hresp_s4_i  (hresp_s4),
        .hrdata_s5_i     (hrdata_s5),    .hreadyout_s5_i  (hreadyout_s5),  .hresp_s5_i  (hresp_s5),
        .hrdata_s6_i     (hrdata_s6),    .hreadyout_s6_i  (hreadyout_s6),  .hresp_s6_i  (hresp_s6),
        .hrdata_def_i    (m1_hrdata_def),.hreadyout_def_i (m1_hreadyout_def),.hresp_def_i(m1_hresp_def),
        .data_hrdata_o   (m1_data_hrdata),
        .data_hready_o   (m1_data_hready),
        .data_hresp_o    (m1_data_hresp)
    );

    ahb_default_slave u_def_m1 (
        .hclk      (hclk),
        .hreset_n  (hreset_n),
        .hsel      (m1_sel_def),
        .htrans    (m1_trans),
        .hrdata    (m1_hrdata_def),
        .hreadyout (m1_hreadyout_def),
        .hresp     (m1_hresp_def),
        .accept_o  (m1_accept_def)
    );

    //--------------------------------------------------------------------------
    // 3. Seven Output Stages (u_out_s0 .. u_out_s6)
    //--------------------------------------------------------------------------
    ahb_output_stage u_out_s0 (
        .hclk         (hclk),         .hreset_n     (hreset_n),     .arb_mode     (arb_mode),
        .req_m0       (m0_sel_s[0]),  .haddr_m0     (m0_addr),      .htrans_m0    (m0_trans),
        .hwrite_m0    (m0_write),     .hsize_m0     (m0_size),      .hburst_m0    (m0_burst),
        .hprot_m0     (m0_prot),      .hmastlock_m0 (m0_mastlock),  .hwdata_m0    (hwdata_m0),
        .req_m1       (m1_sel_s[0]),  .haddr_m1     (m1_addr),      .htrans_m1    (m1_trans),
        .hwrite_m1    (m1_write),     .hsize_m1     (m1_size),      .hburst_m1    (m1_burst),
        .hprot_m1     (m1_prot),      .hmastlock_m1 (m1_mastlock),  .hwdata_m1    (hwdata_m1),
        .accept_m0_o  (m0_accept_s[0]), .accept_m1_o(m1_accept_s[0]),
        .hsel_s       (hsel_s0),      .hready_s     (hready_s0),    .haddr_s      (haddr_s0),
        .htrans_s     (htrans_s0),    .hwrite_s     (hwrite_s0),    .hsize_s      (hsize_s0),
        .hburst_s     (hburst_s0),    .hprot_s      (hprot_s0),     .hmastlock_s  (hmastlock_s0),
        .hwdata_s     (hwdata_s0),    .hreadyout_s  (hreadyout_s0), .hresp_s      (hresp_s0)
    );

    ahb_output_stage u_out_s1 (
        .hclk         (hclk),         .hreset_n     (hreset_n),     .arb_mode     (arb_mode),
        .req_m0       (m0_sel_s[1]),  .haddr_m0     (m0_addr),      .htrans_m0    (m0_trans),
        .hwrite_m0    (m0_write),     .hsize_m0     (m0_size),      .hburst_m0    (m0_burst),
        .hprot_m0     (m0_prot),      .hmastlock_m0 (m0_mastlock),  .hwdata_m0    (hwdata_m0),
        .req_m1       (m1_sel_s[1]),  .haddr_m1     (m1_addr),      .htrans_m1    (m1_trans),
        .hwrite_m1    (m1_write),     .hsize_m1     (m1_size),      .hburst_m1    (m1_burst),
        .hprot_m1     (m1_prot),      .hmastlock_m1 (m1_mastlock),  .hwdata_m1    (hwdata_m1),
        .accept_m0_o  (m0_accept_s[1]), .accept_m1_o(m1_accept_s[1]),
        .hsel_s       (hsel_s1),      .hready_s     (hready_s1),    .haddr_s      (haddr_s1),
        .htrans_s     (htrans_s1),    .hwrite_s     (hwrite_s1),    .hsize_s      (hsize_s1),
        .hburst_s     (hburst_s1),    .hprot_s      (hprot_s1),     .hmastlock_s  (hmastlock_s1),
        .hwdata_s     (hwdata_s1),    .hreadyout_s  (hreadyout_s1), .hresp_s      (hresp_s1)
    );

    ahb_output_stage u_out_s2 (
        .hclk         (hclk),         .hreset_n     (hreset_n),     .arb_mode     (arb_mode),
        .req_m0       (m0_sel_s[2]),  .haddr_m0     (m0_addr),      .htrans_m0    (m0_trans),
        .hwrite_m0    (m0_write),     .hsize_m0     (m0_size),      .hburst_m0    (m0_burst),
        .hprot_m0     (m0_prot),      .hmastlock_m0 (m0_mastlock),  .hwdata_m0    (hwdata_m0),
        .req_m1       (m1_sel_s[2]),  .haddr_m1     (m1_addr),      .htrans_m1    (m1_trans),
        .hwrite_m1    (m1_write),     .hsize_m1     (m1_size),      .hburst_m1    (m1_burst),
        .hprot_m1     (m1_prot),      .hmastlock_m1 (m1_mastlock),  .hwdata_m1    (hwdata_m1),
        .accept_m0_o  (m0_accept_s[2]), .accept_m1_o(m1_accept_s[2]),
        .hsel_s       (hsel_s2),      .hready_s     (hready_s2),    .haddr_s      (haddr_s2),
        .htrans_s     (htrans_s2),    .hwrite_s     (hwrite_s2),    .hsize_s      (hsize_s2),
        .hburst_s     (hburst_s2),    .hprot_s      (hprot_s2),     .hmastlock_s  (hmastlock_s2),
        .hwdata_s     (hwdata_s2),    .hreadyout_s  (hreadyout_s2), .hresp_s      (hresp_s2)
    );

    ahb_output_stage u_out_s3 (
        .hclk         (hclk),         .hreset_n     (hreset_n),     .arb_mode     (arb_mode),
        .req_m0       (m0_sel_s[3]),  .haddr_m0     (m0_addr),      .htrans_m0    (m0_trans),
        .hwrite_m0    (m0_write),     .hsize_m0     (m0_size),      .hburst_m0    (m0_burst),
        .hprot_m0     (m0_prot),      .hmastlock_m0 (m0_mastlock),  .hwdata_m0    (hwdata_m0),
        .req_m1       (m1_sel_s[3]),  .haddr_m1     (m1_addr),      .htrans_m1    (m1_trans),
        .hwrite_m1    (m1_write),     .hsize_m1     (m1_size),      .hburst_m1    (m1_burst),
        .hprot_m1     (m1_prot),      .hmastlock_m1 (m1_mastlock),  .hwdata_m1    (hwdata_m1),
        .accept_m0_o  (m0_accept_s[3]), .accept_m1_o(m1_accept_s[3]),
        .hsel_s       (hsel_s3),      .hready_s     (hready_s3),    .haddr_s      (haddr_s3),
        .htrans_s     (htrans_s3),    .hwrite_s     (hwrite_s3),    .hsize_s      (hsize_s3),
        .hburst_s     (hburst_s3),    .hprot_s      (hprot_s3),     .hmastlock_s  (hmastlock_s3),
        .hwdata_s     (hwdata_s3),    .hreadyout_s  (hreadyout_s3), .hresp_s      (hresp_s3)
    );

    ahb_output_stage u_out_s4 (
        .hclk         (hclk),         .hreset_n     (hreset_n),     .arb_mode     (arb_mode),
        .req_m0       (m0_sel_s[4]),  .haddr_m0     (m0_addr),      .htrans_m0    (m0_trans),
        .hwrite_m0    (m0_write),     .hsize_m0     (m0_size),      .hburst_m0    (m0_burst),
        .hprot_m0     (m0_prot),      .hmastlock_m0 (m0_mastlock),  .hwdata_m0    (hwdata_m0),
        .req_m1       (m1_sel_s[4]),  .haddr_m1     (m1_addr),      .htrans_m1    (m1_trans),
        .hwrite_m1    (m1_write),     .hsize_m1     (m1_size),      .hburst_m1    (m1_burst),
        .hprot_m1     (m1_prot),      .hmastlock_m1 (m1_mastlock),  .hwdata_m1    (hwdata_m1),
        .accept_m0_o  (m0_accept_s[4]), .accept_m1_o(m1_accept_s[4]),
        .hsel_s       (hsel_s4),      .hready_s     (hready_s4),    .haddr_s      (haddr_s4),
        .htrans_s     (htrans_s4),    .hwrite_s     (hwrite_s4),    .hsize_s      (hsize_s4),
        .hburst_s     (hburst_s4),    .hprot_s      (hprot_s4),     .hmastlock_s  (hmastlock_s4),
        .hwdata_s     (hwdata_s4),    .hreadyout_s  (hreadyout_s4), .hresp_s      (hresp_s4)
    );

    ahb_output_stage u_out_s5 (
        .hclk         (hclk),         .hreset_n     (hreset_n),     .arb_mode     (arb_mode),
        .req_m0       (m0_sel_s[5]),  .haddr_m0     (m0_addr),      .htrans_m0    (m0_trans),
        .hwrite_m0    (m0_write),     .hsize_m0     (m0_size),      .hburst_m0    (m0_burst),
        .hprot_m0     (m0_prot),      .hmastlock_m0 (m0_mastlock),  .hwdata_m0    (hwdata_m0),
        .req_m1       (m1_sel_s[5]),  .haddr_m1     (m1_addr),      .htrans_m1    (m1_trans),
        .hwrite_m1    (m1_write),     .hsize_m1     (m1_size),      .hburst_m1    (m1_burst),
        .hprot_m1     (m1_prot),      .hmastlock_m1 (m1_mastlock),  .hwdata_m1    (hwdata_m1),
        .accept_m0_o  (m0_accept_s[5]), .accept_m1_o(m1_accept_s[5]),
        .hsel_s       (hsel_s5),      .hready_s     (hready_s5),    .haddr_s      (haddr_s5),
        .htrans_s     (htrans_s5),    .hwrite_s     (hwrite_s5),    .hsize_s      (hsize_s5),
        .hburst_s     (hburst_s5),    .hprot_s      (hprot_s5),     .hmastlock_s  (hmastlock_s5),
        .hwdata_s     (hwdata_s5),    .hreadyout_s  (hreadyout_s5), .hresp_s      (hresp_s5)
    );

    ahb_output_stage u_out_s6 (
        .hclk         (hclk),         .hreset_n     (hreset_n),     .arb_mode     (arb_mode),
        .req_m0       (m0_sel_s[6]),  .haddr_m0     (m0_addr),      .htrans_m0    (m0_trans),
        .hwrite_m0    (m0_write),     .hsize_m0     (m0_size),      .hburst_m0    (m0_burst),
        .hprot_m0     (m0_prot),      .hmastlock_m0 (m0_mastlock),  .hwdata_m0    (hwdata_m0),
        .req_m1       (m1_sel_s[6]),  .haddr_m1     (m1_addr),      .htrans_m1    (m1_trans),
        .hwrite_m1    (m1_write),     .hsize_m1     (m1_size),      .hburst_m1    (m1_burst),
        .hprot_m1     (m1_prot),      .hmastlock_m1 (m1_mastlock),  .hwdata_m1    (hwdata_m1),
        .accept_m0_o  (m0_accept_s[6]), .accept_m1_o(m1_accept_s[6]),
        .hsel_s       (hsel_s6),      .hready_s     (hready_s6),    .haddr_s      (haddr_s6),
        .htrans_s     (htrans_s6),    .hwrite_s     (hwrite_s6),    .hsize_s      (hsize_s6),
        .hburst_s     (hburst_s6),    .hprot_s      (hprot_s6),     .hmastlock_s  (hmastlock_s6),
        .hwdata_s     (hwdata_s6),    .hreadyout_s  (hreadyout_s6), .hresp_s      (hresp_s6)
    );

endmodule
