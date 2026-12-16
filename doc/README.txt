SPARK-X1000 Mini SoC — COMPLETE Documentation & Register Map Package (v1.1 — 13/13 IPs)
========================================================================================
Total Coverage: 13/13 Core IPs + Full-Chip SoC TRM + 148 CSRs / 400 Detailed Bit-Fields

Folder Structure:
  doc/00_soc_top/
    - spark_x1000_soc_trm_v1.0.pdf             : Full-Chip SoC TRM (14 Chapters, 19 pages)
    - spark_x1000_soc_block_diagram.drawio     : Editable Draw.io Full-Chip Architecture

  doc/01_ip_specs/ (All 13 Latest De-duplicated IP Specifications)
    - 01_spark_x1000_sysctrl_spec_v1.1.pdf     : IP #1  SYSCTRL
    - 02_spark_x1000_ahb_matrix_spec_v1.1.pdf  : IP #2  AHB Bus Matrix (Pure Fabric, 0 CSR)
    - 03_spark_x1000_ahb_to_apb_bridge_spec_v1.0.pdf : IP #3  AHB-to-APB Bridges (Pure Fabric, 0 CSR)
    - 04_spark_x1000_sram_ctrl_spec_v1.0.pdf   : IP #4  SRAM Controller (SECDED ECC)
    - 05_spark_x1000_flash_ctrl_spec_v1.0.pdf  : IP #5  Flash Controller (256 KB eFlash)
    - 06_spark_x1000_intc_spec_v1.0.pdf        : IP #6  INTC (32-Source Priority & Nesting)
    - 07_spark_x1000_dma_ctrl_spec_v1.0.pdf    : IP #7  DMA Controller (4-Ch Burst & Circular)
    - 08_spark_x1000_gpio_spec_v1.0.pdf        : IP #8  GPIO & Pinmux (32-Bit + Debounce)
    - 09_spark_x1000_btim_spec_v1.0.pdf        : IP #9  BTIM (32-Bit Basic Timer)
    - 10_spark_x1000_iwdg_spec_v1.0.pdf        : IP #10 IWDG (Dual-Clock 16M<->32k CDC)
    - 11_spark_x1000_uart_spec_v1.0.pdf        : IP #11 UART (Fractional Baud + Loopback)
    - 12_spark_x1000_spi_spec_v1.0.pdf         : IP #12 SPI (Master/Slave + Loopback)
    - 13_spark_x1000_atim_spec_v1.0.pdf        : IP #13 ATIM (PWM + Dead-Time + Break)

  doc/02_verif_docs/
    - spark_x1000_sysctrl_ut_verif_env_v1.2.pdf: UVM 1.2 + RAL Vertical Reuse Golden Template

  doc/03_register_maps_xlsx/ (3 Tabs per IP: Overview+Chart, Detailed Field Map, 32-Bit Layout)
    - 00_spark_x1000_master_register_index.xlsx: Master 13-IP Index (148 CSRs, 400 Fields)
    - spark_x1000_regmap_01_sysctrl.xlsx       (14 CSRs, 33 Fields)
    - spark_x1000_regmap_04_sram_ctrl.xlsx     ( 9 CSRs, 21 Fields)
    - spark_x1000_regmap_05_flash_ctrl.xlsx    ( 9 CSRs, 25 Fields)
    - spark_x1000_regmap_06_intc.xlsx          (14 CSRs, 22 Fields)
    - spark_x1000_regmap_07_dma_ctrl.xlsx      (32 CSRs, 84 Fields)
    - spark_x1000_regmap_08_gpio.xlsx          (17 CSRs, 17 Fields)
    - spark_x1000_regmap_09_btim.xlsx          (10 CSRs, 19 Fields)
    - spark_x1000_regmap_10_iwdg.xlsx          ( 8 CSRs, 16 Fields)
    - spark_x1000_regmap_11_uart.xlsx          (10 CSRs, 52 Fields)
    - spark_x1000_regmap_12_spi.xlsx           ( 8 CSRs, 39 Fields)
    - spark_x1000_regmap_13_atim.xlsx          (17 CSRs, 72 Fields)
