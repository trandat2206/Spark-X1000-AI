// Common Primitives
../rtl/common/sync_2ff.v
../rtl/common/reset_sync.v
../rtl/common/icg_cell.v

// IP #1: SYSCTRL
../rtl/sys/sysctrl_ahb_if.v
../rtl/sys/sysctrl_clk_gen.v
../rtl/sys/sysctrl_rst_ctrl.v
../rtl/sys/sysctrl_clk_mon.v
../rtl/sys/sysctrl.v

// IP #2: AHB Bus Matrix
../rtl/bus/ahb_input_stage.v
../rtl/bus/ahb_decoder.v
../rtl/bus/ahb_default_slave.v
../rtl/bus/ahb_output_stage.v
../rtl/bus/ahb_bus_matrix.v

// IP #3: AHB-to-APB Synchronous Bridge (APB1 & APB2)
../rtl/bus/ahb_apb_bridge_fsm.v
../rtl/bus/apb_decoder_mux.v
../rtl/bus/ahb_to_apb_bridge.v

// IP #4: SRAM Controller (64 KB + SECDED 39-bit ECC)
../rtl/mem/sram_ecc_codec.v
../rtl/mem/sram_array_39x16k.v
../rtl/mem/sram_ahb_if.v
../rtl/mem/sram_ctrl.v

// IP #5: Flash Controller (256 KB eFlash + 64-bit Prefetch)
../rtl/mem/flash_array_64x32k.v
../rtl/mem/flash_pe_fsm.v
../rtl/mem/flash_ahb_if.v
../rtl/mem/flash_ctrl.v

// IP #6: INTC (32-Source Priority Interrupt Controller)
../rtl/sys/intc_trigger.v
../rtl/sys/intc_prio_arb.v
../rtl/sys/intc_ahb_if.v
../rtl/sys/intc.v

// IP #7: DMA Controller (4-Channel AHB Master M1 + Slave S4)
../rtl/sys/dma_ch_arbiter.v
../rtl/sys/dma_ahb_master.v
../rtl/sys/dma_ahb_slave.v
../rtl/sys/dma_ctrl.v

// IP #8: GPIO & Pinmux Controller (APB2 16 MHz, PSEL[0])
../rtl/periph/gpio_pin_core.v
../rtl/periph/gpio_irq_deb.v
../rtl/periph/gpio_apb_if.v
../rtl/periph/gpio.v

// IP #9: BTIM (32-Bit Basic Timer on APB2 16 MHz, PSEL[1])
../rtl/periph/btim_core.v
../rtl/periph/btim_apb_if.v
../rtl/periph/btim.v

// IP #10: IWDG (Independent Watchdog — APB2 16 MHz <-> LSI 32 kHz CDC)
../rtl/periph/iwdg_cdc_bridge.v
../rtl/periph/iwdg_lsi_core.v
../rtl/periph/iwdg_apb_if.v
../rtl/periph/iwdg.v

// IP #11: UART Controller (APB2 16 MHz, PSEL[3], Loopback & 16-Deep FIFOs)
../rtl/periph/uart_baud_gen.v
../rtl/periph/uart_fifo.v
../rtl/periph/uart_tx.v
../rtl/periph/uart_rx.v
../rtl/periph/uart_apb_if.v
../rtl/periph/uart.v

// IP #12: SPI Controller (APB1 32 MHz, PSEL[1], Master/Slave Mode 0-3)
../rtl/periph/spi_fifo.v
../rtl/periph/spi_master_engine.v
../rtl/periph/spi_slave_engine.v
../rtl/periph/spi_apb_if.v
../rtl/periph/spi.v

// IP #13: ATIM (Advanced-Control PWM / Motor Timer on APB1 32 MHz, PSEL[0])
../rtl/periph/atim_timebase.v
../rtl/periph/atim_cc_unit.v
../rtl/periph/atim_dtg_break.v
../rtl/periph/atim_apb_if.v
../rtl/periph/atim.v

// Top-Level SoC Integration (All 13 IPs)
../rtl/top/spark_x1000_top.v
