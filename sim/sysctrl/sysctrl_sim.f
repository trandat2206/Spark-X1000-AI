//==============================================================================
// Filelist : sim/sysctrl/sysctrl_sim.f
// Run from : ~/DV/spark_x1000/sim/sysctrl/
//==============================================================================

// Include paths for packages
+incdir+../../verif/vip/ahb_vip
+incdir+../../verif/ip_tb/sysctrl

// 1. RTL Common Primitives (Verilog-2001)
../../rtl/common/sync_2ff.v
../../rtl/common/reset_sync.v
../../rtl/common/icg_cell.v

// 2. RTL SYSCTRL (4 Sub-modules + Top)
../../rtl/sys/sysctrl_ahb_if.v
../../rtl/sys/sysctrl_clk_gen.v
../../rtl/sys/sysctrl_rst_ctrl.v
../../rtl/sys/sysctrl_clk_mon.v
../../rtl/sys/sysctrl.v

// 3. Interfaces (MUST be compiled before packages using virtual interfaces)
../../verif/vip/ahb_vip/ahb_if.sv
../../verif/ip_tb/sysctrl/agent/sysctrl_misc_if.sv

// 4. Packages (AHB VIP first, then SYSCTRL TB)
../../verif/vip/ahb_vip/ahb_vip_pkg.sv
../../verif/ip_tb/sysctrl/sysctrl_tb_pkg.sv

// 5. SVA Module & Unit-Test Top
../../verif/ip_tb/sysctrl/env/sysctrl_sva.sv
../../verif/ip_tb/sysctrl/tb_sysctrl_top.sv
