//==============================================================================
// Package : sysctrl_tb_pkg
// Path    : verif/ip_tb/sysctrl/sysctrl_tb_pkg.sv
// Project : SPARK-X1000 Mini SoC
//==============================================================================
package sysctrl_tb_pkg;
    import uvm_pkg::*;
    `include "uvm_macros.svh"
    import ahb_vip_pkg::*;

    // 1. Sideband Misc Agent (6 class files - strict dependency order)
    `include "agent/sysctrl_misc_item.sv"
    `include "agent/sysctrl_misc_config.sv"
    `include "agent/sysctrl_misc_sequencer.sv"
    `include "agent/sysctrl_misc_driver.sv"
    `include "agent/sysctrl_misc_monitor.sv"
    `include "agent/sysctrl_misc_agent.sv"

    // 2. UVM RAL Model
    `include "ral/sysctrl_reg_block.sv"

    // 3. Environment Components
    `include "env/sysctrl_env_cfg.sv"
    `include "env/sysctrl_scoreboard.sv"
    `include "env/sysctrl_coverage.sv"
    `include "env/sysctrl_vseqr.sv"
    `include "env/sysctrl_env.sv"

    // 4. Virtual Sequences & 26 UVM Tests
    `include "seq/sysctrl_vseqs.sv"
    `include "tests/sysctrl_tests.sv"
endpackage : sysctrl_tb_pkg
