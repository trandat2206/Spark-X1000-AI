//==============================================================================
// Class   : sysctrl_env_cfg
// Project : SPARK-X1000 Mini SoC
// Desc    : Master Config Object (Controls UT Active vs ST Passive Reuse)
//==============================================================================
class sysctrl_env_cfg extends uvm_object;

    ahb_config          ahb_cfg;
    sysctrl_misc_config misc_cfg;

    bit has_scoreboard    = 1'b1;
    bit has_coverage      = 1'b1;
    bit has_ral           = 1'b1; // Set 1 in UT; set 0 in ST (soc_env owns soc_reg_block)

    `uvm_object_utils_begin(sysctrl_env_cfg)
        `uvm_field_int(has_scoreboard, UVM_ALL_ON)
        `uvm_field_int(has_coverage,   UVM_ALL_ON)
        `uvm_field_int(has_ral,        UVM_ALL_ON)
    `uvm_object_utils_end

    function new(string name = "sysctrl_env_cfg");
        super.new(name);
        ahb_cfg  = ahb_config::type_id::create("ahb_cfg");
        misc_cfg = sysctrl_misc_config::type_id::create("misc_cfg");
    endfunction

endclass : sysctrl_env_cfg
