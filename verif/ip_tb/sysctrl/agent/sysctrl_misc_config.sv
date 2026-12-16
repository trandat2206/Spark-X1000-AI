//==============================================================================
// Classes : sysctrl_misc_config, sequencer, driver, monitor, agent
// Project : SPARK-X1000 Mini SoC
//==============================================================================
class sysctrl_misc_config extends uvm_object;
    virtual sysctrl_misc_if vif;
    uvm_active_passive_enum is_active = UVM_ACTIVE;

    `uvm_object_utils_begin(sysctrl_misc_config)
        `uvm_field_enum(uvm_active_passive_enum, is_active, UVM_ALL_ON)
    `uvm_object_utils_end

    function new(string name = "sysctrl_misc_config");
        super.new(name);
    endfunction
endclass : sysctrl_misc_config
