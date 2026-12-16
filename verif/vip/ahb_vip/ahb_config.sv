//==============================================================================
// Class   : ahb_config
// Project : SPARK-X1000 Mini SoC
// Desc    : Configuration Object for AHB Agent (Controls Active/Passive Reuse)
//==============================================================================
class ahb_config extends uvm_object;

    virtual ahb_if             vif;
    uvm_active_passive_enum    is_active = UVM_ACTIVE;
    bit [31:0]                 base_addr = 32'h0000_0000;
    bit [31:0]                 addr_mask = 32'h0000_0FFF; // 4KB window in UT

    `uvm_object_utils_begin(ahb_config)
        `uvm_field_enum(uvm_active_passive_enum, is_active, UVM_ALL_ON)
        `uvm_field_int(base_addr, UVM_ALL_ON | UVM_HEX)
        `uvm_field_int(addr_mask, UVM_ALL_ON | UVM_HEX)
    `uvm_object_utils_end

    function new(string name = "ahb_config");
        super.new(name);
    endfunction

endclass : ahb_config

