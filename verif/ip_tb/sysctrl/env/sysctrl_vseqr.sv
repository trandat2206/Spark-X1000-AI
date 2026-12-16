//==============================================================================
// Class   : sysctrl_vseqr
// Project : SPARK-X1000 Mini SoC
//==============================================================================
class sysctrl_vseqr extends uvm_sequencer;
    `uvm_component_utils(sysctrl_vseqr)

    ahb_sequencer          ahb_sqr;
    sysctrl_misc_sequencer misc_sqr;
    sysctrl_reg_block      reg_model;
    virtual sysctrl_misc_if misc_vif; // For phase-synchronized UT corner tests

    function new(string name = "sysctrl_vseqr", uvm_component parent = null);
        super.new(name, parent);
    endfunction
endclass : sysctrl_vseqr
