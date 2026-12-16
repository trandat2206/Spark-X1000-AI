class sysctrl_misc_sequencer extends uvm_sequencer #(sysctrl_misc_item);
    `uvm_component_utils(sysctrl_misc_sequencer)
    
    function new(string name = "sysctrl_misc_sequencer", uvm_component parent = null);
        super.new(name, parent);
    endfunction
endclass : sysctrl_misc_sequencer
