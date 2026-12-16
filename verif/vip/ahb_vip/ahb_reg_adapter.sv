//==============================================================================
// Class   : ahb_reg_adapter
// Project : SPARK-X1000 Mini SoC
// Desc    : UVM RAL Adapter bridging uvm_reg_bus_op <-> ahb_seq_item
//==============================================================================
class ahb_reg_adapter extends uvm_reg_adapter;

    `uvm_object_utils(ahb_reg_adapter)

    function new(string name = "ahb_reg_adapter");
        super.new(name);
        supports_byte_enable = 0; // SYSCTRL CSRs require 32-bit word accesses
        provides_responses   = 0; // Driver updates req.rdata & req.resp in-place
    endfunction

    virtual function uvm_sequence_item reg2bus(const ref uvm_reg_bus_op rw);
        ahb_seq_item tr = ahb_seq_item::type_id::create("ral_ahb_tr");
        tr.addr         = rw.addr[31:0];
        tr.write        = (rw.kind == UVM_WRITE);
        tr.wdata        = rw.data[31:0];
        tr.size         = AHB_SIZE_32;
        tr.trans        = AHB_NONSEQ;
        tr.burst        = 3'b000;
        tr.idle_cycles  = 0;
        tr.busy_cycles  = 0;
        tr.stall_cycles = 0;
        tr.is_pipelined = 1'b0;
        return tr;
    endfunction

    virtual function void bus2reg(uvm_sequence_item bus_item, ref uvm_reg_bus_op rw);
        ahb_seq_item tr;
        if (!$cast(tr, bus_item)) begin
            `uvm_fatal("CAST_ERR", "bus_item is not of type ahb_seq_item")
        end
        rw.kind   = tr.write ? UVM_WRITE : UVM_READ;
        rw.addr   = tr.addr;
        rw.data   = tr.write ? tr.wdata : tr.rdata;
        rw.status = tr.resp ? UVM_NOT_OK : UVM_IS_OK;
    endfunction

endclass : ahb_reg_adapter
