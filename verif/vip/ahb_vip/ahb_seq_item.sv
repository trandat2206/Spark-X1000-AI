//==============================================================================
// Class   : ahb_seq_item
// Project : SPARK-X1000 Mini SoC
// Desc    : AHB-Lite Sequence Item (supports RAL, single, pipelined, & error)
//==============================================================================
typedef enum bit [1:0] {
    AHB_IDLE   = 2'b00,
    AHB_BUSY   = 2'b01,
    AHB_NONSEQ = 2'b10,
    AHB_SEQ    = 2'b11
} ahb_trans_e;

typedef enum bit [2:0] {
    AHB_SIZE_8   = 3'b000,
    AHB_SIZE_16  = 3'b001,
    AHB_SIZE_32  = 3'b010,
    AHB_SIZE_64  = 3'b011
} ahb_size_e;

class ahb_seq_item extends uvm_sequence_item;

    // Transaction fields (Stimulus + Monitored)
    rand bit [31:0]  addr;
    rand bit [31:0]  wdata;
    rand bit         write;          // 1 = Write, 0 = Read
    rand ahb_size_e  size;
    rand ahb_trans_e trans;
    rand bit [2:0]   burst;

    // Driver timing / stress knobs
    rand int unsigned idle_cycles;   // IDLE bubbles inserted BEFORE Address Phase
    rand int unsigned busy_cycles;   // BUSY cycles inserted BEFORE Address Phase
    rand int unsigned stall_cycles;  // External hready_in=0 stall cycles (TC_SYS_020)
    rand bit          is_pipelined;  // 1 = release sequencer at end of Addr Phase (0-bubble B2B)
    rand bit          abort_on_err;  // 1 = drive IDLE on Error Cycle 2 (AMBA 3 error abort)

    // Response fields (filled by Driver & Monitor)
    bit [31:0] rdata;
    bit        resp;                 // 0 = OKAY, 1 = ERROR
    int        err_cycles;           // Observed error duration (should be 2)

    // Internal synchronization event for non-pipelined mode (RAL-friendly)
    event      data_done_ev;

    // Default sane constraints (overridden in negative/stress tests)
    constraint c_default {
        soft size         == AHB_SIZE_32;
        soft trans        == AHB_NONSEQ;
        soft burst        == 3'b000;
        soft addr[1:0]    == 2'b00;
        soft idle_cycles  == 0;
        soft busy_cycles  == 0;
        soft stall_cycles == 0;
        soft is_pipelined == 1'b0;
        soft abort_on_err == 1'b1;
    }

    `uvm_object_utils_begin(ahb_seq_item)
        `uvm_field_int(addr,         UVM_ALL_ON | UVM_HEX)
        `uvm_field_int(wdata,        UVM_ALL_ON | UVM_HEX)
        `uvm_field_int(write,        UVM_ALL_ON)
        `uvm_field_enum(ahb_size_e,  size,  UVM_ALL_ON)
        `uvm_field_enum(ahb_trans_e, trans, UVM_ALL_ON)
        `uvm_field_int(burst,        UVM_ALL_ON)
        `uvm_field_int(rdata,        UVM_ALL_ON | UVM_HEX)
        `uvm_field_int(resp,         UVM_ALL_ON)
        `uvm_field_int(is_pipelined, UVM_ALL_ON)
    `uvm_object_utils_end

    function new(string name = "ahb_seq_item");
        super.new(name);
    endfunction

    function string convert2string();
        return $sformatf("%s addr=0x%08h size=%s wdata=0x%08h rdata=0x%08h resp=%s",
                         (write ? "WR" : "RD"), addr, size.name(), wdata, rdata,
                         (resp ? "ERROR" : "OKAY"));
    endfunction

endclass : ahb_seq_item
