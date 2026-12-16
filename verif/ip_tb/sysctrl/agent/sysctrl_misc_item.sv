//==============================================================================
// Class   : sysctrl_misc_item
// Project : SPARK-X1000 Mini SoC
// Desc    : Dual-purpose Item: Driver Commands (UT) & Monitored Events (UT/ST)
//==============================================================================
typedef enum {
    MISC_CMD_NONE,
    MISC_CMD_POR_PULSE,     // Drive por_rst_n=0 for por_duration_ns then release
    MISC_CMD_IWDG_RST_REQ,  // Drive iwdg_rst_req=1 (clears when lsi_rst_n==0)
    MISC_CMD_LSI_CTRL,      // Set lsi_mode (0=RUN, 1=STUCK_0, 2=STUCK_1) & half_period
    MISC_CMD_WAIT_HRESET    // Wait until hreset_n asserts and deasserts
} misc_cmd_e;

typedef enum {
    MISC_EVT_NONE,
    MISC_EVT_POR_ASSERT,
    MISC_EVT_POR_DEASSERT,
    MISC_EVT_HRESET_ASSERT,
    MISC_EVT_HRESET_DEASSERT,
    MISC_EVT_IWDG_REQ_RISE,
    MISC_EVT_PERIPH_RST_CHG,
    MISC_EVT_SYS_CFG_CHG,
    MISC_EVT_IRQ_CHG
} misc_evt_e;

class sysctrl_misc_item extends uvm_sequence_item;

    // Driver command fields (UT Active mode)
    rand misc_cmd_e   cmd;
    rand int unsigned por_duration_ns;
    rand int unsigned async_delay_ns;   // Random async offset before asserting reset/req
    rand bit [1:0]    lsi_mode;         // 0=RUN, 1=STUCK_0, 2=STUCK_1
    rand int unsigned lsi_half_per_ps;  // Picoseconds (avoids real randomization issues)

    // Monitored event fields (UT & ST Passive mode)
    misc_evt_e        evt;
    bit               por_rst_n;
    bit               hreset_n;
    bit               preset1_n;
    bit               preset2_n;
    bit               lsi_rst_n;
    bit [11:0]        periph_rst_n;
    bit               boot_remap;
    bit [1:0]         arb_mode;
    bit               sysctrl_irq;
    bit [1:0]         div_cnt_obs;
    int unsigned      hreset_low_cycles;

    constraint c_default {
        soft cmd             == MISC_CMD_NONE;
        soft por_duration_ns inside {[40:120]};
        soft async_delay_ns  inside {[0:15]};
        soft lsi_mode        == 2'd0;
        soft lsi_half_per_ps inside {[100_000:500_000]}; // 100ns..500ns half-period
    }

    `uvm_object_utils_begin(sysctrl_misc_item)
        `uvm_field_enum(misc_cmd_e, cmd, UVM_ALL_ON)
        `uvm_field_enum(misc_evt_e, evt, UVM_ALL_ON)
        `uvm_field_int(por_duration_ns,  UVM_ALL_ON)
        `uvm_field_int(lsi_mode,         UVM_ALL_ON)
        `uvm_field_int(periph_rst_n,     UVM_ALL_ON | UVM_HEX)
        `uvm_field_int(boot_remap,       UVM_ALL_ON)
        `uvm_field_int(arb_mode,         UVM_ALL_ON)
        `uvm_field_int(sysctrl_irq,      UVM_ALL_ON)
    `uvm_object_utils_end

    function new(string name = "sysctrl_misc_item");
        super.new(name);
    endfunction

endclass : sysctrl_misc_item
