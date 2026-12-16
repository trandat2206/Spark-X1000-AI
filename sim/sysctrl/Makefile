#===============================================================================
# Makefile : SPARK-X1000 | IP #1: SYSCTRL UT Verification (QuestaSim)
#===============================================================================

TOP      ?= tb_sysctrl_top
TEST     ?= sysctrl_reg_hw_reset_test
SEED     ?= 1
VERB     ?= UVM_LOW
FILELIST := sysctrl_sim.f

QUESTA_HOME ?= /home/tuandat2206/Questa/questasim
UVM_SRC     := $(QUESTA_HOME)/verilog_src/uvm-1.2/src
UVM_LIB     := $(QUESTA_HOME)/uvm-1.2

VLOG_OPTS := -sv -timescale=1ns/1ps +acc +cover=bcesft -mfcu \
             +incdir+$(UVM_SRC) -L $(UVM_LIB)
VSIM_OPTS := -L $(UVM_LIB) -voptargs="+acc" -coverage -assertdebug \
             +UVM_VERBOSITY=$(VERB)


SANITY_TESTS := \
	sysctrl_reg_hw_reset_test \
	sysctrl_reg_bit_bash_test \
	sysctrl_clk_div_ratio_test \
	sysctrl_clk_gating_all12_test \
	sysctrl_por_reset_sync_test \
	sysctrl_sw_sys_rst_test \
	sysctrl_iwdg_rst_cdc_test \
	sysctrl_periph_sw_rst_all12_test \
	sysctrl_reg_lock_protect_test \
	sysctrl_ahb_err_2cyc_test \
	sysctrl_clk_mon_normal_test \
	sysctrl_clk_mon_fault_test \
	sysctrl_boot_remap_arb_test

FULL_TESTS := $(SANITY_TESTS) \
	sysctrl_reg_access_policy_test \
	sysctrl_clk_alive_sw_rst_test \
	sysctrl_clk_gating_4phase_test \
	sysctrl_clk_gating_rst_restore_test \
	sysctrl_sw_sys_rst_neg_test \
	sysctrl_rst_collision_test \
	sysctrl_periph_rst_while_gated_test \
	sysctrl_lock_back2back_test \
	sysctrl_ahb_err_recovery_test \
	sysctrl_ahb_busy_hready_stall_test \
	sysctrl_clk_mon_corner_test \
	sysctrl_w1c_hw_race_test

.PHONY: all compile run gui regress_sanity regress_full cov_report clean

all: compile run

compile:
	@mkdir -p logs cov
	vlib work
	vlog $(VLOG_OPTS) -f $(FILELIST) -l logs/compile.log

run:
	@mkdir -p logs cov
	vsim -c $(TOP) $(VSIM_OPTS) -sv_seed $(SEED) +UVM_TESTNAME=$(TEST) \
		-l logs/$(TEST)_s$(SEED).log \
		-do "coverage save -onexit cov/$(TEST)_s$(SEED).ucdb; run -all; quit -f"
	@grep -E "UVM_ERROR|UVM_FATAL|Total Mismatches" logs/$(TEST)_s$(SEED).log

gui:
	vsim $(TOP) $(VSIM_OPTS) -sv_seed $(SEED) +UVM_TESTNAME=$(TEST) \
		-do "add wave -r /*; run -all"

regress_sanity: compile
	@for t in $(SANITY_TESTS); do \
		echo ">>> Running [SANITY] $$t ..."; \
		$(MAKE) --no-print-directory run TEST=$$t SEED=101 || exit 1; \
	done

regress_full: compile
	@for t in $(FULL_TESTS); do \
		echo ">>> Running [FULL] $$t ..."; \
		$(MAKE) --no-print-directory run TEST=$$t SEED=202 || exit 1; \
	done
	@for s in 1001 2002 3003 4004 5005; do \
		echo ">>> Running [STRESS] sysctrl_random_stress_test SEED=$$s ..."; \
		$(MAKE) --no-print-directory run TEST=sysctrl_random_stress_test SEED=$$s || exit 1; \
	done

cov_report:
	vcover merge cov/merged_sysctrl.ucdb cov/*.ucdb
	vcover report -details -html -output cov/html_report cov/merged_sysctrl.ucdb
	vcover report -summary cov/merged_sysctrl.ucdb

clean:
	rm -rf work logs cov transcript *.wlf vsim.wlf
