# Copyright 2026 Necati Çakacı
# SPDX-License-Identifier: GPL-2.0-or-later
#
# File: Makefile
# Description: Lint, tests and benchmarks of NX68.
#
#   make lint                  Verilator lint of nx68_core and its wrappers
#   make test                  unit tests (decoder, shifter, multiplier, divider)
#   make test_directed         directed test of interrupt timing
#   make step [STEP_ARGS=...]  single-step suite (SingleStepTests), for example
#                              STEP_ARGS="--instr MOVE.w --max 100 --strict"
#   make timing                the 68000 timing model against the
#                              single-step vectors (tb/timing/m68k_cycles.py)
#   make check                 lint, unit tests, the directed test, the timing
#                              model, 100 single-step cases per instruction,
#                              benchmarks: a few minutes
#   make regress               every layer
#   make cosim                 co-simulation with the Musashi emulator
#   make bench                 benchmarks against the baseline of the current core
#   make clean-cache           remove the co-simulation and benchmark caches
#   make clean                 remove build/
#
# Everything generated goes to build/. NX68_DEFS passes build options to
# the core under test, e.g. NX68_DEFS=-DNX68_FAST_MUL=0;
# NX68_DEFS=-DNX68_WB tests nx68_wb, the core with Wishbone buses, and
# NX68_DEFS=-DNX68_LEGACY nx68_legacy, the core on a 68000 bus.

# Toolchain
IVERILOG  ?= iverilog
VVP       ?= $(patsubst %iverilog,%vvp,$(IVERILOG))
VERILATOR ?= verilator
M68K      ?= m68k-linux-gnu-

# The Python runners write under build/ as well
BUILD = build

# The core's files come from rtl/nx68_core.f, shared with the co-simulation
# and benchmark scripts.
CORE_SRCS = $(addprefix rtl/,$(shell sed -e 's/\r//' -e 's/\#.*//' rtl/nx68_core.f))

# The wrappers add the files of their own lists: nx68_wb (Wishbone buses)
# rtl/nx68_wb.f, nx68_legacy (68000 bus) rtl/nx68_legacy.f. The testbenches
# test one of them instead of nx68_core when NX68_DEFS has -DNX68_WB or
# -DNX68_LEGACY (tb/common/nx68_dut.v).
WB_FILES     = $(addprefix rtl/,$(shell sed -e 's/\r//' -e 's/\#.*//' rtl/nx68_wb.f))
LEGACY_FILES = $(addprefix rtl/,$(shell sed -e 's/\r//' -e 's/\#.*//' rtl/nx68_legacy.f))
WRAP_SRCS    = $(if $(filter -DNX68_WB -DNX68_WB=%,$(NX68_DEFS)),$(WB_FILES)) \
               $(if $(filter -DNX68_LEGACY -DNX68_LEGACY=%,$(NX68_DEFS)),$(LEGACY_FILES))

# Core-level testbenches drive the core under test (tb/common/nx68_dut.v)
# through tb/common/nx68_mem_model.v
COMMON_SRCS   = $(WRAP_SRCS) tb/common/nx68_mem_model.v tb/common/nx68_dut.v
STEP_TB       = tb/step/nx68_step_tb.v
CORE_INCLUDES = -Irtl -Itb/common $(NX68_DEFS)

.PHONY: help lint test test_idec test_shift test_mul test_div test_directed step step_tb step_tb_continue check regress timing cosim bench clean-cache clean

help:
	@sed -n '/^#   make lint/,/^#   make clean  /s/^#   //p' $(firstword $(MAKEFILE_LIST))

lint:
	$(VERILATOR) --lint-only -Wall -Irtl --top-module nx68_core $(CORE_SRCS)
	$(VERILATOR) --lint-only -Wall -Irtl --top-module nx68_wb $(CORE_SRCS) $(WB_FILES)
	$(VERILATOR) --lint-only -Wall -Irtl --top-module nx68_wb -GCLASSIC=1 $(CORE_SRCS) $(WB_FILES)
	$(VERILATOR) --lint-only -Wall -Irtl --top-module nx68_legacy $(CORE_SRCS) $(LEGACY_FILES)
	$(VERILATOR) --lint-only -Wall -Irtl --top-module nx68_legacy -GPACE=1 $(CORE_SRCS) $(LEGACY_FILES)

# Unit tests (tb/unit/): modules against independent references
test: test_idec test_shift test_mul test_div

# Decoder: every opcode against binutils and the single-step vectors'
# opcodes, and the extension word positions the execute stage relies on
# (tb/unit/check_idec.py)
test_idec:
	mkdir -p $(BUILD)/unit
	$(IVERILOG) -g2005 -Irtl -o $(BUILD)/unit/idec_dump.vvp tb/unit/idec_dump_tb.v rtl/nx68_idec.v
	cd $(BUILD)/unit && $(VVP) -n idec_dump.vvp > /dev/null
	python3 tb/unit/check_idec.py && echo "ALL DECODER CHECKS PASSED"

# Barrel shifter against an iterated 1-bit shift model (tb/unit/shift_tb.v)
test_shift:
	mkdir -p $(BUILD)/unit
	$(IVERILOG) -g2005 -Irtl -o $(BUILD)/unit/shift_tb.vvp tb/unit/shift_tb.v rtl/nx68_shift.v
	$(VVP) -n $(BUILD)/unit/shift_tb.vvp | tee $(BUILD)/unit/shift_tb.log
	grep -q " 0 mismatches" $(BUILD)/unit/shift_tb.log && echo "ALL SHIFT CASES PASSED"

# Multiplier against Verilog's multiplication, both FAST_MUL settings, with
# its fixed latency (tb/unit/mul_tb.v)
test_mul:
	mkdir -p $(BUILD)/unit
	$(IVERILOG) -g2005 -Irtl -Pmul_tb.FAST=1 -o $(BUILD)/unit/mul_tb_fast.vvp tb/unit/mul_tb.v rtl/nx68_mul.v
	$(IVERILOG) -g2005 -Irtl -Pmul_tb.FAST=0 -o $(BUILD)/unit/mul_tb_iter.vvp tb/unit/mul_tb.v rtl/nx68_mul.v
	$(VVP) -n $(BUILD)/unit/mul_tb_fast.vvp | tee $(BUILD)/unit/mul_tb.log
	$(VVP) -n $(BUILD)/unit/mul_tb_iter.vvp | tee -a $(BUILD)/unit/mul_tb.log
	test $$(grep -c " 0 mismatches" $(BUILD)/unit/mul_tb.log) -eq 2 && echo "ALL MULTIPLIER CASES PASSED"

# Divider against Verilog's division, with the 68000's divide-by-zero and
# overflow rules and its latency (tb/unit/div_tb.v)
test_div:
	mkdir -p $(BUILD)/unit
	$(IVERILOG) -g2005 -Irtl -o $(BUILD)/unit/div_tb.vvp tb/unit/div_tb.v rtl/nx68_div.v
	$(VVP) -n $(BUILD)/unit/div_tb.vvp | tee $(BUILD)/unit/div_tb.log
	grep -q " 0 mismatches" $(BUILD)/unit/div_tb.log && echo "ALL DIVIDER CASES PASSED"

# Directed tests (tb/directed/), on the core under test (NX68_DEFS):
# interrupt timing (a program and a testbench that drives IPL against it),
# and pops from an odd stack pointer (a self-checking program, its last test
# ending in a double bus fault through RTR or RTE)
DIR = $(BUILD)/directed
test_directed:
	mkdir -p $(DIR)
	$(M68K)as -m68000 -o $(DIR)/irq_test.o tb/directed/irq_test.S
	$(M68K)as -m68000 -o $(DIR)/odd_sp_rtr.o tb/directed/odd_sp_test.S
	$(M68K)as -m68000 --defsym HALT_RTE=1 -o $(DIR)/odd_sp_rte.o tb/directed/odd_sp_test.S
	for p in irq_test odd_sp_rtr odd_sp_rte; do 	    $(M68K)ld -e 0 -Ttext=0 -o $(DIR)/$$p.elf $(DIR)/$$p.o && 	    $(M68K)objcopy -O binary --pad-to=0x10000 $(DIR)/$$p.elf $(DIR)/$$p.bin && 	    od -An -v -tx1 -w1 $(DIR)/$$p.bin > $(DIR)/$$p.hex || exit 1; 	done
	$(IVERILOG) -g2005 $(CORE_INCLUDES) -o $(DIR)/nx68_irq_tb $(CORE_SRCS) $(COMMON_SRCS) tb/directed/nx68_irq_tb.v
	$(IVERILOG) -g2005 $(CORE_INCLUDES) -o $(DIR)/nx68_prog_tb $(CORE_SRCS) $(COMMON_SRCS) tb/directed/nx68_prog_tb.v
	$(VVP) -n $(DIR)/nx68_irq_tb +IMAGE=$(DIR)/irq_test.hex | tee $(DIR)/irq.log
	grep -q "ALL DIRECTED TESTS PASSED" $(DIR)/irq.log
	for p in odd_sp_rtr odd_sp_rte; do 	    $(VVP) -n $(DIR)/nx68_prog_tb +IMAGE=$(DIR)/$$p.hex | tee $(DIR)/$$p.log; 	    grep -q "ALL DIRECTED TESTS PASSED" $(DIR)/$$p.log || exit 1; 	done
	@echo "ALL DIRECTED TESTS PASSED"

# Single-step suite (the SingleStepTests vectors, tb/step/run_all_tests.py).
# The runner builds its testbench with step_tb / step_tb_continue. They
# rebuild every time, so a change of NX68_DEFS is never tested with an older
# build.
step:
	python3 tb/step/run_all_tests.py $(STEP_ARGS)

step_tb:
	mkdir -p $(BUILD)/step
	$(IVERILOG) -g2005 $(CORE_INCLUDES) -o $(BUILD)/step/nx68_step_tb $(CORE_SRCS) $(COMMON_SRCS) $(STEP_TB)

step_tb_continue:
	mkdir -p $(BUILD)/step
	$(IVERILOG) -g2005 $(CORE_INCLUDES) -DCONTINUE_ON_FAIL -o $(BUILD)/step/nx68_step_continue_tb \
		$(CORE_SRCS) $(COMMON_SRCS) $(STEP_TB)

# The usual check after a change that does not touch instruction sequences,
# exceptions or memory timing (those also need `make cosim`)
check: lint
	python3 tb/regress.py --stages unit directed timing step bench --step-max 100

regress:
	python3 tb/regress.py

# 68000 timing model: the model against the single-step vectors' clock
# counts (fails on a difference), then how often approx(), nx68_pace's count,
# is the 68000's
timing:
	python3 tb/timing/m68k_cycles.py
	python3 tb/timing/m68k_cycles.py --approx

cosim:
	python3 tb/regress.py --stages cosim

bench:
	python3 tb/bench/run_bench.py --compare tb/bench/baseline/nx68.json

# The co-simulation and the benchmarks cache by content hash (programs,
# reference traces, simulators, results, exported revisions) and never evict:
# every version of the sources adds its own. clean-cache removes them, and
# keeps the reports (build/step, build/regress); all is rebuilt on demand.
clean-cache:
	rm -rf $(BUILD)/cosim $(BUILD)/bench $(BUILD)/rtl-at $(BUILD)/one_case

# Also removes the reports. Needed after a change of Icarus version: the
# cached simulators only run in the vvp that built them.
clean:
	rm -rf $(BUILD)

# Print the value of any variable, e.g. `make -s print-VVP`
print-%:
	@echo $($*)
