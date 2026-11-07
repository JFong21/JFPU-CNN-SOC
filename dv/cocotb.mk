# one cocotb run; called from dv/Makefile with TOPLEVEL, MODULE, SRCS and RESULTS set
SIM             ?= verilator
TOPLEVEL_LANG   := verilog
VERILOG_SOURCES := $(addprefix $(ROOT)/,$(SRCS))
COCOTB_RESULTS_FILE := $(RESULTS)
$(shell mkdir -p results)
EXTRA_ARGS      += --assert -Wno-fatal -Wno-lint -Wno-style -Wno-MULTIDRIVEN $(PARAMS)
ifeq ($(VCOV),1)
# line + toggle, and the branch points --coverage-line adds. Verilator 5.020 always
# writes ./coverage.dat; dv/Makefile moves it to build/cov/<block>.dat. (The switch is
# VCOV, not COVERAGE: cocotb reserves COVERAGE for Python coverage.)
SIM_BUILD       := sim_build/cov_$(or $(FCOV_RUN),$(TOPLEVEL))
EXTRA_ARGS      += --coverage-line --coverage-toggle --coverage-underscore
else
SIM_BUILD       := sim_build/$(or $(FCOV_RUN),$(TOPLEVEL))
endif
ifeq ($(WAVES),1)
EXTRA_ARGS      += --trace-fst --trace-structs
endif
# one build directory per run name, so two configurations of one toplevel (fabric and
# fabric_big) don't rebuild each other and can run in parallel.
# rebuild when the parameters change, not only the sources (the ROM image path is one)
PARAMS_STAMP := $(SIM_BUILD)/params.txt
$(shell mkdir -p $(SIM_BUILD))
ifneq ($(file < $(PARAMS_STAMP)),$(strip $(PARAMS)))
$(file > $(PARAMS_STAMP),$(strip $(PARAMS)))
$(shell rm -f $(SIM_BUILD)/Vtop.mk)
endif
include $(shell cocotb-config --makefiles)/Makefile.sim
