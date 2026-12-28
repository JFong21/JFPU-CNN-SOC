# one cocotb run, called from the Makefile with NAME, TOPLEVEL, MODULE, SRCS, PARAMS
SIM             ?= verilator
TOPLEVEL_LANG   := verilog
VERILOG_SOURCES := $(SRCS)
COCOTB_RESULTS_FILE := results/$(NAME).xml
SIM_BUILD       := sim_build/$(NAME)$(if $(filter 1,$(VCOV)),_cov)
EXTRA_ARGS      += --assert -Wno-fatal -Wno-lint -Wno-style $(PARAMS)
ifeq ($(FAST),1)
# long runs (the PTP tests): optimise the model; the default -Os is for quick builds
EXTRA_ARGS      += -O3 --x-assign fast --x-initial fast
BUILD_ARGS      += OPT_FAST=-O2 OPT_SLOW=-O1 OPT_GLOBAL=-O2
endif
ifeq ($(VCOV),1)
EXTRA_ARGS      += --coverage-line --coverage-toggle --coverage-underscore
endif
ifeq ($(WAVES),1)
EXTRA_ARGS      += --trace-fst --trace-structs
endif
# rebuild when the parameters change, not only the sources
PARAMS_STAMP := $(SIM_BUILD)/params.txt
$(shell mkdir -p $(SIM_BUILD))
ifneq ($(file < $(PARAMS_STAMP)),$(strip $(PARAMS)))
$(file > $(PARAMS_STAMP),$(strip $(PARAMS)))
$(shell rm -f $(SIM_BUILD)/Vtop.mk)
endif
include $(shell cocotb-config --makefiles)/Makefile.sim
