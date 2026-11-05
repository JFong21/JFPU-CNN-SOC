# one cocotb run; called from dv/Makefile with TOPLEVEL, MODULE and SRCS set
SIM             ?= verilator
TOPLEVEL_LANG   := verilog
VERILOG_SOURCES := $(addprefix $(ROOT)/,$(SRCS))
SIM_BUILD       := sim_build/$(TOPLEVEL)
COCOTB_RESULTS_FILE := results/$(TOPLEVEL).xml
$(shell mkdir -p results)
EXTRA_ARGS      += --assert -Wno-fatal -Wno-lint -Wno-style -Wno-MULTIDRIVEN $(PARAMS)
ifeq ($(WAVES),1)
EXTRA_ARGS      += --trace-fst --trace-structs
endif
include $(shell cocotb-config --makefiles)/Makefile.sim
