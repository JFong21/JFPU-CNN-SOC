# cocotb unit tests for the accelerator, simulated with Verilator (spec 9).
# The Python integer model in ml/intmodel.py is the scoreboard everywhere.
#
#   make -C dv                 every block below
#   make -C dv pe | array | act_buf | requant | accel
#   make -C dv accel TESTCASE=test_layers N_IMAGES=10 SEED=3
ROOT  := $(abspath ..)
BLOCKS := pe array act_buf requant uart accel
export PYTHONPATH := $(abspath tests):$(abspath tb):$(ROOT)/ml:$(PYTHONPATH)
export SEED N_IMAGES N_SHAPES

all: $(BLOCKS)

RUN = $(MAKE) --no-print-directory -f $(abspath cocotb.mk) ROOT=$(ROOT)

pe:
	$(RUN) TOPLEVEL=pe MODULE=test_pe SRCS="rtl/accel/pe.sv"
array:
	$(RUN) TOPLEVEL=pe_array_tb MODULE=test_array SRCS="rtl/accel/pe.sv rtl/accel/pe_array.sv dv/tb/pe_array_tb.sv"
act_buf:
	$(RUN) TOPLEVEL=act_buf MODULE=test_act_buf SRCS="rtl/tdp_ram.sv rtl/accel/act_buf.sv"
requant:
	$(RUN) TOPLEVEL=requant MODULE=test_requant SRCS="rtl/accel/requant.sv"
uart:
	$(RUN) TOPLEVEL=uart MODULE=test_uart SRCS="rtl/uart.sv" PARAMS=-GDIV=32
accel:
	$(RUN) TOPLEVEL=accel_top MODULE=test_accel \
		SRCS="rtl/tdp_ram.sv rtl/accel/pe.sv rtl/accel/pe_array.sv rtl/accel/requant.sv rtl/accel/act_buf.sv rtl/accel/accel_engine.sv rtl/accel/accel_top.sv"

clean:
	rm -rf sim_build results results.xml __pycache__ tests/__pycache__ tb/__pycache__

.PHONY: all clean $(BLOCKS)
