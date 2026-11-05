# CNN accelerator SoC on jfpu_riscv.
#
#   make fw                     build firmware (fw/build/*.hex)
#   make sim                    build the Verilator SoC model
#   make run PROG=infer         run one firmware program in the SoC model
#   make test                   count + memtest + infer in the SoC model, UART path, then the cocotb unit tests
#   make uart-sim UART_N=20     host/cnn_host.py sends MNIST test images to the SoC model over a pty
#   make dv                     cocotb unit tests only (dv/)
#   make ml                     retrain, quantize and export (needs torch, torchvision)
#   make export                 just re-export mem/, fw/model_params.h, golden/ from ml/build
#   make TRACE=1 run PROG=...   also dump soc.fst
ROOT    := $(abspath .)
CORE    := ip/riscv-core
PROG    ?= infer
SIM_DIR := sim/obj
VFLAGS  := --cc --exe --build -j 0 --top-module soc_top --assert -Wno-fatal -Wno-lint -Wno-style \
           -Wno-MULTIDRIVEN -O3 -CFLAGS -O1
ifeq ($(TRACE),1)
VFLAGS  += --trace
endif
SIM_PARAMS = -GWEIGHT_INIT='"$(ROOT)/mem/weights.hex"' -GBIAS_INIT='"$(ROOT)/mem/bias.hex"' \
             -GIMAGE_INIT='"$(ROOT)/mem/images.hex"' -GFW_HEX='"$(ROOT)/fw/hex/$(PROG).hex"' \
             -GDEBOUNCE_CYCLES=4 -GREFRESH_CYCLES=4 -GUART_DIV=16

RTL := $(shell cat rtl/soc.f)

fw:
	$(MAKE) -C fw

# one model per program, since the firmware is baked in through a parameter
$(SIM_DIR)/$(PROG)/Vsoc_top: $(RTL) sim/tb_soc.cpp fw/hex/$(PROG).hex mem/weights.hex
	@mkdir -p $(SIM_DIR)/$(PROG)
	verilator $(VFLAGS) $(SIM_PARAMS) -Mdir $(SIM_DIR)/$(PROG) -F $(CORE)/rv32i_core.f $(addprefix $(ROOT)/,$(RTL)) $(ROOT)/sim/tb_soc.cpp -o Vsoc_top > $(SIM_DIR).$(PROG).log 2>&1 || (tail -40 $(SIM_DIR).$(PROG).log; false)

fw/hex/%.hex: fw
	@true

sim: fw $(SIM_DIR)/$(PROG)/Vsoc_top

run: sim
	$(SIM_DIR)/$(PROG)/Vsoc_top $(if $(filter 1,$(TRACE)),+trace)

test: fw
	$(MAKE) run PROG=count
	$(MAKE) run PROG=memtest
	$(MAKE) run PROG=infer
	$(MAKE) uart-sim
	$(MAKE) dv

# the real host script against the Verilator model over a pseudo-terminal
UART_N ?= 20
uart-sim:
	$(MAKE) sim PROG=infer
	python3 scripts/uart_sim.py $(SIM_DIR)/infer/Vsoc_top $(UART_N)

dv:
	$(MAKE) -C dv

ml:
	cd ml && python3 train.py && python3 quantize.py && python3 intmodel.py && python3 export.py

export:
	cd ml && python3 export.py

clean:
	rm -rf sim/obj sim/obj.*.log fw/build
	$(MAKE) -C dv clean

.PHONY: fw sim run test uart-sim dv ml export clean
