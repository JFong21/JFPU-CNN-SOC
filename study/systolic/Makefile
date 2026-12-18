# Systolic array study: one Verilator model per (dataflow, R, C).
#   make sim DF=0 R=8 C=8            build build/df0_8x8/Vsa_gemm
#   make smoke                       a few random GEMMs on several variants
#   python3 sweep.py                 the whole study (python3 sweep.py --help)
HERE := $(abspath .)
TOP  := $(abspath ../..)
RTL  := $(TOP)/rtl/accel/pe.sv $(TOP)/rtl/accel/pe_array.sv \
        $(addprefix $(TOP)/rtl/systolic/,sa_ram.sv os_pipe_array.sv ws_array.sv gemm_os.sv gemm_ws.sv sa_gemm.sv)
DF ?= 0
R  ?= 8
C  ?= 8
OBJ := build/df$(DF)_$(R)x$(C)
# memories big enough for every layer of both networks (sweep.py); bigger GEMMs need
# bigger memories here, the engines do not check (addresses wrap)
SIMP := -GDF=$(DF) -GR=$(R) -GC=$(C) -GA_BYTES=524288 -GW_BYTES=131072 -GO_WORDS=262144

sim: $(OBJ)/Vsa_gemm
$(OBJ)/Vsa_gemm: $(RTL) tb_gemm.cpp
	@mkdir -p $(OBJ)
	verilator --cc --exe --build -j 0 -O3 -CFLAGS "-O2 -DDF=$(DF) -DRR=$(R) -DCC=$(C)" \
	  -Wno-fatal -Werror-USERFATAL -Wno-lint -Wno-style --top-module sa_gemm $(SIMP) -Mdir $(OBJ) $(RTL) $(HERE)/tb_gemm.cpp \
	  -o Vsa_gemm > $(OBJ).log 2>&1 || (tail -30 $(OBJ).log; false)

SMOKE := 1 1 1  0 4 4  4 0 3  5 5 0  3 5 2  17 9 8  8 8 8  1 400 10  26 9 8  33 40 17  5 3 33  64 2 3
smoke:
	@for v in 0:4:4 1:4:4 2:4:4 0:8:8 1:8:8 2:8:8 0:8:16 1:8:16 2:8:16 1:16:8 2:16:8; do \
	  set -- $$(echo $$v | tr : ' '); \
	  $(MAKE) --no-print-directory sim DF=$$1 R=$$2 C=$$3 || exit 1; \
	  echo "df$$1 $$2x$$3"; build/df$$1_$$2x$$3/Vsa_gemm 1 $(SMOKE) || exit 1; \
	done

clean:
	rm -r -f build
.PHONY: sim smoke clean
