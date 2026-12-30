# Neural-network video upscaler: the PC sends 160x120 video over Ethernet, a small int8
# convolutional network in RTL (no CPU) enlarges it 2x, and the board shows it on VGA, next to
# plain bicubic if you like (Nexys A7).
#
#   make model        the model's pieces on known answers: bicubic == MATLAB's, the integer
#                     network == the training script's fake-quantized one (~30 s)
#   make eval         the quality table: PSNR/SSIM of bicubic, the float and the int8 network on
#                     Set5, Set14, BSD100, Urban100 (needs ml/fetch.sh; a few minutes)
#   make units        one convolution layer vs the model: 9 shapes, random stalls (~20 s)
#   make test         the core RTL vs the model, bit for bit: residuals and VGA pins, every
#                     layout, hard pictures, faulty and fast input (~2 min)
#   make board        the whole board top with a PC on its Ethernet pins (~1 min)
#   make formal       k-induction proof of the layer's pipeline rules (formal/sr_conv)
#   make cov          units + core + board tests with Verilator line/toggle coverage, then the report
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
#   make train        retrain + quantize the network (needs ml/fetch.sh; ~40 min on 4 cores)
PY ?= python3
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv
CORE = $(addprefix rtl/,$(shell cat rtl/sr.f))

.PHONY: model eval units test board formal cov cov-report lint est train
model:
	cd dv && $(PY) -m pytest -q test_model.py

eval:
	cd ml && $(PY) evaluate.py

units:
	cd dv && $(PY) -m pytest -q test_conv.py

test:
	cd dv && $(PY) -m pytest -q test_core.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) --no-print-directory -C ../formal sr_conv

cov:
	cd dv && SR_VCOV=1 $(PY) -m pytest -q test_conv.py test_core.py test_board.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py dv/build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-GENUNNAMED -Imem -Irtl $(NET) $(CORE) \
	    ../stab/rtl/vs_udp.sv board/nexys_a7_sr_top.sv ../netstack/dv/xilinx_stubs.sv --top-module nexys_a7_sr_top 2>&1 \
	    | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash sr/scripts/est.sh

train:
	cd ml && ./fetch.sh && $(PY) train.py --c 16 --out build/sr_float.pt && \
	    $(PY) quantize.py --float build/sr_float.pt
