# Keyword spotter: the Nexys A7's PDM mic -> FFT -> 24 log bands (RTL) -> int8 CNN on the
# MNIST-size accelerator (fw/kws.c). docs/learn/29-keyword-spotting.md, README.md here.
#
#   make gen        regenerate rtl/kws_cfg.svh and mem/kws_mel.hex from model/kwsmodel.py
#   make test       feature front-end RTL tests, bit exact against the model (Verilator, ~1 min)
#   make cov        the same with Verilator line/branch/toggle coverage, then the report
#   make soc        the whole SoC in Verilator: 64 ROM test windows, then two real test clips
#                   heard through the mic pin (~10 min)
#   make lint       Verilator lint of the front end
#   make data       Speech Commands -> feature bytes (DATA=, TEST= the extracted archives; ~15 min)
#   make train      train, quantize, tune the detector, score the test stream, export (~20 min)
PY   ?= python3
DATA ?= $(HOME)/data/speech_commands_v0.02
TEST ?= $(HOME)/data/speech_commands_test_set_v0.02

.PHONY: gen test cov cov-report soc lint data train
gen:
	cd model && $(PY) gen.py

test:
	$(PY) -m pytest -q dv/test_kws.py

cov:
	rm -rf dv/build/cov
	KWS_VCOV=1 $(PY) -m pytest -q dv/test_kws.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py --waivers dv/coverage_waivers.txt \
		--json dv/build/cov/code_coverage.json --holes dv/build/cov/*.dat

soc:
	$(MAKE) -C .. kws-sim

lint:
	verilator --lint-only -Wall -Wno-PINCONNECTEMPTY -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL \
	    +define+BF_NMIC_OVERRIDE=2 -Irtl -I../spectro/rtl -I../beamformer/rtl \
	    ../beamformer/rtl/bf_pkg.sv ../beamformer/rtl/pdm_rx.sv ../beamformer/rtl/cic_decim.sv \
	    ../beamformer/rtl/fir_dc.sv $$(cat rtl/kws.f) --top-module kws_io

data:
	cd ml && $(PY) kws_prep.py --data $(DATA) --test $(TEST)

train:
	cd ml && $(PY) kws_train.py && $(PY) kws_quant.py \
	    && $(PY) kws_stream.py --data $(DATA) --tune && $(PY) kws_stream.py --data $(DATA) --minutes 30 \
	    && $(PY) kws_export.py && cp build/kws_qparams.npz ../golden/
