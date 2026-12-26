# microSD card controller (SPI mode) + the card model it is tested against (guide 44).
#
#   make test       block tests: the controller against the card model (~20 s)
#   make cov        block tests with Verilator line/branch/toggle coverage, then the report
#                   (against dv/coverage_waivers.txt)
#   make lint       Verilator -Wall lint of the controller
# xv6 on the card, the whole SoC: `make xv6-sd-test` and `make xv6-sd-cut-test` in the repository root.
# The formal proof: `make -C formal sd`.
PY ?= python3

.PHONY: test cov cov-report lint
test:
	$(PY) -m pytest -q dv/test_sd.py

cov:
	rm -rf dv/build/cov
	SD_VCOV=1 $(PY) -m pytest -q dv/test_sd.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py --waivers dv/coverage_waivers.txt \
		--json dv/build/cov/code_coverage.json --holes dv/build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM rtl/sd_pkg.sv rtl/sd_spi.sv --top-module sd_spi
