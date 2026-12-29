# Proofs for the many-core chip's network (docs/learn/66).
#
#   make -C manycore/formal          everything below, 4 at a time, then a summary (~20 min)
#   make -C manycore/formal cdg      the link graph has no cycle, every mesh 1x1..16x16 (seconds)
#   python3 mutate.py                break the router 7 ways; each must be caught (~30 min)
#
# Tools: formal/setup.sh (yowasp Yosys with read_slang, sby, yices), plus a yosys-abc as new as
# the yowasp Yosys expects: the apt one (Yosys 0.33's) doesn't know today's `pdr` options, so
# this uses the native Yosys 0.60 build from study/timing/setup.sh ($(ABC)).
ABC   ?= $(HOME)/fpga-tools/yosys/yosys-abc
ABCD  := $(CURDIR)/.abcbin
TASKS := router/router.sby:prove_mid router/router.sby:prove_corner router/router.sby:prove_edge \
         router/router.sby:prove_far router/router.sby:cover \
         mesh/mesh.sby:bmc_2x2 mesh/mesh.sby:bmc_3x3 mesh/mesh.sby:cover

.PHONY: all cdg
all: cdg
	@mkdir -p $(ABCD) && ln -sf $(ABC) $(ABCD)/yosys-abc
	@printf '%s\n' $(TASKS) | PATH=$(ABCD):$$PATH xargs -P 4 -I{} sh -c \
	   't={}; f=$${t%%:*}; cd $$(dirname $$f) && sby -f $$(basename $$f) $${t##*:} > /dev/null || true'
	@for t in $(TASKS); do f=$${t%%:*}; n=$${t##*:}; d=$$(dirname $$f); b=$$(basename $$f .sby); \
	   printf "%-28s %s\n" "$$t" "$$(grep -ho 'DONE ([A-Z]*' $$d/$${b}_$$n/logfile.txt 2>/dev/null | tail -1 | cut -c7-)"; done

cdg:
	python3 cdg.py
