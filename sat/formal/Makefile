# Proof of the SAT solver's decision queue (sat/rtl/sat_vmtf.sv, docs/learn/77).
#
#   make -C sat/formal          every task below, then a summary (~3 min; prove7 longer)
#   python3 mutate.py           break the queue 7 ways; the proof must catch each (~10 min)
#
# Tools: formal/setup.sh (yowasp Yosys with read_slang, sby, yices), plus a yosys-abc as new as
# the yowasp Yosys expects: the apt one doesn't know today's `pdr` options, so this uses the
# native Yosys 0.60 build from study/timing/setup.sh ($(ABC)). Not in the formal CI for that reason.
ABC   ?= $(HOME)/fpga-tools/yosys/yosys-abc
ABCD  := $(CURDIR)/.abcbin
TASKS ?= vmtf/vmtf.sby:prove vmtf/vmtf.sby:cover vmtf/vmtf.sby:prove7

.PHONY: all clean
all:
	@mkdir -p $(ABCD) && ln -sf $(ABC) $(ABCD)/yosys-abc
	@printf '%s\n' $(TASKS) | PATH=$(ABCD):$$PATH xargs -P 3 -I{} sh -c \
	   't={}; f=$${t%%:*}; cd $$(dirname $$f) && sby -f $$(basename $$f) $${t##*:} > /dev/null || true'
	@for t in $(TASKS); do f=$${t%%:*}; n=$${t##*:}; d=$$(dirname $$f); b=$$(basename $$f .sby); \
	   printf "%-24s %s\n" "$$t" "$$(grep -ho 'DONE ([A-Z]*' $$d/$${b}_$$n/logfile.txt 2>/dev/null | tail -1 | cut -c7-)"; done

clean:
	rm -rf vmtf/vmtf_prove vmtf/vmtf_prove7 vmtf/vmtf_cover .abcbin
