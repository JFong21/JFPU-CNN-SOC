# Formal verification of the UDP/IP stack with SymbiYosys. See docs/learn/09-formal.md.
# Tools: ../../formal/setup.sh (Yosys with the slang frontend, sby, Yices, yosys-abc).
#
#   make -C netstack/formal            every quick task below (about 2 minutes), then a summary
#   make -C netstack/formal slow       the long ones: bmc depths for the mutants, and the
#                                      TX-to-RX loopback with a symbolic frame (~30 min)
#   make -C netstack/formal rmii       one directory's quick tasks
#   python3 netstack/formal/mutate.py  inject 22 known bugs, check each is caught (~15 min)
#
# Each directory has <name>.sby (the tasks) and <name>_formal.sv (the harness, with the
# properties and what each one means at the top).
QUICK := \
	crc/crc.sby:prove \
	csum/csum.sby:prove \
	csum/csum.sby:cover \
	rmii/rmii.sby:prove \
	rmii/rmii.sby:cover \
	echo/echo.sby:prove \
	echo/echo.sby:cover \
	engine/engine.sby:prove \
	netrx/netrx.sby:prove \
	ptpclk/ptpclk.sby:prove \
	ptpclk/ptpclk.sby:cover \
	appmux/appmux.sby:prove \
	appmux/appmux.sby:cover \
	tcpsrv/tcpsrv.sby:prove \
	tcpsrv/tcpsrv.sby:cover
SLOW := \
	csum/csum.sby:bmc \
	echo/echo.sby:bmc \
	rmii/rmii.sby:bmc \
	rmii/rmii.sby:loop_cover \
	engine/engine.sby:cover \
	netrx/netrx.sby:cover \
	netrx/netrx.sby:bmc \
	engine/engine.sby:bmc \
	rmii/rmii.sby:loopback \
	ptpclk/ptpclk.sby:bmc \
	appmux/appmux.sby:bmc \
	tcpsrv/tcpsrv.sby:bmc

DIRS := crc csum rmii echo engine netrx ptpclk appmux tcpsrv

.PHONY: all slow clean $(DIRS)
all:
	@python3 run.py $(QUICK)
slow:
	@python3 run.py $(SLOW)
$(DIRS):
	@python3 run.py $(filter $@/%,$(QUICK))
clean:
	rm -rf */*_prove */*_cover */*_bmc */*_loopback */*_loop_cover results.txt
