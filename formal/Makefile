# Formal verification of the SoC with SymbiYosys. See docs/learn/15-formal.md.
#
#   ./setup.sh                 install the tools (once)
#   make -C formal             every proof and cover below, then a summary
#   make -C formal pe_array    one directory's tasks
#   make -C formal clean
#   python3 formal/mutate.py   inject the known bugs in mutate.py into a copy of the RTL, check each proof catches its own
#
# Each directory has <name>.sby (the tasks) and <name>_formal.sv (the harness).
# A task passes when sby prints DONE (PASS). The slow ones are marked; the rest take seconds.

TASKS := \
	pe_array/pe_array.sby:prove_2x3 \
	pe_array/pe_array.sby:prove_3x2 \
	pe_array/pe_array.sby:prove_4x4 \
	pe_array/pe_array.sby:prove_8x8 \
	pe_array/pe_array.sby:bmc_matmul \
	pe_array/pe_array.sby:cover \
	pe_array/pe_array.sby:pipe_prove_2x3 \
	pe_array/pe_array.sby:pipe_prove_3x2 \
	pe_array/pe_array.sby:pipe_prove_4x4 \
	pe_array/pe_array.sby:pipe_bmc_matmul \
	pe_array/pe_array.sby:pipe_cover \
	requant/requant.sby:prove \
	requant/requant.sby:cover \
	accel_engine/accel_engine.sby:prove_small \
	accel_engine/accel_engine.sby:prove_big \
	accel_engine/accel_engine.sby:prove_big_load \
	accel_engine/accel_engine.sby:prove_small_pipe \
	accel_engine/accel_engine.sby:bmc_small_pipe \
	accel_engine/accel_engine.sby:cover_small_pipe \
	accel_engine/accel_engine.sby:bmc_small \
	accel_engine/accel_engine.sby:cover_small \
	accel_engine/accel_engine.sby:cover_big \
	accel_engine/accel_engine.sby:prove_big_wc \
	accel_engine/accel_engine.sby:cover_big_wc \
	accel_engine/accel_engine.sby:bmc_big_zs \
	accel_engine/accel_engine.sby:cover_big_zs \
	accel_top/accel_top.sby:prove \
	accel_top/accel_top.sby:cover \
	bus/fabric.sby:prove \
	bus/fabric.sby:prove_big \
	bus/fabric.sby:prove_kws \
	bus/fabric.sby:prove_sd \
	bus/fabric.sby:cover \
	bus/fabric.sby:cover_big \
	bus/fabric.sby:cover_kws \
	bus/fabric.sby:cover_sd \
	bus/fabric.sby:prove_nic \
	bus/fabric.sby:cover_nic \
	bus/fabric.sby:prove_llm \
	bus/fabric.sby:cover_llm \
	bus/fabric.sby:prove_learn \
	bus/fabric.sby:cover_learn \
	servo/servo.sby:prove \
	drop/drop.sby:prove \
	drop/drop.sby:cover \
	vospi/vospi.sby:prove \
	vospi/vospi.sby:cover \
	servo/servo.sby:cover \
	stepper/stepper.sby:prove \
	ddr_arb/ddr_arb.sby:prove \
	ddr_arb/ddr_arb.sby:cover \
	mve/mve.sby:prove \
	mve/mve.sby:cover \
	odl/odl.sby:prove \
	odl/odl.sby:cover \
	stepper/stepper.sby:cover \
	uart/uart.sby:prove \
	uart/uart.sby:bmc \
	uart/uart.sby:cover \
	uart/uart.sby:loopback \
	sd/sd_spi.sby:prove \
	sd/sd_spi.sby:cover \
	sbu/sbu.sby:lock \
	sbu/sbu.sby:lock_prod \
	sbu/sbu.sby:engine \
	sbu/sbu.sby:cover_lock \
	sbu/sbu.sby:cover_lock_prod \
	sbu/sbu.sby:cover_engine \
	nic/nic.sby:prove \
	nic/nic.sby:bmc \
	nic/nic.sby:cover \
	systolic/gemm.sby:os_333 \
	systolic/gemm.sby:cover_os_333 \
	systolic/gemm.sby:pipe_333 \
	systolic/gemm.sby:cover_pipe_333 \
	systolic/gemm.sby:ws_333 \
	systolic/gemm.sby:cover_ws_333 \
	systolic/gemm.sby:os_k1 \
	systolic/gemm.sby:cover_os_k1 \
	systolic/gemm.sby:pipe_k1 \
	systolic/gemm.sby:cover_pipe_k1 \
	systolic/gemm.sby:ws_k1 \
	systolic/gemm.sby:cover_ws_k1 \
	systolic/gemm.sby:os_m1 \
	systolic/gemm.sby:cover_os_m1 \
	systolic/gemm.sby:pipe_m1 \
	systolic/gemm.sby:cover_pipe_m1 \
	systolic/gemm.sby:ws_m1 \
	systolic/gemm.sby:cover_ws_m1 \
	systolic/gemm.sby:os_r4c2_k3 \
	systolic/gemm.sby:cover_os_r4c2_k3 \
	systolic/gemm.sby:pipe_r4c2_k3 \
	systolic/gemm.sby:cover_pipe_r4c2_k3 \
	systolic/gemm.sby:ws_r4c2_m3 \
	systolic/gemm.sby:cover_ws_r4c2_m3 \
	gp_simt/gp_simt.sby:prove_any \
	gp_simt/gp_simt.sby:prove_p1 \
	gp_simt/gp_simt.sby:prove_p2 \
	gp_simt/gp_simt.sby:prove_p3 \
	gp_simt/gp_simt.sby:cover_p1 \
	gp_simt/gp_simt.sby:cover_p2 \
	gp_simt/gp_simt.sby:cover_p3 \
	vs_bufctl/vs_bufctl.sby:prove \
	vs_bufctl/vs_bufctl.sby:cover \
	wind/wind.sby:pos \
	wind/wind.sby:ctl \
	wind/wind.sby:cover \
	sr_conv/sr_conv.sby:prove_l1 \
	sr_conv/sr_conv.sby:prove_c2 \
	sr_conv/sr_conv.sby:bmc \
	sr_conv/sr_conv.sby:cover \
	kv_tx/kv_tx.sby:prove \
	kv_tx/kv_tx.sby:cover \
	kv_rx/kv_rx.sby:prove2 \
	kv_rx/kv_rx.sby:prove4 \
	kv_rx/kv_rx.sby:cover \
	sd_bufctl/sd_bufctl.sby:prove \
	sd_bufctl/sd_bufctl.sby:cover \
	ld_ctl/ld_ctl.sby:prove \
	ld_ctl/ld_ctl.sby:cover \
	ld_rot/ld_rot.sby:prove \
	dn_pe/dn_pe.sby:prove \
	dn_pe/dn_pe.sby:prove_r2 \
	dn_pe/dn_pe.sby:prove_r4 \
	dn_pe/dn_pe.sby:cover \
	rd_fft/rd_fft.sby:dl \
	rd_fft/rd_fft.sby:s0 \
	rd_fft/rd_fft.sby:s0_halve \
	rd_fft/rd_fft.sby:s2 \
	rd_fft/rd_fft.sby:s3 \
	rd_fft/rd_fft.sby:cover \
	rd_rank/rd_rank.sby:prove \
	rd_rank/rd_rank.sby:cover \
	ct_div/ct_div.sby:prove \
	ct_div/ct_div.sby:cover \
	ct_in/ct_in.sby:prove \
	ct_in/ct_in.sby:cover \
	mk_udp/mk_udp.sby:prove \
	mk_udp/mk_udp.sby:cover \
	gx_udp/gx_udp.sby:prove \
	gx_udp/gx_udp.sby:cover \
	qs_agen/qs_agen.sby:prove \
	qs_agen/qs_agen.sby:cover \
	sl_line/sl_line.sby:prove \
	sl_line/sl_line.sby:cover \
	si_udp/si_udp.sby:prove \
	si_udp/si_udp.sby:cover \
	ab_udp/ab_udp.sby:prove \
	ab_udp/ab_udp.sby:cover \
	fm_udp/fm_udp.sby:prove \
	fm_udp/fm_udp.sby:cover \
	tt_edit/tt_edit.sby:prove \
	tt_edit/tt_edit.sby:cover \
	rl_game/rl_game.sby:prove \
	rl_game/rl_game.sby:cover \
	rl_lane/rl_lane.sby:bmc \
	rl_lane/rl_lane.sby:cover

DIRS := $(sort $(foreach t,$(TASKS),$(firstword $(subst /, ,$(t)))))

.PHONY: all clean kvs $(DIRS)
all:
	@python3 run.py $(TASKS)

$(DIRS):
	@python3 run.py $(filter $@/%,$(TASKS))

kvs:
	@python3 run.py $(filter kv_%,$(TASKS))

clean:
	rm -rf */*_prove* */*_cover* */*_bmc* */*_loopback accel_engine/accel_engine accel_top/accel_top bus/fabric servo/servo ddr_arb/ddr_arb mve/mve odl/odl stepper/stepper drop/drop vospi/vospi pe_array/pe_array requant/requant uart/uart sd/sd_spi sbu/sbu_lock sbu/sbu_lock_prod sbu/sbu_engine nic/nic gp_simt/gp_simt vs_bufctl/vs_bufctl wind/wind sr_conv/sr_conv kv_tx/kv_tx kv_rx/kv_rx sd_bufctl/sd_bufctl ld_ctl/ld_ctl ld_rot/ld_rot dn_pe/dn_pe rd_fft/rd_fft_dl rd_fft/rd_fft_s0 rd_fft/rd_fft_s0_halve rd_fft/rd_fft_s2 rd_fft/rd_fft_s3 systolic/gemm_*/ ct_div/ct_div ct_in/ct_in mk_udp/mk_udp gx_udp/gx_udp qs_agen/qs_agen sl_line/sl_line si_udp/si_udp ab_udp/ab_udp fm_udp/fm_udp tt_edit/tt_edit rl_game/rl_game rl_lane/rl_lane results.txt
