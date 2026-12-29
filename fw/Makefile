# Firmware for the CNN SoC. Builds against the core's crt0.S and a local link.ld
# whose LENGTH matches the SoC's MEM_WORDS (4096 words = 16 KiB).
#   make -C fw            all programs -> build/<prog>.hex
#   make -C fw clean all CLK_MHZ=50   for a -clk_mhz 50 build (fw/people.h's uptime and periods)
.DEFAULT_GOAL := all
RISCV   ?= riscv64-unknown-elf-
CORE    := ../ip/riscv-core
BUILD   := build
PROGS   := count memtest infer swbase swbase_m swnn swnn_soft swnn_rqsoft systest detect boardtest pintest sar sar_poll irqdemo kws rtos gdbdemo ddrboot sdboot coremark gfx fpbench_soft fpbench fpbench_fma rtos_f llm llmchat sboot sboot_sw learn swvec gps wg wg_sim wg50 wg50_sim
CLK_MHZ ?= 100
# rv32im: the core has the M extension (rv32i_mdu), so * / % are single instructions
CFLAGS  := -march=rv32im_zicsr -mabi=ilp32 -Os -ffreestanding -nostdlib -nostartfiles \
           -fno-builtin -ffunction-sections -fdata-sections -Wall -Wextra -I. -DCLK_HZ=$(CLK_MHZ)000000u
# detect (the smart camera + people counter + sound tracker + DDR2 weight loading) outgrew
# 16 KiB: it links for 32 KiB (link32.ld), so its SoC has MEM_WORDS = 8192. Shared
# prologue/epilogue routines still save ~600 bytes, for a few cycles per call
$(BUILD)/detect.elf: CFLAGS += -msave-restore
$(BUILD)/detect.elf: LDSCRIPT := link32.ld
# its deepest path (main -> overlay -> decode_boxes -> a UDP report) takes 560 bytes of stack
# (-fstack-usage, and the low-water mark dv/tests/test_cam_soc.py measures); the link fails if
# .bss grows into that. It was 864 bytes before fw/boxes.h kept its candidates as cell numbers,
# which ran the stack into the people counter's variables
$(BUILD)/detect.elf: LDFLAGS += -Wl,--defsym=STACK_MIN=576
$(BUILD)/sar.elf $(BUILD)/sar_poll.elf: CFLAGS += -msave-restore
# the drone payload (thermal + colour + MAVLink + voice) outgrew 16 KiB: it links for 32 KiB
# (link32.ld), the detector board top's MEM_WORDS = 8192
$(BUILD)/sar.elf $(BUILD)/sar_poll.elf: LDSCRIPT := link32.ld
# gp-relative relaxation of crt0's _stack_top load overflows in this layout (ld 2.42)
$(BUILD)/sar.elf $(BUILD)/sar_poll.elf: LDFLAGS += -Wl,--no-relax-gp
# its deepest call path takes ~1 KB of stack (-fstack-usage, see rgb_boxes in sar.c), plus the
# MAVLink interrupt handler's 48 bytes on top of it; 32 KiB leaves room
$(BUILD)/sar.elf $(BUILD)/sar_poll.elf: LDFLAGS += -Wl,--defsym=STACK_MIN=2048
# sar_poll: the same program with the old polled MAVLink driver (-DSAR_POLL), kept so
# make -C dv sar_link can measure what the interrupts buy (docs/learn/25-interrupt-driven-uart.md)
$(BUILD)/sar_poll.elf: CFLAGS += -DSAR_POLL
$(BUILD)/sar_poll.elf: sar.c $(wildcard *.h) link32.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(CFLAGS) $(LDFLAGS) $(CORE)/sw/crt0.S $< -o $@ -lgcc
	@$(RISCV)size $@ | tail -1
# swbase is the no-M software baseline (its multiplies are shift-and-add loops), so it stays
# rv32i. swbase_m is the same network with plain '*' built for rv32im: the CPU with its
# hardware multiplier, for docs/learn/28-hardware-multiply.md's numbers
$(BUILD)/swbase.elf: CFLAGS := $(subst -march=rv32im_zicsr,-march=rv32i_zicsr,$(CFLAGS))
$(BUILD)/swbase_m.elf: CFLAGS += -DHW_MUL
$(BUILD)/swbase_m.elf: swbase.c $(wildcard *.h) link.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(CFLAGS) $(LDFLAGS) $(CORE)/sw/crt0.S $< -o $@ -lgcc
	@$(RISCV)size $@ | tail -1
# swnn: the network with the core's packed int8 MAC instructions (Xjfnn, fw/nn.h, guide 38).
# swnn_soft is the same file with each instruction written as C (-DNN_SOFT): rv32im only, the
# same algorithm and data layout, so the two differ by the instructions alone
# (the C versions inline into a bigger program than 16 KiB: 32 KiB like detect, the same
# single-cycle on-chip memory, so the timing is unchanged)
$(BUILD)/swnn_soft.elf: CFLAGS += -DNN_SOFT
$(BUILD)/swnn_soft.elf: LDSCRIPT := link32.ld
$(BUILD)/swnn_soft.elf: swnn.c $(wildcard *.h) link32.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(CFLAGS) $(LDFLAGS) $(CORE)/sw/crt0.S $< -o $@ -lgcc
	@$(RISCV)size $@ | tail -1
# swnn_rqsoft: nn.mac and nn.acc, the requant in C (-DNN_RQ_SOFT): what nn.rq is worth
$(BUILD)/swnn_rqsoft.elf: CFLAGS += -DNN_RQ_SOFT
$(BUILD)/swnn_rqsoft.elf: LDSCRIPT := link32.ld
$(BUILD)/swnn_rqsoft.elf: swnn.c $(wildcard *.h) link32.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(CFLAGS) $(LDFLAGS) $(CORE)/sw/crt0.S $< -o $@ -lgcc
	@$(RISCV)size $@ | tail -1
# swvec: the network with the core's vector unit (RVV 1.0 Zve32x intrinsics, <riscv_vector.h>;
# guide 54). Runs on the V build only (soc V_EXT=1): crt0 turns mstatus.VS on
$(BUILD)/swvec.elf: CFLAGS := $(subst -march=rv32im_zicsr,-march=rv32im_zicsr_zve32x,$(CFLAGS))
# rtos: FreeRTOS (the unmodified kernel in freertos/, V11.3.3, with its GCC/RISC-V port) and
# fw/rtos.c's tasks (docs/learn/33-freertos.md). 32 KiB like detect; the port's interrupt stack
# is the top of RAM that main() ran on, which nothing uses once the scheduler has started
RTOS_PORT := freertos/portable/GCC/RISC-V
RTOS_SRC  := rtos.c rtos/libc.c rtos/regtest.S freertos/tasks.c freertos/queue.c freertos/list.c \
             $(RTOS_PORT)/port.c $(RTOS_PORT)/portASM.S
RTOS_INC  := -Irtos -Ifreertos/include -I$(RTOS_PORT) -I$(RTOS_PORT)/chip_specific_extensions/RV32I_CLINT_no_extensions
$(BUILD)/rtos.elf: $(RTOS_SRC) $(wildcard rtos/*.h freertos/include/*.h $(RTOS_PORT)/*.h $(RTOS_PORT)/*/*/*.h) soc.h irq.h accel.h model_params.h golden_scores.h link32.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(CFLAGS) $(RTOS_INC) -T link32.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
		-Wl,--defsym=__freertos_irq_stack_top=_stack_top -Wl,--defsym=STACK_MIN=512 \
		$(CORE)/sw/crt0.S $(RTOS_SRC) -o $@ -lgcc
	@$(RISCV)size $@ | tail -1
# fpbench (guide 43): one float workload, soft-float (rv32im, libgcc) against the core's FPU
# (rv32imf, hard-float ABI), with each a*b+c rounded twice like the soft build (must match it
# bit for bit) and with fused multiply-adds. 32 KiB like detect
FP_CFLAGS = $(subst -march=rv32im_zicsr -mabi=ilp32,-march=rv32imf_zicsr -mabi=ilp32f,$(CFLAGS)) -fno-math-errno
$(BUILD)/fpbench_soft.elf $(BUILD)/fpbench.elf $(BUILD)/fpbench_fma.elf: fpbench.c soc.h link32.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(FPB_FLAGS) -T link32.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
		$(CORE)/sw/crt0.S fpbench.c -o $@ -lgcc
	@$(RISCV)size $@ | tail -1
$(BUILD)/fpbench_soft.elf: FPB_FLAGS = $(CFLAGS) -ffp-contract=off
$(BUILD)/fpbench.elf:      FPB_FLAGS = $(FP_CFLAGS) -ffp-contract=off
$(BUILD)/fpbench_fma.elf:  FPB_FLAGS = $(FP_CFLAGS) -ffp-contract=fast -DFP_FUSED

# rtos_f: the same FreeRTOS program on the F build (rv32imf, hard-float ABI) with the port's FPU
# support (configENABLE_FPU: f0-f31 and fcsr saved per task while FS is Dirty) and two more
# tasks checking every FP register across switches (rtos/fregtest.S)
# (64 KiB: link64.ld, MEM_WORDS = 16384; the hard-float build adds the FP context code and stacks)
$(BUILD)/rtos_f.elf: $(RTOS_SRC) rtos/fregtest.S $(wildcard rtos/*.h freertos/include/*.h $(RTOS_PORT)/*.h $(RTOS_PORT)/*/*/*.h) soc.h irq.h accel.h model_params.h golden_scores.h link64.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(FP_CFLAGS) -DconfigENABLE_FPU=1 -DRTOS_FPU $(RTOS_INC) -T link64.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
		-Wl,--defsym=__freertos_irq_stack_top=_stack_top -Wl,--defsym=STACK_MIN=512 \
		$(CORE)/sw/crt0.S $(RTOS_SRC) rtos/fregtest.S -o $@ -lgcc
	@$(RISCV)size $@ | tail -1

# gdbdemo is for the debugger (guide 36): debug info, and -Og so every variable and line is
# where GDB expects it
$(BUILD)/gdbdemo.elf: CFLAGS := $(subst -Os,-Og -g,$(CFLAGS))
# programs that run from DDR2 through the CPU's caches (guide 37): linked at 0x8010_0000
# (link_ddr.ld), finished by mkddrimg.py into hex/<prog>.ddr.hex (one 128-bit word per line, the
# DDR2 model's image) and build/<prog>.img (for host/load_ddr.py). ddrboot, the on-chip boot
# loader that starts them, is an ordinary program
DDR_PROGS := ddrmnist ddrcoremark smptest sbhello sbtest
$(BUILD)/ddr_%.bin: ../mem/%.hex hex2bin.py
	@mkdir -p $(BUILD)
	python3 hex2bin.py $< $@
$(BUILD)/ddrmnist.elf: ddrmnist.c ddr_data.S soc.h model_params.h golden_scores.h link_ddr.ld $(CORE)/sw/crt0.S \
		$(BUILD)/ddr_weights.bin $(BUILD)/ddr_bias.bin $(BUILD)/ddr_images.bin
	$(RISCV)gcc $(CFLAGS) -T link_ddr.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
		$(CORE)/sw/crt0.S ddrmnist.c ddr_data.S -o $@ -lgcc
	@$(RISCV)size $@ | tail -1
# smptest: the two-hart self-test (guide 42), both harts from DDR2, with atomics (rv32ima)
$(BUILD)/smptest.elf: smptest.c smp_start.S soc.h irq.h link_ddr.ld
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(subst -march=rv32im_zicsr,-march=rv32ima_zicsr_zifencei,$(CFLAGS)) -T link_ddr.ld \
		-Wl,--gc-sections -Wl,--no-warn-rwx-segments smp_start.S smptest.c -o $@ -lgcc
	@$(RISCV)size $@ | tail -1
hex/%.ddr.hex: $(BUILD)/%.elf mkddrimg.py
	@mkdir -p hex
	$(RISCV)objcopy -O binary $< $(BUILD)/$*.bin
	python3 mkddrimg.py $(BUILD)/$*.bin $@ $(BUILD)/$*.img
# CoreMark (coremark/README.md): the same sources from the on-chip memory (coremark, 32 KiB) and
# from DDR2 through the caches (ddrcoremark), CM_ITER iterations, -O2 as CoreMark is usually built
CM_ITER ?= 10
CM_SRC  := coremark/core_list_join.c coremark/core_main.c coremark/core_matrix.c coremark/core_state.c \
           coremark/core_util.c coremark/core_portme.c coremark/ee_printf.c coremark/cm_main.c rtos/libc.c
CM_FLAGS = $(subst -Os,-O2,$(CFLAGS)) -Icoremark -Irtos -DITERATIONS=$(CM_ITER) -DPERFORMANCE_RUN=1 \
           -DFLAGS_STR='"-O2"' -Wno-unused-parameter -Wno-implicit-fallthrough
CM_DEPS := $(CM_SRC) $(wildcard coremark/*.h) soc.h $(CORE)/sw/crt0.S
$(BUILD)/coremark.elf: $(CM_DEPS) link32.ld
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(CM_FLAGS) -c coremark/core_main.c -Dmain=coremark_main -o $(BUILD)/cm_core_main_tcm.o
	$(RISCV)gcc $(CM_FLAGS) -T link32.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments -Wl,--defsym=STACK_MIN=2048 \
		$(CORE)/sw/crt0.S $(filter-out coremark/core_main.c,$(CM_SRC)) $(BUILD)/cm_core_main_tcm.o -o $@ -lgcc
	@$(RISCV)size $@ | tail -1
$(BUILD)/ddrcoremark.elf: $(CM_DEPS) link_ddr.ld
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(CM_FLAGS) -c coremark/core_main.c -Dmain=coremark_main -o $(BUILD)/cm_core_main_ddr.o
	$(RISCV)gcc $(CM_FLAGS) -T link_ddr.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
		$(CORE)/sw/crt0.S $(filter-out coremark/core_main.c,$(CM_SRC)) $(BUILD)/cm_core_main_ddr.o -o $@ -lgcc
	@$(RISCV)size $@ | tail -1

# gfx: the 3D graphics demo (guide 39); its torus tables and vertex array take ~13 KiB, so it
# links for 32 KiB like detect (the GFX build's MEM_WORDS = 8192)
$(BUILD)/gfx.elf: LDSCRIPT := link32.ld
# learn (guide 50): the CPU's copy of the layer for training without the engine (fw/odl_sw.h,
# 8 KB) needs 32 KiB like detect; the LEARN build's MEM_WORDS = 8192
$(BUILD)/learn.elf: LDSCRIPT := link32.ld
$(BUILD)/learn.elf: learn.c odl.h odl_sw.h learn_params.h
$(BUILD)/gfx.elf: gfx3d.h gfx_mesh.h

# llm: the tiny language model (guide 46) on the LLM build: integer fixed point around the matrix
# engine's int8 products (the PC reference, llm/model/llm_ref.c, runs the same fw/llm_model.h).
# The per-row multipliers and the key/value scales take ~30 KiB: 64 KiB (link64.ld, MEM_WORDS = 16384)
$(BUILD)/llm.elf: llm.c llm_hw.h llm_model.h llm_params.h llm_exp2.h soc.h nn.h link64.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(CFLAGS) -O2 -T link64.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
		-Wl,--defsym=STACK_MIN=2048 $(CORE)/sw/crt0.S llm.c -o $@ -lgcc
	@$(RISCV)size $@ | tail -1

# llmchat: the same model as a chat program for the board (guide 47, board/nexys_a7_llm_top.sv):
# the PC loads the model image into DDR2 and sends prompts (host/llm_chat.py). fence.i (after a
# load) needs zifencei. llm_sum.h is the image's checksum, so the program knows a good model
$(BUILD)/llmchat.elf: llmchat.c llm_hw.h llm_model.h llm_params.h llm_exp2.h llm_sum.h soc.h nn.h link64.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(subst -march=rv32im_zicsr,-march=rv32im_zicsr_zifencei,$(CFLAGS)) -O2 -T link64.ld \
		-Wl,--gc-sections -Wl,--no-warn-rwx-segments \
		-Wl,--defsym=STACK_MIN=2048 $(CORE)/sw/crt0.S llmchat.c -o $@ -lgcc
	@$(RISCV)size $@ | tail -1
llm_sum.h: ../mem/llm/model.hex mkllmsum.py
	python3 mkllmsum.py $< $@

# the secure boot ROM (guide 49): sboot with the secure boot unit's SHA-256 engine, sboot_sw the
# same source with SHA-256 in software (-DSB_SW), for the boot-time comparison. link_sboot.ld
# fails the link if any constant table or initialised variable lands in the data memory, and
# switches must not become tables. 3 KB of stack: the LMS chain ends (67 x 32 bytes at most)
SB_CFLAGS = $(subst -march=rv32im_zicsr,-march=rv32im_zicsr_zifencei,$(CFLAGS)) -fno-jump-tables -fno-tree-switch-conversion
SB_DEPS   = sboot.c sb_hash.h hss_verify.h soc.h link_sboot.ld $(CORE)/sw/crt0.S
$(BUILD)/sboot.elf: $(SB_DEPS)
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(SB_CFLAGS) -T link_sboot.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
		-Wl,--defsym=STACK_MIN=3072 $(CORE)/sw/crt0.S sboot.c -o $@ -lgcc
	@$(RISCV)size $@ | tail -1
$(BUILD)/sboot_sw.elf: $(SB_DEPS)
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(SB_CFLAGS) -DSB_SW -T link_sboot.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
		-Wl,--defsym=STACK_MIN=3072 $(CORE)/sw/crt0.S sboot.c -o $@ -lgcc
	@$(RISCV)size $@ | tail -1
# programs for it to start: sbhello reports the boot and checks the lock, sbtest runs the ROM's
# verifier on the engine against RFC 8554's test cases (DDR2 programs, signed by make sb-test)
$(BUILD)/sbhello.elf: sbhello.c soc.h link_ddr.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(CFLAGS) -T link_ddr.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
		$(CORE)/sw/crt0.S sbhello.c -o $@ -lgcc
	@$(RISCV)size $@ | tail -1
$(BUILD)/sbtest.elf: sbtest.c sb_hash.h hss_verify.h sb_rfc_vectors.h soc.h link_ddr.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(CFLAGS) -T link_ddr.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
		$(CORE)/sw/crt0.S sbtest.c -o $@ -lgcc
	@$(RISCV)size $@ | tail -1
sb_rfc_vectors.h: ../sboot/vectors/rfc8554_appendix_f.txt ../sboot/host/mkvectors.py
	python3 ../sboot/host/mkvectors.py $< $@

# gps: the GPS receiver (guide 56) on the GPS build: navigation message, ephemerides and the
# position fix in double precision (libgcc's soft-float; fw/gps_math.h for sqrt/sin/cos/atan).
# 64 KiB (link64.ld, the GPS build's MEM_WORDS = 16384)
$(BUILD)/gps.elf: gps.c gps_hw.h gps_nav.h gps_math.h gps_params.h soc.h link64.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(CFLAGS) -T link64.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
		-Wl,--defsym=STACK_MIN=2048 $(CORE)/sw/crt0.S gps.c -o $@ -lgcc
	@$(RISCV)size $@ | tail -1

# wg: the WireGuard endpoint (guide 62) on the WG build: the handshake, keypair slots and timers
# (the hardware moves the packets). 32 KiB (link32.ld, the WG build's MEM_WORDS = 8192).
# wg_sim is the same program with every protocol timer WG_TDIV times shorter, because the
# simulation runs about that much slower than a board (~0.8 M clocks/s) (make wg-soc-test); never put it on a board
WG_TDIV ?= 100
$(BUILD)/wg_sim.elf: CFLAGS += -DWG_TDIV=$(WG_TDIV)
# wg50 and wg50_sim: the same two for the 50 MHz board build (nexys_a7_wg_top -clk_mhz 50, which
# scripts/build.tcl gives wg50.hex), whatever CLK_MHZ says: the timers and the handshake's
# timestamps count mcycle, so the firmware must know the clock it runs at
$(BUILD)/wg50.elf $(BUILD)/wg50_sim.elf: CFLAGS := $(subst -DCLK_HZ=$(CLK_MHZ)000000u,-DCLK_HZ=50000000u,$(CFLAGS))
$(BUILD)/wg50_sim.elf: CFLAGS += -DWG_TDIV=$(WG_TDIV)
$(BUILD)/wg.elf $(BUILD)/wg_sim.elf $(BUILD)/wg50.elf $(BUILD)/wg50_sim.elf: wg.c wg_hw.h wg_crypto.h wg_keys.h soc.h link32.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(CFLAGS) -T link32.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
		-Wl,--defsym=STACK_MIN=2048 $(CORE)/sw/crt0.S wg.c -o $@ -lgcc
	@$(RISCV)size $@ | tail -1

# ddrboot and sdboot (the xv6 board build's boot loader, guide 67) run fence.i, which needs
# zifencei in -march
$(BUILD)/ddrboot.elf $(BUILD)/sdboot.elf: CFLAGS := $(subst -march=rv32im_zicsr,-march=rv32im_zicsr_zifencei,$(CFLAGS))

LDSCRIPT ?= link.ld
LDFLAGS = -T $(LDSCRIPT) -Wl,--gc-sections -Wl,--no-warn-rwx-segments

# hex/ is committed, so the Vivado build works on a machine without the RISC-V
# toolchain. make keeps it in step with the sources.
all: $(PROGS:%=hex/%.hex) hex/detect.end $(DDR_PROGS:%=hex/%.ddr.hex)

hex/%.hex: $(BUILD)/%.hex
	@mkdir -p hex
	cp $< $@

# the end of .bss beside the image, so dv/cam_soc can check the stack never reached it
hex/%.end: $(BUILD)/%.elf
	$(RISCV)nm $< | awk '$$3 == "_end" { print $$1 }' > $@

$(BUILD)/%.elf: %.c soc.h accel.h model_params.h golden_scores.h det_params.h det_boxes.h det_aerial_params.h det_aerial_boxes.h boxes.h smartcam.h counter.h people.h tracker.h soundcam.h ov7670.h geo.h mavlink.h sarcore.h zoom.h voice.h irq.h kws_params.h kws_golden.h link.ld link32.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(CFLAGS) $(LDFLAGS) $(CORE)/sw/crt0.S $< -o $@ -lgcc
	@$(RISCV)size $@ | tail -1

$(BUILD)/%.hex: $(BUILD)/%.elf
	$(RISCV)objcopy -O binary $< $(BUILD)/$*.bin
	python3 $(CORE)/tools/bin2hex.py $(BUILD)/$*.bin $@

clean:
	rm -rf $(BUILD)

.PHONY: all clean
.SECONDARY:
