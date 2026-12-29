# Firmware for the many-core chip (docs/learn/66). Every tile runs the same image: the core's
# crt0.S, a 16 KiB data link whose loaded part fits the 8 KiB instruction memory (link.ld), rv32im.
#   make -C manycore/fw     -> build/<prog>.hex
RISCV  ?= riscv64-unknown-elf-
CORE   := ../../ip/riscv-core
BUILD  := build
PROGS  := demo nitest demo_gap
CFLAGS := -march=rv32im_zicsr -mabi=ilp32 -Os -ffreestanding -nostdlib -nostartfiles \
          -fno-builtin -ffunction-sections -fdata-sections -Wall -Wextra -I.
LDFLAGS := -Wl,--gc-sections -Wl,-T,link.ld -Wl,--defsym=STACK_MIN=512

all: $(PROGS:%=$(BUILD)/%.hex)

$(BUILD)/%.elf: %.c mc.h link.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(CFLAGS) $(LDFLAGS) $(CORE)/sw/crt0.S $< -o $@ -lgcc
	@$(RISCV)size $@ | tail -1

$(BUILD)/%.hex: $(BUILD)/%.elf
	$(RISCV)objcopy -O binary $< $(BUILD)/$*.bin
	python3 $(CORE)/tools/bin2hex.py $(BUILD)/$*.bin $@

# demo with a pause between the heat hand-outs (dv/test_demo.py test_demo_gap)
$(BUILD)/demo_gap.elf: demo.c mc.h link.ld $(CORE)/sw/crt0.S
	@mkdir -p $(BUILD)
	$(RISCV)gcc $(CFLAGS) -DHEAT_GAP=400 $(LDFLAGS) $(CORE)/sw/crt0.S $< -o $@ -lgcc
	@$(RISCV)size $@ | tail -1

.PRECIOUS: $(BUILD)/%.elf

clean:
	rm -rf $(BUILD)
.PHONY: all clean
