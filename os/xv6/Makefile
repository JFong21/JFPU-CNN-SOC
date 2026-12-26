# xv6 on JFPU-CNN-SOC: the rv32 port (guide 41). Builds into build/:
#   build/kernel.elf    the kernel, linked at 0x8010_0000 with the file system inside
#   build/xv6.ddr.hex   the DDR2 image for the simulation's DDR2 model (fw/mkddrimg.py)
#   build/xv6.img       the same image for host/load_ddr.py (a board)
#   build/fs.img        the file system: README and the user programs
#
# From the SoC's top: make xv6-test (boots it in the Verilator model and talks to the shell).
# Based on xv6-riscv's Makefile (fe940f4); no qemu targets.

K = kernel
U = user
B = build

OBJS = \
  $B/$K/entry.o \
  $B/$K/start.o \
  $B/$K/console.o \
  $B/$K/printf.o \
  $B/$K/uart.o \
  $B/$K/kalloc.o \
  $B/$K/spinlock.o \
  $B/$K/string.o \
  $B/$K/main.o \
  $B/$K/vm.o \
  $B/$K/proc.o \
  $B/$K/swtch.o \
  $B/$K/trampoline.o \
  $B/$K/trap.o \
  $B/$K/syscall.o \
  $B/$K/sysproc.o \
  $B/$K/bio.o \
  $B/$K/fs.o \
  $B/$K/log.o \
  $B/$K/sleeplock.o \
  $B/$K/file.o \
  $B/$K/pipe.o \
  $B/$K/exec.o \
  $B/$K/sysfile.o \
  $B/$K/kernelvec.o \
  $B/$K/ramdisk.o \
  $B/$K/sd.o \
  $B/$K/nic.o \
  $B/$K/net.o \
  $B/$K/sysnet.o \
  $B/$K/fsimg.o

TOOLPREFIX ?= riscv64-unknown-elf-
CC      = $(TOOLPREFIX)gcc
OBJCOPY = $(TOOLPREFIX)objcopy
OBJDUMP = $(TOOLPREFIX)objdump

# the core: RV32IMA with Zicsr/Zifencei, S and U modes, Sv32 (MMU=1 A_EXT=1)
ARCH    = -march=rv32ima_zicsr_zifencei -mabi=ilp32

CFLAGS = -Wall -Werror -O -fno-omit-frame-pointer -ggdb -gdwarf-2
CFLAGS += -MD $(ARCH)
CFLAGS += -mcmodel=medany
CFLAGS += -ffreestanding -fno-common -nostdlib -mno-relax
CFLAGS += -fno-builtin-strncpy -fno-builtin-strncmp -fno-builtin-strlen -fno-builtin-memset
CFLAGS += -fno-builtin-memmove -fno-builtin-memcmp -fno-builtin-log -fno-builtin-bzero
CFLAGS += -fno-builtin-strchr -fno-builtin-exit -fno-builtin-malloc -fno-builtin-putc
CFLAGS += -fno-builtin-free
CFLAGS += -fno-builtin-memcpy -Wno-main
CFLAGS += -fno-builtin-printf -fno-builtin-fprintf -fno-builtin-vprintf
CFLAGS += -I.
CFLAGS += -fno-stack-protector -fno-pie -no-pie

LDFLAGS = -nostdlib -Wl,-z,max-page-size=4096 -Wl,--no-warn-rwx-segments
LIBGCC  = $(shell $(CC) $(ARCH) -print-libgcc-file-name)

SOC = ../..

all: $B/xv6.ddr.hex

$B/xv6.ddr.hex: $B/kernel.elf
	$(OBJCOPY) -O binary -j .text -j .rodata -j .data $< $B/kernel.bin
	python3 $(SOC)/fw/mkddrimg.py $B/kernel.bin $@ $B/xv6.img

$B/kernel.elf: $(OBJS) $K/kernel.ld
	$(CC) $(CFLAGS) $(LDFLAGS) -T $K/kernel.ld -o $@ $(OBJS) $(LIBGCC)
	$(OBJDUMP) -S $@ > $B/kernel.asm
	$(OBJDUMP) -t $@ | sed '1,/SYMBOL TABLE/d; s/ .* / /; /^$$/d' > $B/kernel.sym

$B/$K/%.o: $K/%.c
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) -c -o $@ $<

$B/$K/%.o: $K/%.S
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) -c -o $@ $<

# the file system image goes into the kernel's data
$B/$K/fsimg.o: $K/fsimg.S $B/fs.img
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) -Wa,-I$B -c -o $@ $<

ULIB = $B/$U/ulib.o $B/$U/usys.o $B/$U/printf.o $B/$U/umalloc.o

$B/$U/%.o: $U/%.c
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) -c -o $@ $<

$B/$U/_%: $B/$U/%.o $(ULIB) $U/user.ld
	$(CC) $(CFLAGS) $(LDFLAGS) -T $U/user.ld -o $@ $< $(ULIB) $(LIBGCC)
	$(OBJDUMP) -S $@ > $B/$U/$*.asm

$B/$U/usys.S: $U/usys.pl
	@mkdir -p $(@D)
	perl $U/usys.pl > $@

$B/$U/usys.o: $B/$U/usys.S
	$(CC) $(CFLAGS) -c -o $@ $<

$B/$U/_forktest: $B/$U/forktest.o $(ULIB)
	# forktest has less library code linked in - needs to be small
	# in order to be able to max out the proc table.
	$(CC) $(CFLAGS) $(LDFLAGS) -Wl,-N -e main -Wl,-Ttext=0 -o $@ $< $B/$U/ulib.o $B/$U/usys.o $(LIBGCC)

$B/mkfs: mkfs/mkfs.c $K/fs.h $K/param.h
	@mkdir -p $(@D)
	gcc -Werror -Wall -I. -o $@ mkfs/mkfs.c

.PRECIOUS: $B/$U/%.o

# usertests and grind are left out: they need more memory and time than a simulation has
UPROGS = cat echo forktest grep init kill ln ls mkdir rm sh stressfs wc zombie \
         ping udpecho udpsend netstat nettest
UBINS  = $(addprefix $B/$U/_,$(UPROGS))

$B/fs.img: $B/mkfs README $(UBINS)
	cp README $B/README
	cd $B && ./mkfs fs.img README $(addprefix $U/_,$(UPROGS))

-include $B/$K/*.d $B/$U/*.d

clean:
	rm -rf $B

.PHONY: all clean
