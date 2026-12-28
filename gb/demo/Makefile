# Star Catcher, the console's demo cartridge. Needs RGBDS 0.9 (rgbasm, rgblink, rgbfix).
#   make            -> catcher.gb (+ catcher.hex for the board's ROM initial contents)
PY ?= python3
all: catcher.gb catcher.hex hello.gb

gfx.inc: gfx.py
	$(PY) gfx.py

catcher.o: catcher.asm hw.inc gfx.inc
	rgbasm -o $@ catcher.asm

# MBC1 + RAM + battery (03), 32 KiB ROM, 8 KiB RAM; header checksums only (no logo)
catcher.gb: catcher.o
	rgblink -m catcher.map -n catcher.sym -o $@ $<
	rgbfix -f hg -t "STARCATCHER" -m 0x03 -r 0x02 -p 0x00 $@

catcher.hex: catcher.gb
	$(PY) -c "import sys; d=open('catcher.gb','rb').read(); open('catcher.hex','w').write('\n'.join('%02x'%b for b in d)+'\n')"

hello.gb: hello.asm hw.inc
	rgbasm -o hello.o hello.asm
	rgblink -o $@ hello.o
	rgbfix -f hg -t "HELLO" -m 0x00 -p 0x00 $@

clean:
	rm -f catcher.o catcher.gb catcher.hex catcher.map catcher.sym hello.o hello.gb
