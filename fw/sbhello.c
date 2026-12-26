// A program for the secure boot ROM to start (guide 49, make sb-test): signed with the test key,
// it reports what the secure boot unit says about the boot, and checks that the lock holds against
// the program itself (it tries to undo every record and to switch the debugger on).
// Prints "sbhello: lock holds" and ends the simulation with pass, or fail. SW15 = 0 keeps it
// running afterwards instead (the JTAG test attaches to it).
#include "soc.h"

#define SBU         0x1A000000u
#define SB_BOOT     REG(SBU + 0x140)
#define SB_SVN      REG(SBU + 0x144)
#define SB_MEAS(k)  REG(SBU + 0x160 + 4 * (k))

static void hex8(uint32_t v) { puthex(v); }

void main(void) {
    uint32_t boot = SB_BOOT, svn = SB_SVN, meas[8];
    puts_("sbhello: booted, BOOT=0x"); hex8(boot);
    puts_(" SVN="); putdec(svn);
    puts_(" MEASURE=");
    for (int k = 0; k < 8; k++) { meas[k] = SB_MEAS(k); hex8(meas[k]); }
    putc_('\n');
    // everything below is ignored once LOCKED is set
    SB_BOOT = 0x3u;                 // VERIFIED | DBG_EN, LOCKED clear
    SB_BOOT = 0x80000003u;
    SB_SVN = 999;
    for (int k = 0; k < 8; k++) SB_MEAS(k) = 0;
    int ok = (boot & 0x80000001u) == 0x80000001u && SB_BOOT == boot && SB_SVN == svn;
    for (int k = 0; k < 8; k++) ok &= SB_MEAS(k) == meas[k];
    puts_(ok ? "sbhello: lock holds\n" : "sbhello: LOCK BROKEN\n");
    if ((SWITCHES >> 15) & 1) SCRATCH = ok ? SIM_PASS : SIM_FAIL;
    LEDS = ok ? 0xA5 : 0xFF;
    for (;;) ;
}
