// The on-device learning engine (learn/rtl/odl.sv, slot 8, the LEARN build; guide 50): registers
// and the few helpers fw/learn.c uses. The arithmetic is learn/model/odl_ref.py's.
#pragma once
#include "soc.h"

#define ODL_BASE     0x18000000u
#define ODL_W(k, i)  REG(ODL_BASE + (uint32_t)(k) * 0x800u + (uint32_t)(i) * 4u)  // int16, sign-extended
#define ODL_CTRL     REG(ODL_BASE + 0x7000)     // W: 1 FWD, 2 TRAIN   R: [0] BUSY, [1] DONE
#define ODL_SLOT     REG(ODL_BASE + 0x7004)
#define ODL_COUNT    REG(ODL_BASE + 0x7008)
#define ODL_EPOCHS   REG(ODL_BASE + 0x700C)
#define ODL_KM       REG(ODL_BASE + 0x7010)
#define ODL_KS       REG(ODL_BASE + 0x7014)
#define ODL_LRM      REG(ODL_BASE + 0x7018)
#define ODL_LRS      REG(ODL_BASE + 0x701C)
#define ODL_BLRM     REG(ODL_BASE + 0x7020)
#define ODL_BLRS     REG(ODL_BASE + 0x7024)
#define ODL_PRED     REG(ODL_BASE + 0x7028)
#define ODL_RIGHT    REG(ODL_BASE + 0x702C)
#define ODL_STEPS    REG(ODL_BASE + 0x7030)
#define ODL_CYCLES   REG(ODL_BASE + 0x7034)
#define ODL_ID       REG(ODL_BASE + 0x7038)     // 0x4F444C31 "ODL1"
#define ODL_SCORE(k) REG(ODL_BASE + 0x7040 + 4u * (uint32_t)(k))
#define ODL_PROB(k)  REG(ODL_BASE + 0x7080 + 4u * (uint32_t)(k))
#define ODL_BIAS(k)  REG(ODL_BASE + 0x70C0 + 4u * (uint32_t)(k))
#define ODL_LABEL(s) REG(ODL_BASE + 0x7100 + 4u * (uint32_t)(s))
#define ODL_X(s)     (ODL_BASE + 0x8000u + (uint32_t)(s) * 0x200u)               // a slot's 400 bytes
#define ODL_FWD      0x1u
#define ODL_TRAIN    0x2u
#define ODL_BUSY     0x1u
#define ODL_DONE     0x2u
#define ODL_NSLOT    64
#define ODL_IN       400
#define ODL_OUT      10

static inline void odl_wait(void) {
    while (ODL_CTRL & ODL_BUSY) ;
}

// start a command and wait for it: FWD on slot, or TRAIN over count slots from slot, epochs times
static inline void odl_run(uint32_t cmd, uint32_t slot, uint32_t count, uint32_t epochs) {
    ODL_SLOT   = slot;
    ODL_COUNT  = count;
    ODL_EPOCHS = epochs;
    ODL_CTRL   = cmd;
    odl_wait();
}

// copy one feature vector (pool2's 400 bytes, 100 words) into a slot
static inline void odl_put_x(uint32_t slot, uint32_t src) {
    volatile uint32_t *s = (volatile uint32_t *)src;
    volatile uint32_t *d = (volatile uint32_t *)ODL_X(slot);
    for (int j = 0; j < ODL_IN / 4; j++) d[j] = s[j];
}
