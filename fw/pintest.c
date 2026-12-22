// Pin test for the detector board top (board/nexys_a7_det_top.sv), run by
// dv/tests/test_board_pins.py (make -C dv board_pins): a small monitor on the USB UART, so the
// testbench can reach every peripheral behind the top's pins through the real core and bus,
// and check what comes out of (and goes into) each pin. boardtest.c covers the clocking, reset,
// switches, LEDs, 7-seg, UART and PHY pins; this covers the rest: camera (SCCB both ways, XCLK,
// RESET, PWDN, the pixel bus into the frame RAM), VGA, the mic array, servo, stepper, the SAR
// payload (Lepton, MAVLink UART, release servo, strobe, siren) and the alarm pin.
//
// Commands (little endian), each answered so the testbench can pace itself:
//   'W' addr32 val32   bus write          -> 'k'
//   'R' addr32         bus read           -> val32
//   'S' reg            SCCB read (OV7670) -> the byte
//   'T' reg val        SCCB write         -> 'k'
// Anything else is answered with '?'.
#include "soc.h"

#define ETH_STATUS REG(0x15080000u)     // fw/ov7670.h's cam_start() names these; not used here
#define ST_FRAME   0x1u
#include "ov7670.h"

static uint8_t getc_(void) {
    while (!(UART_STATUS & UART_RX_VALID)) ;
    return (uint8_t)UART_DATA;
}

static uint32_t get32(void) {
    uint32_t v = 0;
    for (int i = 0; i < 4; i++) v |= (uint32_t)getc_() << (8 * i);
    return v;
}

void main(void) {
    UART_IRQ_EN = 0;
    LEDS = 0;
    for (;;) {
        uint8_t c = getc_();
        if (c == 'W') {
            uint32_t a = get32();
            uint32_t v = get32();
            REG(a) = v;
            uart_putc('k');
        } else if (c == 'R') {
            uart_put32(REG(get32()));
        } else if (c == 'S') {
            uart_putc((uint8_t)cam_rd(getc_()));
        } else if (c == 'T') {
            uint32_t r = getc_();
            cam_wr(r, getc_());
            uart_putc('k');
        } else {
            uart_putc('?');
        }
    }
}
