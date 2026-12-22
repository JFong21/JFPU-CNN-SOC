// The search-and-rescue drone payload (rtl/sar_io.sv on the detector SoC): finds people and
// fires from the air, works out where they are, and tells the pilot through the flight
// controller.
//
//   colour camera   OV7670 (fw/ov7670.h) -> the person detector (the accelerator) -> boxes
//   thermal camera  FLIR Lepton 3.5 -> rtl/thermal_stats.sv tiles -> fire and body heat
//   microphones     the 8-mic ring -> voice/rtl/vd_core.sv -> someone shouting, and which
//                   way; the rotors' hum notched out from the motor RPM the flight
//                   controller reports (ESC_STATUS / ESC_TELEMETRY_1_TO_4, fw/voice.h)
//   position        MAVLink GLOBAL_POSITION_INT from the flight controller (fw/mavlink.h)
//   judgement       fw/sarcore.h: fuse, geotag (fw/geo.h), merge sightings into finds
//   alerts          MAVLink STATUSTEXT "SAR W3 37.4219983 -122.0840000 87%" (QGroundControl and
//                   Mission Planner show and speak them; sar/gcs.py collects them as map points)
//
// Commands (MAVLink COMMAND_LONG to this component, MAV_COMP_ID_CAMERA = 100), each answered
// with a COMMAND_ACK:
//   MAV_CMD_USER_1 (31010)      param1 1: arm the payload release (needs the safety switch,
//                               the drone armed and flying, a fresh position); 0: disarm
//   MAV_CMD_DO_GRIPPER (211)    param2 0: release, only if armed here and the drone is armed
//                               and between DROP_MIN_MM and DROP_MAX_MM above the ground
//   MAV_CMD_USER_2 (31011)      param1 bit 0 strobe, bit 1 siren
//   MAV_CMD_USER_3 (31012)      param1 camera tilt below the horizon (1..90 degrees),
//                               param2 lowest body temperature (C), param3 fire threshold (C);
//                               param4 colour camera zoom: 1 (whole view), 2 or 4 (a sweep of
//                               4 or 16 windows of the full sensor, fw/zoom.h); param5 day or
//                               night for the fusion: 1 auto (the colour picture's brightness),
//                               2 day (heat alone is only an 'H' candidate), 3 night (it
//                               alerts); 0 leaves a value as it is. Anything else is DENIED
//   MAV_CMD_USER_4 (31013)      the serial link's health, as a STATUSTEXT (severity 6, info):
//                               "SAR link rx 1234 lost 0 ovr 0 txw 0ms": bytes received, bytes
//                               lost (ring full), receive FIFO overruns, time spent waiting to send
//   MAV_CMD_USER_5 (31014)      the thermal camera's boresight (fw/sarcore.h): param3 0 sets
//                               it, param1 right, param2 down, in half thermal pixels (-80..80);
//                               param3 1 reports what the firmware has measured as a STATUSTEXT
//                               (severity 6): "SAR cal n 23 du -1 dv 26", n box-to-spot pairs and
//                               the setting they suggest. Hover over a person (or fly a few legs)
//                               and set what it says
// The release itself is behind rtl/drop_guard.sv's hardware interlock: arming writes its key,
// firing the other, and it closes by itself.
//
// Board: LED0 position fresh, LED1 drone armed, LED2 thermal frames arriving, LED3 colour
// camera running, LED4 release armed, LED5 safety switch on, LED15 golden self-test passed
// (LED14 failed). 7-seg digits 7-4: thermal frames, 3-0: alerts sent.
//   SW13 up   bench mode, no camera: the frame RAM's picture (the golden frame at power-up) is
//             run through the detector once a second as if the camera had sent it
//   SW11 up   with SW13: the bench frames back to back instead of once a second (the frame rate,
//             and dv's test_link_flood: MAVLink at full rate while the detector runs)
//   SW15 up   simulation: print the self-test, end the run's first phase (SCRATCH), don't
//             probe for a camera (unless SW12 is up too: the testbench has a model one), carry on
// the drone's own detector weights (ml/aerial_train.py): mem/det_aerial/, trained on drone views
#define MODEL_PARAMS_H "det_aerial_params.h"
#define BOX_TABLES_H "det_aerial_boxes.h"
#include "soc.h"
#include "irq.h"
// a layer runs for milliseconds; meanwhile commands from the flight controller want answers
// (the interrupt handler below has the bytes) and thermal frames keep landing
static void sar_idle(void);
#define ACCEL_IDLE() sar_idle()
#include "accel.h"

#define FRAME_RAM  0x15000000u
#define ETH_REGS   0x15080000u
#define ETH_STATUS REG(ETH_REGS + 0x00)
#define ST_FRAME   1u

#include "ov7670.h"
#define MAV_PUTC(c) mav_putc(c)
static void mav_putc(uint8_t c);
#include "mavlink.h"
#include "sarcore.h"
#include "zoom.h"

// ---- rtl/sar_io.sv -----------------------------------------------------------------------
#define SAR_BASE    0x19000000u
#define TH_CTRL     REG(SAR_BASE + 0x000)
#define TH_STAT     REG(SAR_BASE + 0x004)
#define TH_BAND     REG(SAR_BASE + 0x008)
#define TH_FIRE     REG(SAR_BASE + 0x00C)
#define TH_TAB(i)   REG(SAR_BASE + 0x200 + 4 * (i))
#define MAV_DATA    REG(SAR_BASE + 0x400)
#define MAV_STATUS  REG(SAR_BASE + 0x404)
#define MAV_IRQ_EN  REG(SAR_BASE + 0x408)
#define DROP_ARM    REG(SAR_BASE + 0x600)
#define DROP_FIRE   REG(SAR_BASE + 0x604)
#define BEACON      REG(SAR_BASE + 0x608)
#define VD_CTRL     REG(SAR_BASE + 0x800)
#define VD_EN       REG(SAR_BASE + 0x808)
#define VD_EVENT    REG(SAR_BASE + 0x80C)
#define VD_LMASK(i) REG(SAR_BASE + 0x820 + 4 * (i))
#define VD_NC(i)    REG(SAR_BASE + 0x840 + 4 * (i))
#define ARM_KEY     0xA5A55A5Au
#define FIRE_KEY    0xF1BED20Bu

#define DROP_MIN_MM 2000              // release only between 2 and 30 m above the ground
#define DROP_MAX_MM 30000
#define POSE_MS     1500              // a position older than this is no position
#define TH_FRESH_MS 600               // thermal tiles this recent go with a colour frame
#define ESC_MS      1000              // RPM older than this: notches off (they'd be wrong)
#define VOICE_MS    250               // a voice counts as one sighting per this long

#ifndef CLK_HZ
#define CLK_HZ 100000000u
#endif
#define CLK_PER_MS (CLK_HZ / 1000u)

// ---- the flight controller's serial port -------------------------------------------------
// Interrupt-driven (docs/learn/25-interrupt-driven-uart.md): the MAVLink UART interrupts when a
// byte arrives and when its transmit FIFO is half empty, and the handler moves bytes between the
// FIFOs and two rings in RAM. The main loop only ever touches the rings, so a long stretch of
// work (a layer, decoding boxes, a burst of alerts) can't lose a byte, and sending an alert no
// longer waits for the wire. Built with -DSAR_POLL (fw/hex/sar_poll.hex, kept to measure the
// difference) it is the old polled driver: every loop and wait drains the 64-byte FIFO by hand.
#define RXQ 1024u                     // 11 ms at 921600 baud: the main loop's longest stretch is ~3 ms
#define TXQ 1024u                     // 15 STATUSTEXTs: a burst of alerts never waits
static volatile uint8_t rxq[RXQ], txq[TXQ];
static volatile uint32_t rxq_w, rxq_r, txq_w, txq_r;   // free-running; one writer each
static volatile uint32_t mav_lost, mav_ovr;           // bytes the ring had no room for; FIFO overruns
static uint32_t mav_rxn, tx_wait;                      // bytes taken in; cycles mav_putc waited

static inline void rx_take(void) {     // the receive FIFO -> rxq (the handler, or the polled driver)
    while (MAV_STATUS & UART_RX_VALID) {
        uint8_t c = (uint8_t)MAV_DATA;
        uint32_t w = rxq_w;
        if (w - rxq_r >= RXQ) { mav_lost++; continue; }   // full: drop it, never stop draining
        rxq[w % RXQ] = c;
        rxq_w = w + 1;
    }
    if (MAV_STATUS & UART_RX_OVERRUN) { mav_ovr++; MAV_STATUS = UART_RX_OVERRUN; }
}

#ifdef SAR_POLL
static void mav_rx_drain(void) { rx_take(); }
static void mav_putc(uint8_t c) {
    uint32_t t0 = CYCLES;
    while (MAV_STATUS & UART_TX_FULL) mav_rx_drain();
    tx_wait += CYCLES - t0;
    MAV_DATA = c;
}
static void mav_irq_init(void) { mav_lost = mav_ovr = 0; }
#else
static inline void mav_rx_drain(void) {}   // the handler does it

// an exception is a firmware bug: say so and stop (drop_guard closes the hook by itself)
static volatile uint32_t fault_cause, fault_epc;
static __attribute__((noreturn, noinline)) void sar_fault(void) {
    irq_disable();
    LEDS = 0x4000u;                            // LED14, as a failed self-test
    puts_("SAR trap "); puthex(fault_cause); putc_(' '); puthex(fault_epc); putc_('\n');
    for (;;) ;
}

// the one trap handler: the external interrupt is the MAVLink UART (the console's is off). It
// calls nothing, so gcc saves only the registers it uses (an exception leaves through mret
// into sar_fault rather than calling it, which would make gcc save all 16 caller-saved ones)
__attribute__((interrupt("machine"), aligned(4)))
static void sar_trap(void) {
    uint32_t cause = csr_read(mcause);
    if (cause != (MCAUSE_IRQ | IRQ_EXT)) {
        fault_cause = cause;
        fault_epc = csr_read(mepc);
        csr_write(mepc, (uint32_t)&sar_fault);
        return;
    }
    rx_take();
    uint32_t r = txq_r;
    while (r != txq_w && !(MAV_STATUS & UART_TX_FULL)) MAV_DATA = txq[r++ % TXQ];
    txq_r = r;
    if (r == txq_w) MAV_IRQ_EN = UART_IE_RX;  // nothing left to send: TX interrupt off
}

static void mav_putc(uint8_t c) {
    uint32_t w = txq_w;
    if (w - txq_r >= TXQ) {                    // full: the handler empties it as the wire allows
        uint32_t t0 = CYCLES;
        while (w - txq_r >= TXQ) ;
        tx_wait += CYCLES - t0;
    }
    txq[w % TXQ] = c;
    txq_w = w + 1;
    // TX interrupt on. Racing the handler is fine: it only turns it off once the ring is empty,
    // and if it ran just before this write, the next interrupt finds the ring empty and stops
    MAV_IRQ_EN = UART_IE_RX | UART_IE_TX;
}

static void mav_irq_init(void) {
    UART_IRQ_EN = 0;                           // the console's receive interrupt: nothing reads it here
    rxq_w = rxq_r = txq_w = txq_r = 0;
    mav_lost = mav_ovr = 0;
    csr_write(mtvec, (uint32_t)&sar_trap);
    MAV_IRQ_EN = UART_IE_RX;
    csr_set(mie, MIE_MEIE);
    irq_enable();
}
#endif

// plain reads: the core waits for the memories' second-cycle ack (Wishbone wait states)
static inline uint32_t rd32(const volatile uint32_t *p) { return *p; }
static inline uint8_t  rd8(const volatile uint8_t *p)   { return *p; }

static volatile uint32_t cold_boot = 1, selftest_ok = 1;   // .data isn't reloaded by a reset
static uint32_t now_ms, ms_acc, last_cyc;
static uint32_t fc_sysid;             // the vehicle we ride on: the first autopilot heard
static uint32_t pose_ms, fc_armed, fc_hb_ms, th_seq, th_frames, th_ms, rgb_frames, alerts, bench_ms;
static uint32_t cam_on;
static uint32_t esc_ms, vd_seq, vd_ms, voice_n;   // voice detector (fw/voice.h)
// zoom scan (fw/zoom.h): 1, 2 or 4; the tile the camera is on; frames to drop before the next
// one shows it; a zoom a command asked for, applied in the main loop (not mid-command)
#define ZOOM_DEFAULT 2
static uint32_t zoom_z = ZOOM_DEFAULT, zoom_i, zoom_skip, zoom_want;
static uint32_t cam_ms;                        // when the last colour frame came
static geo_pose_t pose;
static mav_rx_t rx;
static sar_state_t st;
static th_tile_t tiles[TH_TILES];
static sar_cfg_t cfg = {
    {9000, 7640}, {9000, 8896},       // straight down; colour 50 degrees wide, thermal 57
    2, 60, 1,                         // a warm spot: 2..60 body pixels in a tile; fire: 1 pixel
    2,                                // fire: 2 sightings before an alert
    10000, 20000,                     // one find: within 10 m (people), 20 m (fire)
    3, 30000,                         // voices: heard 3 times (0.75 s), one find within 30 m
    // people (fw/sarcore.h, sar/fusion_eval.py): points for a colour box with heat, colour
    // only, colour on cool empty ground, heat only; 12 to alert. A colour box and a warm spot
    // within 3 m are one person; thermal votes for 600 ms if it has at most 8 warm spots, on
    // tiles of at most 40 body pixels, from 50 m or lower
    6, 4, 2, 3, 12,
    3000, TH_FRESH_MS, 8, 40, 50000,
    0, 0, 10000,                      // boresight (MAV_CMD 31014), measured from pairs within 10 m
};

// ---- day or night -------------------------------------------------------------------------
// fw/sarcore.h lets heat alone raise an alert only while the colour camera can't see. Auto: the
// mean of 1,024 green samples of each colour frame (the frame RAM holds R, G, B planes of
// pixel >> 1, 0..127), with hysteresis; no colour frame for 2 s counts as dark (no camera, or it
// stopped). MAV_CMD_USER_3 param5 can pin it: 1 auto, 2 day, 3 night.
#define DARK_LVL   10
#define LIGHT_LVL  16
static uint32_t light_mode = 1;

static __attribute__((noinline)) uint32_t frame_light(void) {
    volatile uint32_t *g = (volatile uint32_t *)(FRAME_RAM + FRAME_BYTES / 3);
    uint32_t sum = 0;
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t w = rd32(g + i * (FRAME_BYTES / 3 / 4 / 256));
        sum += (w & 0xFF) + ((w >> 8) & 0xFF) + ((w >> 16) & 0xFF) + (w >> 24);
    }
    return sum >> 10;
}

static void light_update(int frame) {
    if (light_mode == 2) st.dark = 0;
    else if (light_mode == 3) st.dark = 1;
    else if (frame) {
        uint32_t l = frame_light();
        if (l < DARK_LVL) st.dark = 1;
        else if (l > LIGHT_LVL) st.dark = 0;
    } else if (now_ms - cam_ms >= 2000) st.dark = 1;
}

// ---- time ---------------------------------------------------------------------------------
static void tick(void) {
    uint32_t now = CYCLES, d = now - last_cyc;
    last_cyc = now;
    ms_acc += d;
    while (ms_acc >= CLK_PER_MS) { ms_acc -= CLK_PER_MS; now_ms++; }
}

static int pose_fresh(void) { return pose_ms && now_ms - pose_ms < POSE_MS; }

// ---- alerts --------------------------------------------------------------------------------
static void alert_new(void) {
    for (int i = 0; i < st.n_new; i++) {
        char t[52];
        sar_alert_text(&st.f[st.new_idx[i]], t);
        // MAV_SEVERITY_CRITICAL, spoken by the GCS; a day-time heat-only candidate ('H',
        // fw/sarcore.h) is a NOTICE: on the map, not read out
        mav_text(st.f[st.new_idx[i]].alerted == 2 ? 5 : 2, t);
        puts_(t); putc_('\n');
        alerts++;
    }
    st.n_new = 0;
}

// ---- detector ---------------------------------------------------------------------------------
static void cam_regs(const uint8_t (*r)[2], uint32_t n) {
    for (uint32_t i = 0; i < n; i++) {
        cam_wr(r[i][0], r[i][1]);
        tick();
        mav_rx_drain();                        // ~0.6 ms a register: keep the UART FIFO empty (SAR_POLL)
    }
}

// capture the next whole frame, unless a capture is still armed or under way: a second ARM
// would be kept in reserve and make the captures run back to back, each frame then started
// before its window moved
static void cam_arm(void) {
    if (!(CAM_STATUS & 3)) CAM_ARM = 1;
}

// set the camera up for zoom z, on the sweep's first tile
static void cam_zoom(uint32_t z) {
    zoom_z = z;
    zoom_i = 0;
    if (!cam_on) return;
    if (z == 1) {
        cam_regs(ov7670_qvga, sizeof ov7670_qvga / sizeof ov7670_qvga[0]);
    } else {
        uint8_t r[6][2];
        cam_regs(ov7670_vga, sizeof ov7670_vga / sizeof ov7670_vga[0]);
        zoom_window(z, 0, r);
        cam_regs(r, 6);
    }
    CAM_CTRL = CAM_XCLK | CAM_RESET_N | CAM_OWN | (z == 4 ? 0 : CAM_DECIM);
    // an ARM while a capture is under way would be taken at that frame's end and keep the
    // camera capturing back to back: let the one in flight finish first (a VGA frame ~130 ms,
    // and one left short by the mode change is retried), serving MAVLink and the Lepton meanwhile
    uint32_t t0 = now_ms;
    while ((CAM_STATUS & 3) && now_ms - t0 < 500) sar_idle();
    ETH_STATUS = ST_FRAME;                     // that frame was the old mode's
    zoom_skip = ZOOM_SKIP + 1;                 // a new mode may take an extra frame to settle
    cam_ms = now_ms;
    cam_arm();
}

// the frame just copied out was tile zoom_i: point the camera at the next tile, then capture
static void cam_next(void) {
    if (zoom_z > 1) {
        uint8_t r[6][2];
        zoom_i = (zoom_i + 1) % (uint32_t)zoom_tiles((int)zoom_z);
        zoom_window((int)zoom_z, (int)zoom_i, r);
        cam_regs(r, 6);
        zoom_skip = ZOOM_SKIP;
    }
    cam_arm();
}

static int infer(void) {
    volatile uint32_t *s = (volatile uint32_t *)FRAME_RAM, *d = (volatile uint32_t *)ACT_BUF0;
    for (uint32_t i = 0; i < FRAME_BYTES / 4; i++) d[i] = rd32(s + i);
    if (cam_on) cam_next();                    // the next frame is captured while this one runs
    int err = 0;
    for (int l = 0; l < N_LAYERS; l++) if (run_layer(&layers[l])) err = 1;
    return err;
}

static uint32_t cksum(uint32_t base, uint32_t bytes) {
    volatile uint32_t *p = (volatile uint32_t *)base;
    uint32_t h = 0;
    for (uint32_t i = 0; i < ((bytes + 3) >> 2); i++) h = ((h << 5) | (h >> 27)) ^ rd32(p + i);
    return h;
}

// the last layer's output must match the integer model's for the golden frame
static int golden_test(void) {
    if (infer()) return 0;
    uint32_t buf = ((N_LAYERS - 1) & 1) ? ACT_BUF0 : ACT_BUF1;
    volatile uint8_t *p = (volatile uint8_t *)buf;
    for (uint32_t i = layer_bytes[N_LAYERS - 1]; i & 3; i++) p[i] = 0;
    return cksum(buf, layer_bytes[N_LAYERS - 1]) == golden_ck[N_LAYERS - 1];
}

// Stack: 16 KB holds code, data and stack, so the big locals live in functions of their own
// and are gone before the calls that nest deepest (rgb_frame -> infer -> sar_idle -> th_poll
// -> th_read is now the deepest path, 928 bytes; fw/Makefile makes the link keep 1 KB).
static __attribute__((noinline)) int rgb_boxes(box_t *b) {
    static int8_t g[GRID_BYTES];
    volatile uint8_t *src = (volatile uint8_t *)ACT_BUF0;
    for (uint32_t i = 0; i < GRID_BYTES; i++) g[i] = (int8_t)rd8(src + i);
    return decode_boxes(g, b);                 // 400 bytes of candidates on the stack
}

static void rgb_frame(void) {
    if (cam_on && zoom_skip) {                 // a frame to drop: a new mode settling (ZOOM_SKIP)
        zoom_skip--;
        cam_arm();
        return;
    }
    sar_view_t v;
    zoom_view(cam_on ? (int)zoom_z : 1, cam_on ? (int)zoom_i : 0, &v);
    cam_ms = now_ms;
    // where the drone was when this frame came, not after the detector's run: positions keep
    // arriving meanwhile, and the thermal camera's spots are matched on the map
    geo_pose_t at;
    geo_pose_copy(&at, &pose);
    light_update(1);
    int fresh = pose_fresh();
    infer();
    rgb_frames++;
    box_t b[BOX_MAX];
    int n = rgb_boxes(b);
    if (!fresh) return;
    sar_rgb_frame(&st, &cfg, &at, b, n, rgb_frames, now_ms, &v);
    alert_new();
}

// ---- thermal ----------------------------------------------------------------------------------
// the tile table -> tiles, unless the next frame landed meanwhile (512 bytes of stack, see rgb_boxes)
static __attribute__((noinline)) int th_read(void) {
    uint32_t w[2 * TH_TILES];
    for (int i = 0; i < 2 * TH_TILES; i++) w[i] = TH_TAB(i);
    if ((TH_STAT & 0xFFFF) != th_seq) return 0;
    th_unpack(w, tiles);
    return 1;
}

static void th_poll(void) {
    uint32_t s = TH_STAT;
    if ((s & 0xFFFF) == th_seq) return;
    th_seq = s & 0xFFFF;
    if (((s >> 16) & 0xF) != 0xF) return;      // part of it is an older frame's
    if (!th_read()) return;
    th_frames++;
    th_ms = now_ms;
    if (!pose_fresh()) return;
    sar_th_frame(&st, &cfg, &pose, tiles, 0x80000000u | th_frames, now_ms);
    alert_new();
}

// ---- voices ----------------------------------------------------------------------------------
// new motor RPM: notches and lag mask to match (vd_plan: ~2 ms of integer work, 10 times a second)
static __attribute__((noinline)) void vd_rpm(const int32_t *rpm) {
    vd_plan_t p;
    vd_plan(rpm, &p);
    // notches off while their frequencies change: one 12.2 kHz sample may go through without
    // them, but never with a notch whose c is half old, half new (or 0: a 3 kHz notch)
    VD_EN = 0;
    for (int k = 0; k < VD_NNOTCH; k++) VD_NC(k) = (uint32_t)p.c[k];
    for (int w = 0; w < 4; w++) VD_LMASK(w) = p.lm[w];
    VD_EN = p.en;
    esc_ms = now_ms ? now_ms : 1;
}

static void vd_poll(void) {
    if (esc_ms && now_ms - esc_ms > ESC_MS) {  // RPM gone quiet: no notches beat wrong ones
        VD_EN = 0;
        for (int w = 0; w < 4; w++) VD_LMASK(w) = 0;
        esc_ms = 0;
    }
    uint32_t e = VD_EVENT;
    if ((e & 0xFF) == vd_seq) return;          // a new frame every 21 ms
    vd_seq = e & 0xFF;
    // detected, and speech in this very frame: its beam is where the voice is now
    if ((e & 0x300) != 0x300 || !pose_fresh() || now_ms - vd_ms < VOICE_MS) return;
    vd_ms = now_ms;
    sar_voice(&st, &cfg, &pose, (int)((e >> 12) & 15), (int)((e >> 16) & 31), 0x40000000u | ++voice_n, now_ms);
    alert_new();
}

// ---- MAVLink in --------------------------------------------------------------------------------
static int drop_checks(void) {
    return fc_armed && now_ms - fc_hb_ms < 3000 && pose_fresh() && pose.alt_mm >= DROP_MIN_MM && pose.alt_mm <= DROP_MAX_MM;
}

static char *put_s(char *o, const char *s) { while (*s) *o++ = *s++; return o; }

static char *put_i(char *o, int32_t v) {
    if (v < 0) { *o++ = '-'; v = -v; }
    return put_u(o, (uint32_t)v, 0);
}

// "SAR cal n 23 du -1 dv 26": the boresight the pairs measured (fw/sarcore.h sar_cal_get)
static __attribute__((noinline)) void cal_report(void) {
    char t[52];
    int32_t du, dv;
    char *o = put_s(t, "SAR cal n ");
    o = put_u(o, (uint32_t)sar_cal_get(&st, &cfg, &du, &dv), 0);
    o = put_s(o, " du ");
    o = put_i(o, du);
    o = put_s(o, " dv ");
    put_i(o, dv)[0] = 0;
    mav_text(6, t);
}

static __attribute__((noinline)) void link_stats(void) {
    char t[72];                                // worst case 69; mav_text sends the first 50
    char *o = put_s(t, "SAR link rx ");
    o = put_u(o, mav_rxn, 0);
    o = put_s(o, " lost ");
    o = put_u(o, mav_lost, 0);
    o = put_s(o, " ovr ");
    o = put_u(o, mav_ovr, 0);
    o = put_s(o, " txw ");
    o = put_u(o, tx_wait / (CLK_HZ / 1000u), 0);  // ms: keeps the text inside 50 characters
    put_s(o, "ms")[0] = 0;
    mav_text(6, t);
}

static void command(void) {
    const uint8_t *p = rx.pay;
    uint16_t cmd = mav_u16(p + 28);
    uint8_t tsys = p[30], tcomp = p[31];
    if ((tsys && tsys != mav_sysid) || (tcomp && tcomp != mav_compid)) return;
    // the release only for a command addressed to this payload by name, never a broadcast
    if ((cmd == 31010 || cmd == 211) && (tsys != mav_sysid || tcomp != mav_compid)) return;
    int32_t a1 = mav_f2i(p), a2 = mav_f2i(p + 4), a3 = mav_f2i(p + 8), a4 = mav_f2i(p + 12);
    int32_t a5 = mav_f2i(p + 16);
    uint8_t res = 0;                           // MAV_RESULT_ACCEPTED
    if (cmd == 31010) {                        // arm / disarm the release
        if (a1 == 0) DROP_ARM = 0;
        else if (!(DROP_ARM & 4)) { res = 2; mav_text(4, "SAR drop: safety switch off"); }
        else if (!drop_checks()) { res = 2; mav_text(4, "SAR drop: not flying in 2-30 m"); }
        else DROP_ARM = ARM_KEY;
    } else if (cmd == 211) {                   // MAV_CMD_DO_GRIPPER
        if (a2 == 0) {
            if ((DROP_ARM & 3) != 1) { res = 2; mav_text(4, "SAR drop: not armed"); }
            else if (!drop_checks()) { res = 2; mav_text(4, "SAR drop: not flying in 2-30 m"); DROP_ARM = 0; }
            else {
                DROP_FIRE = FIRE_KEY;
                char t[52];
                const char *h = "SAR DROP ";
                char *o = t;
                while (*h) *o++ = *h++;
                o = put_deg(o, pose.lat);
                *o++ = ' ';
                put_deg(o, pose.lon)[0] = 0;
                mav_text(2, t);
            }
        }
    } else if (cmd == 31011) {                 // strobe / siren
        BEACON = (uint32_t)a1 & 3;
    } else if (cmd == 31012) {                 // tilt, body band, fire threshold, zoom
        if (a4 && !zoom_ok(a4)) { res = 2; mav_text(4, "SAR zoom: 1, 2 or 4"); }
        else if (a5 < 0 || a5 > 3) { res = 2; mav_text(4, "SAR light: 1 auto, 2 day, 3 night"); }
        else {
            if (a5) light_mode = (uint32_t)a5;
            if (a1 > 0 && a1 <= 90) cfg.rgb.pitch_cd = cfg.th.pitch_cd = a1 * 100;
            if (a2) TH_BAND = (TH_BAND & 0xFFFF0000u) | (uint32_t)TL_C(a2);
            if (a3) TH_FIRE = (uint32_t)TL_C(a3);
            if (a4) zoom_want = (uint32_t)a4;
        }
    } else if (cmd == 31013) {                 // link statistics
        link_stats();
    } else if (cmd == 31014) {                 // thermal boresight: set, or report the measurement
        if (a3 == 1) cal_report();
        else if (a3 || a1 < -80 || a1 > 80 || a2 < -80 || a2 > 80) { res = 2; mav_text(4, "SAR cal: -80..80"); }
        else {
            cfg.th_du2 = (int16_t)a1;
            cfg.th_dv2 = (int16_t)a2;
            st.cal_su = st.cal_sv = 0;         // a new setting: measure afresh
            st.cal_n = 0;
        }
    } else {
        if (!tcomp) return;                    // a broadcast for someone else
        res = 3;                               // MAV_RESULT_UNSUPPORTED
    }
    mav_ack(cmd, res, rx.sysid, rx.compid);
}

// A frame whose bytes stopped coming (lost to an overrun, or a stray 0xFD read as a start with
// a long length) would swallow the next real frame as its payload. Senders send a frame's bytes
// back to back (a byte every ~1 ms even at 9600 baud), so a parser left mid-frame with nothing
// to read for RX_GAP_MS hunts for the next 0xFD afresh.
#define RX_GAP_MS 5
static uint32_t rx_last_ms;

static void mav_poll(void) {
    for (;;) {
        mav_rx_drain();
        uint32_t r = rxq_r;
        if (r == rxq_w) {
            if (rx.st && now_ms - rx_last_ms >= RX_GAP_MS) rx.st = 0;
            break;
        }
        rx_last_ms = now_ms;
        uint8_t b = rxq[r % RXQ];
        rxq_r = r + 1;
        mav_rxn++;
        if (!mav_rx_byte(&rx, b)) continue;
        const uint8_t *p = rx.pay;
        if (rx.msgid == MAV_MSG_HEARTBEAT && rx.compid == 1 && p[5] != 8 && !fc_sysid)
            mav_sysid = fc_sysid = rx.sysid;   // join the vehicle's system
        // only our own vehicle's autopilot: other drones' messages are forwarded to us too
        int ours = rx.compid == 1 && fc_sysid && rx.sysid == fc_sysid;
        if (rx.msgid == MAV_MSG_GLOBAL_POSITION_INT && ours) {
            pose.lat = (int32_t)mav_u32(p + 4);
            pose.lon = (int32_t)mav_u32(p + 8);
            pose.alt_mm = (int32_t)mav_u32(p + 16);
            uint16_t h = mav_u16(p + 26);
            if (h != 65535) pose.hdg_cd = h;   // UINT16_MAX: heading unknown, keep the last
            pose_ms = now_ms ? now_ms : 1;
        } else if (rx.msgid == MAV_MSG_HEARTBEAT && ours && p[5] != 8) {
            fc_armed = (p[6] & 0x80) != 0;     // MAV_MODE_FLAG_SAFETY_ARMED
            fc_hb_ms = now_ms;
        } else if (rx.msgid == MAV_MSG_ESC_STATUS && ours && p[56] == 0) {
            int32_t r[4];
            for (int i = 0; i < 4; i++) { r[i] = (int32_t)mav_u32(p + 8 + 4 * i); if (r[i] < 0) r[i] = -r[i]; }
            vd_rpm(r);
        } else if (rx.msgid == MAV_MSG_ESC_TELEMETRY_1_TO_4 && ours) {
            int32_t r[4];
            for (int i = 0; i < 4; i++) r[i] = mav_u16(p + 24 + 2 * i);
            vd_rpm(r);
        } else if (rx.msgid == MAV_MSG_COMMAND_LONG) {
            command();
        }
    }
}

static void sar_idle(void) {
    tick();
    mav_poll();
    th_poll();
    vd_poll();
}

// ---- board ------------------------------------------------------------------------------------------
static uint32_t bcd4(uint32_t v) {
    if (v > 9999) v = 9999;
    uint32_t r = 0;
    for (int i = 0; i < 4; i++) { r |= (v % 10u) << (4 * i); v /= 10u; }
    return r;
}

static void show(void) {
    uint32_t d = DROP_ARM;
    LEDS = (LEDS & 0xC000u) | (pose_fresh() ? 1u : 0) | (fc_armed && now_ms - fc_hb_ms < 3000 ? 2u : 0) |
           (th_frames && now_ms - th_ms < 1000 ? 4u : 0) | (cam_on ? 8u : 0) |
           ((d & 3) == 1 ? 0x10u : 0) | (d & 4 ? 0x20u : 0);
    SEG7 = bcd4(th_frames % 10000u) << 16 | bcd4(alerts);
}

void main(void) {
    mav_irq_init();                            // before anything can send (a command mid self-test)
    int sim = (SWITCHES >> 15) & 1;
    cam_on = 0;                                // the self-test's inference must not move the camera
    int ok = selftest_ok;
    if (cold_boot || sim) ok = selftest_ok = golden_test();
    cold_boot = 0;
    if (sim) { puts_(ok ? "selftest ok\n" : "selftest BAD\n"); SCRATCH = ok ? SIM_PASS : SIM_FAIL; }
    LEDS = ok ? 0x8000u : 0x4000u;
    SEG7_BLANK = 0;
    sar_init(&st);
    pose_ms = fc_armed = fc_sysid = th_seq = th_frames = rgb_frames = alerts = 0;
    mav_rxn = tx_wait = 0;                     // (lost and overruns count from power-up)
    esc_ms = vd_ms = voice_n = 0;
    vd_seq = VD_EVENT & 0xFF;
    VD_EN = 0;                                 // no notches until the RPM is known
    VD_CTRL = 1;
    last_cyc = CYCLES;
    TH_CTRL = 1;                               // the Lepton: resync, then frames
    // simulation has no camera unless SW12 says the testbench has a model one
    cam_on = sim && !((SWITCHES >> 12) & 1) ? 0 : (uint32_t)cam_start();
    zoom_want = 0;
    cam_zoom(zoom_z = ZOOM_DEFAULT);
    uint32_t hb = (uint32_t)-1000, shown = 0;  // the first heartbeat goes out at once
    bench_ms = (uint32_t)-1000;                // and so does the first bench frame
    for (;;) {
        tick();
        mav_poll();
        th_poll();
        vd_poll();
        if (zoom_want) {                       // cleared first: cam_zoom serves commands too
            uint32_t z = zoom_want;
            zoom_want = 0;
            cam_zoom(z);
        }
        light_update(0);
        if (cam_on && now_ms - cam_ms >= 2000) {   // no frame: a window the sensor won't send?
            if (zoom_z > 1) mav_text(4, "SAR cam: no frames, zoom 1");
            cam_zoom(1);
        }
        if (ETH_STATUS & ST_FRAME) {
            ETH_STATUS = ST_FRAME;
            if (cam_on) rgb_frame();
        }
        if (!cam_on && (SWITCHES >> 13) & 1 && (now_ms - bench_ms >= 1000 || (SWITCHES >> 11) & 1)) {
            bench_ms = now_ms;
            rgb_frame();
        }
        if (now_ms - hb >= 1000) { hb = now_ms; mav_heartbeat(); }
        if (now_ms - shown >= 100) { shown = now_ms; show(); }
    }
}
