// Sound direction finder and pan drive, bus slot 0x1800_0000 (detector build only).
//
// The microphone array front end of beamformer/ (pdm_rx -> cic_decim -> fir_dc -> beamformer:
// 8 PDM mics, one direction per block of 2**BLOCK_LOG2 audio samples, 42 ms at the board's
// 2048) plus two ways to pan the camera: a hobby-servo output (servo_pwm.sv, 180 degrees) and
// a stepper motor STEP/DIR drive with homing (stepper_ctl.sv, all the way round). Firmware
// (fw/tracker.h, fw/soundcam.h) closes the loop: a loud sound swings the camera to it, then
// the person detector keeps the person in the middle.
//
// RING picks the mic layout, and with it the beams (CTRL tells firmware which):
//   RING = 0  a straight line, 1-inch spacing: 37 beams from -90 to +90 in 5-degree steps
//             (beam 18 = straight ahead). It can't tell front from back. Pair with the servo.
//   RING = 1  a circle of radius 6 cm, mic m at 45*m degrees clockwise from the front: 72
//             beams from -180 to +175 in 5-degree steps (beam 36 = straight ahead, beam b
//             at 5*b - 180). Pair with the stepper.
//
// The mics sit still on the base and the camera turns above them, so a beam's angle is a
// direction in the room, and so is the pan drive's: no conversion between the two frames.
//
// Registers (byte offsets; everything else in the 256-byte window reads 0, writes are dropped):
//   0x00 CTRL       RW [0] servo output on
//                   R  [8] RING, [23:16] beams (37 or 72)
//   0x04 DOA        R  [6:0] loudest beam of the last block (line: 0 = -90 deg, 18 = 0,
//                      36 = +90; ring: 0 = -180, 36 = 0, 71 = +175),
//                      [15:8] blocks so far (wraps): firmware sees a new block when it changes,
//                      [16] the servo or the stepper moved during that block (the mics heard
//                      its motor)
//   0x08 DOA_POW    R  that beam's mean power over the block
//   0x0C PEAK       R  [6:0] beam of the loudest block since PEAK was last cleared, [15:8] its
//                      sequence number (steps each time PEAK takes a new block), [31] valid.
//                      Blocks during which a motor moved don't count: the motor is loud.
//                      A read also copies the power into PEAK_POW, so the two always match
//                   W  clears it, but only if [15:8] is the sequence number now: firmware
//                      writes back what it read, and a block that arrived in between survives
//                      (as does one ending in the same clock as the write); a write whose byte
//                      selects leave out [15:8] carries no sequence number and clears nothing
//   0x10 PEAK_POW   R  the power of the block PEAK last returned
//   0x14 POW_IDX    RW [6:0] beam to read in POW
//   0x18 POW        R  that beam's power in the last block (0 past the last beam)
//   0x20 SERVO_TGT  RW [11:0] target pulse width, us (reset 1500 = straight ahead)
//   0x24 SERVO_CUR  R  [11:0] pulse width now being sent, [16] moving (not at the target yet),
//                      [17] toggles every 20 ms servo period
//   0x28 SERVO_STEP RW [11:0] slew limit, us per period (reset 20: 90 degrees in 0.9 s); 0 = none
//   0x2C SERVO_LIM  RW [11:0] lowest, [27:16] highest pulse width, us (reset 600 / 2400)
// The stepper (positions in microsteps, signed; the resets suit fw/tracker.h's mechanics,
// 9600 microsteps per turn of the camera):
//   0x40 STP_CTRL   RW [0] driver on (the EN pin, active low on the driver, follows it),
//                      [3] the home switch is active low (reset 1: a hall switch pulls low)
//                   W  [1] = 1: start homing, towards + if [2] else towards - (reads 0)
//   0x44 STP_STAT   R  [0] moving, [1] homing, [2] homed, [3] homing failed, [4] at home
//                      (the switch, after [3]'s polarity and two synchronising flops)
//   0x48 STP_POS    R  where the motor is   W  set it (only at speed 0, not homing; e.g. after homing)
//   0x4C STP_TGT    RW where to go (clamped to the limits)
//   0x50 STP_VMAX   RW [19:0] top speed, steps/s (reset 9600: a turn a second)
//   0x54 STP_ACC    RW [15:0] speed change per ms, steps/s (reset 48: full speed in 0.2 s)
//   0x58 STP_LO     RW lowest position (reset -7200 = -270 degrees: the cable wrap)
//   0x5C STP_HI     RW highest position (reset +7200)
//   0x60 STP_VHOME  RW [19:0] homing speed, steps/s (reset 1200)
//   0x64 STP_HMAX   RW homing gives up after this many steps (reset 10560 = 1.1 turns)
//   0x68 STP_VEL    R  [19:0] speed now, steps/s
//
// pdm_rx divides clk by 32 for the 3.125 MHz mic clock, so clk has to be 100 MHz.
module snd_track import bf_pkg::*; #(
    parameter        COEF_INIT  = "fir_coef.hex",
    parameter        DELAY_INIT = "delay_tab.hex",
    parameter int    BLOCK_LOG2 = 11,
    parameter int    CLK_HZ     = 100_000_000,
    parameter int    PERIOD_US  = 20_000,
    parameter bit    RING       = 1'b0,
    parameter int    STEP_UPD_HZ = 1_000,         // the stepper's speed updates per second
    parameter int    STEP_CLK_HZ = CLK_HZ         // the stepper's idea of clk (tests: lower = faster)
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        stb,
    input  logic        we,
    input  logic [31:0] adr,
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    output logic        ack,
    output logic [31:0] dat_r,
    // mics: pair p shares line p (left mic on the clock's high half, right on the low half)
    output logic        pdm_clk,
    input  logic [3:0]  pdm_dat,
    output logic        servo,
    // stepper driver (e.g. TMC2209) and its home switch
    output logic        stp_step,
    output logic        stp_dir,
    output logic        stp_en_n,
    input  logic        stp_home,
    // the mic samples after the front end's filters, for sar_io.sv's voice detector
    output logic        mic_v,
    output logic [2:0]  mic_ch,
    output logic signed [15:0] mic_y
);
    localparam int NB = RING ? BF_NBEAM_RING : BF_NBEAM;
    localparam int BW = $clog2(NB);
    // ---- the beamformer's front end, as in beamformer/rtl/bf_core.sv ------------------------
    logic                       pdm_stb;
    logic [BF_NMIC-1:0]         pdm_bits;
    logic                       cic_stb;
    logic signed [BF_CIC_W-1:0] cic_out [BF_NMIC];
    logic                       dc_v;
    logic [$clog2(BF_NMIC)-1:0] dc_ch;
    logic signed [15:0]         dc_y;
    logic [BW-1:0]              doa_b, pidx_b;
    logic [6:0]                 doa, pow_idx;
    logic [31:0]                doa_pow, pow_q;
    logic                       pass_done, block_done;

    pdm_rx u_pdm (.clk, .rst_n, .pdm_clk, .pdm_dat, .stb (pdm_stb), .bits (pdm_bits));
    cic_decim u_cic (.clk, .rst_n, .in_stb (pdm_stb), .in_bits (pdm_bits),
                     .out_stb (cic_stb), .out (cic_out));
    fir_dc #(.COEF_INIT (COEF_INIT)) u_fir (
        .clk, .rst_n, .in_stb (cic_stb), .in (cic_out), .out_v (dc_v), .out_ch (dc_ch), .out_y (dc_y));
    beamformer #(.DELAY_INIT (DELAY_INIT), .BLOCK_LOG2 (BLOCK_LOG2), .NBEAM (NB)) u_bf (
        .clk, .rst_n, .in_v (dc_v), .in_ch (dc_ch), .in_y (dc_y),
        .audio_sel (BW'(NB / 2)), .audio_v (), .audio_y (), .audio_beam (),
        .pass_done, .block_done, .doa (doa_b), .doa_pow, .pow_idx (pidx_b), .pow_q,
        .beam_v (), .beam_b (), .beam_y ());
    assign mic_v  = dc_v;
    assign mic_ch = 3'(dc_ch);
    assign mic_y  = dc_y;
    assign doa    = 7'(doa_b);
    assign pidx_b = BW'(pow_idx);      // only read when pow_idx < NB (below)

    // ---- registers --------------------------------------------------------------------------
    logic [5:0]  off;
    logic        wr;
    assign off    = adr[7:2];
    assign wr     = stb && we;

    logic        servo_en, blk_d, peak_v, moving, per_tgl, mv_now, mv_last, mv;
    logic [7:0]  nblk;
    logic [6:0]  peak_b;
    logic [31:0] peak_p, peak_snap;
    logic [7:0]  peak_seq;
    logic        clr;
    assign clr = wr && off == 6'h03 && sel[1] && dat_w[15:8] == peak_seq;
    logic [11:0] tgt, step, lo, hi, cur;

    function automatic logic [31:0] merge(logic [31:0] old, logic [31:0] d, logic [3:0] s);
        for (int i = 0; i < 4; i++) if (s[i]) old[8*i +: 8] = d[8*i +: 8];
        return old;
    endfunction

    // stepper
    logic               s_en, s_hinv, s_home_go, s_home_dir, s_set;
    logic signed [31:0] s_pos, s_tgt, s_lo, s_hi;
    logic        [19:0] s_vmax, s_vhome, s_vel;
    logic        [15:0] s_acc;
    logic        [31:0] s_hmax;
    logic               s_moving, s_homing, s_homed, s_hfail, s_hlvl;

    // a motor that isn't driven doesn't make a sound
    assign mv = (moving && servo_en) || s_moving;

    // the beamformer updates doa/doa_pow on the edge that raises block_done: use them a clock later
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            blk_d  <= 1'b0;
            nblk   <= '0;
            mv_now <= 1'b0;
            mv_last <= 1'b0;
            peak_v <= 1'b0;
            peak_b <= '0;
            peak_p <= '0;
            peak_seq <= '0;
            peak_snap <= '0;
        end else begin
            if (stb && !we && off == 6'h03) peak_snap <= peak_p;
            blk_d <= pass_done && block_done;
            // moved during this block: sticky from the moving bit, restarted as each block ends
            mv_now <= blk_d ? mv : (mv_now | mv);
            if (clr) peak_v <= 1'b0;
            if (blk_d) begin
                nblk    <= nblk + 1'b1;
                mv_last <= mv_now | mv;
            end
            if (blk_d && !(mv_now | mv)) begin
                if (!(peak_v && !clr) || doa_pow > peak_p) begin
                    peak_v <= 1'b1;
                    peak_seq <= peak_seq + 1'b1;
                    peak_b <= doa;
                    peak_p <= doa_pow;
                end
            end
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            servo_en <= 1'b0;
            pow_idx  <= '0;
            s_en     <= 1'b0;
            s_hinv   <= 1'b1;
            s_tgt    <= '0;
            s_vmax   <= 20'd9600;
            s_acc    <= 16'd48;
            s_lo     <= -32'sd7200;
            s_hi     <= 32'sd7200;
            s_vhome  <= 20'd1200;
            s_hmax   <= 32'd10560;
            s_home_go  <= 1'b0;
            s_home_dir <= 1'b0;
            s_set    <= 1'b0;
            tgt      <= 12'd1500;
            step     <= 12'd20;
            lo       <= 12'd600;
            hi       <= 12'd2400;
        end else begin
            s_home_go <= 1'b0;
            s_set     <= 1'b0;
          if (wr) begin
            logic [31:0] m;
            case (off)
                6'h00: begin m = merge({31'd0, servo_en}, dat_w, sel); servo_en <= m[0]; end
                6'h05: begin m = merge({25'd0, pow_idx}, dat_w, sel);  pow_idx  <= m[6:0]; end
                6'h08: begin m = merge({20'd0, tgt}, dat_w, sel);      tgt      <= m[11:0]; end
                6'h0A: begin m = merge({20'd0, step}, dat_w, sel);     step     <= m[11:0]; end
                6'h0B: begin
                    m  = merge({4'd0, hi, 4'd0, lo}, dat_w, sel);
                    lo <= m[11:0];
                    hi <= m[27:16];
                end
                6'h10: begin
                    m = merge({28'd0, s_hinv, 2'd0, s_en}, dat_w, sel);
                    s_en   <= m[0];
                    s_hinv <= m[3];
                    if (sel[0] && dat_w[1]) begin
                        s_home_go  <= 1'b1;
                        s_home_dir <= dat_w[2];
                    end
                end
                6'h12: if (sel == 4'hF) s_set <= 1'b1;            // whole word only
                6'h13: s_tgt   <= merge(s_tgt, dat_w, sel);
                6'h14: begin m = merge({12'd0, s_vmax}, dat_w, sel);  s_vmax  <= m[19:0]; end
                6'h15: begin m = merge({16'd0, s_acc}, dat_w, sel);   s_acc   <= m[15:0]; end
                6'h16: s_lo    <= merge(s_lo, dat_w, sel);
                6'h17: s_hi    <= merge(s_hi, dat_w, sel);
                6'h18: begin m = merge({12'd0, s_vhome}, dat_w, sel); s_vhome <= m[19:0]; end
                6'h19: s_hmax  <= merge(s_hmax, dat_w, sel);
                default: ;
            endcase
          end
        end
    end
    logic signed [31:0] s_setv;
    always_ff @(posedge clk) if (wr && off == 6'h12) s_setv <= dat_w;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack   <= 1'b0;
            dat_r <= '0;
        end else begin
            ack   <= stb;
            dat_r <= '0;
            if (stb && !we) begin
                case (off)
                    6'h00: dat_r <= {8'd0, 8'(NB), 7'd0, RING, 7'd0, servo_en};
                    6'h01: dat_r <= {15'd0, mv_last, nblk, 1'd0, doa};
                    6'h02: dat_r <= doa_pow;
                    6'h03: dat_r <= {peak_v, 15'd0, peak_seq, 1'd0, peak_b};
                    6'h04: dat_r <= peak_snap;
                    6'h05: dat_r <= {25'd0, pow_idx};
                    6'h06: dat_r <= pow_idx < 7'(NB) ? pow_q : '0;
                    6'h08: dat_r <= {20'd0, tgt};
                    6'h09: dat_r <= {14'd0, per_tgl, moving, 4'd0, cur};
                    6'h0A: dat_r <= {20'd0, step};
                    6'h0B: dat_r <= {4'd0, hi, 4'd0, lo};
                    6'h10: dat_r <= {28'd0, s_hinv, 2'd0, s_en};
                    6'h11: dat_r <= {27'd0, s_hlvl, s_hfail, s_homed, s_homing, s_moving};
                    6'h12: dat_r <= s_pos;
                    6'h13: dat_r <= s_tgt;
                    6'h14: dat_r <= {12'd0, s_vmax};
                    6'h15: dat_r <= {16'd0, s_acc};
                    6'h16: dat_r <= s_lo;
                    6'h17: dat_r <= s_hi;
                    6'h18: dat_r <= {12'd0, s_vhome};
                    6'h19: dat_r <= s_hmax;
                    6'h1A: dat_r <= {12'd0, s_vel};
                    default: dat_r <= '0;
                endcase
            end
        end
    end
    servo_pwm #(.CLK_HZ (CLK_HZ), .PERIOD_US (PERIOD_US)) u_servo (
        .clk, .rst_n, .en (servo_en), .tgt, .step, .lo, .hi, .cur, .moving,
        .period_tgl (per_tgl), .pwm (servo));

    stepper_ctl #(.CLK_HZ (STEP_CLK_HZ), .UPD_HZ (STEP_UPD_HZ), .STEP_W (STEP_CLK_HZ / 500_000),
                  .DIR_SETUP (STEP_CLK_HZ / 500_000)) u_stp (
        .clk, .rst_n, .en (s_en), .tgt (s_tgt), .vmax (s_vmax), .acc (s_acc),
        .lim_lo (s_lo), .lim_hi (s_hi), .vhome (s_vhome), .home_max (s_hmax),
        .home_go (s_home_go), .home_dir (s_home_dir), .set_pos (s_set), .set_val (s_setv),
        .home_in (stp_home ^ s_hinv), .pos (s_pos), .vel (s_vel), .moving (s_moving), .homing (s_homing),
        .homed (s_homed), .home_fail (s_hfail), .home_lvl (s_hlvl), .step (stp_step),
        .dir (stp_dir));
    assign stp_en_n = !s_en;
endmodule
