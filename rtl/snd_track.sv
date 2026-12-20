// Sound direction finder and pan servo, bus slot 0x1800_0000 (detector build only).
//
// The microphone array front end of beamformer/ (pdm_rx -> cic_decim -> fir_dc -> beamformer:
// 8 PDM mics, 37 beams from -90 to +90 degrees in 5-degree steps, one direction per block of
// 2**BLOCK_LOG2 audio samples, 42 ms at the board's 2048) plus a hobby-servo output
// (servo_pwm.sv) that pans the camera. Firmware (fw/tracker.h) closes the loop: a loud sound
// swings the camera to it, then the person detector keeps the person in the middle.
//
// The mics sit still on the base and the camera turns above them, so a beam's angle is a
// direction in the room, and so is the servo's: no conversion between the two frames.
//
// Registers (byte offsets; everything else in the 256-byte window reads 0, writes are dropped):
//   0x00 CTRL       RW [0] servo output on
//   0x04 DOA        R  [5:0] loudest beam of the last block (0 = -90 deg, 18 = 0, 36 = +90),
//                      [15:8] blocks so far (wraps): firmware sees a new block when it changes,
//                      [16] the servo moved during that block (the mics heard its motor)
//   0x08 DOA_POW    R  that beam's mean power over the block
//   0x0C PEAK       R  [5:0] beam of the loudest block since PEAK was last cleared, [15:8] its
//                      sequence number (steps each time PEAK takes a new block), [31] valid.
//                      Blocks during which the servo moved don't count: the motor is loud.
//                      A read also copies the power into PEAK_POW, so the two always match
//                   W  clears it, but only if [15:8] is the sequence number now: firmware
//                      writes back what it read, and a block that arrived in between survives
//                      (as does one ending in the same clock as the write)
//   0x10 PEAK_POW   R  the power of the block PEAK last returned
//   0x14 POW_IDX    RW [5:0] beam to read in POW
//   0x18 POW        R  that beam's power in the last block (0 above beam 36)
//   0x20 SERVO_TGT  RW [11:0] target pulse width, us (reset 1500 = straight ahead)
//   0x24 SERVO_CUR  R  [11:0] pulse width now being sent, [16] moving (not at the target yet),
//                      [17] toggles every 20 ms servo period
//   0x28 SERVO_STEP RW [11:0] slew limit, us per period (reset 20: 90 degrees in 0.9 s); 0 = none
//   0x2C SERVO_LIM  RW [11:0] lowest, [27:16] highest pulse width, us (reset 600 / 2400)
//
// pdm_rx divides clk by 32 for the 3.125 MHz mic clock, so clk has to be 100 MHz.
module snd_track import bf_pkg::*; #(
    parameter        COEF_INIT  = "fir_coef.hex",
    parameter        DELAY_INIT = "delay_tab.hex",
    parameter int    BLOCK_LOG2 = 11,
    parameter int    CLK_HZ     = 100_000_000,
    parameter int    PERIOD_US  = 20_000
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
    output logic        servo
);
    // ---- the beamformer's front end, as in beamformer/rtl/bf_core.sv ------------------------
    logic                       pdm_stb;
    logic [BF_NMIC-1:0]         pdm_bits;
    logic                       cic_stb;
    logic signed [BF_CIC_W-1:0] cic_out [BF_NMIC];
    logic                       dc_v;
    logic [$clog2(BF_NMIC)-1:0] dc_ch;
    logic signed [15:0]         dc_y;
    logic [5:0]                 doa, pow_idx;
    logic [31:0]                doa_pow, pow_q;
    logic                       pass_done, block_done;

    pdm_rx u_pdm (.clk, .rst_n, .pdm_clk, .pdm_dat, .stb (pdm_stb), .bits (pdm_bits));
    cic_decim u_cic (.clk, .rst_n, .in_stb (pdm_stb), .in_bits (pdm_bits),
                     .out_stb (cic_stb), .out (cic_out));
    fir_dc #(.COEF_INIT (COEF_INIT)) u_fir (
        .clk, .rst_n, .in_stb (cic_stb), .in (cic_out), .out_v (dc_v), .out_ch (dc_ch), .out_y (dc_y));
    beamformer #(.DELAY_INIT (DELAY_INIT), .BLOCK_LOG2 (BLOCK_LOG2)) u_bf (
        .clk, .rst_n, .in_v (dc_v), .in_ch (dc_ch), .in_y (dc_y),
        .audio_sel (6'(BF_NBEAM / 2)), .audio_v (), .audio_y (), .audio_beam (),
        .pass_done, .block_done, .doa, .doa_pow, .pow_idx, .pow_q,
        .beam_v (), .beam_b (), .beam_y ());

    // ---- registers --------------------------------------------------------------------------
    logic [5:0]  off;
    logic        wr;
    assign off    = adr[7:2];
    assign wr     = stb && we;

    logic        servo_en, blk_d, peak_v, moving, per_tgl, mv_now, mv_last, mv;
    logic [7:0]  nblk;
    logic [5:0]  peak_b;
    logic [31:0] peak_p, peak_snap;
    logic [7:0]  peak_seq;
    logic        clr;
    assign clr = wr && off == 6'h03 && dat_w[15:8] == peak_seq;
    logic [11:0] tgt, step, lo, hi, cur;

    function automatic logic [31:0] merge(logic [31:0] old, logic [31:0] d, logic [3:0] s);
        for (int i = 0; i < 4; i++) if (s[i]) old[8*i +: 8] = d[8*i +: 8];
        return old;
    endfunction

    assign mv = moving && servo_en;    // a servo that isn't driven doesn't make a sound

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
            tgt      <= 12'd1500;
            step     <= 12'd20;
            lo       <= 12'd600;
            hi       <= 12'd2400;
        end else if (wr) begin
            logic [31:0] m;
            case (off)
                6'h00: begin m = merge({31'd0, servo_en}, dat_w, sel); servo_en <= m[0]; end
                6'h05: begin m = merge({26'd0, pow_idx}, dat_w, sel);  pow_idx  <= m[5:0]; end
                6'h08: begin m = merge({20'd0, tgt}, dat_w, sel);      tgt      <= m[11:0]; end
                6'h0A: begin m = merge({20'd0, step}, dat_w, sel);     step     <= m[11:0]; end
                6'h0B: begin
                    m  = merge({4'd0, hi, 4'd0, lo}, dat_w, sel);
                    lo <= m[11:0];
                    hi <= m[27:16];
                end
                default: ;
            endcase
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack   <= 1'b0;
            dat_r <= '0;
        end else begin
            ack   <= stb;
            dat_r <= '0;
            if (stb && !we) begin
                case (off)
                    6'h00: dat_r <= {31'd0, servo_en};
                    6'h01: dat_r <= {15'd0, mv_last, nblk, 2'd0, doa};
                    6'h02: dat_r <= doa_pow;
                    6'h03: dat_r <= {peak_v, 15'd0, peak_seq, 2'd0, peak_b};
                    6'h04: dat_r <= peak_snap;
                    6'h05: dat_r <= {26'd0, pow_idx};
                    6'h06: dat_r <= pow_idx < 6'(BF_NBEAM) ? pow_q : '0;
                    6'h08: dat_r <= {20'd0, tgt};
                    6'h09: dat_r <= {14'd0, per_tgl, moving, 4'd0, cur};
                    6'h0A: dat_r <= {20'd0, step};
                    6'h0B: dat_r <= {4'd0, hi, 4'd0, lo};
                    default: dat_r <= '0;
                endcase
            end
        end
    end
    servo_pwm #(.CLK_HZ (CLK_HZ), .PERIOD_US (PERIOD_US)) u_servo (
        .clk, .rst_n, .en (servo_en), .tgt, .step, .lo, .hi, .cur, .moving,
        .period_tgl (per_tgl), .pwm (servo));
endmodule
