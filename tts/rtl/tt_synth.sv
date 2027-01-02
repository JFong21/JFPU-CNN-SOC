// The synthesizer's clockwork: a speech sample every TT_DIV clocks, a frame every TT_SPF samples.
//
//   cnt 0            sample n starts (tt_dsp, ~370 clocks), then tt_up makes its three 48.8 kHz copies
//   cnt 1024/3072/5120  the audio out's 48.8 kHz ticks present y0 / y1 / y2 of sample n
//   cnt DIV-1        on a frame's last sample: swap the coefficient banks (the next sample starts a frame)
//   a frame's start  ask the frame engine for the NEXT frame (fstep); its parameters go through
//                    tt_coef into the bank not in use, long before the next swap
//
// After reset the DSP clears its register file and banks; the first frame's samples use the cleared
// bank (silence) while frame 0 is computed: tts_model.render's leading frame of zeros. late counts
// swaps that came before the coefficients were done (none expected: a frame has 491,520 clocks).
module tt_synth import tt_pkg::*; (
    input  logic               clk,
    input  logic               rst_n,
    output logic               fstep,        // to the frame engine: compute the next frame
    input  logic               fdone,        // the frame engine's answer
    input  tt_frame_t          fr,
    output logic signed [15:0] smp,          // the 16 kHz sample, valid at smp_v
    output logic               smp_v,
    output logic               tick,         // 48.8 kHz sample tick, with s48
    output logic signed [15:0] s48,
    output logic               ds_stb,
    output logic               fstart,       // a clock: a new frame's first sample starts
    output logic [15:0]        sat_cnt,
    output logic [7:0]         late
);
    `include "tt_cfg.svh"
    logic        run;
    logic [12:0] cnt;
    logic [6:0]  sidx;
    logic        dsp_busy, kw_en, kdone, kready, swap;
    logic [5:0]  kw_a;
    logic signed [17:0] kw_d;
    logic [23:0] inc;
    logic signed [15:0] y0, y1, y2;
    logic        fstart_armed;

    wire go = run && cnt == 13'd0;
    assign swap = run && cnt == 13'(TT_DIV - 1) && sidx == 7'(TT_SPF - 1);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            run <= 1'b0; cnt <= '0; sidx <= '0; fstep <= 1'b0; kready <= 1'b0; late <= '0;
            tick <= 1'b0; s48 <= '0; fstart <= 1'b0;
        end else begin
            fstep  <= 1'b0;
            tick   <= 1'b0;
            fstart <= 1'b0;
            if (!run) begin
                if (!dsp_busy) begin
                    run   <= 1'b1;
                    fstep <= 1'b1;            // frame 0, while the first frame plays the cleared bank
                end
            end else begin
                cnt <= (cnt == 13'(TT_DIV - 1)) ? 13'd0 : cnt + 13'd1;
                if (cnt == 13'(TT_DIV - 1)) sidx <= (sidx == 7'(TT_SPF - 1)) ? 7'd0 : sidx + 7'd1;
                if (cnt == 13'd0 && sidx == 7'd0 && fstart_armed) begin
                    fstep  <= 1'b1;
                    fstart <= 1'b1;
                end
                case (cnt)
                    13'd1024: begin tick <= 1'b1; s48 <= y0; end
                    13'd3072: begin tick <= 1'b1; s48 <= y1; end
                    13'd5120: begin tick <= 1'b1; s48 <= y2; end
                    default: ;
                endcase
            end
            if (kdone) kready <= 1'b1;
            if (swap) begin
                kready <= 1'b0;
                if (!kready && late != 8'hFF) late <= late + 1'b1;
            end
        end
    end
    // the first frame start (sample 0) is the cleared bank's: frame 0 was asked for at run
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)    fstart_armed <= 1'b0;
        else if (swap) fstart_armed <= 1'b1;
    end
    assign ds_stb = run && cnt[5:0] == 6'd31;

    tt_coef u_coef (.clk, .rst_n, .start (fdone), .fr, .kw_en, .kw_a, .kw_d, .inc, .done (kdone));
    tt_dsp u_dsp (.clk, .rst_n, .go, .swap, .kw_en, .kw_a, .kw_d, .inc_in (inc), .smp, .smp_v,
                  .busy (dsp_busy), .sat_cnt);
    tt_up u_up (.clk, .rst_n, .push (smp_v), .x (smp), .y0, .y1, .y2);
endmodule
