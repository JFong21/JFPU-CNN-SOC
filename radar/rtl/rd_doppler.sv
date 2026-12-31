// Doppler processing of a whole frame (rd_model.doppler): for each range bin r = 0..255 the 128
// chirps' values from the corner-turn memory, times the Hann window, through the 128-point FFT;
// each output's power and log go into the log map at {d, r}, d = bitrev(position) xor 64.
// A block of zeros after the last column pushes it out (and keeps the FFT on 128-sample blocks):
// 257 x 128 = 32,896 clocks a frame plus the pipelines.
//
// FFT output j (since reset) is position (j - 127) mod 128 of block (j - 127) div 128, and blocks
// go 0..255 (real) then 256 (zeros) every frame: counters oc (position, starts at 1) and ob
// (block, starts at 256: the outputs before the first real block are the zeros').
// Power P = re^2 + im^2 (50 bits); L = 256 msb(P) + the 8 bits under the leading one (0 for 0).
module rd_doppler import rd_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    output logic        busy,
    output logic        done,
    output logic [14:0] ct_addr,
    input  logic [35:0] ct_rd,           // a clock after ct_addr
    output logic        lm_we,
    output logic [14:0] lm_addr,         // {d, r}
    output logic [15:0] lm_wd
);
`include "rd_tables.svh"
    // ---- reader: 257 blocks of 128 --------------------------------------------------------------
    logic       rd_on, r0v, r0z, r1v, r1z, r2v, fv;
    logic [8:0] blk;
    logic [6:0] c, c0;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_on <= 1'b0; blk <= '0; c <= '0; r0v <= 1'b0; r0z <= 1'b0; c0 <= '0;
        end else begin
            r0v <= rd_on; r0z <= blk[8]; c0 <= c;
            if (start && !rd_on) begin rd_on <= 1'b1; blk <= '0; c <= '0; end
            else if (rd_on) begin
                c <= c + 1'b1;
                if (c == 7'd127) begin
                    blk <= blk + 1'b1;
                    if (blk == 9'd256) rd_on <= 1'b0;
                end
            end
        end
    end
    assign ct_addr = {c, blk[7:0]};
    // r0: address out (data next clock); r1: data + window; r2: products; f: rounded -> FFT
    logic signed [17:0] x1r, x1i;
    logic [15:0]        w1;
    logic signed [34:0] p2r, p2i;
    logic signed [WD-1:0] fr, fi;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin r1v <= 1'b0; r1z <= 1'b0; r2v <= 1'b0; fv <= 1'b0; end
        else begin r1v <= r0v; r1z <= r0z; r2v <= r1v; fv <= r2v; end
    end
    always_ff @(posedge clk) begin
        x1r <= r0z ? 18'sd0 : ct_rd[35:18];
        x1i <= r0z ? 18'sd0 : ct_rd[17:0];
        w1  <= rd_win_d(c0);
        p2r <= x1r * $signed({1'b0, w1});
        p2i <= x1i * $signed({1'b0, w1});
        fr  <= WD'((p2r + 35'sd16384) >>> 15);
        fi  <= WD'((p2i + 35'sd16384) >>> 15);
    end

    logic                 ov;
    logic signed [WD-1:0] ore, oim;
    rd_fft #(.LOG2N (7), .W (WD), .SCALE (DSCALE)) u_fft (
        .clk, .rst_n, .in_v (fv), .in_re (fr), .in_im (fi), .out_v (ov), .out_re (ore), .out_im (oim)
    );

    // ---- outputs: power, log, write ---------------------------------------------------------------
    logic [6:0] oc;
    logic [8:0] ob;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin oc <= 7'd1; ob <= 9'd256; end
        else if (ov) begin
            oc <= oc + 1'b1;
            if (oc == 7'd127) ob <= (ob == 9'd256) ? 9'd0 : ob + 1'b1;
        end
    end
    function automatic logic [6:0] rev7(input logic [6:0] x);
        for (int i = 0; i < 7; i++) rev7[i] = x[6 - i];
    endfunction
    function automatic logic [5:0] msb50(input logic [49:0] x);
        logic [5:0] m;
        m = '0;
        for (int i = 0; i < 50; i++) if (x[i]) m = 6'(i);
        return m;
    endfunction
    logic                 q0v, q1v, q2v, q3v, q0l, q1l, q2l, q3l;
    logic [14:0]          q0a, q1a, q2a, q3a;
    logic signed [WD-1:0] q0r, q0i;
    logic signed [49:0]   q1rr, q1ii;
    logic [49:0]          q2p, q3p;
    logic [5:0]           q3m;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            q0v <= 1'b0; q1v <= 1'b0; q2v <= 1'b0; q3v <= 1'b0; q0l <= 1'b0; q1l <= 1'b0; q2l <= 1'b0; q3l <= 1'b0;
            lm_we <= 1'b0; done <= 1'b0;
        end else begin
            q0v <= ov && !ob[8]; q0l <= ov && ob == 9'd255 && oc == 7'd127;
            q1v <= q0v; q1l <= q0l; q2v <= q1v; q2l <= q1l; q3v <= q2v; q3l <= q2l;
            lm_we <= q3v; done <= q3l;
        end
    end
    always_ff @(posedge clk) begin
        q0a <= {rev7(oc) ^ 7'd64, ob[7:0]}; q0r <= ore; q0i <= oim;
        q1a <= q0a; q1rr <= q0r * q0r; q1ii <= q0i * q0i;
        q2a <= q1a; q2p <= 50'(q1rr + q1ii);
        q3a <= q2a; q3p <= q2p; q3m <= msb50(q2p);
        // L = {msb, the 8 bits under it}: shift the leading one to bit 49
        lm_addr <= q3a;
        lm_wd   <= (q3p == '0) ? 16'd0 : {2'b00, q3m, 8'((q3p << (6'd49 - q3m)) >> 41)};
    end
    // busy from start until the last column's last word is written
    logic q_tail;
    assign busy = rd_on || q_tail;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                      q_tail <= 1'b0;
        else if (start && !rd_on)        q_tail <= 1'b1;
        else if (done)                   q_tail <= 1'b0;
endmodule
