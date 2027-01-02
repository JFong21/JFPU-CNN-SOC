// FM demodulator (fm_model.cordic, discriminate, quality): a vectoring CORDIC turns each 256 kHz
// complex sample into a phase (16-bit turns) and a magnitude (x 1.6468); the frequency is the phase
// difference, wrapped to 16 bits: the multiplex, 3.90625 Hz per LSB (75 kHz = 19200).
//
//   x < 0: negate both, angle starts at half a turn
//   16 iterations: y >= 0 ? (x + y>>k, y - x>>k, z + atan_k) : (x - y>>k, y + x>>k, z - atan_k)
//   theta = (z + 8) >>> 4 (z in 2^-20 turns)
//
// Signal quality, per sample, on the magnitude a:
//   dev = (a << 4) - m1,  m1 += dev >>> 8          the mean |z| (Q4)
//   va += (dev >>> 4)^2 - (va >> 10); v = va >> 10  its variance (full precision): the CNR estimate
//   pw += ((a >> 4)^2 - pw) >>> 10                 mean power: the signal strength
// One iteration a clock: 20 clocks a sample (samples come >= 160 apart).
module fm_demod (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               iv,
    input  logic signed [17:0] xi,
    input  logic signed [17:0] xq,
    output logic               ov,
    output logic signed [15:0] mpx,
    output logic [19:0]        mag,
    output logic [23:0]        m1,       // Q4 mean magnitude
    output logic [41:0]        var_q,
    output logic [32:0]        pw
);
`include "fm_tables.svh"
    logic signed [20:0] x, y;
    logic signed [20:0] z;
    logic [4:0]         k;
    logic               run, fin;
    logic [15:0]        th_prev;
    wire  [15:0]        theta = 16'((z + 21'sd8) >>> 4);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x <= '0; y <= '0; z <= '0; k <= '0; run <= 1'b0; fin <= 1'b0; th_prev <= '0;
            ov <= 1'b0; mpx <= '0; mag <= '0;
        end else begin
            ov  <= 1'b0;
            fin <= 1'b0;
            if (iv) begin
                run <= 1'b1; k <= '0;
                if (xi < 0) begin x <= -21'(xi); y <= -21'(xq); z <= 21'sd524288; end
                else        begin x <=  21'(xi); y <=  21'(xq); z <= '0; end
            end else if (run) begin
                if (y >= 0) begin
                    x <= x + (y >>> k); y <= y - (x >>> k); z <= z + 21'(fm_atan(k[3:0]));
                end else begin
                    x <= x - (y >>> k); y <= y + (x >>> k); z <= z - 21'(fm_atan(k[3:0]));
                end
                k <= k + 1'b1;
                if (k == 5'd15) begin run <= 1'b0; fin <= 1'b1; end
            end
            if (fin) begin
                ov      <= 1'b1;
                mpx     <= $signed(theta - th_prev);
                th_prev <= theta;
                mag     <= 20'(x);
            end
        end
    end

    // quality: a clock behind ov (mag is registered with it). The variance takes three clocks (the
    // deviation, its square, the average: one clock for all three was the chip's worst path, a
    // 44 x 44 multiply between two adders); demodulated samples are 8 input samples (8 SPC clocks) apart.
    logic               q1, q2, q3;
    logic [51:0]        va;                  // var_q x 2^10, full precision
    logic signed [24:0] dev;
    logic signed [20:0] dq;
    logic signed [20:0] dq_r;                // the deviation, at q2
    logic [41:0]        sq;                  // its square, at q3
    logic [15:0]        a8;
    always_comb begin
        dev = $signed({1'b0, mag, 4'd0}) - $signed({1'b0, m1});
        dq  = 21'(dev >>> 4);
        a8  = 16'(mag >> 4);
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            q1 <= 1'b0; q2 <= 1'b0; q3 <= 1'b0; m1 <= '0; var_q <= '0; va <= '0; pw <= '0; dq_r <= '0; sq <= '0;
        end else begin
            q1 <= ov; q2 <= q1; q3 <= q2;
            if (q1) begin
                dq_r  <= dq;
                m1    <= 24'($signed({1'b0, m1}) + (dev >>> 8));
                pw    <= 33'($signed({2'b0, pw}) + (($signed({3'b0, 32'(a8) * 32'(a8)}) - $signed({2'b0, pw})) >>> 10));
            end
            if (q2) sq <= 42'($signed(44'(dq_r) * 44'(dq_r)));
            if (q3) begin
                automatic logic [51:0] vn = va + 52'(sq) - (va >> 10);
                va    <= vn;
                var_q <= 42'(vn >> 10);
            end
        end
    end
endmodule
