// SHA-256 compression engine (FIPS 180-4 section 6.2.2): one round per clock.
//
// start loads a 512-bit block (block[511:480] is the message word W0, the first four bytes) and
// starts it from the digest state H, or from the initial value H(0) when init is set (the first
// block of a message). 64 round cycles and one cycle adding the working variables into H follow:
// busy is high for 65 cycles, and the new H is there the cycle busy falls. start while busy is
// ignored (the wrapper, sbu.sv, queues it).
//
// The round's critical path is the new 'a': T1 + T2 = h + S1(e) + Ch(e,f,g) + K[t] + W[t] +
// S0(a) + Maj(a,b,c), seven 32-bit terms. h + K[t] + W[t] doesn't depend on this round's result,
// so it is added one round early, in hkw (h of the next round is g of this one, and its W is the
// window's next word): five terms are left in the round. formal/sbu proves hkw always equals
// h + K[t] + W[t], so each cycle's update is exactly the textbook round.
module sha256_core (
    input  logic         clk,
    input  logic         rst_n,
    input  logic         start,
    input  logic         init,         // with start: begin from H(0) instead of H
    input  logic [511:0] block,
    output logic         busy,
    output logic [255:0] digest        // H0 in [255:224] ... H7 in [31:0]
);
    localparam logic [255:0] IV = {32'h6a09e667, 32'hbb67ae85, 32'h3c6ef372, 32'ha54ff53a,
                                   32'h510e527f, 32'h9b05688c, 32'h1f83d9ab, 32'h5be0cd19};

    function automatic logic [31:0] k_of(input logic [5:0] t);
        case (t)
            6'd0:  k_of = 32'h428a2f98;  6'd1:  k_of = 32'h71374491;  6'd2:  k_of = 32'hb5c0fbcf;  6'd3:  k_of = 32'he9b5dba5;
            6'd4:  k_of = 32'h3956c25b;  6'd5:  k_of = 32'h59f111f1;  6'd6:  k_of = 32'h923f82a4;  6'd7:  k_of = 32'hab1c5ed5;
            6'd8:  k_of = 32'hd807aa98;  6'd9:  k_of = 32'h12835b01;  6'd10: k_of = 32'h243185be;  6'd11: k_of = 32'h550c7dc3;
            6'd12: k_of = 32'h72be5d74;  6'd13: k_of = 32'h80deb1fe;  6'd14: k_of = 32'h9bdc06a7;  6'd15: k_of = 32'hc19bf174;
            6'd16: k_of = 32'he49b69c1;  6'd17: k_of = 32'hefbe4786;  6'd18: k_of = 32'h0fc19dc6;  6'd19: k_of = 32'h240ca1cc;
            6'd20: k_of = 32'h2de92c6f;  6'd21: k_of = 32'h4a7484aa;  6'd22: k_of = 32'h5cb0a9dc;  6'd23: k_of = 32'h76f988da;
            6'd24: k_of = 32'h983e5152;  6'd25: k_of = 32'ha831c66d;  6'd26: k_of = 32'hb00327c8;  6'd27: k_of = 32'hbf597fc7;
            6'd28: k_of = 32'hc6e00bf3;  6'd29: k_of = 32'hd5a79147;  6'd30: k_of = 32'h06ca6351;  6'd31: k_of = 32'h14292967;
            6'd32: k_of = 32'h27b70a85;  6'd33: k_of = 32'h2e1b2138;  6'd34: k_of = 32'h4d2c6dfc;  6'd35: k_of = 32'h53380d13;
            6'd36: k_of = 32'h650a7354;  6'd37: k_of = 32'h766a0abb;  6'd38: k_of = 32'h81c2c92e;  6'd39: k_of = 32'h92722c85;
            6'd40: k_of = 32'ha2bfe8a1;  6'd41: k_of = 32'ha81a664b;  6'd42: k_of = 32'hc24b8b70;  6'd43: k_of = 32'hc76c51a3;
            6'd44: k_of = 32'hd192e819;  6'd45: k_of = 32'hd6990624;  6'd46: k_of = 32'hf40e3585;  6'd47: k_of = 32'h106aa070;
            6'd48: k_of = 32'h19a4c116;  6'd49: k_of = 32'h1e376c08;  6'd50: k_of = 32'h2748774c;  6'd51: k_of = 32'h34b0bcb5;
            6'd52: k_of = 32'h391c0cb3;  6'd53: k_of = 32'h4ed8aa4a;  6'd54: k_of = 32'h5b9cca4f;  6'd55: k_of = 32'h682e6ff3;
            6'd56: k_of = 32'h748f82ee;  6'd57: k_of = 32'h78a5636f;  6'd58: k_of = 32'h84c87814;  6'd59: k_of = 32'h8cc70208;
            6'd60: k_of = 32'h90befffa;  6'd61: k_of = 32'ha4506ceb;  6'd62: k_of = 32'hbef9a3f7;  default: k_of = 32'hc67178f2;
        endcase
    endfunction

    function automatic logic [31:0] rotr(input logic [31:0] x, input int n);
        rotr = (x >> n) | (x << (32 - n));
    endfunction

    logic [31:0] a, b, c, d, e, f, g, h;     // working variables
    logic [31:0] hkw;                         // h + K[t] + W[t] for this round
    logic [15:0][31:0] w;                     // W[t] .. W[t+15] (packed: plain flops, which formal can see)
    logic [5:0]  t;
    logic        rounds, fin;                 // 64 round cycles, then the add into H

    logic [31:0] s0, s1, ch, maj, t1, t2, ssig0, ssig1, w_new;
    assign s1    = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
    assign ch    = (e & f) ^ (~e & g);
    assign s0    = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
    assign maj   = (a & b) ^ (a & c) ^ (b & c);
    assign t1    = hkw + s1 + ch;
    assign t2    = s0 + maj;
    assign ssig0 = rotr(w[1], 7) ^ rotr(w[1], 18) ^ (w[1] >> 3);
    assign ssig1 = rotr(w[14], 17) ^ rotr(w[14], 19) ^ (w[14] >> 10);
    assign w_new = ssig1 + w[9] + ssig0 + w[0];

    assign busy = rounds || fin;

    logic [255:0] base;
    assign base = init ? IV : digest;
    // the K this cycle loads into hkw (one function call, outside the always block: Yosys's
    // front end left a call inside a branch undefined in its other branches)
    logic [31:0] k_next;
    assign k_next = k_of((start && !busy) ? 6'd0 : t + 6'd1);

    // control and H: reset
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rounds <= 1'b0;
            fin    <= 1'b0;
            t      <= '0;
            digest <= IV;
        end else if (start && !busy) begin
            if (init) digest <= IV;
            t      <= '0;
            rounds <= 1'b1;
        end else if (rounds) begin
            t <= t + 6'd1;
            if (t == 6'd63) begin
                rounds <= 1'b0;
                fin    <= 1'b1;
            end
        end else if (fin) begin
            digest <= {digest[255:224] + a, digest[223:192] + b, digest[191:160] + c, digest[159:128] + d,
                       digest[127:96]  + e, digest[95:64]   + f, digest[63:32]   + g, digest[31:0]    + h};
            fin <= 1'b0;
        end
    end

    // the working variables and the message window: no reset (loaded at every start)
    always_ff @(posedge clk) begin
        if (start && !busy) begin
            {a, b, c, d, e, f, g, h} <= base;
            hkw <= base[31:0] + k_next + block[511:480];
            for (int i = 0; i < 16; i++) w[i] <= block[511 - 32 * i -: 32];
        end else if (rounds) begin
            h <= g;  g <= f;  f <= e;  e <= d + t1;
            d <= c;  c <= b;  b <= a;  a <= t1 + t2;
            hkw <= g + k_next + w[1];
            for (int i = 0; i < 15; i++) w[i] <= w[i + 1];
            w[15] <= w_new;
        end
    end
endmodule
