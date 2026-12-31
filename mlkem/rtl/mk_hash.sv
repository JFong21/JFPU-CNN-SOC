// The hash unit: Keccak-f[1600] at one round a clock (24 clocks a permutation) and the sponge around
// it (FIPS 202): SHA3-256, SHA3-512, SHAKE128, SHAKE256.
//
// A job (start): absorb seg0 (n0 bytes from a0) || seg1 (n1 bytes from a1) || nl literal bytes,
// a byte a clock from the byte memory (the engine sends addresses >= 0x4000 to the TRNG's raw
// buffer), pad (the domain bits 0x06 for SHA3, 0x1F for SHAKE, and 0x80 at the end of the block),
// permute after each block. Then:
//   n2 > 0   write the first n2 output bytes to the byte memory at a2 (n2 <= the rate), done
//   n2 = 0   a stream: done as soon as the first block is in the output shift register; the
//            consumer takes 3 bytes at a time from SHAKE128 (SampleNTT) or 1 from SHAKE256 (the
//            CBD sampler). The next block is permuted while the consumer drains this one, so a
//            SampleNTT stream never waits after the first block.
//
// The output shift register (ssr, the rate's 168 bytes at most) is loaded from the state after a
// permutation and shifted right as bytes go out, so the state can be permuted again meanwhile.
module mk_hash import mk_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    input  logic [1:0]  mode,
    input  logic [14:0] a0,
    input  logic [11:0] n0,
    input  logic [14:0] a1,
    input  logic [11:0] n1,
    input  logic [15:0] lit,
    input  logic [1:0]  nl,
    input  logic [14:0] a2,
    input  logic [7:0]  n2,
    output logic        done,
    // byte memory: reads (data one clock after m_re), writes
    output logic        m_re,
    output logic [14:0] m_raddr,
    input  logic [7:0]  m_rdata,
    output logic        m_we,
    output logic [14:0] m_waddr,
    output logic [7:0]  m_wdata,
    // the output stream
    output logic        s_valid,
    output logic [23:0] s_data,          // [7:0] first
    input  logic        s_take
);
`include "mk_tables.svh"
    // ---- Keccak-f[1600] round (FIPS 202 3.2; lane (x, y) is st[x + 5y]) ---------------------------
    function automatic logic [63:0] rotl(input logic [63:0] v, input int n);
        return (n == 0) ? v : ((v << n) | (v >> (64 - n)));
    endfunction
    localparam int RHO [25] = '{0, 1, 62, 28, 27, 36, 44, 6, 55, 20, 3, 10, 43, 25, 39,
                                 41, 45, 15, 21, 8, 18, 2, 61, 56, 14};
    function automatic logic [1599:0] kround(input logic [1599:0] s, input logic [63:0] rc);
        logic [63:0] a [25];
        logic [63:0] b [25];
        logic [63:0] c [5];
        logic [63:0] d [5];
        logic [1599:0] o;
        for (int i = 0; i < 25; i++) a[i] = s[64 * i +: 64];
        for (int x = 0; x < 5; x++) c[x] = a[x] ^ a[x + 5] ^ a[x + 10] ^ a[x + 15] ^ a[x + 20];
        for (int x = 0; x < 5; x++) d[x] = c[(x + 4) % 5] ^ rotl(c[(x + 1) % 5], 1);
        for (int i = 0; i < 25; i++) a[i] = a[i] ^ d[i % 5];
        // rho and pi: B[y][2x + 3y] = rot(A[x][y], r[x][y])
        for (int x = 0; x < 5; x++)
            for (int y = 0; y < 5; y++)
                b[y + 5 * ((2 * x + 3 * y) % 5)] = rotl(a[x + 5 * y], RHO[x + 5 * y]);
        for (int x = 0; x < 5; x++)
            for (int y = 0; y < 5; y++)
                a[x + 5 * y] = b[x + 5 * y] ^ (~b[(x + 1) % 5 + 5 * y] & b[(x + 2) % 5 + 5 * y]);
        a[0] = a[0] ^ rc;
        for (int i = 0; i < 25; i++) o[64 * i +: 64] = a[i];
        return o;
    endfunction

    typedef enum logic [2:0] {S_IDLE, S_ABS, S_PERM, S_OUT, S_STRM} st_t;
    st_t          st;
    logic [1599:0] state;
    logic [4:0]   rnd;
    logic [1:0]   md;
    logic [7:0]   rate, ob;          // rate in bytes; output bytes left
    logic [14:0]  ra0, ra1, wa;
    logic [11:0]  rn0, rn1;
    logic [12:0]  len, mi;           // message length, bytes issued (saturates past len + 1)
    logic [15:0]  rlit;
    logic [1:0]   rnl;
    logic [7:0]   bi;                // bytes issued in this block
    logic         last_blk;          // the block being issued is the last (the padding's)
    logic         after;             // what the permutation is for: 0 absorbing, 1 the final one
    logic         strm, son, nxt;    // stream mode; the stream is on; the next block is in the state
    logic [1599:0] nstate;
    assign nstate = kround(state, mk_rc(rnd));
    // arrival stage (the byte issued last clock)
    logic         av, amem, alast, afinal;
    logic [7:0]   aval;
    logic [7:0]   ap;                // its position in the block
    logic [55:0]  acc;
    // output shift register
    logic [1343:0] ssr;
    logic [7:0]    sc;               // bytes in it

    assign s_data  = ssr[23:0];
    assign s_valid = son && sc != 8'd0;
    assign m_wdata = ssr[7:0];

    // the byte to issue now
    logic        iss;
    logic        i_mem;
    logic [14:0] i_addr;
    logic [7:0]  i_val;
    logic        i_pad;
    always_comb begin
        i_mem = 1'b0; i_addr = '0; i_val = 8'd0; i_pad = 1'b0;
        if (mi < 13'(rn0)) begin
            i_mem = 1'b1; i_addr = ra0 + 15'(mi);
        end else if (mi < 13'(rn0) + 13'(rn1)) begin
            i_mem = 1'b1; i_addr = ra1 + 15'(mi - 13'(rn0));
        end else if (mi < len) begin
            i_val = (rnl == 2'd2 && mi == 13'(rn0) + 13'(rn1)) ? rlit[15:8] : rlit[7:0];
        end else begin
            i_pad = 1'b1;
            i_val = ((mi == len) ? (md[1] ? 8'h1F : 8'h06) : 8'h00) | ((bi == rate - 8'd1) ? 8'h80 : 8'h00);
        end
    end
    assign iss     = st == S_ABS && bi != rate;
    assign m_re    = iss && i_mem;
    assign m_raddr = i_addr;
    assign m_we    = st == S_OUT;
    assign m_waddr = wa;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; state <= '0; rnd <= '0; md <= '0; rate <= 8'd136; ob <= '0;
            ra0 <= '0; ra1 <= '0; wa <= '0; rn0 <= '0; rn1 <= '0; len <= '0; mi <= '0; rlit <= '0; rnl <= '0;
            bi <= '0; last_blk <= 1'b0; after <= 1'b0; strm <= 1'b0; son <= 1'b0; nxt <= 1'b0;
            av <= 1'b0; amem <= 1'b0; alast <= 1'b0; afinal <= 1'b0; aval <= '0; ap <= '0; acc <= '0;
            ssr <= '0; sc <= '0; done <= 1'b0;
        end else begin
            done <= 1'b0;
            av <= 1'b0;
            if (start) begin
                st <= S_ABS; state <= '0; md <= mode;
                rate <= (mode == H_SHA3_256 || mode == H_SHAKE256) ? 8'd136 : (mode == H_SHA3_512) ? 8'd72 : 8'd168;
                ra0 <= a0; ra1 <= a1; rn0 <= n0; rn1 <= n1; rlit <= lit; rnl <= nl;
                len <= 13'(n0) + 13'(n1) + 13'(nl); mi <= '0;
                wa <= a2; ob <= n2; strm <= n2 == 8'd0; son <= 1'b0; nxt <= 1'b0; sc <= '0;
                bi <= '0; last_blk <= 1'b0; acc <= '0;
            end else begin
                // ---- issue ----
                if (iss) begin
                    av <= 1'b1; amem <= i_mem; aval <= i_val; ap <= bi;
                    alast <= bi == rate - 8'd1;
                    afinal <= bi == rate - 8'd1 && (i_pad || last_blk);
                    if (i_pad) last_blk <= 1'b1;
                    if (mi <= len) mi <= mi + 1'b1;
                    bi <= bi + 1'b1;
                end
                // ---- arrival: into the lane being assembled, a lane into the state ----
                if (av) begin
                    automatic logic [7:0] b = amem ? m_rdata : aval;
                    if (ap[2:0] != 3'd7) acc[8 * ap[2:0] +: 8] <= b;
                    else state[64 * ap[7:3] +: 64] <= state[64 * ap[7:3] +: 64] ^ {b, acc};
                    if (alast) begin
                        st <= S_PERM; rnd <= '0; after <= afinal;
                    end
                end
                // ---- permute ----
                if (st == S_PERM) begin
                    state <= nstate;
                    rnd <= rnd + 1'b1;
                    if (rnd == 5'd23) begin
                        if (!after) begin
                            st <= S_ABS; bi <= '0;
                        end else if (!strm) begin
                            st <= S_OUT;
                            for (int i = 0; i < 21; i++) ssr[64 * i +: 64] <= (i < int'(rate >> 3)) ? nstate[64 * i +: 64] : 64'd0;
                        end else if (!son) begin
                            // a stream's first block: out to the consumer, and the next one meanwhile
                            for (int i = 0; i < 21; i++) ssr[64 * i +: 64] <= (i < int'(rate >> 3)) ? nstate[64 * i +: 64] : 64'd0;
                            sc <= rate; son <= 1'b1; done <= 1'b1;
                            rnd <= '0;
                        end else begin
                            st <= S_STRM; nxt <= 1'b1;        // the next block waits in the state
                        end
                    end
                end
                // ---- write the output ----
                if (st == S_OUT) begin
                    ssr <= ssr >> 8;
                    wa <= wa + 1'b1;
                    ob <= ob - 1'b1;
                    if (ob == 8'd1) begin st <= S_IDLE; done <= 1'b1; end
                end
                // ---- the stream: the consumer takes; an empty register reloads from the state ----
                if (son) begin
                    if (s_take && sc != 8'd0) begin
                        ssr <= md == H_SHAKE128 ? ssr >> 24 : ssr >> 8;
                        sc  <= sc - (md == H_SHAKE128 ? 8'd3 : 8'd1);
                    end
                    if (st == S_STRM && sc == 8'd0 && nxt) begin
                        for (int i = 0; i < 21; i++) ssr[64 * i +: 64] <= (i < int'(rate >> 3)) ? state[64 * i +: 64] : 64'd0;
                        sc <= rate; nxt <= 1'b0;
                        st <= S_PERM; rnd <= '0; after <= 1'b1;
                    end
                end
            end
        end
    end
endmodule
