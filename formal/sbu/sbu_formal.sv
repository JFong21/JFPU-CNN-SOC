// Formal harness for the secure boot unit (sboot/rtl/sbu.sv + sha256_core.sv, guide 49).
// The solver drives the bus freely (any address, data, byte select, read or write, any cycle),
// apart from the core's one-request-at-a-time rule, and reset only at the start.
//
// The lock (task lock):
//   p_sticky     once LOCKED, it stays set until reset
//   p_frozen     once LOCKED, VERIFIED, DBG_EN, SVN and MEASURE never change until reset
//   p_dbg        dbg_en (soc_top opens JTAG) only when LOCKED and VERIFIED and DBG_EN (and DBG_OK)
//   p_prod       (task lock_prod, DBG_OK = 0, a production board) DBG_EN never sets and dbg_en is
//                never 1, whatever is written: a debug-signed image can't open JTAG there
//   p_dbg_ver    DBG_EN is never set without VERIFIED
//   p_keyhash    KEYHASH and MIN_SVN always read as built; nothing writes them
//   p_ack        every request acked the next cycle, nothing else acked
// The engine (task engine):
//   p_hkw        the look-ahead sum always equals h + K[t] + W[t], so ...
//   p_round      ... each round cycle is exactly FIPS 180-4's round, checked here against the
//                textbook formula on the registers (T1 with all seven terms), and the message
//                schedule's new word is sigma1(W[t-2]) + W[t-7] + sigma0(W[t-15]) + W[t-16]
//   p_load       a block starts from the block given (W0..W15) and from H(0) or H
//   p_final      after round 63, H = H + (a..h), then idle: a block takes exactly 65 cycles
//   p_m_stable   M doesn't change while MBUSY (a waiting START or a running CHAIN uses it)
//   p_chain_*    every chain step's block is I, q, i from M, j counting up from M's j by one a step,
//                tmp from M first and then the previous step's digest, and the padding for 55 bytes;
//                a chain runs exactly CHAIN_N steps
module sbu_formal (
    input logic        clk,
    input logic        stb,
    input logic        we,
    input logic [31:0] adr,
    input logic [31:0] dat_w,
    input logic [3:0]  sel
);
    localparam logic [255:0] KH = 256'h0123456789abcdeffedcba9876543210_00112233445566778899aabbccddeeff;
    localparam logic [31:0]  MS = 32'd7;
`ifdef NODBG
    localparam bit           DOK = 1'b0;
`else
    localparam bit           DOK = 1'b1;
`endif

    logic rst_n, init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    assign rst_n = !init;

    logic ack, dbg_en;
    logic [31:0] dat_r;
    sbu #(.KEYHASH (KH), .MIN_SVN (MS), .DBG_OK (DOK)) dut (
        .clk, .rst_n, .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r, .dbg_en);

    // the core: one access at a time (stb for a cycle, the next no earlier than the ack)
    logic waiting = 1'b0;
    always @(posedge clk) waiting <= rst_n && stb;
    always @(*) if (waiting) assume(!stb);

    logic past_ok = 1'b0;
    always @(posedge clk) past_ok <= rst_n;

    function automatic logic [31:0] bswap(input logic [31:0] x);
        bswap = {x[7:0], x[15:8], x[23:16], x[31:24]};
    endfunction
    function automatic logic [31:0] rotr(input logic [31:0] x, input int n);
        rotr = (x >> n) | (x << (32 - n));
    endfunction
    // FIPS 180-4 4.2.2 (checked when written against the first 32 bits of the fractional parts of the
    // cube roots of the first 64 primes). A case: a function-local table elaborated to undefined values
    function automatic logic [31:0] kk(input logic [5:0] t);
        case (t)
            6'd0: kk = 32'h428a2f98;
            6'd1: kk = 32'h71374491;
            6'd2: kk = 32'hb5c0fbcf;
            6'd3: kk = 32'he9b5dba5;
            6'd4: kk = 32'h3956c25b;
            6'd5: kk = 32'h59f111f1;
            6'd6: kk = 32'h923f82a4;
            6'd7: kk = 32'hab1c5ed5;
            6'd8: kk = 32'hd807aa98;
            6'd9: kk = 32'h12835b01;
            6'd10: kk = 32'h243185be;
            6'd11: kk = 32'h550c7dc3;
            6'd12: kk = 32'h72be5d74;
            6'd13: kk = 32'h80deb1fe;
            6'd14: kk = 32'h9bdc06a7;
            6'd15: kk = 32'hc19bf174;
            6'd16: kk = 32'he49b69c1;
            6'd17: kk = 32'hefbe4786;
            6'd18: kk = 32'h0fc19dc6;
            6'd19: kk = 32'h240ca1cc;
            6'd20: kk = 32'h2de92c6f;
            6'd21: kk = 32'h4a7484aa;
            6'd22: kk = 32'h5cb0a9dc;
            6'd23: kk = 32'h76f988da;
            6'd24: kk = 32'h983e5152;
            6'd25: kk = 32'ha831c66d;
            6'd26: kk = 32'hb00327c8;
            6'd27: kk = 32'hbf597fc7;
            6'd28: kk = 32'hc6e00bf3;
            6'd29: kk = 32'hd5a79147;
            6'd30: kk = 32'h06ca6351;
            6'd31: kk = 32'h14292967;
            6'd32: kk = 32'h27b70a85;
            6'd33: kk = 32'h2e1b2138;
            6'd34: kk = 32'h4d2c6dfc;
            6'd35: kk = 32'h53380d13;
            6'd36: kk = 32'h650a7354;
            6'd37: kk = 32'h766a0abb;
            6'd38: kk = 32'h81c2c92e;
            6'd39: kk = 32'h92722c85;
            6'd40: kk = 32'ha2bfe8a1;
            6'd41: kk = 32'ha81a664b;
            6'd42: kk = 32'hc24b8b70;
            6'd43: kk = 32'hc76c51a3;
            6'd44: kk = 32'hd192e819;
            6'd45: kk = 32'hd6990624;
            6'd46: kk = 32'hf40e3585;
            6'd47: kk = 32'h106aa070;
            6'd48: kk = 32'h19a4c116;
            6'd49: kk = 32'h1e376c08;
            6'd50: kk = 32'h2748774c;
            6'd51: kk = 32'h34b0bcb5;
            6'd52: kk = 32'h391c0cb3;
            6'd53: kk = 32'h4ed8aa4a;
            6'd54: kk = 32'h5b9cca4f;
            6'd55: kk = 32'h682e6ff3;
            6'd56: kk = 32'h748f82ee;
            6'd57: kk = 32'h78a5636f;
            6'd58: kk = 32'h84c87814;
            6'd59: kk = 32'h8cc70208;
            6'd60: kk = 32'h90befffa;
            6'd61: kk = 32'ha4506ceb;
            6'd62: kk = 32'hbef9a3f7;
            default: kk = 32'hc67178f2;
        endcase
    endfunction
    localparam logic [255:0] IV = {32'h6a09e667, 32'hbb67ae85, 32'h3c6ef372, 32'ha54ff53a,
                                   32'h510e527f, 32'h9b05688c, 32'h1f83d9ab, 32'h5be0cd19};

`ifdef LOCK
    // ---------------- the lock ----------------
    logic        locked_q, verified_q, dbg_q;
    logic [31:0] svn_q;
    logic [255:0] meas_q;
    always @(posedge clk) begin
        locked_q <= dut.locked; verified_q <= dut.verified; dbg_q <= dut.dbg;
        svn_q <= dut.svn; meas_q <= dut.measure;
    end
    always @(*) if (past_ok) begin
        if (locked_q) begin
            p_sticky: assert(dut.locked);
            p_frozen: assert(dut.verified == verified_q && dut.dbg == dbg_q && dut.svn == svn_q && dut.measure == meas_q);
        end
        p_dbg:     assert(dbg_en == (dut.locked && dut.verified && dut.dbg));
        p_dbg_ver: assert(!dut.dbg || dut.verified);
        if (!DOK) p_prod: assert(!dut.dbg && !dbg_en);
    end
    // reads of the read-only words: what was built
    logic rd_q; logic [9:0] a_q;
    always @(posedge clk) begin rd_q <= rst_n && stb && !we; a_q <= adr[11:2]; end
    wire [31:0] kh_want = bswap(KH[255 - 32 * a_q[2:0] -: 32]);
    always @(*) if (past_ok && rd_q) begin
        if (a_q[9:3] == 7'h08) p_keyhash: assert(dat_r == kh_want);
        if (a_q == 10'h048)    p_minsvn:  assert(dat_r == MS);
        if (a_q == 10'h000)    p_id:      assert(dat_r == 32'h53423031);
    end
    logic req_q;
    always @(posedge clk) req_q <= rst_n && stb;
    always @(*) if (past_ok) p_ack: assert(ack == req_q);
    // covers: a lock with debug allowed; a write ignored after it
`ifndef NODBG
    always @(*) c_dbg: cover(past_ok && dbg_en);
`else
    always @(*) c_prod_locked: cover(past_ok && dut.locked && dut.verified);
`endif
    always @(*) c_locked_write: cover(past_ok && locked_q && stb && we && sel == 4'hF && adr[11:2] == 10'h050 && dat_w == 32'd0);
`endif

`ifdef ENGINE
    // ---------------- the engine ----------------
    wire [31:0] a = dut.u_core.a, b = dut.u_core.b, c = dut.u_core.c, d = dut.u_core.d;
    wire [31:0] e = dut.u_core.e, f = dut.u_core.f, g = dut.u_core.g, h = dut.u_core.h;
    wire        rounds = dut.u_core.rounds, fin = dut.u_core.fin;
    wire [5:0]  t = dut.u_core.t;

    wire [31:0] k_t = kk(t);      // the call outside any branch (see sha256_core's k_next)
    always @(*) if (rst_n) begin
        p_hkw:   assert(!rounds || dut.u_core.hkw == h + k_t + dut.u_core.w[0]);
        p_excl:  assert(!(rounds && fin));
    end

    // the textbook round on this cycle's registers, compared with the next cycle's
    logic [31:0] t1, t2, s0n, s1n, wn;
    assign t1  = h + (rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25)) + ((e & f) ^ (~e & g)) + k_t + dut.u_core.w[0];
    assign t2  = (rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
    assign s0n = rotr(dut.u_core.w[1], 7) ^ rotr(dut.u_core.w[1], 18) ^ (dut.u_core.w[1] >> 3);
    assign s1n = rotr(dut.u_core.w[14], 17) ^ rotr(dut.u_core.w[14], 19) ^ (dut.u_core.w[14] >> 10);
    assign wn  = s1n + dut.u_core.w[9] + s0n + dut.u_core.w[0];
    logic        rnd_q, last_q, fin_q, start_q, init_q;
    logic [255:0] spec_q, dig_q, base_q;
    logic [31:0] wn_q;
    logic [31:0] wsh_q [15];
    logic [511:0] blk_q;
    logic [5:0]  t_q;
    always @(posedge clk) begin
        rnd_q   <= rst_n && rounds;
        last_q  <= rounds && t == 6'd63;
        fin_q   <= rst_n && fin;
        t_q     <= t;
        spec_q  <= {t1 + t2, a, b, c, d + t1, e, f, g};
        wn_q    <= wn;
        for (int i = 0; i < 15; i++) wsh_q[i] <= dut.u_core.w[i + 1];
        dig_q   <= dut.u_core.digest + 256'd0;
        base_q  <= dut.core_init ? IV : dut.u_core.digest;
        start_q <= rst_n && dut.core_start && !dut.core_busy;
        blk_q   <= dut.core_block;
        // the digest the add should give
    end
    logic [255:0] add_q;
    always @(posedge clk)
        add_q <= {dut.u_core.digest[255:224] + a, dut.u_core.digest[223:192] + b, dut.u_core.digest[191:160] + c,
                  dut.u_core.digest[159:128] + d, dut.u_core.digest[127:96] + e, dut.u_core.digest[95:64] + f,
                  dut.u_core.digest[63:32] + g, dut.u_core.digest[31:0] + h};
    always @(*) if (past_ok) begin
        if (rnd_q) begin
            p_round: assert({a, b, c, d, e, f, g, h} == spec_q);
            p_sched: assert(dut.u_core.w[15] == wn_q);
            p_t:     assert(last_q ? (!rounds && fin) : (rounds && t == t_q + 6'd1));
        end
        if (fin_q) begin
            p_final: assert(dut.u_core.digest == add_q && !dut.u_core.busy);
        end
        if (start_q) begin
            p_load: assert({a, b, c, d, e, f, g, h} == base_q && rounds && t == 6'd0 &&
                           dut.u_core.digest == (base_q) );
        end
    end
    // M is held while in use
    logic        mbusy_q;
    logic [31:0] m_q [16];
    always @(posedge clk) begin
        mbusy_q <= rst_n && dut.mbusy;
        for (int i = 0; i < 16; i++) m_q[i] <= dut.m[i];
    end
    for (genvar i = 0; i < 16; i++) begin : g_w
        if (i < 15) begin : g_sh
            always @(*) if (past_ok && rnd_q) p_shift: assert(dut.u_core.w[i] == wsh_q[i]);
        end
        always @(*) if (past_ok && start_q) p_loadw: assert(dut.u_core.w[i] == blk_q[511 - 32 * i -: 32]);
        always @(*) if (past_ok && mbusy_q) p_m_stable: assert(dut.m[i] == m_q[i]);
    end


    // chains: count the steps, follow j and tmp
    logic [7:0]   steps, want_n, j0;
    logic         in_chain = 1'b0;
    logic [255:0] prev_dig;
    always @(posedge clk) begin
        if (!rst_n) begin
            in_chain <= 1'b0; steps <= '0;
        end else if (dut.arm_chain) begin
            in_chain <= 1'b1; steps <= '0; want_n <= dut.chain_n; j0 <= dut.m[5][15:8];
        end else begin
            if (dut.chain_step) steps <= steps + 8'd1;
            if (dut.chain_done) in_chain <= 1'b0;
        end
    end
    always @(*) if (rst_n) begin
        p_chain_in:   assert(in_chain == dut.chain_act);
        if (dut.chain_act) begin
            p_chain_le:   assert(steps <= want_n);
            p_chain_left: assert(dut.chain_left == want_n - steps);
            p_chain_first: assert(dut.chain_first == (steps == 8'd0));
            p_chain_j:    assert(dut.chain_first || dut.jreg == j0 + steps);
            p_chain_j0:   assert(j0 == dut.m[5][15:8]);
        end
        if (dut.chain_done) p_chain_n: assert(steps == want_n);
        if (dut.chain_step) begin
            p_chain_blk: assert(dut.core_block == {dut.m[0], dut.m[1], dut.m[2], dut.m[3], dut.m[4], dut.m[5][31:16],
                                                   8'(j0 + steps),
                                                   (steps == 8'd0) ? {dut.m[5][7:0], dut.m[6], dut.m[7], dut.m[8], dut.m[9],
                                                                     dut.m[10], dut.m[11], dut.m[12], dut.m[13][31:8]}
                                                                   : dut.u_core.digest,
                                                   8'h80, 32'd0, 32'd440});
            p_chain_idle: assert(!dut.u_core.busy && dut.core_init);
        end
    end
    always @(*) c_chain2: cover(rst_n && dut.chain_step && steps == 8'd1);
    always @(*) c_block_done: cover(past_ok && fin_q);
`endif
endmodule
