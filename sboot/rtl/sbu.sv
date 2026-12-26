// Secure boot unit (guide 49): a SHA-256 engine with an LMS chain mode, the root of trust's
// read-only key hash, and the boot lock. In the SECURE build it is slot 10 (0x1A00_0000, a 4 KB
// window). Word accesses only: a write with sel != 4'hF is ignored.
//
// Hashing (sha256_core does one 64-byte block in 65 cycles):
//   0x000 ID        'SB01'
//   0x004 CTRL      write: bit 0 INIT, bit 1 START, bit 2 CHAIN. START compresses M into H (from
//                   H(0) with INIT: a message's first block). CHAIN runs CHAIN_N steps of an LMS
//                   Winternitz chain (below). One request can wait while the engine works; a
//                   request while one is already waiting (STATUS.MBUSY) is dropped
//   0x008 STATUS    bit 0 BUSY (H is not final yet), bit 1 MBUSY (M is in use: writes to M,
//                   CHAIN_N and CTRL are ignored). M is free again as soon as a START has begun,
//                   so the next block can be written while this one is compressed
//   0x00C CHAIN_N   steps for CHAIN, 0-255
//   0x040-0x07C     M0-M15, the block as SHA-256 sees it: M0 holds message bytes 0-3, byte 0 in [31:24]
//   0x080-0x0BC     the same words byte-swapped: store a little-endian word loaded from memory here
//                   and the bytes go in in memory order
//   0x0C0-0x0DC     H0-H7 (read only), the digest words
//   0x0E0-0x0FC     the same byte-swapped: stored to memory, they are the digest's 32 bytes in order
//
// CHAIN (RFC 8554 algorithm 4b's inner loop, n = 32): M holds I (bytes 0-15), q (16-19), i (20-21),
// the first j (byte 22) and tmp (23-54). Each step replaces tmp with H(I || q || i || j || tmp),
// from H(0), with the padding added here (bytes 55-63 of M are ignored), then j counts up. After
// CHAIN_N steps H holds the end of the chain. M is held (MBUSY) until the chain is done.
//
// The root of trust and the lock:
//   0x100-0x11C     KEYHASH, read only: SHA-256 of the trusted HSS public key, set when the FPGA is
//                   built (the KEYHASH parameter: the stand-in for one-time-programmable fuses).
//                   Memory order: word k holds digest bytes 4k..4k+3, byte 4k in [7:0]
//   0x120 MIN_SVN   read only: the lowest security version the boot ROM accepts
//   0x124 CONFIG    read only: bit 0 DBG_OK, this board may open JTAG for a debug-signed image
//                   (the DBG_OK parameter, another fuse stand-in). A signature is not tied to one
//                   board, so a debug-signed image boots on every board with the same KEYHASH;
//                   boards built with DBG_OK = 0 run it with the debugger still shut out
//   0x140 BOOT      bit 0 VERIFIED, bit 1 DBG_EN, bit 31 LOCKED
//   0x144 SVN       the security version of the image that booted
//   0x160-0x17C     MEASURE: the boot ROM's record of what it started (memory order, like KEYHASH)
// BOOT, SVN and MEASURE can be written until LOCKED is set, and never after it until reset. The boot
// ROM sets them and LOCKED before it jumps to the image. DBG_EN only sets along with VERIFIED, and
// never when DBG_OK = 0. dbg_en (JTAG debug allowed, soc_top) = LOCKED && VERIFIED && DBG_EN && DBG_OK.
// formal/sbu proves the lock's rules, the engine's round, and the chain's message layout.
module sbu #(
    parameter logic [255:0] KEYHASH = '0,   // byte 0 of the digest in [255:248]
    parameter logic [31:0]  MIN_SVN = 32'd0,
    parameter bit           DBG_OK  = 1'b0    // 1: a debug-signed image may open JTAG (development boards)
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
    output logic        dbg_en
);
    localparam logic [31:0] ID = 32'h5342_3031;   // "SB01"

    function automatic logic [31:0] bswap(input logic [31:0] x);
        bswap = {x[7:0], x[15:8], x[23:16], x[31:24]};
    endfunction

    // ---- registers
    logic [15:0][31:0] m;     // packed: plain flops, which formal/sbu can see
    logic [7:0]   chain_n, chain_left, jreg;
    logic         pend, pend_init, pend_chain, chain_act, chain_first, go_q;
    logic         locked, verified, dbg;
    logic [31:0]  svn;
    logic [255:0] measure;

    logic         core_start, core_init, core_busy;
    logic [511:0] core_block, m_block, chain_block;
    logic [255:0] digest;

    sha256_core u_core (
        .clk (clk), .rst_n (rst_n), .start (core_start), .init (core_init), .block (core_block),
        .busy (core_busy), .digest (digest)
    );

    // ---- the engine's requests
    logic mbusy, wr, wr_ok;
    assign mbusy = pend || chain_act;
    assign wr    = stb && we && sel == 4'hF;
    logic [9:0] a;
    assign a = adr[11:2];   // word index in the 4 KB window
    logic unused_adr;       // the bus decodes the slot; bytes within a word come from sel
    assign unused_adr = ^{adr[31:12], adr[1:0]};

    always_comb
        for (int i = 0; i < 16; i++) m_block[511 - 32 * i -: 32] = m[i];

    // a chain step's block: I, q, i from M, j, tmp (M's on the first step, then the last digest),
    // and the padding of a 55-byte message (0x80, zeros, the length 440 bits)
    logic [7:0]   j_cur;
    logic [255:0] tmp;
    assign j_cur = chain_first ? m[5][15:8] : jreg;
    assign tmp   = chain_first ? {m[5][7:0], m[6], m[7], m[8], m[9], m[10], m[11], m[12], m[13][31:8]}
                               : digest;
    assign chain_block = {m[0], m[1], m[2], m[3], m[4], m[5][31:16], j_cur, tmp, 8'h80, 32'd0, 32'd440};

    logic launch_blk, arm_chain, chain_step, chain_done, idle;
    assign idle       = !core_busy && !go_q;
    assign launch_blk = pend && !pend_chain && idle && !chain_act;
    assign arm_chain  = pend && pend_chain && idle && !chain_act;
    assign chain_step = chain_act && chain_left != 8'd0 && idle;
    assign chain_done = chain_act && chain_left == 8'd0 && idle;
    assign core_start = launch_blk || chain_step;
    assign core_init  = chain_step ? 1'b1 : pend_init;
    assign core_block = chain_step ? chain_block : m_block;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pend <= 1'b0;  pend_init <= 1'b0;  pend_chain <= 1'b0;
            chain_act <= 1'b0;  chain_first <= 1'b0;  chain_left <= '0;  jreg <= '0;  chain_n <= '0;
            go_q <= 1'b0;
        end else begin
            go_q <= core_start;
            if (launch_blk) pend <= 1'b0;
            if (arm_chain) begin
                pend        <= 1'b0;
                chain_act   <= 1'b1;
                chain_first <= 1'b1;
                chain_left  <= chain_n;
            end
            if (chain_step) begin
                jreg        <= j_cur + 8'd1;
                chain_first <= 1'b0;
                chain_left  <= chain_left - 8'd1;
            end
            if (chain_done) chain_act <= 1'b0;
            if (wr && !mbusy) begin
                if (a == 10'h001 && (dat_w[1] || dat_w[2])) begin
                    pend       <= 1'b1;
                    pend_init  <= dat_w[0];
                    pend_chain <= dat_w[2];
                end
                if (a == 10'h003) chain_n <= dat_w[7:0];
            end
        end
    end

    // (function calls stay outside the always blocks: Yosys's front end left a call inside a
    // branch undefined in its other branches)
    logic [31:0] dat_sw;
    assign dat_sw = bswap(dat_w);
    always_ff @(posedge clk)
        if (wr && !mbusy) begin
            if (a[9:4] == 6'h01) m[a[3:0]] <= dat_w;          // 0x040-0x07C
            if (a[9:4] == 6'h02) m[a[3:0]] <= dat_sw;         // 0x080-0x0BC
        end

    // ---- the lock
    assign wr_ok = wr && !locked;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            locked   <= 1'b0;
            verified <= 1'b0;
            dbg      <= 1'b0;
            svn      <= '0;
            measure  <= '0;
        end else if (wr_ok) begin
            if (a == 10'h050) begin                            // 0x140 BOOT
                verified <= dat_w[0];
                dbg      <= dat_w[1] && dat_w[0] && DBG_OK;
                locked   <= dat_w[31];
            end
            if (a == 10'h051) svn <= dat_w;                    // 0x144 SVN
            if (a[9:3] == 7'h0B)                               // 0x160-0x17C MEASURE
                measure[255 - 32 * a[2:0] -: 32] <= dat_sw;
        end
    end
    assign dbg_en = locked && verified && dbg && DBG_OK;

    // ---- reads: registered, acked the next cycle
    logic [31:0] m_w, h_w, kh_w, me_w, m_sw, h_sw, kh_sw, me_sw;
    assign m_w   = m[a[3:0]];
    assign h_w   = digest[255 - 32 * a[2:0] -: 32];
    assign kh_w  = KEYHASH[255 - 32 * a[2:0] -: 32];
    assign me_w  = measure[255 - 32 * a[2:0] -: 32];
    assign m_sw  = bswap(m_w);
    assign h_sw  = bswap(h_w);
    assign kh_sw = bswap(kh_w);
    assign me_sw = bswap(me_w);

    logic [31:0] rd;
    always_comb begin
        rd = 32'd0;
        case (a[9:3])
            7'h02, 7'h03: rd = m_w;                                        // 0x040-0x07C
            7'h04, 7'h05: rd = m_sw;                                       // 0x080-0x0BC
            7'h06:        rd = h_w;                                        // 0x0C0-0x0DC
            7'h07:        rd = h_sw;                                       // 0x0E0-0x0FC
            7'h08:        rd = kh_sw;                                      // 0x100-0x11C
            7'h0B:        rd = me_sw;                                      // 0x160-0x17C
            default:
                case (a)
                    10'h000: rd = ID;
                    10'h002: rd = {30'd0, mbusy, core_busy || go_q || mbusy};
                    10'h003: rd = {24'd0, chain_n};
                    10'h048: rd = MIN_SVN;                                 // 0x120
                    10'h049: rd = {31'd0, DBG_OK};                         // 0x124 CONFIG
                    10'h050: rd = {locked, 29'd0, dbg, verified};          // 0x140
                    10'h051: rd = svn;
                    default: rd = 32'd0;
                endcase
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack   <= 1'b0;
            dat_r <= '0;
        end else begin
            ack   <= stb;
            dat_r <= rd;
        end
    end
endmodule
