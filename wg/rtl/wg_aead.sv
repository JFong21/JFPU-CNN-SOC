// ChaCha20-Poly1305 AEAD (RFC 8439 2.8) over a word buffer, in place.
//
//   one-time key = ChaCha20(key, counter 0, nonce)[0..31]
//   ciphertext   = plaintext XOR ChaCha20(key, counter 1, 2, ..., nonce)
//   tag          = Poly1305(one-time key, aad | pad16 | ciphertext | pad16 | len(aad) | len(ct))
//
// The buffer holds 32-bit words, bytes little-endian (byte 4w+i in bits [8i+7:8i]) through one
// port with a read latency of one clock (a block RAM port). The additional data sits at word
// aad_base, the text at word dat_base; the text is replaced in place by its encryption (enc = 1) or
// decryption (enc = 0). Bytes after the text in its last word are overwritten with junk; bytes
// after the text in its last 16-byte chunk are read as zeros for the MAC. tag is the computed tag:
// for decryption the caller compares it with the received one, and keeps the plaintext only if
// they match (wg_engine does).
//
// Sequential, no overlap: per 64 bytes one ChaCha20 block (41 clocks) and four chunks of four
// reads, four writes and one Poly1305 block (34 clocks), ~190 clocks: 34 MB/s at 100 MHz.
// key, nonce, the bases and lengths are sampled at start.
module wg_aead #(
    parameter int AW = 9                  // buffer address bits (words)
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          start,
    input  logic          enc,
    input  logic [255:0]  key,
    input  logic [95:0]   nonce,
    input  logic [AW-1:0] aad_base,
    input  logic [10:0]   aad_len,       // bytes
    input  logic [AW-1:0] dat_base,
    input  logic [10:0]   dat_len,       // bytes
    output logic          busy,
    output logic          done,          // one clock; tag valid until the next start
    output logic [127:0]  tag,
    // the buffer
    output logic [AW-1:0] b_addr,
    output logic          b_we,
    output logic [31:0]   b_wdata,
    input  logic [31:0]   b_rdata
);
    typedef enum logic [3:0] {IDLE, OTK, OTK_W, AAD_RD, AAD_MAC, KS, KS_W, DAT_RD, DAT_WR,
                              DAT_MAC, LENS, LENS_W, FIN, FIN_W} st_t;
    st_t st;

    logic          r_enc;
    logic [255:0]  r_key;
    logic [95:0]   r_nonce;
    logic [AW-1:0] r_abase, r_dbase;
    logic [10:0]   r_alen, r_dlen;
    logic [10:0]   off;                   // byte offset of the current chunk in its region
    logic [31:0]   ctr;                   // ChaCha20 block counter
    logic [2:0]    wi;                    // word within the chunk (reads issued / writes done)
    logic [2:0]    ri;                    // read data received
    logic [31:0]   cw [4];                // the chunk's words as read
    logic [127:0]  mac_m;                 // the chunk for Poly1305 (ciphertext, masked)

    // ChaCha20 and Poly1305
    logic         cc_start, cc_done;
    logic [511:0] ks;
    chacha20_core u_cc (
        .clk, .rst_n, .start (cc_start), .key (r_key), .counter (ctr), .nonce (r_nonce),
        .busy (), .done (cc_done), .ks
    );
    logic         p_init, p_blk, p_fin, p_busy, p_done;
    logic [127:0] p_m;
    poly1305_core u_poly (
        .clk, .rst_n, .init (p_init), .key (ks[255:0]), .blk (p_blk), .m (p_m), .len (5'd16),
        .fin (p_fin), .busy (p_busy), .done (p_done), .tag
    );

    // the keystream word for word wi of the current chunk: chunk (off / 16) % 4 of the block
    logic [31:0] ksw;
    logic [1:0]  ch;
    assign ch  = off[5:4];
    assign ksw = ks[32 * {ch, wi[1:0]} +: 32];

    // bytes of the chunk inside its region (a 1 for each of the 16 bytes below the length)
    function automatic logic [127:0] keep(input logic [10:0] o, input logic [10:0] n);
        logic [127:0] k;
        for (int b = 0; b < 16; b++) k[8*b +: 8] = {8{(o + 11'(b)) < n}};
        return k;
    endfunction

    logic [127:0] chunk_rd, keep_d;
    assign keep_d = keep(off, r_dlen);
    assign chunk_rd = {cw[3], cw[2], cw[1], cw[0]};

    always_comb begin
        b_addr  = '0;
        b_we    = 1'b0;
        b_wdata = cw[wi[1:0]] ^ ksw;
        case (st)
            AAD_RD: b_addr = r_abase + AW'(off >> 2) + AW'(wi);
            DAT_RD: b_addr = r_dbase + AW'(off >> 2) + AW'(wi);
            DAT_WR: begin b_addr = r_dbase + AW'(off >> 2) + AW'(wi); b_we = 1'b1; end
            default: ;
        endcase
    end

    assign cc_start = (st == OTK) || (st == KS);
    assign p_init   = (st == OTK_W) && cc_done;
    assign p_blk    = (st == AAD_MAC || st == DAT_MAC || st == LENS) && !p_busy;
    assign p_m      = (st == LENS) ? {53'd0, r_dlen, 53'd0, r_alen} : mac_m;   // le64(aad), le64(ct)
    assign p_fin    = (st == FIN) && !p_busy;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; done <= 1'b0;
        end else begin
            done <= 1'b0;
            case (st)
                IDLE:   if (start) st <= OTK;
                OTK:    st <= OTK_W;
                OTK_W:  if (cc_done) begin
                            if (r_alen != 0)      st <= AAD_RD;
                            else if (r_dlen != 0) st <= KS;
                            else                  st <= LENS;
                        end
                AAD_RD: if (ri == 3'd4) st <= AAD_MAC;
                AAD_MAC: if (!p_busy) begin
                            if (off + 11'd16 < r_alen) st <= AAD_RD;
                            else if (r_dlen != 0)    st <= KS;
                            else                     st <= LENS;
                        end
                KS:     st <= KS_W;
                KS_W:   if (cc_done) st <= DAT_RD;
                DAT_RD: if (ri == 3'd4) st <= DAT_WR;
                DAT_WR: if (wi == 3'd3) st <= DAT_MAC;
                DAT_MAC: if (!p_busy) begin
                            if (off + 11'd16 >= r_dlen)  st <= LENS;
                            else if (off[5:4] == 2'd3)  st <= KS;     // next block of keystream
                            else                        st <= DAT_RD;
                        end
                LENS:   if (!p_busy) st <= LENS_W;
                LENS_W: st <= FIN;
                FIN:    if (!p_busy) st <= FIN_W;
                FIN_W:  if (p_done) begin st <= IDLE; done <= 1'b1; end
                default: st <= IDLE;
            endcase
        end
    end

    always_ff @(posedge clk) begin
        if (st == IDLE && start) begin
            r_enc <= enc; r_key <= key; r_nonce <= nonce;
            r_abase <= aad_base; r_alen <= aad_len; r_dbase <= dat_base; r_dlen <= dat_len;
            ctr <= 32'd0;
        end
        case (st)
            OTK_W: if (cc_done) begin off <= '0; wi <= '0; ri <= '0; ctr <= 32'd1; end
            AAD_RD: begin
                if (wi != 3'd4) wi <= wi + 3'd1;
                if (wi != 3'd0 && ri != 3'd4) begin cw[ri[1:0]] <= b_rdata; ri <= ri + 3'd1; end
                if (ri == 3'd4) mac_m <= chunk_rd & keep(off, r_alen);
            end
            AAD_MAC: if (!p_busy) begin
                wi <= '0; ri <= '0;
                off <= (off + 11'd16 < r_alen) ? off + 11'd16 : 11'd0;
            end
            KS_W: if (cc_done) begin wi <= '0; ri <= '0; end
            DAT_RD: begin
                if (wi != 3'd4) wi <= wi + 3'd1;
                if (wi != 3'd0 && ri != 3'd4) begin cw[ri[1:0]] <= b_rdata; ri <= ri + 3'd1; end
                if (ri == 3'd4) wi <= '0;
            end
            DAT_WR: begin
                wi <= wi + 3'd1;
                // the MAC takes the ciphertext: what was read when decrypting, what is written
                // when encrypting
                mac_m[32 * wi[1:0] +: 32] <= (r_enc ? cw[wi[1:0]] ^ ksw : cw[wi[1:0]])
                                             & keep_d[32 * wi[1:0] +: 32];
            end
            DAT_MAC: if (!p_busy) begin
                wi <= '0; ri <= '0;
                off <= off + 11'd16;
                if (off[5:4] == 2'd3) ctr <= ctr + 32'd1;
            end
            default: ;
        endcase
    end

    assign busy = st != IDLE;
endmodule
