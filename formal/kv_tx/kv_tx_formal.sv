// Formal harness for kv_tx, the answer framer (memcached UDP frames on the stack's s_* port).
//
// The solver plays kv_cmd (commits an answer of any length 1..8192 into the free half, writes
// bytes only into a free half) and the stack (s_tready, rx_pend and tx_wire any way at all).
// Proved for any number of cycles (k-induction), watching only the stream:
//   p_hold   once s_tvalid is up it stays up, with the same byte, tlast and tuser, until taken
//   p_start  a datagram starts only when the stack has no received frame waiting and nothing is
//            on the wire (so the stack never waits in SEND with frames to deliver)
//   p_piece  every datagram carries 1..1400 bytes after its 8-byte header (P; 1400 = MAX_DGRAM)
//   p_hdr    its header is {the answer's request ID, sequence number, total, 0}: the sequence
//            numbers of an answer's datagrams are 0, 1, ... and total is ceil(length / 1400)
//   p_sum    an answer's datagrams carry exactly its length, and answers go out in commit order,
//            each once, to the address and port they were committed with
module kv_tx_formal #(
    parameter int P = 1400               // bytes a datagram (the cover task uses a small one)
)(
    input logic        clk,
    input logic        rst_n,
    input logic        rs_we,
    input logic [13:0] rs_waddr,
    input logic [7:0]  rs_wdata,
    input logic        rs_commit,
    input logic [13:0] rs_len,
    input logic [15:0] rs_id,
    input logic [31:0] rs_dip,
    input logic [15:0] rs_dport,
    input logic        s_tready,
    input logic        rx_pend,
    input logic        tx_wire
);
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume (!rst_n);

    logic        rs_free, s_tvalid, s_tlast, ev_sent;
    logic [7:0]  s_tdata;
    net_pkg::udp_tx_meta_t s_tuser;
    kv_tx #(.PIECE (P)) dut (
        .clk, .rst_n, .rs_free, .rs_we, .rs_waddr, .rs_wdata, .rs_commit, .rs_len, .rs_id,
        .rs_dip, .rs_dport, .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .rx_pend, .tx_wire,
        .ev_sent
    );

    // ---- kv_cmd's side ---------------------------------------------------------------------------
    always @(*) begin
        if (rs_commit) assume (rs_free && rs_len >= 14'd1 && rs_len <= 14'(6 * P) && rs_len <= 14'd8192);
        if (rs_we) assume (!dut.full[rs_waddr[13]]);       // only into a half that isn't waiting
    end

    // ---- the answers committed, in order (the solver's own record, two deep like the halves) -----
    logic        gw, gr;                    // next to commit / next to go out
    logic [1:0]  gn;                        // committed, not yet all sent
    logic [13:0] glen [2];
    logic [15:0] gid [2];
    logic [31:0] gdip [2];
    logic [15:0] gport [2];
    logic [10:0] gb;                        // bytes of the current datagram so far
    logic [13:0] gsum;                      // payload bytes of the current answer so far
    logic [2:0]  gseq;                      // datagrams of the current answer so far
    logic        beat, last_dg;
    logic [7:0]  h3, h5;                    // header bytes 3 (seq) and 5 (total) of this datagram
    assign beat = s_tvalid && s_tready;
    function automatic logic [2:0] pieces(input logic [13:0] l);
        return l > 14'(5 * P) ? 3'd6 : l > 14'(4 * P) ? 3'd5 : l > 14'(3 * P) ? 3'd4 :
               l > 14'(2 * P) ? 3'd3 : l > 14'(P) ? 3'd2 : 3'd1;
    endfunction
    assign last_dg = gseq + 3'd1 == pieces(glen[gr]);
    always @(posedge clk) begin
        if (!rst_n) begin
            gw <= 1'b0; gr <= 1'b0; gn <= '0; gb <= '0; gsum <= '0; gseq <= '0; h3 <= '0; h5 <= '0;
        end else begin
            if (rs_commit) begin
                glen[gw] <= rs_len; gid[gw] <= rs_id; gdip[gw] <= rs_dip; gport[gw] <= rs_dport;
                gw <= !gw;
            end
            if (beat) begin
                gb <= s_tlast ? 11'd0 : gb + 11'd1;
                if (gb == 11'd3) h3 <= s_tdata;
                if (gb == 11'd5) h5 <= s_tdata;
                if (gb >= 11'd8) gsum <= gsum + 14'd1;
                if (s_tlast) begin
                    if (last_dg) begin gr <= !gr; gsum <= '0; gseq <= '0; end
                    else gseq <= gseq + 3'd1;
                end
            end
            gn <= gn + {1'b0, rs_commit} - {1'b0, beat && s_tlast && last_dg};
        end
    end

    // ---- the checks ------------------------------------------------------------------------------
    logic        s_wait = 1'b0, s_tlast_q, tv_q = 1'b0, pend_q, wire_q;
    logic [7:0]  s_tdata_q;
    net_pkg::udp_tx_meta_t s_tuser_q;
    always @(posedge clk) begin
        s_wait <= rst_n && s_tvalid && !s_tready;
        s_tdata_q <= s_tdata; s_tlast_q <= s_tlast; s_tuser_q <= s_tuser;
        tv_q <= rst_n && s_tvalid; pend_q <= rx_pend; wire_q <= tx_wire;
    end
    always @(*) if (rst_n && !init) begin
        p_hold:  assert (!s_wait || (s_tvalid && s_tdata == s_tdata_q && s_tlast == s_tlast_q && s_tuser == s_tuser_q));
        p_start: assert (!(s_tvalid && !tv_q) || (!pend_q && !wire_q));
        p_only:  assert (!s_tvalid || gn != 2'd0);                       // nothing sent that wasn't committed
        p_piece: assert (!(s_tvalid && s_tlast) || (gb >= 11'd8 && gb <= 11'(P + 7)));
        p_short: assert (!s_tvalid || gb <= 11'(P + 7));
        p_hdr:   assert (!s_tvalid || (gb == 11'd0 ? s_tdata == gid[gr][15:8] :
                                       gb == 11'd1 ? s_tdata == gid[gr][7:0] :
                                       gb == 11'd3 ? s_tdata == {5'd0, gseq} :
                                       gb == 11'd5 ? s_tdata == {5'd0, pieces(glen[gr])} :
                                       gb == 11'd2 || gb == 11'd4 || gb == 11'd6 || gb == 11'd7 ? s_tdata == 8'd0 : 1'b1));
        p_dest:  assert (!s_tvalid || (s_tuser.dip == gdip[gr] && s_tuser.dport == gport[gr] &&
                                       s_tuser.sport == kv_pkg::PORT));
        // an answer's last datagram ends exactly at its length; earlier ones are 1400 bytes
        p_sum:   assert (!(s_tvalid && s_tlast) || (last_dg ? gsum + 14'd1 == glen[gr]
                                                            : gb == 11'(P + 7)));
        // (invariants the induction needs, all about the solver's record against the block's state)
        i_ptr:   assert (gw == dut.wh && gr == dut.sh && gn == {1'b0, dut.full[0]} + {1'b0, dut.full[1]});
        i_full:  assert ((gn == 2'd0 || dut.full[gr]) && gw == (gr ^ (gn == 2'd1)));
        i_len:   assert ((!dut.full[0] || (dut.len[0] == glen[0] && dut.rid[0] == gid[0] && dut.dip[0] == gdip[0] &&
                                           dut.dport[0] == gport[0] && dut.ntot[0] == pieces(glen[0]) &&
                                           glen[0] >= 14'd1 && glen[0] <= 14'd8192)) &&
                         (!dut.full[1] || (dut.len[1] == glen[1] && dut.rid[1] == gid[1] && dut.dip[1] == gdip[1] &&
                                           dut.dport[1] == gport[1] && dut.ntot[1] == pieces(glen[1]) &&
                                           glen[1] >= 14'd1 && glen[1] <= 14'd8192)));
        i_seq1:  assert (dut.seq == gseq && dut.off == 14'(P) * 14'(gseq));
        i_seq2:  assert (gsum == 14'(P) * 14'(gseq) + (dut.sending && gb > 11'd8 ? 14'(gb) - 14'd8 : 14'd0));
        i_seq3:  assert (gseq < pieces(glen[gr]) && (gn != 2'd0 || gseq == 3'd0));
        i_b:     assert (dut.sending ? (dut.b == gb && dut.plen == (glen[gr] - dut.off > 14'(P) ? 11'(P) : 11'(glen[gr] - dut.off)))
                                     : gb == 11'd0);
        i_gn:    assert (gn != 2'd3);
        i_b2:    assert (!dut.sending || (dut.b <= dut.plen + 11'd7 && dut.plen >= 11'd1 && gn != 2'd0));
        i_off:   assert (gn == 2'd0 || dut.off < glen[gr]);
    end

    // reachability: a three-piece answer goes out whole, and two answers queue up
    logic [2:0] n_done;
    always @(posedge clk)
        if (!rst_n) n_done <= '0;
        else if (beat && s_tlast && last_dg && n_done != 3'd7) n_done <= n_done + 3'd1;
    always @(*) if (rst_n) begin
        c_three: cover (beat && s_tlast && last_dg && gseq == 3'd2);
        c_queue: cover (gn == 2'd2 && n_done == 3'd2);
    end
endmodule
