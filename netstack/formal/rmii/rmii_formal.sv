// Formal harness for the two RMII MACs, rmii_tx and rmii_rx.
//
// LOOP = 0: each MAC on its own, inputs free (the solver drives start/len/rd_data and
// CRS_DV/RXD however it likes). Proved for any number of cycles (prove task):
//   rmii_tx
//     p_tx_start  TX_EN only rises after an accepted start
//     p_tx_len    TX_EN stays high for exactly 4 x (8 + max(len, MIN_LEN) + 4) clocks:
//                 preamble+SFD, body with padding, FCS, one dibit per clock
//     p_tx_pre    the first 31 dibits are 01 and the 32nd is 11 (7 x 0x55, 0xD5)
//     p_tx_gap    at least 48 idle clocks (12 byte times) before TX_EN rises again
//     p_tx_idle   TX_EN is low whenever busy is low
//   rmii_rx
//     p_rx_bn     bytes come out numbered 0, 1, 2, ... from each SFD
//     p_rx_frame  bv and eof only between an SFD and its eof; eof once per frame; the
//                 length it reports is the number of bytes that came out
// LOOP = 1 (loopback task): TX's pins wired to RX's, a frame of up to 4 symbolic bytes,
// MIN_LEN 4. Checked from reset through the whole frame:
//   p_loop_ok   RX sees eof with fcs_ok and length max(len, 4) + 4
//   p_loop_data every byte RX delivers is the byte the TX buffer held there (0 for padding)
// Together with formal/crc this is the CRC argument end to end: TX computes it, puts the
// complement on the wire LSB first, and RX recognises the residue.
module rmii_formal #(
    parameter bit LOOP    = 0,
    parameter int MIN_LEN = 4
)(
    input logic        clk,
    input logic        rst_n,
    input logic        start,
    input logic [10:0] len,
    input logic [7:0]  rd_free,
    input logic        crs_dv_free,
    input logic [1:0]  rxd_free
);
    import net_pkg::*;
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume (!rst_n);

    // ---- the DUTs -------------------------------------------------------------------
    logic        busy, done, tx_en;
    logic [1:0]  txd;
    logic [10:0] rd_addr;
    logic [7:0]  rd_data;
    rmii_tx #(.MIN_LEN (MIN_LEN)) tx (
        .clk, .rst_n, .start, .len, .busy, .done, .rd_addr, .rd_data, .tx_en, .txd
    );
    logic        sof, bv, eof, fcs_ok;
    logic [7:0]  bd;
    logic [10:0] bn, rlen;
    rmii_rx #(.MIN_FRAME (MIN_LEN + 4)) rx (
        .clk, .rst_n, .crs_dv (LOOP ? tx_en : crs_dv_free), .rxd (LOOP ? txd : rxd_free),
        .sof, .bv, .bd, .bn, .eof, .fcs_ok, .len (rlen)
    );

    // the TX buffer: four symbolic bytes (each a flop with no reset that only ever reloads
    // itself, so the solver picks its value once), zero above. One clock read latency.
    logic [7:0] m0, m1, m2, m3;
    always_ff @(posedge clk) begin m0 <= m0; m1 <= m1; m2 <= m2; m3 <= m3; end
    function automatic logic [7:0] mem(input logic [10:0] a);
        return a == 0 ? m0 : a == 1 ? m1 : a == 2 ? m2 : a == 3 ? m3 : 8'h00;
    endfunction
    logic [7:0] rd_q;
    always_ff @(posedge clk) rd_q <= mem(rd_addr);
    assign rd_data = LOOP ? rd_q : rd_free;

    // ---- TX: a model of what the wire must carry ------------------------------------------
    logic        acc;                    // start accepted
    logic        in_f, en_q;
    logic [13:0] cnt, E;                 // TX_EN clocks so far / expected
    logic [6:0]  gap;                    // idle clocks since TX_EN fell (saturating)
    logic [10:0] tot;
    assign acc = start && !busy && rst_n;
    assign tot = (len < 11'(MIN_LEN)) ? 11'(MIN_LEN) : len;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            in_f <= 1'b0; en_q <= 1'b0; cnt <= '0; E <= '0; gap <= 7'd127;
        end else begin
            en_q <= tx_en;
            if (acc) begin in_f <= 1'b1; cnt <= '0; E <= 14'(4 * (32'(tot) + 12)); end
            if (tx_en) cnt <= cnt + 14'd1;
            if (en_q && !tx_en) in_f <= 1'b0;
            if (tx_en)               gap <= '0;
            else if (gap != 7'd127)  gap <= gap + 7'd1;
        end
    end

    always @(*) if (!init && rst_n && !LOOP) begin
        p_tx_start: assert (!tx_en || in_f);
        p_tx_len:   assert (!(in_f && tx_en) || cnt < E);
        p_tx_end:   assert (!(en_q && !tx_en) || cnt == E);
        p_tx_pre:   assert (!(tx_en && cnt < 14'd31) || txd == 2'b01);
        p_tx_sfd:   assert (!(tx_en && cnt == 14'd31) || txd == 2'b11);
        p_tx_gap:   assert (!(tx_en && !en_q) || gap >= 7'd48);
        p_tx_idle:  assert (busy || !tx_en);
    end

    // helpers for the induction: where the model's count stands in each state of the FSM.
    // pos = the dibit the FSM is producing now
    // (rmii_tx's state codes: 0 IDLE, 1 PRE, 2 BODY, 3 FCS, 4 GAP)
    logic [13:0] pos;
    always_comb begin
        pos = '0;
        case (tx.st)
            3'd1: pos = 14'(4 * 32'(tx.n) + 32'(tx.d));
            3'd2: pos = 14'(32 + 4 * 32'(tx.n) + 32'(tx.d));
            3'd3: pos = 14'(32 + 4 * (32'(tx.last) + 1) + 4 * 32'(tx.n) + 32'(tx.d));
            default: ;
        endcase
    end
    always @(*) if (!init && rst_n && !LOOP) begin
        h_st:    assert (tx.st <= 3'd4);
        h_d:     assert (tx.st != 3'd0 || tx.d == 2'd0);
        h_pre:   assert (tx.st != 3'd1 || tx.n <= 11'd7);
        h_body:  assert (tx.st != 3'd2 || tx.n <= tx.last);
        h_fcs:   assert (tx.st != 3'd3 || tx.n <= 11'd3);
        h_gapn:  assert (tx.st != 3'd4 || tx.n <= 11'd11);
        h_last:  assert (tx.st == 3'd0 || tx.last >= 11'(MIN_LEN - 1));
        h_E:     assert (!in_f || tx.st == 3'd0 || E == 14'(4 * (32'(tx.last) + 13)));
        // TX_EN/TXD are registered: in state position pos the pins show dibit pos - 1
        h_cnt:   assert (!(tx.st inside {3'd1, 3'd2, 3'd3}) ||
                         (in_f && cnt == (pos == '0 ? '0 : pos - 14'd1)));
        h_en:    assert ((tx.st inside {3'd2, 3'd3}) || (tx.st == 3'd1 && (tx.n != 0 || tx.d != 0))
                         || (tx.st == 3'd4 && tx.n == 0 && tx.d == 0) || !tx_en);
        h_en2:   assert (!(tx.st inside {3'd2, 3'd3}) || (tx_en && en_q && gap == '0));
        h_en3:   assert (!(tx.st == 3'd1 && (tx.n != 0 || tx.d > 2'd1)) || (tx_en && en_q && gap == '0));
        h_en4:   assert (!(tx.st == 3'd1 && tx.n == 0 && tx.d <= 2'd1) || (!en_q && gap >= 7'd48));
        h_gin:   assert (tx.st != 3'd4 || tx.n != 0 || tx.d != 0 || (in_f && cnt == E - 14'd1));
        h_gap:   assert (tx.st != 3'd4 || (tx.n == 0 && tx.d == 0) ||
                         (in_f == (tx.n == 0 && tx.d == 2'd1) && !tx_en &&
                          32'(gap) == 4 * 32'(tx.n) + 32'(tx.d) - 1));
        h_idle:  assert (tx.st != 3'd0 || (!in_f && !tx_en && gap >= 7'd47));
    end

    // ---- RX: framing --------------------------------------------------------------------
    logic        r_in;                   // between sof and eof
    logic [10:0] r_cnt;                  // bytes since sof
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            r_in <= 1'b0; r_cnt <= '0;
        end else begin
            if (sof) begin r_in <= 1'b1; r_cnt <= '0; end
            if (bv && r_cnt != 11'h7FF) r_cnt <= r_cnt + 11'd1;
            if (eof) r_in <= 1'b0;
        end
    end
    always @(*) if (!init && rst_n) begin
        p_rx_bv:    assert (!bv || (r_in && !sof && !eof));
        p_rx_bn:    assert (!bv || bn == r_cnt);
        p_rx_eof:   assert (!eof || (r_in && !sof));
        p_rx_len:   assert (!eof || rlen == r_cnt);
        // helpers: the FSM (0 IDLE, 1 PRE, 2 DATA) agrees with the model. sof comes with
        // the first clock of DATA and eof with the first clock after it, both registered,
        // so the model's r_in lags them by one clock
        h_rx_st:    assert (rx.st != 2'd3);
        h_rx_in:    assert (rx.st == 2'd2 ? (r_in != sof) : (r_in == eof));
        h_rx_n:     assert (!(rx.st == 2'd2 && !sof) ||
                            rx.n == (bv && r_cnt != 11'h7FF ? r_cnt + 11'd1 : r_cnt));
        h_rx_bv:    assert (!bv || (rx.dib == 2'd0 && rx.st == 2'd2));
        h_rx_sof:   assert (!sof || (rx.n == 11'd0 && rx.dib == 2'd0 && !bv && !eof));
    end

    // ---- loopback: one frame, end to end ----------------------------------------------------
    logic        started, got_eof;
    logic [10:0] L;
    always_ff @(posedge clk) begin
        if (!rst_n) begin started <= 1'b0; got_eof <= 1'b0; L <= '0; end
        else begin
            if (acc) begin started <= 1'b1; L <= len; end
            if (eof) got_eof <= 1'b1;
        end
    end
    always @(*) if (LOOP && !init) begin
        assume (!started || !start);                   // one frame
        assume (!start || len <= 11'd4);
        assume (rst_n);
    end
    always @(*) if (LOOP && !init && rst_n) begin
        p_loop_ok:   assert (!eof || (fcs_ok && rlen == 11'(MIN_LEN + 4)));
        p_loop_data: assert (!bv || bn >= 11'(MIN_LEN) || bd == (bn < L ? mem(bn) : 8'h00));
        p_loop_one:  assert (!(eof && got_eof));
        c_loop:      cover (eof && fcs_ok && L == 11'd3 && m0 == 8'hA5);
    end
    always @(*) if (!LOOP && !init && rst_n) begin
        c_tx:  cover (en_q && !tx_en && E == 14'd64);
        c_rx:  cover (eof && rlen == 11'd2);
    end
endmodule
