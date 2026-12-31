// ld_ctl (ldpc/rtl/ld_ctl.sv, guide 82): the turns of the decoder's two banks and ld_out's two
// slots, with the loader, decoder and output engine as small abstract models that behave as the
// real ones may: the loader takes a datagram only when can_load (ld_udp), its first byte comes
// any time later (load_start) and its last column later still (load_done); the decoder takes a
// job when start is up and it is idle, unloads and is done any number of clocks later; the
// output engine starts on out_go when idle (and not on the clock of its own done, as ld_out)
// and finishes later. Ghost state: each codeword's number, in the order loaded.
// Checked (k-induction):
//   a  a load only ever goes into a bank that isn't full, and lp names it the whole time
//   b  the decoder's bank is full, is dp, and is never the one being loaded
//   c  while the decoder runs, the slot it will unload into (up) is free; the output engine's
//      slot is full, is op, and is never up while the decoder runs
//   d  codewords are decoded, and leave the output engine, in the order they were loaded,
//      none twice and none skipped
// Covers: both banks full at once while both slots are full; four codewords out.
module ld_ctl_formal (
    input logic clk,
    input logic take,        // the loader takes a datagram (when it may)
    input logic sop,         // its first value byte, or (while its data comes) its last byte
    input logic ldone,       // the bank's last column, after the last byte
    input logic dfin,        // the decoder finishes
    input logic ofin         // the output engine finishes
);
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;

    logic can_load, lp, load_start, load_done, start, dp, taken, dec_done, up, out_go, op, out_done;
    ld_ctl dut (.*);

    // ---- the abstract loader -------------------------------------------------------------------
    // L_IDLE -> (a datagram taken) L_HDR -> (its first value byte: load_start) L_DATA -> (its last
    // byte) back to L_IDLE, while the bank's last column is still on its way (pend) and comes
    // (load_done) any time later: ld_udp may already be looking at the next datagram by then.
    typedef enum logic [1:0] {L_IDLE, L_HDR, L_DATA} lst_t;
    lst_t lst;
    logic pend;
    assign load_start = lst == L_HDR && sop;
    assign load_done  = pend && ldone;
    // ---- the abstract decoder (as ld_dec: idle takes start, taken and done come a clock late,
    // so it is idle again on the clock its done is seen) and output engine ------------------------
    logic drun, tk_q, dn_q, orun, odone_q;
    assign taken    = tk_q;
    assign dec_done = dn_q;
    assign out_done = orun && ofin;

    localparam int SW = 6;
    logic [SW-1:0] nload, ndec, nout;            // next codeword number to load / decode / output
    logic [SW-1:0] btag [2], stag [2];
    logic          lb, db, ob;                   // the bank being loaded / decoded, slot being output
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            lst <= L_IDLE; pend <= 1'b0; drun <= 1'b0; tk_q <= 1'b0; dn_q <= 1'b0; orun <= 1'b0; odone_q <= 1'b0;
            nload <= '0; ndec <= '0; nout <= '0;
            btag[0] <= '0; btag[1] <= '0; stag[0] <= '0; stag[1] <= '0; lb <= 1'b0; db <= 1'b0; ob <= 1'b0;
        end else begin
            odone_q <= out_done;
            case (lst)
                L_IDLE: if (take && can_load) lst <= L_HDR;
                L_HDR:  if (sop) begin lst <= L_DATA; lb <= lp; end
                default: if (sop) begin lst <= L_IDLE; pend <= 1'b1; end   // (sop reused: the last byte)
            endcase
            if (load_done) begin pend <= 1'b0; btag[lb] <= nload; nload <= nload + 1'b1; end
            tk_q <= 1'b0; dn_q <= 1'b0;
            if (!drun && start) begin drun <= 1'b1; tk_q <= 1'b1; db <= dp; end
            if (drun && dfin) begin drun <= 1'b0; dn_q <= 1'b1; end
            if (dn_q) begin stag[up] <= btag[db]; ndec <= ndec + 1'b1; end
            if (out_go && !orun && !odone_q) begin orun <= 1'b1; ob <= op; end
            if (out_done) begin orun <= 1'b0; nout <= nout + 1'b1; end
        end
    end
    always_comb if (rst_n) assume (nload < 6'd60);

    logic dbusy;                                 // the decoder holds bank db (running or its done pending)
    assign dbusy = drun || dn_q;
    always_comb if (rst_n) begin
        // a (lst is one of the three states)
        assert (lst == L_IDLE || lst == L_HDR || lst == L_DATA);
        if (lst == L_DATA || pend) assert (lb == lp && !dut.bfull[lb] && dut.loading);
        if (lst == L_DATA) assert (!pend);
        if (pend) assert (lst == L_IDLE);
        if (lst == L_HDR) assert (!dut.bfull[lp] && !dut.loading);
        if (lst == L_IDLE && !pend) assert (!dut.loading);
        // b
        if (dbusy) begin
            assert (db == dp && dut.bfull[db]);
            assert (!((lst == L_DATA || pend) && lb == db));
            assert (btag[db] == ndec);
        end
        assert (dut.running == ((drun && !tk_q) || dn_q));
        assert (!(tk_q && dn_q));
        if (tk_q) assert (drun);
        if (dn_q) assert (!drun);
        // c
        if (dbusy) assert (!dut.sfull[up]);
        if (orun) begin
            assert (ob == op && dut.sfull[ob]);
            assert (!(dbusy && up == ob));
            assert (stag[ob] == nout);
        end
        // d (and the strengthening the induction needs: the rings' contents and pointers agree)
        assert (nout <= ndec && ndec <= nload);
        assert (ndec - nout == SW'(dut.sfull[0]) + SW'(dut.sfull[1]));
        assert (nload - ndec == SW'(dut.bfull[0]) + SW'(dut.bfull[1]));
        if (dut.bfull[dp]) assert (btag[dp] == ndec);
        if (dut.bfull[!dp]) assert (btag[!dp] == ndec + 1'b1 && dut.bfull[dp]);
        if (dut.bfull[dp] && !dut.bfull[!dp]) assert (lp == !dp);
        if (!dut.bfull[dp]) assert (lp == dp && !dut.bfull[!dp]);
        if (dut.bfull == 2'b11) assert (lp == dp);
        if (dut.sfull[op]) assert (stag[op] == nout);
        if (dut.sfull[!op]) assert (stag[!op] == nout + 1'b1 && dut.sfull[op]);
        if (dut.sfull[op] && !dut.sfull[!op]) assert (up == !op);
        if (!dut.sfull[op]) assert (up == op && !dut.sfull[!op]);
        if (dut.sfull == 2'b11) assert (up == op);
        if (odone_q) assert (!orun);
    end
`ifdef COVER
    logic [2:0] both;
    always_ff @(posedge clk) if (!rst_n) both <= '0;
        else if (dut.bfull == 2'b11 && dut.sfull == 2'b11) both <= 3'd1;
    always_comb if (rst_n) begin
        cover (both != 0 && nout == 6'd4);
    end
`endif
endmodule
