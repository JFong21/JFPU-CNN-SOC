// tt_edit (tts/rtl/tt_edit.sv, guide 94): the talking keyboard's line editor, for any keys at any
// rate, any switches, a front end that takes bytes whenever it likes and a screen that answers
// whenever it likes (k-induction, so for every length of run):
//   - the key FIFO's and the output FIFO's pointers and counts agree and never pass their size; an
//     output write is in flight for at most one clock and goes to the slot after the last one
//   - a byte the front end reads is one that was written there, after its write landed: for any slot
//     (chosen by the solver), the byte at the head when it is that slot is the one last written to it,
//     and it was written since the slot was last read (the write lands a clock after the push, and
//     the count only includes landed bytes)
//   - the pending word holds at most 40 keys, a key is only stored inside it, a commit never reads past it
//   - a screen operation is held still until the screen answers, and dropped the clock after (the
//     screen ignores c_v for the clock after its answer)
//   - abort is a single clock
// The environment: o_take only when o_v; c_rdy only while c_v, never two clocks running.
module tt_edit_formal (
    input  logic       clk,
    input  logic       key_v,
    input  logic [7:0] key,
    input  logic       word,
    input  logic       spell,
    input  logic       o_take,
    input  logic       c_rdy,
    input  logic [7:0] fa_in           // any output FIFO slot (taken at the start, then held)
);
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;

    logic       abort, o_v, c_v;
    logic [7:0] o_d, c_ch, lost;
    logic [1:0] c_op;
    tt_edit dut (.clk, .rst_n, .key_v, .key, .word, .spell, .abort, .o_v, .o_d, .o_take, .c_v, .c_op, .c_ch,
                 .c_rdy, .lost);

    localparam logic [2:0] E_CON = 3'd2, E_COMMIT = 3'd3;

    // ---- the environment ----------------------------------------------------------------------------
    logic rdy_q = 1'b0;
    always_ff @(posedge clk) rdy_q <= c_rdy;
    always_comb if (o_take) assume (rst_n && o_v);
    always_comb if (c_rdy)  assume (rst_n && c_v && !rdy_q);

    // ---- FIFOs ----------------------------------------------------------------------------------------
    always_comb if (rst_n) begin
        assert (dut.kn <= 5'd16 && dut.kt == 4'(dut.kh + 4'(dut.kn)));
        assert (10'(dut.on) + 10'(dut.oq_we) <= 10'd256);
        assert (dut.ot == 8'(dut.oh + 8'(dut.on) + 8'(dut.oq_we)));
        if (dut.oq_we) assert (dut.oq_wa == 8'(dut.ot - 8'd1));
        assert (o_v == (dut.on != 9'd0));
    end

    // ---- a byte read is the byte written, after it landed -----------------------------------------------
    logic [7:0] fa, shadow;
    logic       full_slot;           // written since last read
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            fa <= fa_in; full_slot <= 1'b0;
        end else begin
            if (o_take && dut.oh == fa) full_slot <= 1'b0;
            if (dut.oq_we && dut.oq_wa == fa) begin full_slot <= 1'b1; shadow <= dut.oq_wd; end
        end
    end
    wire [7:0] fo = 8'(fa - dut.oh);                    // the slot's place in the FIFO
    always_comb if (rst_n) begin
        // in the landed window: written, and the memory still holds it
        if (9'(fo) < dut.on) assert (full_slot && dut.oq[fa] == shadow);
        // outside it (and not being written): nothing pending there
        if (9'(fo) >= dut.on && !(dut.oq_we && dut.oq_wa == fa)) assert (!full_slot);
        if (o_v && dut.oh == fa) assert (full_slot && o_d == shadow);
    end

    // ---- the pending word ---------------------------------------------------------------------------------
    always_comb if (rst_n) begin
        assert (dut.pn <= 6'd40);
        if (dut.st != E_COMMIT) assert (dut.pn <= 6'd39);     // so p[pn] is always in the word
        if (dut.st != E_COMMIT) assert (dut.pi == 6'd0 || dut.pn == 6'd0);   // a key since the last commit
        if (dut.st == E_CON) assert (dut.pi == 6'd0);
        if (dut.st == E_COMMIT) assert (dut.pi <= dut.pn);
    end

    // ---- the screen handshake -------------------------------------------------------------------------------
    logic       cv_q = 1'b0;
    logic [1:0] cop_q;
    logic [7:0] cch_q;
    always_ff @(posedge clk) begin cv_q <= rst_n && c_v && !c_rdy; cop_q <= c_op; cch_q <= c_ch; end
    always_comb if (rst_n && cv_q) assert (c_v && c_op == cop_q && (c_op != 2'd0 || c_ch == cch_q));
    always_comb if (rst_n && rdy_q) assert (!c_v);
    always_comb if (rst_n) assert (c_v == (dut.st == E_CON));

    // ---- abort: one clock --------------------------------------------------------------------------------------
    logic ab_q = 1'b0;
    always_ff @(posedge clk) ab_q <= rst_n && abort;
    always_comb if (rst_n && ab_q) assert (!abort);

`ifdef COVER
    always_comb if (rst_n) begin
        cover (o_v && o_take && dut.oh == fa && o_d == 8'hED);       // a spelled 'm' read
        cover (abort);
        cover (dut.on == 9'd3 && dut.pn == 6'd2);
    end
`endif
endmodule
