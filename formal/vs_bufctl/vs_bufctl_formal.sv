// vs_bufctl (stab/rtl/vs_bufctl.sv, guide 75): the video stabilizer's frame buffer roles,
// driven the way vs_core drives it. The other blocks are small abstract models:
//   input writer (vs_in)   a frame may start (wr_open) on any clock; if a frame is open then, it
//                          is closed in the same clock (wr_close with wr_open); an open frame may
//                          also close by itself (its last pair) on any clock. A refused frame
//                          (wr_grant low) leaves nothing open.
//   estimator (vs_me)      me_idle until me_start; then busy for any number of clocks (>= 1);
//                          it ends with a one-clock me_done during which me_idle is high again
//                          (vs_me's S_DONE -> S_IDLE), so a new take can happen in that clock.
//   display (vs_disp)      swap (vsync) on any clock.
// Ghost state: each buffer's frame number (frames numbered as they are granted) and its
// new-stream mark.
// Checked (k-induction):
//   a  no two buffers share a role other than FREE
//   b  a buffer is WR exactly when the writer has a frame open, and it is the buffer the frame
//      was granted (the writes go to the right buffer)
//   c  a buffer is PROC exactly when the estimator is busy, just told to start or just done; me_start only
//      comes when the estimator is idle (the bug found by the core tests: two takes in a row)
//   d  frames move forward only: SHOWN < DONE < PROC < FULL < WR in frame number, so frames reach
//      the estimator and the screen in the order they came, never one twice
//   e  me_news is the new-stream mark of the frame taken; a frame just processed is DONE; a swap that changes the screen puts the
//      newest processed frame there; the screen buffer is never the one written or estimated
//   f  a free buffer exists whenever the writer can need one and the screen is not holding two:
//      with WR/FULL/PROC/DONE/SHOWN all distinct among 3 buffers, a frame is refused only when
//      3 roles are taken
// Covers: a frame refused, a FULL frame replaced, a DONE frame replaced, 3 frames shown in a row.
module vs_bufctl_formal (
    input logic clk,
    input logic wr_open,
    input logic wr_news,
    input logic wr_end,          // the open frame's last pair (closes it without a new one)
    input logic me_fin,          // the estimator finishes (when busy)
    input logic swap
);
    import vs_pkg::*;
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;

    // ---- the writer -------------------------------------------------------------------------
    logic wopen;                      // a frame is open
    logic wr_close;
    logic wr_grant;
    assign wr_close = wopen && (wr_open || wr_end);

    // ---- the estimator ----------------------------------------------------------------------
    logic run, dn;
    logic me_idle, me_done, me_start, me_news;
    assign me_idle = !run;
    assign me_done = dn;

    logic [1:0] wr_buf, me_buf, ds_buf;
    logic swap_hit, swapped, dropped_full, dropped_done;
    vs_bufctl dut (.clk, .rst_n, .wr_open, .wr_news, .wr_grant, .wr_close, .me_idle, .me_done, .swap,
                   .wr_buf, .me_buf, .me_start, .me_news, .ds_buf, .swap_hit, .swapped, .dropped_full,
                   .dropped_done);

    // ---- ghost frame numbers --------------------------------------------------------------------
    localparam int SW = 8;
    logic [SW-1:0] nxt;               // the next frame's number
    logic [SW-1:0] fno [NBUF];
    logic          gnews [NBUF];
    logic [1:0]    gb;                // the buffer the open frame was granted
    logic [SW-1:0] last_shown;
    logic          any_shown;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            wopen <= 1'b0; run <= 1'b0; dn <= 1'b0; nxt <= '0; gb <= 2'd3; last_shown <= '0; any_shown <= 1'b0;
            for (int i = 0; i < NBUF; i++) begin fno[i] <= '0; gnews[i] <= 1'b0; end
        end else begin
            if (wr_open) begin
                wopen <= wr_grant;
                if (wr_grant) begin
                    gb <= dut.gbuf; fno[dut.gbuf] <= nxt; gnews[dut.gbuf] <= wr_news; nxt <= nxt + 1'b1;
                end
            end else if (wr_close) wopen <= 1'b0;
            dn <= 1'b0;
            if (me_start) run <= 1'b1;
            else if (run && me_fin) begin run <= 1'b0; dn <= 1'b1; end
            if (swap_hit) begin any_shown <= 1'b1; last_shown <= fof(B_DONE); end
        end
    end
    // the frame numbers stay far from wrapping (each proof step adds at most one)
    always_comb if (rst_n) assume (nxt < 8'd200);

    function automatic logic [3:0] count(bst_t s);
        count = 0;
        for (int i = 0; i < NBUF; i++) if (dut.st[i] == s) count++;
    endfunction
    function automatic logic has(bst_t s);
        return count(s) != 0;
    endfunction
    function automatic logic [SW-1:0] fof(bst_t s);   // frame number of the buffer in role s
        fof = '0;
        for (int i = 0; i < NBUF; i++) if (dut.st[i] == s) fof = fno[i];
    endfunction

    always_comb if (rst_n) begin
        // a
        a_wr:    assert (count(B_WR) <= 1);
        a_full:  assert (count(B_FULL) <= 1);
        a_proc:  assert (count(B_PROC) <= 1);
        a_done:  assert (count(B_DONE) <= 1);
        a_shown: assert (count(B_SHOWN) <= 1);
        for (int i = 0; i < NBUF; i++) assert (dut.st[i] <= B_SHOWN);
        // b
        b_open:  assert (has(B_WR) == wopen);
        b_buf:   assert (!wopen || (gb < NBUF && dut.st[gb] == B_WR && wr_buf == gb));
        // c
        c_proc:  assert (has(B_PROC) == (run || me_start || dn));
        c_start: assert (!me_start || !run);
        c_done:  assert (!dn || !run);
        c_buf:   assert (!has(B_PROC) || dut.st[me_buf] == B_PROC);
        // d
        for (int i = 0; i < NBUF; i++) if (dut.st[i] != B_FREE) assert (fno[i] < nxt);
        // roles rank SHOWN(5) < DONE(4) < PROC(3) < FULL(2) < WR(1) in age: older = smaller number
        for (int i = 0; i < NBUF; i++)
            for (int j = 0; j < NBUF; j++)
                if (dut.st[i] != B_FREE && dut.st[j] != B_FREE && dut.st[i] > dut.st[j])
                    assert (fno[i] < fno[j]);
        for (int i = 0; i < NBUF; i++)
            if (any_shown && dut.st[i] != B_FREE)
                assert (dut.st[i] == B_SHOWN ? fno[i] == last_shown : fno[i] > last_shown);
        d_show:  assert (has(B_SHOWN) == any_shown);
        // e
        if (has(B_SHOWN)) begin
            e_ds:  assert (dut.st[ds_buf] == B_SHOWN);
            e_wr:  assert (wr_buf != ds_buf);
            e_me:  assert (me_buf != ds_buf);
        end
        for (int i = 0; i < NBUF; i++) if (dut.st[i] != B_FREE) assert (dut.news[i] == gnews[i]);
        if (me_start) e_news: assert (me_news == gnews[me_buf]);
        // f
        if (wr_open && !wr_grant) f_why: assert (count(B_FREE) == 0);
    end

    // the screen moves only forward, and only at a swap (ghost copies of last clock's values)
    logic          p_hit, p_has;
    logic [1:0]    p_ds;
    logic [SW-1:0] p_donef, p_last;
    logic          p_any, p_dn;
    logic [SW-1:0] p_procf;
    always_ff @(posedge clk) begin
        if (!rst_n) begin p_hit <= 1'b0; p_has <= 1'b0; p_ds <= 2'd3; p_donef <= '0; p_last <= '0; p_any <= 1'b0; p_dn <= 1'b0; p_procf <= '0; end
        else begin
            p_hit <= swap_hit; p_has <= has(B_SHOWN); p_ds <= ds_buf; p_donef <= fof(B_DONE);
            p_last <= last_shown; p_any <= any_shown; p_dn <= me_done; p_procf <= fof(B_PROC);
        end
    end
    always_comb if (rst_n) begin
        e_swd:  assert (swapped == p_hit);
        e_hit:  assert (!swap_hit || has(B_DONE));
        if (!p_hit && p_has) e_stay: assert (has(B_SHOWN) && ds_buf == p_ds);
        // the estimator's frame waits for the screen once done
        if (p_dn) e_done: assert (has(B_DONE) && fof(B_DONE) == p_procf);
        if (p_hit) begin
            e_new: assert (has(B_SHOWN) && fof(B_SHOWN) == p_donef && last_shown == p_donef);
            if (p_any) e_fwd: assert (fof(B_SHOWN) > p_last);
        end
    end

`ifdef COVER
    logic [3:0] nshown;
    always_ff @(posedge clk) if (!rst_n) nshown <= '0; else if (swap_hit && nshown != 4'd15) nshown <= nshown + 1'b1;
    always_comb if (rst_n) begin
        c_refused: cover (wr_open && !wr_grant);
        c_dfull:   cover (dropped_full);
        c_ddone:   cover (dropped_done);
        c_three:   cover (nshown == 4'd3);
    end
`endif
endmodule
