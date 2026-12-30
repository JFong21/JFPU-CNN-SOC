// sd_bufctl (stereo/rtl/sd_bufctl.sv, guide 81): the disparity buffer roles, driven the way
// sd_core drives them. The writer (sd_post) is a small abstract model: it opens a frame
// (wr_open) only when none is open (the engine starts a frame only once sd_post is idle), and an
// open frame ends with wr_done or wr_abort on any later clock. The display swaps on any clock.
// Ghost state: each buffer's frame number (numbered as frames open).
// Checked (k-induction):
//   a  no two buffers share a role other than FREE
//   b  a buffer is WR exactly when a frame is open, and wr_buf names it (the writes go there);
//      every open finds a free buffer (wr_buf is set the clock after any wr_open)
//   c  frames move forward only: SHOWN < DONE < WR in frame number
//   d  the screen buffer (ds_buf) is never the written one; once a frame is shown one always is;
//      a swap that changes the screen shows the newest finished frame
// Covers: an aborted frame, a finished frame replaced before it was shown, 3 frames shown.
module sd_bufctl_formal (
    input logic clk,
    input logic wr_open_i,
    input logic fin,             // the open frame ends now ...
    input logic ab,              // ... given up (else finished)
    input logic swap
);
    import sd_pkg::*;
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;

    logic wopen, wr_open, wr_done, wr_abort;
    assign wr_open  = wr_open_i && !wopen;
    assign wr_done  = wopen && fin && !ab;
    assign wr_abort = wopen && fin && ab;

    logic [1:0] wr_buf, ds_buf;
    logic swapped, dropped;
    sd_bufctl dut (.clk, .rst_n, .wr_open, .wr_done, .wr_abort, .swap, .wr_buf, .ds_buf, .swapped, .dropped);

    localparam int SW = 8;
    logic [SW-1:0] nxt;
    logic [SW-1:0] fno [NBUF];
    logic [SW-1:0] last_done;         // the newest finished frame
    logic          any_done, opened_q, ever_shown;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            wopen <= 1'b0; nxt <= '0; last_done <= '0; any_done <= 1'b0; opened_q <= 1'b0; ever_shown <= 1'b0;
            for (int i = 0; i < NBUF; i++) fno[i] <= '0;
        end else begin
            opened_q <= wr_open;
            if (swapped) ever_shown <= 1'b1;
            if (wr_open) begin
                wopen <= 1'b1; fno[dut.gbuf] <= nxt; nxt <= nxt + 1'b1;
            end else if (wr_done || wr_abort) wopen <= 1'b0;
            if (wr_done) begin last_done <= fno[wr_buf]; any_done <= 1'b1; end
        end
    end
    always_comb if (rst_n) assume (nxt < 8'd200);

    function automatic logic [3:0] count(bst_t s);
        count = 0;
        for (int i = 0; i < NBUF; i++) if (dut.st[i] == s) count++;
    endfunction
    function automatic logic [SW-1:0] fof(bst_t s);
        fof = '0;
        for (int i = 0; i < NBUF; i++) if (dut.st[i] == s) fof = fno[i];
    endfunction

    always_comb if (rst_n) begin
        a_wr:    assert (count(B_WR) <= 1);
        a_done:  assert (count(B_DONE) <= 1);
        a_shown: assert (count(B_SHOWN) <= 1);
        b_open:  assert ((count(B_WR) == 1) == wopen);
        b_buf:   assert (!wopen || (wr_buf < NBUF && dut.st[wr_buf] == B_WR));
        b_free:  assert (!wr_open || dut.grant);
        for (int i = 0; i < NBUF; i++) if (dut.st[i] != B_FREE) assert (fno[i] < nxt);
        for (int i = 0; i < NBUF; i++)
            for (int j = 0; j < NBUF; j++)
                if (dut.st[i] != B_FREE && dut.st[j] != B_FREE && dut.st[i] > dut.st[j])
                    assert (fno[i] < fno[j]);
        d_kept:   assert (!ever_shown || count(B_SHOWN) == 1);   // the screen never goes blank
        d_screen: assert (ds_buf == 2'd3 || ds_buf != wr_buf);
        d_done:   assert (count(B_DONE) == 0 || (any_done && fof(B_DONE) == last_done));
    end
    // a swap that changes the screen shows the newest finished frame
    logic hit_q;
    logic [SW-1:0] want_q;
    always_ff @(posedge clk) begin
        hit_q  <= rst_n && dut.sw_hit;
        want_q <= fof(B_DONE);
    end
    always_comb if (rst_n && hit_q) d_swap: assert (swapped && fof(B_SHOWN) == want_q);

`ifdef COVER
    int n_shown = 0;
    always_ff @(posedge clk) if (rst_n && swapped) n_shown <= n_shown + 1;
    always_comb if (rst_n) begin
        cover (wr_abort);
        cover (dropped);
        cover (n_shown == 3);
    end
`endif
endmodule
