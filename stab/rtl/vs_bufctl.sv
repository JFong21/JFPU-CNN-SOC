// The frame buffers' roles. Each of the three buffers is, at any time, one of:
//   FREE    nobody uses it
//   WR      the input is writing a frame into it
//   FULL    a whole frame, waiting for the motion estimator
//   PROC    the motion estimator is working on it
//   DONE    processed (its correction known), waiting for the next vsync
//   SHOWN   on the screen
// and no two buffers are ever WR, FULL, PROC, DONE or SHOWN at once (formal/vs_bufctl.sby
// proves it, with the rest of the rules below). Events, in this order within a clock:
//   swap     (vsync) a DONE buffer goes on the screen; the one that was there is FREE
//   me_done  PROC -> DONE; an older DONE that never got on the screen is FREE (newest wins)
//   wr_close WR -> FULL; an older FULL that the estimator never took is FREE (newest wins)
//   take     the estimator is idle and a buffer is FULL: it becomes PROC (me_start)
//   wr_open  the input starts a frame: the lowest FREE buffer becomes WR; none free = the frame
//            is dropped (wr_grant low)
// A frame that starts a new stream carries the mark to the estimator (me_news): it forgets the
// last frame's corners and restarts its smoothing.
module vs_bufctl import vs_pkg::*; (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       wr_open,
    input  logic       wr_news,
    output logic       wr_grant,
    input  logic       wr_close,
    input  logic       me_idle,
    input  logic       me_done,
    input  logic       swap,
    output logic [1:0] wr_buf,        // 3 = none
    output logic [1:0] me_buf,
    output logic       me_start,
    output logic       me_news,
    output logic [1:0] ds_buf,
    output logic       swap_hit,      // this swap puts a new buffer on the screen (now)
    output logic       swapped,       // the same, a clock later
    output logic       dropped_full,  // a FULL frame was replaced before the estimator took it
    output logic       dropped_done   // a DONE frame was replaced before it was shown
);
    bst_t st [NBUF];
    logic news [NBUF];

    bst_t nst [NBUF];
    logic nnews [NBUF];
    logic grant, take, sw_hit, dfull, ddone;
    logic [1:0] gbuf, tbuf;
    always_comb begin
        for (int i = 0; i < NBUF; i++) begin nst[i] = st[i]; nnews[i] = news[i]; end
        sw_hit = 1'b0; dfull = 1'b0; ddone = 1'b0;
        // swap
        if (swap) begin
            for (int i = 0; i < NBUF; i++) if (st[i] == B_DONE) sw_hit = 1'b1;
            if (sw_hit)
                for (int i = 0; i < NBUF; i++) begin
                    if (nst[i] == B_SHOWN)     nst[i] = B_FREE;
                    else if (nst[i] == B_DONE) nst[i] = B_SHOWN;
                end
        end
        // me_done
        if (me_done)
            for (int i = 0; i < NBUF; i++) begin
                if (nst[i] == B_DONE) begin nst[i] = B_FREE; ddone = 1'b1; end
                else if (nst[i] == B_PROC) nst[i] = B_DONE;
            end
        // wr_close
        if (wr_close)
            for (int i = 0; i < NBUF; i++) begin
                if (nst[i] == B_FULL) begin nst[i] = B_FREE; dfull = 1'b1; end
                else if (nst[i] == B_WR) nst[i] = B_FULL;
            end
        // take
        take = 1'b0; tbuf = 2'd3;
        if (me_idle && !me_start)       // me_idle falls a clock after me_start
            for (int i = NBUF - 1; i >= 0; i--) if (nst[i] == B_FULL) begin take = 1'b1; tbuf = 2'(i); end
        if (take) nst[tbuf] = B_PROC;
        // wr_open
        grant = 1'b0; gbuf = 2'd3;
        if (wr_open)
            for (int i = NBUF - 1; i >= 0; i--) if (nst[i] == B_FREE) begin grant = 1'b1; gbuf = 2'(i); end
        if (grant) begin nst[gbuf] = B_WR; nnews[gbuf] = wr_news; end
    end
    assign wr_grant = grant;
    assign swap_hit = sw_hit;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < NBUF; i++) begin st[i] <= B_FREE; news[i] <= 1'b0; end
            me_start <= 1'b0; me_news <= 1'b0; swapped <= 1'b0; dropped_full <= 1'b0; dropped_done <= 1'b0;
        end else begin
            for (int i = 0; i < NBUF; i++) begin st[i] <= nst[i]; news[i] <= nnews[i]; end
            me_start <= take;
            if (take) me_news <= nnews[tbuf];
            swapped <= sw_hit;
            dropped_full <= dfull;
            dropped_done <= ddone;
        end
    end

    // the buffer of each role, from the registered states
    always_comb begin
        wr_buf = 2'd3; me_buf = 2'd3; ds_buf = 2'd3;
        for (int i = 0; i < NBUF; i++) begin
            if (st[i] == B_WR)    wr_buf = 2'(i);
            if (st[i] == B_PROC)  me_buf = 2'(i);
            if (st[i] == B_SHOWN) ds_buf = 2'(i);
        end
    end
endmodule
