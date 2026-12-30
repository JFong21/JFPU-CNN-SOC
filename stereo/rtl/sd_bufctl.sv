// The disparity frame buffers' roles. Each of the 3 buffers is, at any time, FREE, WR (sd_post is
// writing a frame into it), DONE (a whole frame, waiting for the next vsync) or SHOWN (on the
// screen), and no two buffers are ever WR, DONE or SHOWN at once (formal/sd_bufctl proves it, with
// the rules below). Events, in this order within a clock:
//   swap      (vsync) a DONE buffer goes on the screen; the one that was there is FREE
//   wr_done   WR -> DONE; an older DONE that never got on the screen is FREE (newest wins)
//   wr_abort  WR -> FREE
//   wr_open   the lowest FREE buffer becomes WR (there always is one: at most one is DONE and one
//             SHOWN, and a frame is never opened while one is being written)
module sd_bufctl import sd_pkg::*; (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       wr_open,
    input  logic       wr_done,
    input  logic       wr_abort,
    input  logic       swap,
    output logic [1:0] wr_buf,          // 3 = none
    output logic [1:0] ds_buf,          // 3 = nothing on the screen yet
    output logic       swapped,         // a new buffer went on the screen (a clock after swap)
    output logic       dropped          // a DONE frame was replaced before it was shown
);
    bst_t st [NBUF];
    bst_t nst [NBUF];
    logic sw_hit, ddone, grant;
    logic [1:0] gbuf;
    always_comb begin
        for (int i = 0; i < NBUF; i++) nst[i] = st[i];
        sw_hit = 1'b0; ddone = 1'b0; grant = 1'b0; gbuf = 2'd3;
        if (swap) begin
            for (int i = 0; i < NBUF; i++) if (st[i] == B_DONE) sw_hit = 1'b1;
            if (sw_hit)
                for (int i = 0; i < NBUF; i++) begin
                    if (nst[i] == B_SHOWN)     nst[i] = B_FREE;
                    else if (nst[i] == B_DONE) nst[i] = B_SHOWN;
                end
        end
        if (wr_done)
            for (int i = 0; i < NBUF; i++) begin
                if (nst[i] == B_DONE) begin nst[i] = B_FREE; ddone = 1'b1; end
                else if (nst[i] == B_WR) nst[i] = B_DONE;
            end
        if (wr_abort)
            for (int i = 0; i < NBUF; i++) if (nst[i] == B_WR) nst[i] = B_FREE;
        if (wr_open)
            for (int i = NBUF - 1; i >= 0; i--) if (nst[i] == B_FREE) begin grant = 1'b1; gbuf = 2'(i); end
        if (grant) begin
            for (int i = 0; i < NBUF; i++) if (nst[i] == B_WR) nst[i] = B_FREE;   // (never: see above)
            nst[gbuf] = B_WR;
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < NBUF; i++) st[i] <= B_FREE;
            swapped <= 1'b0; dropped <= 1'b0;
        end else begin
            for (int i = 0; i < NBUF; i++) st[i] <= nst[i];
            swapped <= sw_hit; dropped <= ddone;
        end
    end
    always_comb begin
        wr_buf = 2'd3; ds_buf = 2'd3;
        for (int i = 0; i < NBUF; i++) begin
            if (st[i] == B_WR)    wr_buf = 2'(i);
            if (st[i] == B_SHOWN) ds_buf = 2'(i);
        end
    end
endmodule
