// Which frame buffer holds what: the two reference pictures, the picture on the screen, the
// pictures waiting to be shown (in display order), and the one being decoded.
//
// A picture starts in a free buffer: not a reference it still needs (a B picture needs both,
// an I or P picture keeps the newer one, which becomes the older), not on the screen, not
// waiting. With four buffers there is always one once the display has moved on (two references +
// the screen + the one being decoded), so the parser waits at most until the next display tick.
// Display order (MPEG-1's reordering): a B picture joins the queue when it starts (shown once
// complete), an I or P picture when the next I or P picture starts, or when `forget` (sequence
// end) flushes it. The display takes the queue's head at a tick if it is complete; else the
// screen keeps the last picture (a late picture is shown late, never half-decoded).
// Ticks: `rate` pictures a second out of the 60 Hz display's vsyncs (24 -> 2,3,2,3 vsyncs a
// picture), every vsync in `fast`, none in `pause`, or the testbench's own (`ext_en`).
module mp_bufctl import mp_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    // from the parser
    input  logic        pic_req,
    input  logic [1:0]  pic_type,
    input  logic [8:0]  seq_w,
    input  logic [7:0]  seq_h,
    output logic        pic_gnt,
    output logic        fref_ok,
    output logic        last_ok,
    output logic        prev_ok,
    input  logic        pic_end,
    input  logic        forget,
    // to the reconstruction unit / frame buffers
    output logic [1:0]  tgt,
    output logic [1:0]  fref,
    output logic [1:0]  bref,
    // display
    input  logic        vsync,         // pulse at the start of each display frame's blanking
    input  logic [5:0]  rate,
    input  logic        fast,
    input  logic        pause,
    input  logic        ext_en,
    input  logic        ext_tick,
    output logic        shown_ok,
    output logic [1:0]  shown,
    output logic [8:0]  shown_w,
    output logic [7:0]  shown_h,
    // counters and events
    output logic [31:0] n_shown,       // display changes
    output logic        ev_push,       // (testbench) a picture joined the display queue
    output logic [31:0] ev_push_no,    //   its number (pictures counted from 0 as they start)
    output logic        ev_done,       // (testbench) a picture is complete
    output logic [31:0] ev_done_no,
    output logic [1:0]  ev_done_buf,
    output logic        ev_show,       // (testbench) the screen changed
    output logic [31:0] ev_show_no
);
    logic        prev_v, last_v;
    logic [1:0]  prev_id, last_id;
    logic [1:0]  qid [NBUF];
    logic        qrdy [NBUF];
    logic [2:0]  qn;
    logic [31:0] pno [NBUF];           // picture number in each buffer
    logic [8:0]  bw [NBUF];
    logic [7:0]  bh [NBUF];
    logic [31:0] npic;
    logic        cur_b;
    logic [5:0]  acc;

    assign last_ok = last_v;
    assign prev_ok = prev_v;
    assign shown_w = bw[shown];
    assign shown_h = bh[shown];

    // free buffers for the requested picture
    logic [NBUF-1:0] busy;
    logic [1:0]      pick;
    logic            any;
    always_comb begin
        busy = '0;
        if (last_v) busy[last_id] = 1'b1;
        if (prev_v && pic_type == 2'd3) busy[prev_id] = 1'b1;
        if (shown_ok) busy[shown] = 1'b1;
        for (int n = 0; n < NBUF; n++) if (3'(n) < qn) busy[qid[n]] = 1'b1;
        any = 1'b0; pick = '0;
        for (int n = NBUF - 1; n >= 0; n--) if (!busy[n]) begin any = 1'b1; pick = 2'(n); end
    end

    // display tick
    logic tick;
    always_comb begin
        if (ext_en)     tick = ext_tick;
        else if (pause) tick = 1'b0;
        else if (fast)  tick = vsync;
        else            tick = vsync && (7'(acc) + 7'(rate) >= 7'd60);
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prev_v <= 1'b0; last_v <= 1'b0; prev_id <= '0; last_id <= '0; qn <= '0; npic <= '0;
            cur_b <= 1'b0; acc <= '0; tgt <= '0; fref <= '0; bref <= '0; fref_ok <= 1'b0; pic_gnt <= 1'b0;
            shown_ok <= 1'b0; shown <= '0; n_shown <= '0;
            ev_push <= 1'b0; ev_push_no <= '0; ev_done <= 1'b0; ev_done_no <= '0; ev_done_buf <= '0;
            ev_show <= 1'b0; ev_show_no <= '0;
            for (int n = 0; n < NBUF; n++) begin qid[n] <= '0; qrdy[n] <= 1'b0; pno[n] <= '0; bw[n] <= '0; bh[n] <= '0; end
        end else begin
            automatic logic [1:0] nid [NBUF];
            automatic logic       nrdy [NBUF];
            automatic logic [2:0] nn;
            automatic logic       push = 1'b0, push_rdy = 1'b0;
            automatic logic [1:0] push_id = '0;
            automatic logic [31:0] push_no = '0;
            pic_gnt <= 1'b0; ev_push <= 1'b0; ev_done <= 1'b0; ev_show <= 1'b0;
            for (int n = 0; n < NBUF; n++) begin nid[n] = qid[n]; nrdy[n] = qrdy[n]; end
            nn = qn;
            if (vsync && !ext_en && !fast && !pause) acc <= (7'(acc) + 7'(rate) >= 7'd60) ? acc + rate - 6'd60 : acc + rate;
            // the display takes the head
            if (tick && nn != 0 && nrdy[0]) begin
                shown <= nid[0]; shown_ok <= 1'b1; n_shown <= n_shown + 1'b1;
                ev_show <= 1'b1; ev_show_no <= pno[nid[0]];
                for (int n = 0; n < NBUF - 1; n++) begin nid[n] = nid[n+1]; nrdy[n] = nrdy[n+1]; end
                nn = nn - 1'b1;
            end
            // the parser
            if (pic_end && cur_b)
                for (int n = 0; n < NBUF; n++) if (3'(n) < nn && nid[n] == tgt) nrdy[n] = 1'b1;
            if (pic_end) begin ev_done <= 1'b1; ev_done_no <= pno[tgt]; ev_done_buf <= tgt; end
            if (forget && last_v) begin push = 1'b1; push_rdy = 1'b1; push_id = last_id; push_no = pno[last_id]; end
            if (forget) begin prev_v <= 1'b0; last_v <= 1'b0; end
            if (pic_req && !pic_gnt && any && !forget) begin
                pic_gnt <= 1'b1; tgt <= pick; pno[pick] <= npic; npic <= npic + 1'b1;
                bw[pick] <= seq_w; bh[pick] <= seq_h;
                cur_b <= pic_type == 2'd3;
                if (pic_type == 2'd3) begin
                    push = 1'b1; push_rdy = 1'b0; push_id = pick; push_no = npic;
                    fref <= prev_id; bref <= last_id; fref_ok <= prev_v;
                end else begin
                    if (last_v) begin push = 1'b1; push_rdy = 1'b1; push_id = last_id; push_no = pno[last_id]; end
                    fref <= last_id; bref <= last_id; fref_ok <= last_v;
                    prev_v <= last_v; prev_id <= last_id;
                    last_v <= 1'b1; last_id <= pick;
                end
            end
            if (push) begin
                nid[2'(nn)] = push_id; nrdy[2'(nn)] = push_rdy; nn = nn + 1'b1;   // (nn < 4: the free-buffer rule)
                ev_push <= 1'b1; ev_push_no <= push_no;
            end
            for (int n = 0; n < NBUF; n++) begin qid[n] <= nid[n]; qrdy[n] <= nrdy[n]; end
            qn <= nn;
        end
    end
endmodule
