// After the engine: the 3 x 3 median (sd_model.median3) and the writes into the disparity frame
// buffer the engine's frame was given.
//
// The engine's pixels go into a ring of 4 row memories ({valid, disparity}, row mod 4). When row y
// is in, a PASS makes row y - 1's output from rows y - 2, y - 1, y (rows clamped to the frame);
// after the last row, one more pass for row H - 1. A pass reads the 4 memories at column
// c = 0..W (W again repeats the last column), one a clock, keeps a 3 x 3 window of keys
// (0 = invalid, else disparity + 1), and puts each pixel through the 19-step median network in 3
// pipeline stages: about W + 10 clocks a row, while the engine takes ~790, so a pass is over long
// before the engine's next row but one reaches its rows' memory.
// A valid pixel takes the median's disparity when the median is a valid key (and the median is
// on), else keeps its own; an invalid one is written invalid with its own disparity.
module sd_post import sd_pkg::*; (
    input  logic          clk,
    input  logic          rst_n,
    input  logic          f_start,
    input  logic          f_med,
    input  logic          f_end,
    input  logic          f_abort,
    input  logic          row_done,
    input  logic          i_valid,
    input  logic [XB-1:0] i_x,
    input  logic [YB-1:0] i_y,
    input  logic [7:0]    i_disp,
    input  logic          i_ok,
    output logic          idle,
    // the frame buffer (sd_fbuf) and its controller (sd_bufctl)
    output logic          wr_open,
    output logic          wr_done,
    output logic          wr_abort,
    output logic          w_we,
    output logic [AB-1:0] w_addr,
    output logic [8:0]    w_wd          // {valid, disparity}
);
    // ---- row memories -----------------------------------------------------------------------------
    logic          rd_en;
    logic [XB-1:0] rd_c;
    logic [8:0]    lq [4];
    for (genvar m = 0; m < 4; m++) begin : g_line
        sd_ram #(.W (9), .D (512)) u_line (
            .clk, .a_we (i_valid && i_y[1:0] == 2'(m)), .a_addr (i_x), .a_wd ({i_ok, i_disp}),
            .b_en (rd_en), .b_addr (rd_c), .b_rd (lq[m])
        );
    end

    // ---- passes -------------------------------------------------------------------------------------------
    typedef enum logic [1:0] {P_IDLE, P_RUN, P_DRAIN} pst_t;
    pst_t          ps;
    logic          inframe, med, last_q;   // last_q: the final pass (row H - 1) is owed
    logic          req;                    // a pass is owed for row req_row
    logic [YB-1:0] req_row, prow;
    logic [XB:0]   c;                      // 0..W
    logic [3:0]    dr;
    logic [1:0]    sel [3];                // the memory of window row 0, 1, 2
    logic [AB-1:0] rbase;                  // prow * W
    assign idle = !inframe;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ps <= P_IDLE; inframe <= 1'b0; med <= 1'b1; last_q <= 1'b0; req <= 1'b0; req_row <= '0; prow <= '0;
            c <= '0; dr <= '0; rbase <= '0; wr_open <= 1'b0; wr_done <= 1'b0; wr_abort <= 1'b0;
            for (int j = 0; j < 3; j++) sel[j] <= '0;
        end else begin
            wr_open <= 1'b0; wr_done <= 1'b0; wr_abort <= 1'b0;
            if (f_start) begin
                inframe <= 1'b1; med <= f_med; wr_open <= 1'b1; req <= 1'b0; last_q <= 1'b0; ps <= P_IDLE;
            end else if (f_abort) begin
                inframe <= 1'b0; wr_abort <= 1'b1; req <= 1'b0; last_q <= 1'b0; ps <= P_IDLE;
            end else begin
                if (row_done && i_y != 0) begin req <= 1'b1; req_row <= i_y - 1'b1; end
                if (f_end) last_q <= 1'b1;
                case (ps)
                    P_IDLE: begin
                        if (req || (last_q && !(row_done && i_y != 0))) begin
                            automatic logic [YB-1:0] r = req ? req_row : YB'(H - 1);
                            automatic logic [YB-1:0] ra = (r == 0) ? r : r - 1'b1;
                            automatic logic [YB-1:0] rb = (r == YB'(H - 1)) ? r : r + 1'b1;
                            if (req) req <= 1'b0; else last_q <= 1'b0;
                            prow <= r; rbase <= AB'(r) * AB'(W);
                            sel[0] <= ra[1:0]; sel[1] <= r[1:0]; sel[2] <= rb[1:0];
                            c <= '0; ps <= P_RUN;
                        end
                    end
                    P_RUN: begin
                        if (c == (XB + 1)'(W)) begin ps <= P_DRAIN; dr <= 4'd6; end
                        c <= c + 1'b1;
                    end
                    default: begin              // P_DRAIN: the last pixels leave the pipeline
                        if (dr == 0) begin
                            ps <= P_IDLE;
                            if (prow == YB'(H - 1)) begin inframe <= 1'b0; wr_done <= 1'b1; end
                        end else dr <= dr - 1'b1;
                    end
                endcase
            end
        end
    end
    assign rd_en = ps == P_RUN;
    assign rd_c  = (c >= (XB + 1)'(W)) ? XB'(W - 1) : XB'(c);

    // ---- the window: data of read c arrives a clock later -----------------------------------------------
    logic          v1, first1;
    logic [XB:0]   c1;
    logic [8:0]    win [3][3];             // [row][column], column 2 newest: {valid, disparity}
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v1 <= 1'b0; first1 <= 1'b0; c1 <= '0; end
        else begin v1 <= ps == P_RUN; first1 <= ps == P_RUN && c == 0; c1 <= c; end
    end
    always_ff @(posedge clk)
        if (v1)
            for (int j = 0; j < 3; j++)
                for (int i = 0; i < 3; i++)
                    if (first1 || i == 2) win[j][i] <= lq[sel[j]];
                    else win[j][i] <= win[j][i + 1];
    // after the shift of column c1, the window is centred on column c1 - 1
    logic          v2;
    logic [XB-1:0] x2;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v2 <= 1'b0; x2 <= '0; end
        else begin v2 <= v1 && c1 != 0; x2 <= XB'(c1 - 1'b1); end
    end

    // ---- the median network (19 compare-exchanges, 3 stages) ---------------------------------------------
    function automatic logic [8:0] key(input logic [8:0] v);
        return v[8] ? 9'(v[7:0]) + 9'd1 : 9'd0;
    endfunction
    typedef logic [8:0] k9_t [9];
    function automatic k9_t cx(input k9_t p, input int a, input int b);
        k9_t q = p;
        if (p[a] > p[b]) begin q[a] = p[b]; q[b] = p[a]; end
        return q;
    endfunction
    k9_t           ka, kb, kc;
    logic [8:0]    ca, cb, cc;             // the centre pixel {valid, disparity}
    logic          va, vb, vc;
    logic [XB-1:0] xa, xb, xc;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin va <= 1'b0; vb <= 1'b0; vc <= 1'b0; end
        else begin va <= v2; vb <= va; vc <= vb; end
    end
    always_ff @(posedge clk) begin
        automatic k9_t p;
        for (int j = 0; j < 3; j++) for (int i = 0; i < 3; i++) p[3 * j + i] = key(win[j][i]);
        p = cx(p, 1, 2); p = cx(p, 4, 5); p = cx(p, 7, 8);
        p = cx(p, 0, 1); p = cx(p, 3, 4); p = cx(p, 6, 7);
        p = cx(p, 1, 2); p = cx(p, 4, 5); p = cx(p, 7, 8);
        ka <= p; ca <= win[1][1]; xa <= x2;
    end
    always_ff @(posedge clk) begin
        automatic k9_t p = ka;
        p = cx(p, 0, 3); p = cx(p, 5, 8); p = cx(p, 4, 7);
        p = cx(p, 3, 6); p = cx(p, 1, 4); p = cx(p, 2, 5);
        kb <= p; cb <= ca; xb <= xa;
    end
    always_ff @(posedge clk) begin
        automatic k9_t p = kb;
        p = cx(p, 4, 7); p = cx(p, 4, 2); p = cx(p, 6, 4); p = cx(p, 4, 2);
        kc <= p; cc <= cb; xc <= xb;
    end
    // the write
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin w_we <= 1'b0; w_addr <= '0; w_wd <= '0; end
        else begin
            w_we   <= vc && inframe;
            w_addr <= rbase + AB'(xc);
            if (cc[8] && med && kc[4] != 0) w_wd <= {1'b1, 8'(kc[4] - 9'd1)};
            else                             w_wd <= cc;
        end
    end
endmodule
