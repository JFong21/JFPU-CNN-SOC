// One 3x3 convolution layer of the upscaler's network, as a streaming stage: pixels (all CIN
// channels at once) come in in raster order, pixels (all COUT channels) go out in raster order,
// both with valid/ready. Zero padding at the frame's edges. sr_model.residual() is the spec.
//
//   row buffer   the last 4 input rows (a ring, row y in slot y mod 4). Input row y may be
//                written once the window loader has moved to row y-2 (slot y mod 4 then holds a
//                row nobody needs any more), so the input runs up to two rows ahead.
//   loader       builds the 3x3 window of the next output pixel as 3 columns, shifting one in
//                per pixel (3 reads, once the input has got that far); a row starts from two
//                zero columns plus column 0.
//   compute      a copy of the window; S = 9 * CIN / K steps a pixel, each multiplies K window
//                values (one position, K channels) by their weights for all COUT outputs at once
//                (COUT * K multipliers), then a K-input sum per output, then the accumulators
//                (which start from the bias). 4 pipeline stages; pixels follow each other with
//                no gap.
//   requant      RQ channels a clock: clamp((acc * M[c] + 2^(SH-1)) >> SH) to 0..255 (ReLU), or
//                to -256..255 in the last layer (LAST), into the output register.
// A pixel may start only while at most one older pixel is still waiting to leave. Its sums
// finish S + 4 clocks after it starts, by when (COUT / RQ + 3 <= S - 1) the older one has left
// the requant buffer: so nothing in the pipeline ever has to wait.
module sr_conv #(
    parameter int    CIN   = 16,
    parameter int    COUT  = 16,
    parameter int    K     = 4,
    parameter int    RQ    = 1,
    parameter bit    LAST  = 1'b0,
    parameter int    W     = 160,
    parameter int    H     = 120,
    parameter int    SH    = 20,
    parameter        WFILE = "",
    parameter        BFILE = "",
    parameter        MFILE = "",
    localparam int   OB    = LAST ? 9 : 8,
    localparam int   G     = CIN / K,
    localparam int   S     = 9 * G,
    localparam int   IW    = CIN * 8
)(
    input  logic                clk,
    input  logic                rst_n,
    input  logic                start,          // a new frame (the layer is empty)
    input  logic                in_valid,
    output logic                in_ready,
    input  logic [IW-1:0]       in_data,
    output logic                out_valid,
    input  logic                out_ready,
    output logic [COUT*OB-1:0]  out_data
);
    localparam int XW = $clog2(W + 2);
    localparam int YW = $clog2(H + 3);
    localparam int AW = $clog2(4 * W);
    localparam int SW = $clog2(S + 1);
    localparam int ACC = 26;

    initial begin
        if (CIN % K != 0) $fatal(1, "K must divide CIN");
        if (COUT % RQ != 0) $fatal(1, "RQ must divide COUT");
        if (COUT / RQ + 3 > S - 1) $fatal(1, "requant too slow for S");
    end

    // ---- the row buffer ------------------------------------------------------------------------------
    logic [XW-1:0] wx;
    logic [YW-1:0] wy;                  // the next input pixel to arrive
    logic [YW-1:0] ly;                  // the loader's row
    logic          in_fire;
    assign in_ready = wy < YW'(H) && wy <= ly + YW'(2);
    assign in_fire  = in_valid && in_ready;
    function automatic logic [AW-1:0] slot_addr(input logic [YW-1:0] y, input logic [XW-1:0] x);
        return AW'(y[1:0]) * AW'(W) + AW'(x);
    endfunction
    logic [AW-1:0] rd_addr;
    logic [IW-1:0] rd_q;
    sr_ram #(.W (IW), .D (4 * W)) u_rows (
        .clk, .a_we (in_fire), .a_addr (slot_addr(wy, wx)), .a_wd (in_data), .a_rd (),
        .b_addr (rd_addr), .b_rd (rd_q)
    );
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin wx <= '0; wy <= '0; end
        else if (start) begin wx <= '0; wy <= '0; end
        else if (in_fire) begin
            if (wx == XW'(W - 1)) begin wx <= '0; wy <= wy + 1'b1; end
            else wx <= wx + 1'b1;
        end
    end

    // ---- the window loader -----------------------------------------------------------------------------
    // shift-fetch of column fc: L <= C, C <= R, R <= column fc of rows ly-1 .. ly+1 (zero outside)
    logic [IW-1:0] lw [3][3];           // [column L C R][row]
    logic          lw_ok;               // the window of pixel (lx, ly) is complete
    logic [XW-1:0] lx;                  // its column
    logic [XW-1:0] fc;                  // the column being fetched
    logic [1:0]    fk;                  // the row of it to fetch next (3 = all issued)
    logic          f_on;                // a fetch is going on
    logic          f_rv1, f_rv2;        // a read issued 1 / 2 clocks ago (its data comes at 2)
    logic [1:0]    f_rk1, f_rk2;        // its row
    logic          take;
    logic          frame_on;            // the loader still has pixels to do this frame
    logic          row_init;            // at a row's start: column 0 is fetched before pixel 0's
    // can row fk of column fc be read (or is it zero)?
    logic signed [YW:0] fr;
    logic          f_zero, f_avail;
    assign fr      = $signed({1'b0, ly}) - 1 + $signed({1'b0, fk});
    assign f_zero  = fr < 0 || fr >= H || fc >= XW'(W);
    assign f_avail = f_zero || wy > YW'(fr) || (wy == YW'(fr) && wx > fc);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lx <= '0; ly <= '0; fc <= '0; fk <= 2'd3; f_on <= 1'b0; lw_ok <= 1'b0;
            f_rv1 <= 1'b0; f_rv2 <= 1'b0; f_rk1 <= '0; f_rk2 <= '0; frame_on <= 1'b0; row_init <= 1'b0;
            rd_addr <= '0;
            for (int c = 0; c < 3; c++) for (int r = 0; r < 3; r++) lw[c][r] <= '0;
        end else if (start) begin
            lx <= '0; ly <= '0; fk <= 2'd3; f_on <= 1'b0; lw_ok <= 1'b0; f_rv1 <= 1'b0; f_rv2 <= 1'b0;
            frame_on <= 1'b1; row_init <= 1'b1;
            for (int c = 0; c < 3; c++) for (int r = 0; r < 3; r++) lw[c][r] <= '0;
        end else begin
            f_rv1 <= 1'b0;
            f_rv2 <= f_rv1; f_rk2 <= f_rk1;
            // a read's data (address registered here, the RAM's own register: 2 clocks)
            if (f_rv2) lw[2][f_rk2] <= rd_q;
            // start a shift-fetch
            if (frame_on && !f_on && !lw_ok) begin
                for (int r = 0; r < 3; r++) begin lw[0][r] <= lw[1][r]; lw[1][r] <= lw[2][r]; lw[2][r] <= '0; end
                f_on <= 1'b1; fk <= 2'd0; fc <= row_init ? '0 : lx + 1'b1;
            end else if (f_on) begin
                // issue the rows' reads in turn (zero rows need none)
                if (fk != 2'd3 && f_avail) begin
                    if (!f_zero) begin
                        rd_addr <= slot_addr(YW'(fr), fc);
                        f_rv1 <= 1'b1; f_rk1 <= fk;
                    end
                    fk <= fk + 1'b1;
                end
                // done when all issued and the last data is in
                if (fk == 2'd3 && !f_rv1 && !f_rv2) begin
                    f_on <= 1'b0;
                    if (row_init) row_init <= 1'b0;
                    else lw_ok <= 1'b1;
                end
            end
            // the compute takes the window: the loader moves on
            if (take) begin
                lw_ok <= 1'b0;
                if (lx == XW'(W - 1)) begin
                    lx <= '0; ly <= ly + 1'b1; row_init <= 1'b1;
                    for (int c = 0; c < 3; c++) for (int r = 0; r < 3; r++) lw[c][r] <= '0;
                    if (ly == YW'(H - 1)) frame_on <= 1'b0;
                end else lx <= lx + 1'b1;
            end
        end
    end

    // ---- compute --------------------------------------------------------------------------------------
    logic [IW-1:0]    cw [9];           // the window being computed: position ky*3+kx
    logic             busy;
    logic [SW-1:0]    s;
    logic [1:0]       inflight;         // pixels started and not yet out
    logic             out_fire;
    assign out_fire = out_valid && out_ready;
    assign take = lw_ok && inflight <= 2'd1 && (!busy || s == SW'(S - 1));
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy <= 1'b0; s <= '0; inflight <= '0;
            for (int p = 0; p < 9; p++) cw[p] <= '0;
        end else if (start) begin
            busy <= 1'b0; s <= '0; inflight <= '0;
        end else begin
            inflight <= inflight + 2'(take) - 2'(out_fire);
            if (take) begin
                for (int c = 0; c < 3; c++) for (int r = 0; r < 3; r++) cw[r * 3 + c] <= lw[c][r];
                busy <= 1'b1; s <= '0;
            end else if (busy) begin
                if (s == SW'(S - 1)) busy <= 1'b0;
                else s <= s + 1'b1;
            end
        end
    end

    // stage 1: the step's window values and weights
    localparam int WW = COUT * K * 8;
    logic [WW-1:0] wrom [S];
    initial if (WFILE != "") $readmemh(WFILE, wrom);
    logic [K*8-1:0] p1_x;
    logic [WW-1:0]  p1_w;
    logic           p1_v, p1_first, p1_last;
    always_ff @(posedge clk) begin
        automatic int pos = int'(s) / G;
        automatic int grp = int'(s) % G;
        p1_x <= cw[pos][grp * K * 8 +: K * 8];
        p1_w <= wrom[s];
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin p1_v <= 1'b0; p1_first <= 1'b0; p1_last <= 1'b0; end
        else begin
            p1_v     <= busy && !start;
            p1_first <= s == '0;
            p1_last  <= s == SW'(S - 1);
        end
    end
    // stage 2: products
    logic signed [16:0] p2_p [COUT][K];
    logic               p2_v, p2_first, p2_last;
    always_ff @(posedge clk) begin
        for (int o = 0; o < COUT; o++)
            for (int e = 0; e < K; e++)
                p2_p[o][e] <= $signed({1'b0, p1_x[e * 8 +: 8]}) * $signed(p1_w[(o * K + e) * 8 +: 8]);
    end
    // stage 3: sums of K
    localparam int SUMW = 17 + $clog2(K + 1);
    logic signed [SUMW-1:0] p3_s [COUT];
    logic                   p3_v, p3_first, p3_last;
    always_ff @(posedge clk) begin
        for (int o = 0; o < COUT; o++) begin
            automatic logic signed [SUMW-1:0] t = '0;
            for (int e = 0; e < K; e++) t = t + SUMW'(p2_p[o][e]);
            p3_s[o] <= t;
        end
    end
    // stage 4: accumulators (from the bias)
    logic signed [ACC-1:0] bias [COUT];
    initial if (BFILE != "") $readmemh(BFILE, bias);
    logic signed [ACC-1:0] acc [COUT];
    logic signed [ACC-1:0] ob [COUT];   // a finished pixel's sums, waiting for the requant
    logic                  ob_full;
    always_ff @(posedge clk) begin
        for (int o = 0; o < COUT; o++)
            if (p3_v) acc[o] <= (p3_first ? bias[o] : acc[o]) + ACC'(p3_s[o]);
    end
    logic acc_done;                     // acc holds a finished pixel
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            p2_v <= 1'b0; p2_first <= 1'b0; p2_last <= 1'b0; p3_v <= 1'b0; p3_first <= 1'b0; p3_last <= 1'b0;
            acc_done <= 1'b0;
        end else begin
            p2_v <= p1_v && !start; p2_first <= p1_first; p2_last <= p1_last;
            p3_v <= p2_v && !start; p3_first <= p2_first; p3_last <= p2_last;
            acc_done <= p3_v && p3_last && !start;
        end
    end

    // ---- requant ----------------------------------------------------------------------------------------
    localparam int NJ = COUT / RQ;
    localparam int JW = $clog2(NJ + 1);
    logic [15:0] mval [COUT];
    initial if (MFILE != "") $readmemh(MFILE, mval);
    logic [JW-1:0] j;                   // the next group of RQ channels to requant
    logic          rq_on;
    logic          q1_v, q2_v;
    logic [JW-1:0] q1_j, q2_j;
    logic signed [ACC-1:0] q1_a [RQ];
    logic [15:0]           q1_m [RQ];
    logic signed [ACC+16:0] q2_p [RQ];
    logic [COUT*OB-1:0] oreg;
    logic               rq_last_out;
    always_ff @(posedge clk) begin
        for (int r = 0; r < RQ; r++) begin
            q1_a[r] <= ob[int'(j) * RQ + r];
            q1_m[r] <= mval[int'(j) * RQ + r];
            q2_p[r] <= q1_a[r] * $signed({1'b0, q1_m[r]});
        end
        if (acc_done) for (int o = 0; o < COUT; o++) ob[o] <= acc[o];
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ob_full <= 1'b0; rq_on <= 1'b0; j <= '0; q1_v <= 1'b0; q2_v <= 1'b0; q1_j <= '0; q2_j <= '0;
            oreg <= '0; out_valid <= 1'b0; rq_last_out <= 1'b0;
        end else if (start) begin
            ob_full <= 1'b0; rq_on <= 1'b0; j <= '0; q1_v <= 1'b0; q2_v <= 1'b0; out_valid <= 1'b0;
            rq_last_out <= 1'b0;
        end else begin
            if (acc_done) ob_full <= 1'b1;
            // a requant pass starts when the output register is free
            if (ob_full && !rq_on && !out_valid && !rq_last_out) begin rq_on <= 1'b1; j <= '0; end
            q1_v <= rq_on; q1_j <= j;
            q2_v <= q1_v; q2_j <= q1_j;
            if (rq_on) begin
                if (j == JW'(NJ - 1)) begin rq_on <= 1'b0; ob_full <= 1'b0; rq_last_out <= 1'b1; end
                else j <= j + 1'b1;
            end
            if (q2_v) begin
                for (int r = 0; r < RQ; r++) begin
                    automatic logic signed [ACC+16:0] t = (q2_p[r] + (ACC+17)'(64'sd1 <<< (SH - 1))) >>> SH;
                    automatic logic signed [OB-1:0] y;
                    if (LAST) y = (t < -256) ? -9'sd256 : (t > 255) ? 9'sd255 : OB'(t);
                    else      y = (t < 0) ? '0 : (t > 255) ? OB'(255) : OB'(t);
                    oreg[(int'(q2_j) * RQ + r) * OB +: OB] <= y;
                end
                if (q2_j == JW'(NJ - 1)) begin out_valid <= 1'b1; rq_last_out <= 1'b0; end
            end
            if (out_fire) out_valid <= 1'b0;
        end
    end
    assign out_data = oreg;
endmodule
