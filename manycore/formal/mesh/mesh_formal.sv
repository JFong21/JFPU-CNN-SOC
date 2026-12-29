// Formal harness for a whole small mesh (manycore/formal/mesh/mesh.sby, docs/learn/66).
// No router-level reasoning: the real noc_mesh, every link and buffer, checked end to end.
//
// Each node's network interface is replaced by a free source that only keeps the rules the
// real one (noc_ni) keeps:
//   S1 valid/ready on the injection link
//   S2 headers name a node of the mesh
//   S3 a packet goes in without gaps (noc_ni sends only whole packets it already holds), at
//      most L flits
//   S4 marking: a body flit carries its source's number in bits 31:28 (a header already has it
//      in sx, sy). The routers never look at body data (data independence)
//   S5 (live) every ejection port is ready at least once in any R cycles: the tiles keep
//      reading. This is the one assumption the chip's software has to keep (guide 66)
// One flit, chosen by the free input `pick` (so: any flit at all), is followed through:
//   M1 every packet comes out at the node its header names, whole and alone (the body flits
//      after a header carry that header's source)
//   M2 the chosen flit comes out exactly where its packet was going, unchanged, after exactly
//      the flits its source sent the same node before it: nothing lost, doubled, reordered
//      or corrupted on the way
//   M3 (live) it comes out less than BL cycles after it went in, and no source waits BI
//      cycles or more to put a flit in: the network can't deadlock, livelock or starve anyone
module mesh_formal import noc_pkg::*; #(
    parameter int W = 2, H = 2,
    parameter bit LIVE = 0,
    parameter int L  = 3,
    parameter int R  = 2,
    parameter int BL = 64,
    parameter int BI = 64
)(
    input logic             clk,
    input logic [W*H-1:0]   inj_valid,
    input flit_t [W*H-1:0]  inj_flit,
    input logic [W*H-1:0]   ej_ready,
    input logic             pick
);
    localparam int NT = W*H;
    localparam int NB = (NT > 1) ? $clog2(NT) : 1;

    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;

    logic  [NT-1:0] inj_ready, ej_valid;
    flit_t [NT-1:0] ej_flit;
    noc_mesh #(.W(W), .H(H), .DEPTH(2)) dut (.clk, .rst_n, .inj_valid, .inj_ready, .inj_flit,
                                            .ej_valid, .ej_ready, .ej_flit);

    function automatic int node(input logic [3:0] x, input logic [3:0] y);
        return int'(y) * W + int'(x);
    endfunction

    // ---- sources --------------------------------------------------------------------------
    logic [NT-1:0] s_mid;
    logic [3:0]    s_len [NT];
    logic [NB-1:0] s_dst [NT];           // where the packet going in goes
    logic [NT-1:0] acc;
    assign acc = inj_valid & inj_ready;

    always_ff @(posedge clk)
        if (!rst_n)
            for (int s = 0; s < NT; s++) begin s_mid[s] <= 0; s_len[s] <= 0; s_dst[s] <= 0; end
        else
            for (int s = 0; s < NT; s++)
                if (acc[s]) begin
                    s_mid[s] <= !inj_flit[s][32];
                    s_len[s] <= inj_flit[s][32] ? 4'd0 : s_len[s] + 4'd1;
                    if (!s_mid[s]) s_dst[s] <= NB'(node(inj_flit[s][31:28], inj_flit[s][27:24]));
                end

    always_comb
        for (int s = 0; s < NT; s++) begin
            if (!rst_n) assume (!inj_valid[s]);
            if (inj_valid[s]) begin
                if (!s_mid[s]) begin
                    assume (int'(inj_flit[s][31:28]) < W && int'(inj_flit[s][27:24]) < H);   // S2
                    assume (node(inj_flit[s][23:20], inj_flit[s][19:16]) == s);              // sx, sy
                end else
                    assume (int'(inj_flit[s][31:28]) == s);                                 // S4
            end
            if (rst_n && s_mid[s]) assume (inj_valid[s]);                                   // S3
            if (inj_valid[s] && s_len[s] == 4'(L - 1)) assume (inj_flit[s][32]);
        end
    always_ff @(posedge clk)                                                                 // S1
        if (rst_n && $past(rst_n))
            for (int s = 0; s < NT; s++)
                if ($past(inj_valid[s] && !inj_ready[s])) begin
                    assume (inj_valid[s]);
                    assume (inj_flit[s] == $past(inj_flit[s]));
                end
    logic [3:0] e_wait [NT];                                                                 // S5
    always_ff @(posedge clk)
        for (int d = 0; d < NT; d++) e_wait[d] <= (!rst_n || ej_ready[d]) ? 4'd0 : e_wait[d] + 4'd1;
    always_comb
        if (LIVE) for (int d = 0; d < NT; d++) assume (e_wait[d] < 4'(R));

    // ---- sinks: M1 ----------------------------------------------------------------------
    logic [NT-1:0] d_mid;
    logic [NB-1:0] d_src [NT];
    logic [NT-1:0] ej;
    assign ej = ej_valid & ej_ready;
    always_ff @(posedge clk)
        if (!rst_n)
            for (int d = 0; d < NT; d++) begin d_mid[d] <= 0; d_src[d] <= 0; end
        else
            for (int d = 0; d < NT; d++)
                if (ej[d]) begin
                    d_mid[d] <= !ej_flit[d][32];
                    if (!d_mid[d]) d_src[d] <= NB'(node(ej_flit[d][23:20], ej_flit[d][19:16]));
                end
    // the source of the flit coming out at d
    function automatic int ej_src(input int d);
        return d_mid[d] ? int'(ej_flit[d][31:28]) : node(ej_flit[d][23:20], ej_flit[d][19:16]);
    endfunction
    always_comb
        if (rst_n)
            for (int d = 0; d < NT; d++)
                if (ej_valid[d]) begin
                    if (!d_mid[d]) assert (node(ej_flit[d][31:28], ej_flit[d][27:24]) == d);
                    else           assert (int'(ej_flit[d][31:28]) == int'(d_src[d]));
                    assert (ej_src(d) < NT);
                end

    // ---- M2: the chosen flit ------------------------------------------------------------
    // flits per (source, destination) pair, in and out
    logic [5:0] n_in  [NT][NT];
    logic [5:0] n_out [NT][NT];
    logic       t_on, t_done;            // a flit is chosen; it came out
    logic [NB-1:0] t_s, t_d;
    logic [5:0] t_k;                     // it is flit number t_k from t_s to t_d
    flit_t      t_f;
    logic [7:0] t_age;

    always_ff @(posedge clk)
        if (!rst_n) begin
            for (int s = 0; s < NT; s++) for (int d = 0; d < NT; d++) begin n_in[s][d] <= 0; n_out[s][d] <= 0; end
            t_on <= 0; t_done <= 0; t_s <= 0; t_d <= 0; t_k <= 0; t_f <= '0; t_age <= 0;
        end else begin
            for (int s = 0; s < NT; s++)
                if (acc[s]) begin
                    automatic int d = s_mid[s] ? int'(s_dst[s])
                                               : node(inj_flit[s][31:28], inj_flit[s][27:24]);
                    n_in[s][d] <= n_in[s][d] + 6'd1;
                    if (pick && !t_on) begin
                        t_on <= 1; t_s <= NB'(s); t_d <= NB'(d); t_k <= n_in[s][d]; t_f <= inj_flit[s];
                    end
                end
            for (int d = 0; d < NT; d++)
                if (ej[d]) begin
                    automatic int s = ej_src(d);
                    n_out[s][d] <= n_out[s][d] + 6'd1;
                    if (t_on && !t_done && s == int'(t_s) && d == int'(t_d) && n_out[s][d] == t_k)
                        t_done <= 1;
                end
            if (t_on && !t_done) t_age <= t_age + 8'd1;
        end
    // only one flit a cycle may be picked (several sources can put flits in at once)
    always_comb if (rst_n && pick) assume ($onehot0(acc));

    always_comb
        if (rst_n && t_on && !t_done)
            for (int d = 0; d < NT; d++)
                if (ej[d] && ej_src(d) == int'(t_s) && n_out[t_s][d] == t_k && d == int'(t_d))
                    assert (ej_flit[d] == t_f);

    // ---- M3 -------------------------------------------------------------------------------
    logic [7:0] i_wait [NT];
    always_ff @(posedge clk)
        for (int s = 0; s < NT; s++)
            i_wait[s] <= (!rst_n || !inj_valid[s] || inj_ready[s]) ? 8'd0 : i_wait[s] + 8'd1;
    always_comb
        if (LIVE && rst_n) begin
            assert (int'(t_age) < BL);
            for (int s = 0; s < NT; s++) assert (int'(i_wait[s]) < BI);
        end

    // covers: a chosen flit makes it through; everyone sends at once
    always_comb
        if (rst_n) begin
            cover (t_done && t_f[32] == 0 && t_s != t_d);
            cover (&acc && &ej);
        end
endmodule
