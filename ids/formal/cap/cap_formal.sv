// formal/cap: the capture ring (rtl/ids_cap.sv) never writes over a frame the parser still owns,
// and its descriptors always describe exactly the bytes it keeps, end to end (k-induction).
// The RMII side is any sequence rmii_rx can make: sof, bytes at any offsets, eof (a good FCS
// only with 64..1522 bytes); the parser pops whenever it likes.
module cap_formal #(
    parameter int RL = 11,
    parameter int DL = 2
)(
    input logic          clk,
    input logic          sof, bv, eof, fcs_ok,
    input logic [7:0]    bd,
    input logic [10:0]   bn, len,
    input logic          ren,
    input logic [RL-1:0] raddr,
    input logic          pop
);
    localparam int N = 1 << DL;
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;
    logic [47:0] my_mac = 48'h02_4A_46_50_00_0A;

    logic          d_v;
    logic [RL-1:0] d_start;
    logic [10:0]   d_len;
    logic [31:0]   d_fno, n_frames, n_drop, n_bad;
    logic [7:0]    rdata;
    ids_cap #(.RL (RL), .DL (DL)) dut (
        .clk, .rst_n, .my_mac, .sof, .bv, .bd, .bn, .eof, .fcs_ok, .len, .ren, .raddr, .rdata,
        .d_v, .d_start, .d_len, .d_fno, .d_pop (pop && d_v), .n_frames, .n_drop, .n_bad
    );

    // the environment: rmii_rx's framing
    logic in_frame = 1'b0;
    always_ff @(posedge clk) if (!rst_n) in_frame <= 1'b0; else if (sof) in_frame <= 1'b1; else if (eof) in_frame <= 1'b0;
    always_comb begin
        assume (!(sof && (bv || eof)) && !(bv && eof));
        if (!rst_n) assume (!sof && !bv && !eof);
        if (in_frame) assume (!sof); else assume (!bv && !eof);
        if (eof && fcs_ok) assume (len >= 11'd64 && len <= 11'd1522);
    end

    logic [31:0] tot;
    logic [RL:0] used;
    assign used = (RL+1)'(dut.used);
    always_comb if (rst_n) begin
        // nothing written over kept bytes: the write lands at used + bn bytes past rp
        if (bv && dut.acc && bn < 11'd1522) p_nowrap: assert (32'(dut.used) + 32'(bn) < 32'(1 << RL));
        if (in_frame && dut.acc) p_room: assert (32'(dut.used) + 32'd1522 <= 32'(1 << RL) && dut.cnt < (DL+1)'(N));
        p_cnt: assert (dut.cnt <= (DL+1)'(N));
        if (!in_frame) p_acc: assert (!dut.acc);
        p_wi: assert (dut.wi == dut.ri + DL'(dut.cnt));
        if (dut.cnt == '0) p_empty: assert (dut.fs == dut.rp);
        else               p_head:  assert (d_start == dut.rp);
        // the descriptors, oldest first, tile [rp, fs), and their lengths add up to what is kept
        tot = '0;
        for (int k = 0; k < N; k++) begin
            automatic logic [DL-1:0] i = dut.ri + DL'(k);
            automatic logic [RL+11+32-1:0] e = dut.dq[i], e2 = dut.dq[DL'(i + 1'b1)];
            automatic logic [RL-1:0] st = e[RL+43-1:43], st2 = e2[RL+43-1:43];
            automatic logic [10:0] ln = e[42:32];
            if ((DL+1)'(k) < dut.cnt) begin
                tot = tot + 32'(ln);
                assert (ln >= 11'd60 && ln <= 11'd1518);
                if ((DL+1)'(k + 1) < dut.cnt) assert (st + RL'(ln) == st2);
                else                          assert (st + RL'(ln) == dut.fs);
            end
        end
        p_sum: assert (32'(used) == tot);
    end
    always_comb if (rst_n) cover (dut.cnt == (DL+1)'(N) && !dut.acc && in_frame);
endmodule
