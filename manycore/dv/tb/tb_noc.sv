// Random-traffic test of the mesh (noc_mesh) with a scoreboard (manycore/dv/test_noc.py).
//
// Every node sends random packets (destination by PATTERN, 0-MAXLEN payload words) for
// CYCLES clocks, then stops; the test then waits for the network to empty. Every ejection port
// checks, flit by flit, that each packet:
//   - arrived at the node its header names, and its len field matches the flits that came,
//   - came whole and alone (no flit of another packet in between), last = 1 only on its end,
//   - carries exactly the payload its source sent (word 0 = source and sequence number, the
//     rest a hash of them), and
//   - is the next one from that source to this node (in order, none lost, none twice).
// At the end every packet sent must have arrived within DRAIN clocks of the last one sent:
// the network didn't lock up. Ejection ports are ready with probability EJ_PCT %, injection
// offers a packet with probability INJ_PCT % a cycle, and with GAPS a source may pause
// between the flits of a packet (the network interfaces never do; the routers must cope).
//
// PATTERN: 0 uniform random, 1 transpose (x,y)->(y,x), 2 hotspot (half to node 0),
//          3 bit complement, 4 nearest neighbour, 5 everyone to one random node per burst
module tb_noc import noc_pkg::*; #(
    parameter int W       = 4,
    parameter int H       = 4,
    parameter int DEPTH   = 2,
    parameter int SEED    = 1,
    parameter int PATTERN = 0,
    parameter int MAXLEN  = 8,
    parameter int INJ_PCT = 30,
    parameter int EJ_PCT  = 80,
    parameter int GAPS    = 0,
    parameter int CYCLES  = 20000,
    parameter int DRAIN   = 20000
);
    localparam int NT = W*H;
    logic clk = 0, rst_n = 0;
    always #5 clk = !clk;

    logic  [NT-1:0] inj_valid, inj_ready, ej_valid, ej_ready;
    flit_t [NT-1:0] inj_flit, ej_flit;

    noc_mesh #(.W(W), .H(H), .DEPTH(DEPTH)) dut (.*);

    function automatic logic [31:0] hash(input logic [31:0] a, input int i);
        logic [31:0] h = a ^ (32'h9E37_79B9 * (i + 1));
        h = h ^ (h >> 15); h = h * 32'h2C1B_3C6D; h = h ^ (h >> 12);
        return h;
    endfunction

    // ---- sources --------------------------------------------------------------------------
    int unsigned sent [NT][NT];          // packets src -> dst
    int unsigned got  [NT][NT];
    longint unsigned n_sent = 0, n_got = 0, flits_got = 0;
    int   last_send = 0;
    int   cyc = 0;
    logic stop = 0;
    int   burst_dst = 0;

    function automatic int pick_dst(input int s);
        int x = s % W, y = s / W, d;
        case (PATTERN)
            1: d = (x < H && y < W) ? x * W + y : s;                  // transpose
            2: d = ($urandom % 2) ? 0 : $urandom % NT;               // hotspot
            3: d = (W-1-x) + (H-1-y) * W;                            // bit complement
            4: begin                                                 // a neighbour
                   int dir = $urandom % 4;
                   int nx = x + (dir == 0) - (dir == 1), ny = y + (dir == 2) - (dir == 3);
                   d = (nx >= 0 && nx < W && ny >= 0 && ny < H) ? ny * W + nx : s;
               end
            5: d = burst_dst;
            default: d = $urandom % NT;
        endcase
        return d;
    endfunction

    always_ff @(posedge clk) if (PATTERN == 5 && cyc % 500 == 0) burst_dst <= $urandom % NT;

    for (genvar s = 0; s < NT; s++) begin : g_src
        int len, cur;                    // payload words; the flit on offer (0 = header)
        logic [31:0] hdr, w0;
        logic busy = 0;
        function automatic flit_t flit(input int i);
            return {i == len, i == 0 ? hdr : i == 1 ? w0 : hash(w0, i)};
        endfunction
        always_ff @(posedge clk) begin
            if (!rst_n) begin
                inj_valid[s] <= 0; inj_flit[s] <= '0;
            end else begin
                if (inj_valid[s] && inj_ready[s]) begin
                    if (cur == len) begin                // the packet's last flit went
                        busy <= 0;
                        inj_valid[s] <= 0;
                    end else begin
                        cur <= cur + 1;
                        if (GAPS && $urandom % 4 == 0) inj_valid[s] <= 0;     // pause
                        else inj_flit[s] <= flit(cur + 1);
                    end
                end else if (busy && !inj_valid[s]) begin // go on after a pause
                    inj_valid[s] <= 1;
                    inj_flit[s] <= flit(cur);
                end
                if (!busy && !stop && $urandom % 100 < INJ_PCT) begin
                    automatic int d = pick_dst(s);
                    automatic int l = $urandom % (MAXLEN + 1);
                    automatic logic [31:0] h = {4'(d % W), 4'(d / W), 4'(s % W), 4'(s / W), 8'(l), 8'($urandom)};
                    w0  <= {8'(s), 24'(sent[s][d])};
                    sent[s][d]++;
                    n_sent++;
                    last_send <= cyc;
                    busy <= 1;
                    len <= l; cur <= 0; hdr <= h;
                    inj_valid[s] <= 1;
                    inj_flit[s] <= {l == 0, h};
                end
            end
        end
    end

    // ---- sinks + scoreboard ---------------------------------------------------------------
    for (genvar d = 0; d < NT; d++) begin : g_sink
        int left, src, idx;
        logic in_pkt = 0;
        logic [31:0] w0;
        always_ff @(posedge clk) begin
            ej_ready[d] <= ($urandom % 100) < EJ_PCT;
            if (rst_n && ej_valid[d] && ej_ready[d]) begin
                automatic logic [31:0] v = ej_flit[d][31:0];
                automatic logic last = ej_flit[d][32];
                flits_got++;
                if (!in_pkt) begin
                    // a header
                    if (v[31:28] != 4'(d % W) || v[27:24] != 4'(d / W))
                        $fatal(1, "node %0d: header for (%0d,%0d)", d, v[31:28], v[27:24]);
                    src = int'(v[19:16]) * W + int'(v[23:20]);
                    left = int'(v[15:8]);
                    idx = 0;
                    if (last != (left == 0)) $fatal(1, "node %0d: header last=%0d len=%0d", d, last, left);
                    if (left == 0) begin
                        got[src][d]++; n_got++;
                    end else in_pkt <= 1;
                end else begin
                    idx = idx + 1;
                    if (idx == 1) begin
                        w0 = v;
                        if (int'(v[31:24]) != src) $fatal(1, "node %0d: flit of source %0d inside a packet from %0d", d, v[31:24], src);
                        if (v[23:0] != 24'(got[src][d]))
                            $fatal(1, "node %0d: packet %0d from %0d, expected %0d", d, v[23:0], src, got[src][d]);
                    end else if (v != hash(w0, idx))
                        $fatal(1, "node %0d: word %0d of packet %0d from %0d is %h", d, idx, w0[23:0], src, v);
                    left = left - 1;
                    if (last != (left == 0)) $fatal(1, "node %0d: last=%0d with %0d words to go", d, last, left);
                    if (left == 0) begin
                        in_pkt <= 0; got[src][d]++; n_got++;
                    end
                end
            end
        end
    end

    initial begin
        void'($urandom(SEED));
        repeat (5) @(posedge clk);
        rst_n = 1;
        while (cyc < CYCLES) begin @(posedge clk); cyc++; end
        stop = 1;
        while (n_got != n_sent && cyc < CYCLES + DRAIN) begin @(posedge clk); cyc++; end
        if (n_got != n_sent) begin
            for (int s = 0; s < NT; s++)
                for (int d = 0; d < NT; d++)
                    if (sent[s][d] != got[s][d]) $display("  %0d -> %0d: sent %0d got %0d", s, d, sent[s][d], got[s][d]);
            $fatal(1, "network stuck: %0d of %0d packets arrived, %0d clocks after the last was sent",
                   n_got, n_sent, cyc - last_send);
        end
        repeat (20) @(posedge clk);
        if (|ej_valid) $fatal(1, "a flit appeared after every packet had arrived");
        $display("PASS packets=%0d flits=%0d cycles=%0d drained=%0d", n_sent, flits_got, cyc, cyc - last_send);
        $finish;
    end
endmodule
