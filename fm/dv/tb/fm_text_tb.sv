// fm_text alone: the raw state from +in (lines "name value", fm_screen.SRC's names; several states
// separated by "end" lines); after each, two passes later, every slot (72..255) is printed:
// "L <state> <slot> <char>".
module fm_text_tb;
    logic clk = 0, rst_n = 0;
    always #10 clk = !clk;
    logic [19:0] centre; logic signed [11:0] tune; logic [4:0] vol; logic pi_v; logic [15:0] pi; logic [4:0] pty;
    logic tp, ta, ct_v; logic [4:0] ct_h; logic [5:0] ct_m; logic signed [5:0] ct_off; logic [16:0] ct_mjd;
    logic [32:0] q_pw; logic [23:0] q_m1; logic [41:0] q_var; logic signed [11:0] p_snr; logic stereo;
    logic [4:0] blend; logic [16:0] rds_q; logic sync; logic [15:0] n_sync;
    logic [31:0] n_grp, n_dgram, n_lost, n_resync, n_asent, n_adrop, n_gdrop;
    logic signed [34:0] as_step; logic [15:0] as_fill, as_under, as_resync; logic as_run;
    logic [1:0] mode, deemph; logic [2:0] maxb;
    logic [7:0] rd_a = 0, rd_d; logic pass;
    fm_text dut (.*);
    string fn, name;
    longint v;
    int f, k, ns = 0;
    initial begin
        if (!$value$plusargs("in=%s", fn)) $fatal(1, "+in");
        f = $fopen(fn, "r");
        repeat (3) @(posedge clk);
        rst_n = 1;
        while ($fscanf(f, "%s %d", name, v) == 2) begin
            case (name)
                "centre": centre = 20'(v); "tune": tune = 12'(v); "vol": vol = 5'(v); "pi_v": pi_v = 1'(v);
                "pi": pi = 16'(v); "pty": pty = 5'(v); "tp": tp = 1'(v); "ta": ta = 1'(v); "ct_v": ct_v = 1'(v);
                "ct_h": ct_h = 5'(v); "ct_m": ct_m = 6'(v); "ct_off": ct_off = 6'(v); "ct_mjd": ct_mjd = 17'(v);
                "q_pw": q_pw = 33'(v); "q_m1": q_m1 = 24'(v); "q_var": q_var = 42'(v); "p_snr": p_snr = 12'(v);
                "stereo": stereo = 1'(v); "blend": blend = 5'(v); "rds_q": rds_q = 17'(v); "sync": sync = 1'(v);
                "n_sync": n_sync = 16'(v); "n_grp": n_grp = 32'(v); "n_dgram": n_dgram = 32'(v); "n_lost": n_lost = 32'(v);
                "n_resync": n_resync = 32'(v); "n_asent": n_asent = 32'(v); "n_adrop": n_adrop = 32'(v);
                "n_gdrop": n_gdrop = 32'(v); "as_step": as_step = 35'(v); "as_fill": as_fill = 16'(v);
                "as_under": as_under = 16'(v); "as_resync": as_resync = 16'(v); "as_run": as_run = 1'(v);
                "mode": mode = 2'(v); "deemph": deemph = 2'(v); "maxb": maxb = 3'(v);
                "end": begin
                    k = 0;
                    while (k < 2) begin @(posedge clk); if (pass) k++; end
                    for (int s = 72; s < 256; s++) $display("L %0d %0d %0d", ns, s, dut.slot_ram[s]);
                    ns++;
                end
                default: $fatal(1, "unknown %s", name);
            endcase
        end
        $finish;
    end
endmodule
