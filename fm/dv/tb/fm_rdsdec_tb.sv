// fm_rdsdec alone: groups from groups.txt (hex: A B C D statuses C'), the decoder's state after each
// into dec.txt (test_rdsdec.py compares it with fm_model.RdsDecoder group by group).
module fm_rdsdec_tb;
    logic clk = 1'b0, rst_n = 1'b0, clr = 1'b0, gv = 1'b0, gcp = 1'b0;
    logic [63:0] gd = '0;
    logic [7:0]  gs = '0;
    logic        pi_v, tp, ta, ct_v;
    logic [15:0] pi;
    logic [4:0]  pty, ct_h;
    logic [16:0] ct_mjd;
    logic [5:0]  ct_m;
    logic signed [5:0] ct_off;
    logic [7:0]  ps_c, rt_c;
    fm_rdsdec dut (.clk, .rst_n, .clr, .gv, .gd, .gs, .gcp, .pi_v, .pi, .pty, .tp, .ta, .ct_v, .ct_mjd, .ct_h, .ct_m,
                   .ct_off, .ps_a (3'd0), .ps_c, .rt_a (6'd0), .rt_c);
    always #5 clk = !clk;
    initial begin
        int fi, fo, n;
        logic [15:0] a, b, c, d;
        logic [7:0] s;
        logic cp;
        fi = $fopen("groups.txt", "r");
        fo = $fopen("dec.txt", "w");
        repeat (3) @(posedge clk);
        rst_n = 1'b1;
        while ($fscanf(fi, "%h %h %h %h %h %h", a, b, c, d, s, cp) == 6) begin
            @(negedge clk); gv = 1'b1; gd = {a, b, c, d}; gs = s; gcp = cp;
            @(negedge clk); gv = 1'b0;
            $fwrite(fo, "%0d %0d %0d %0d %0d %0d %0d %0d %0d %0d", pi_v, pi, pty, tp, ta, ct_v, ct_mjd, ct_h, ct_m, ct_off);
            for (int k = 0; k < 8; k++) $fwrite(fo, " %0d", dut.ps[k]);
            for (int k = 0; k < 64; k++) $fwrite(fo, " %0d", dut.rt[k]);
            $fwrite(fo, "\n");
        end
        $fclose(fo);
        $finish;
    end
endmodule
