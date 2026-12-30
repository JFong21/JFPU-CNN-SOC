// Unit checks of wt_prims: wt_delay at several lengths with a random clock enable (against a
// queue of the enabled inputs), wt_isqrt on every 16-bit input (r^2 <= a < (r+1)^2, with the
// tag beside it). Prints "UNIT <name> <checked> <errors>" lines.
module wt_unit_tb;
    logic clk = 1'b0;
    always #5 clk = !clk;
    logic ce = 1'b0;
    logic [11:0] din = '0;
    localparam int NK = 6;
    localparam int KS [NK] = '{3, 4, 5, 17, 254, 255};
    logic [11:0] dout [NK];
    for (genvar g = 0; g < NK; g++) begin : g_d
        wt_delay #(.WD (12), .K (KS[g])) u (.clk, .ce, .din, .dout (dout[g]));
    end
    logic [15:0] a = '0;
    logic [7:0]  r;
    logic [15:0] tag;
    logic        sce = 1'b0;
    wt_isqrt #(.TW (16)) u_sq (.clk, .ce (sce), .a, .ti (a), .r, .to (tag));

    logic [11:0] hist [$];
    int nchk [NK], nerr [NK];
    int qchk = 0, qerr = 0;
    initial begin
        for (int g = 0; g < NK; g++) begin nchk[g] = 0; nerr[g] = 0; end
        for (int t = 0; t < 4000; t++) begin
            @(negedge clk);
            ce  = ($urandom % 4) != 0;
            din = 12'($urandom);
            @(posedge clk);
            if (ce) hist.push_front(din);
            #1;
            for (int g = 0; g < NK; g++)
                if (hist.size() >= KS[g]) begin
                    nchk[g]++;
                    if (dout[g] !== hist[KS[g] - 1]) nerr[g]++;
                end
        end
        for (int g = 0; g < NK; g++) $display("UNIT delay%0d %0d %0d", KS[g], nchk[g], nerr[g]);
        // square root: every input, with stalls; the result is out after the 8th enabled clock that follows the input
        for (int i = 0; i < 65536 + 8; ) begin
            @(negedge clk);
            sce = ($urandom % 3) != 0;
            if (sce) a = 16'(i);
            @(posedge clk);
            #1;
            if (sce) begin
                if (i >= 8) begin
                    qchk++;
                    if (tag != 16'(i - 8) || 32'(r) * r > tag || (32'(r) + 1) * (32'(r) + 1) <= tag) qerr++;
                end
                i++;
            end
        end
        $display("UNIT isqrt %0d %0d", qchk, qerr);
        $finish;
    end
endmodule
