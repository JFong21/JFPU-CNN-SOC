// wt_core testbench, driven by a script (+in=), results to +out= and dump files.
//   L <file>              lattice RAM <- $readmemh file (144-bit words), before the first step
//   K <file>              mask RAM <- $readmemh file (one bit per line), before the first step
//   M <addr> <v>          mask write through the port (the solver must be held)
//   P <ju> <om> <parab> <gain>    settings (hex ju/om), taken when the next step starts
//   I                     restart request (held up until reinit_ack)
//   S <n>                 run n steps, then hold
//   D <step> <file>       write the lattice after that step (from the write stream) to file
//   V <step> <file>       write the display words of that step to file
// Output: "C <clocks not held> <steps> <lattice writes> <display writes>" at the end, and
// "A <step>" when a restart request was taken (the step it applies to).
module wt_tb;
    localparam int W = `W, H = `H, N = W * H, AW = $clog2(N);
    logic clk = 1'b0;
    always #5 clk = !clk;
    logic rst_n = 1'b0;
    logic hold = 1'b1, parab = 1'b0, reinit = 1'b0, mw_en = 1'b0, mw_d = 1'b0;
    logic [17:0] ju = '0;
    logic [15:0] om = 16'd16384;
    logic [2:0]  gain = 3'd4;
    logic [AW-1:0] mw_addr = '0;
    logic held, reinit_ack, dw_en;
    logic [AW-1:0] dw_addr;
    logic [16:0]   dw_d;
    logic [31:0]   steps;
    wt_core #(.W (W), .H (H)) dut (.clk, .rst_n, .hold, .held, .ju, .om, .parab, .reinit_req (reinit), .reinit_ack,
        .gain, .mw_en, .mw_addr, .mw_d, .dw_en, .dw_addr, .dw_d, .steps);

    // ---- write streams -> shadows, dumps when a step's last write has happened
    logic [143:0] lsh [N];
    logic [16:0]  dsh [N];
    longint lw = 0, dwc = 0, run_clk = 0;
    int dl_step [$], dv_step [$];
    string dl_file [$], dv_file [$];
    integer fo;
    task automatic dump_l(input string f);
        integer fp = $fopen(f, "w");
        for (int i = 0; i < N; i++) $fwrite(fp, "%036x\n", lsh[i]);
        $fclose(fp);
    endtask
    task automatic dump_d(input string f);
        integer fp = $fopen(f, "w");
        for (int i = 0; i < N; i++) $fwrite(fp, "%05x\n", dsh[i]);
        $fclose(fp);
    endtask
    always @(posedge clk) if (rst_n) begin
        if (!held) run_clk++;
        if (dut.ce && dut.livew) begin
            lsh[{dut.yw, dut.xw}] = dut.lat_wd;
            lw++;
            for (int k = 0; k < dl_step.size(); k++)
                if (lw == longint'(dl_step[k] + 1) * N) dump_l(dl_file[k]);
        end
        if (dw_en) begin
            dsh[dw_addr] = dw_d;
            dwc++;
            for (int k = 0; k < dv_step.size(); k++)
                if (dwc == longint'(dv_step[k] + 1) * N) dump_d(dv_file[k]);
        end
        if (reinit_ack) begin
            reinit <= 1'b0;
            $fwrite(fo, "A %0d\n", steps);
        end
    end

    integer fi, n, a, b, c, d;
    string  op, fn;
    initial begin
        string fin_name, fout_name;
        if (!$value$plusargs("in=%s", fin_name)) $fatal(1, "+in=");
        if (!$value$plusargs("out=%s", fout_name)) $fatal(1, "+out=");
        fi = $fopen(fin_name, "r");
        fo = $fopen(fout_name, "w");
        repeat (3) @(posedge clk);
        rst_n = 1'b1;
        @(posedge clk);
        while (!$feof(fi)) begin
            n = $fscanf(fi, "%s", op);
            if (n != 1) break;
            case (op)
                "L": begin n = $fscanf(fi, "%s", fn); $readmemh(fn, dut.u_lat.mem); end
                "K": begin n = $fscanf(fi, "%s", fn); $readmemh(fn, dut.u_msk.mem); end
                "M": begin
                    n = $fscanf(fi, "%h %h", a, b);
                    if (!held) $fatal(1, "mask write while running");
                    @(negedge clk); mw_en = 1'b1; mw_addr = AW'(a); mw_d = b[0];
                    @(negedge clk); mw_en = 1'b0;
                end
                "P": begin
                    n = $fscanf(fi, "%h %h %h %h", a, b, c, d);
                    @(negedge clk); ju = 18'(a); om = 16'(b); parab = c[0]; gain = 3'(d);
                end
                "I": begin @(negedge clk); reinit = 1'b1; end
                "S": begin
                    longint target;
                    n = $fscanf(fi, "%d", a);
                    target = longint'(steps) + a;
                    @(negedge clk); hold = 1'b0;
                    while (held) @(negedge clk);
                    while (longint'(steps) < target - 1) @(negedge clk);
                    hold = 1'b1;
                    while (!held) @(negedge clk);
                    if (longint'(steps) != target) $fatal(1, "stopped at step %0d, not %0d", steps, target);
                end
                "D": begin n = $fscanf(fi, "%d %s", a, fn); dl_step.push_back(a); dl_file.push_back(fn); end
                "V": begin n = $fscanf(fi, "%d %s", a, fn); dv_step.push_back(a); dv_file.push_back(fn); end
                default: $fatal(1, "bad op %s", op);
            endcase
        end
        $fwrite(fo, "C %0d %0d %0d %0d\n", run_clk, steps, lw, dwc);
        $fclose(fo);
        $finish;
    end
endmodule
