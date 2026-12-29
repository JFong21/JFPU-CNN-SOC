// Unit testbench for the arithmetic blocks: rt_isqrt (32-bit) and rt_div (40 / 18 -> 19 bits).
// +in= file of lines "Q <x hex>" or "D <num hex> <den hex>", one per clock into the pipelines;
// +out= gets "Q <x> <root>" and "D <num> <den> <quotient>" as the results come out (hex).
module rt_unit_tb;
    logic clk = 1'b0;
    always #5 clk = !clk;
    logic [31:0] qx = '0;
    logic [15:0] qr;
    logic [39:0] dn = '0;
    logic [17:0] dd = 18'd1;
    logic [18:0] dq;
    rt_isqrt #(16) u_sq (.clk, .x (qx), .r (qr));
    rt_div #(40, 18, 19) u_dv (.clk, .num (dn), .den (dd), .q (dq));

    logic [31:0] qh [16];
    logic [39:0] nh [19];
    logic [17:0] dh [19];
    logic        qv [16], dv [19];
    integer fi, fo, r;
    string  op, fn;
    logic [63:0] a, b;
    initial begin
        for (int i = 0; i < 16; i++) qv[i] = 1'b0;
        for (int i = 0; i < 19; i++) dv[i] = 1'b0;
        if (!$value$plusargs("in=%s", fn)) $fatal(1, "no +in=");
        fi = $fopen(fn, "r");
        if (!$value$plusargs("out=%s", fn)) $fatal(1, "no +out=");
        fo = $fopen(fn, "w");
        forever begin
            logic iq, id;
            iq = 1'b0; id = 1'b0;
            if (!$feof(fi)) begin
                r = $fscanf(fi, "%s", op);
                if (r == 1 && op == "Q") begin r = $fscanf(fi, "%h", a); qx = 32'(a); iq = 1'b1; end
                if (r == 1 && op == "D") begin r = $fscanf(fi, "%h %h", a, b); dn = 40'(a); dd = 18'(b); id = 1'b1; end
            end
            @(posedge clk);
            // results leaving the pipelines this clock belong to the inputs N clocks ago
            for (int i = 15; i > 0; i--) begin qh[i] = qh[i-1]; qv[i] = qv[i-1]; end
            qh[0] = qx; qv[0] = iq;
            for (int i = 18; i > 0; i--) begin nh[i] = nh[i-1]; dh[i] = dh[i-1]; dv[i] = dv[i-1]; end
            nh[0] = dn; dh[0] = dd; dv[0] = id;
            #1;
            if (qv[15]) $fdisplay(fo, "Q %h %h", qh[15], qr);
            if (dv[18]) $fdisplay(fo, "D %h %h %h", nh[18], dh[18], dq);
            if ($feof(fi) && !qv[15] && !dv[18]) begin
                logic any;
                any = 1'b0;
                for (int i = 0; i < 16; i++) any |= qv[i];
                for (int i = 0; i < 19; i++) any |= dv[i];
                if (!any) begin $fclose(fo); $finish; end
            end
        end
    end
endmodule
