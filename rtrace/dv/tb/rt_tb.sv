// Core testbench: rt_scene + rt_core, driven by a script (+in=), pixels written to files.
// Script lines:
//   C <addr hex> <data hex>                       scene/camera register write (rt_scene cfg)
//   S <keys hex> <nv> <phase> <anim> <maxb> <shad>  frame setup
//   R <file>                                      render one frame, write its pixels (hex RGB444
//                                                 per line, row by row) to <file>
// Output (+out=): "F <clocks> <passes> <writes> <dup>" per frame; "K x y z yaw pitch" camera after setup.
module rt_tb;
    import rt_pkg::*;
    localparam int W = `W, H = `H;
    logic clk = 1'b0;
    always #5 clk = !clk;
    logic rst_n = 1'b0;

    logic        setup = 1'b0, start = 1'b0, cfg_we = 1'b0;
    logic [7:0]  cfg_addr;
    logic [31:0] cfg_d;
    logic [10:0] keys = '0;
    logic [3:0]  nv = '0;
    logic [9:0]  phase = '0;
    logic        anim = 1'b0, shad = 1'b1;
    logic [1:0]  maxb = 2'd2;
    logic        setup_busy, busy, ready, fb_we;
    logic [16:0] fb_addr;
    logic [11:0] fb_d;
    logic [31:0] passes, frame_clk;
    frame_t      fr;
    sph_t        sph [N_SPH];
    logic [9:0]  yaw;
    logic signed [9:0] pitch;

    rt_scene #(.PIXH (`PIXH)) u_scene (.clk, .rst_n, .setup, .setup_busy, .keys, .nv, .phase, .anim, .maxb,
        .shad, .cfg_we, .cfg_addr, .cfg_d, .fr, .sph, .yaw, .pitch);
    rt_core #(.W (W), .H (H), .SPP (`SPP)) u_core (.clk, .rst_n, .fr, .sph, .start, .busy, .ready, .fb_we, .fb_addr, .fb_d,
        .passes, .frame_clk);

    logic [11:0] img [W*H];
    int          nwr, ndup;
    bit          seen [W*H];
    always @(posedge clk) if (fb_we) begin
        if (seen[fb_addr]) ndup++;
        seen[fb_addr] = 1'b1;
        img[fb_addr] = fb_d;
        nwr++;
    end

    integer fi, fo, fp, r;
    string  op, fn;
    int     a, d, k1, k2, k3, k4, k5, k6;
    initial begin
        if (!$value$plusargs("in=%s", fn)) $fatal(1, "no +in=");
        fi = $fopen(fn, "r");
        if (!$value$plusargs("out=%s", fn)) $fatal(1, "no +out=");
        fo = $fopen(fn, "w");
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        wait (ready);
        @(posedge clk);
        while (!$feof(fi)) begin
            r = $fscanf(fi, "%s", op);
            if (r != 1) break;
            case (op)
                "C": begin
                    r = $fscanf(fi, "%h %h", a, d);
                    cfg_addr <= 8'(a); cfg_d <= d; cfg_we <= 1'b1;
                    @(posedge clk);
                    cfg_we <= 1'b0;
                end
                "S": begin
                    r = $fscanf(fi, "%h %d %d %d %d %d", k1, k2, k3, k4, k5, k6);
                    keys <= 11'(k1); nv <= 4'(k2); phase <= 10'(k3); anim <= k4[0]; maxb <= 2'(k5); shad <= k6[0];
                    setup <= 1'b1;
                    @(posedge clk);
                    setup <= 1'b0;
                    @(posedge clk);
                    while (setup_busy) @(posedge clk);
                    $fdisplay(fo, "K %0d %0d %0d %0d %0d", fr.cx, fr.cy, fr.cz, yaw, pitch);
                end
                "R": begin
                    r = $fscanf(fi, "%s", fn);
                    nwr = 0; ndup = 0;
                    for (int i = 0; i < W*H; i++) seen[i] = 1'b0;
                    start <= 1'b1;
                    @(posedge clk);
                    start <= 1'b0;
                    @(posedge clk);
                    while (busy) @(posedge clk);
                    repeat (4) @(posedge clk);
                    fp = $fopen(fn, "w");
                    for (int i = 0; i < W*H; i++) $fdisplay(fp, "%03h", img[i]);
                    $fclose(fp);
                    $fdisplay(fo, "F %0d %0d %0d %0d", frame_clk, passes, nwr, ndup);
                end
                default: $fatal(1, "bad script op %s", op);
            endcase
        end
        $fclose(fo);
        $finish;
    end
endmodule
