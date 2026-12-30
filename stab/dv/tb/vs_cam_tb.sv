// vs_cam (the camera input) behind jpeg_cam, with an OV7670's pins driven from a file of RGB565
// frames: PCLK = 50 MHz / 8 (what ov7670_init sets), two bytes a pixel high first, HREF per line,
// VSYNC high in the blank, bytes changing after PCLK falls (as jpeg_board_tb's camera).
//   +in=<hex>       RGB565 words, frame after frame, 240 x 320 each      +frames=<n>
//   +out=<file>     every pair vs_cam sends: a line 'P pair newf news', then a line of its 960 bytes in hex
//   +cut=<f> +cut_lines=<n>   frame f stops after n lines (VSYNC comes early)
//   +short=<f> +short_line=<l> +short_px=<n>   that line of frame f has only n pixels
//   +off_at=<frame>  run low during that frame's blank and first lines, high again for the next
module vs_cam_tb;
    logic clk = 1'b0, rst_n = 1'b0;
    always #10 clk = !clk;
    logic        pclk = 1'b0, href = 1'b0, vsync = 1'b0;
    logic [7:0]  d = '0;
    logic        run = 1'b1;
    logic        px_valid, px_sof, px_sol;
    logic [15:0] px_data, n_frames;
    logic        xclk;
    jpeg_cam u_cam (.clk, .rst_n, .run, .xclk_on (1'b1), .pclk, .href, .vsync, .d, .xclk,
                    .px_valid, .px_sof, .px_sol, .px_data, .n_frames);
    logic        vin_valid, vin_sop, vin_newf, vin_news;
    logic [7:0]  vin_data;
    logic [6:0]  vin_pair;
    logic [31:0] n_pairs, n_busy;
    vs_cam dut (.clk, .rst_n, .run, .px_valid, .px_sof, .px_sol, .px_data, .vin_valid, .vin_data, .vin_sop,
                .vin_pair, .vin_newf, .vin_news, .n_pairs, .n_busy);

    int nfr = 1, cut = -1, cut_lines = 240, shortf = -1, short_line = 0, short_px = 320, off_at = -1;
    logic [15:0] mem [8 * 76800];      // up to 8 frames
    int fout;
    initial begin
        string fi, fo;
        void'($value$plusargs("frames=%d", nfr));
        void'($value$plusargs("cut=%d", cut));
        void'($value$plusargs("cut_lines=%d", cut_lines));
        void'($value$plusargs("short=%d", shortf));
        void'($value$plusargs("short_line=%d", short_line));
        void'($value$plusargs("short_px=%d", short_px));
        void'($value$plusargs("off_at=%d", off_at));
        if (!$value$plusargs("in=%s", fi)) $fatal(1, "+in");
        $readmemh(fi, mem);
        if (!$value$plusargs("out=%s", fo)) fo = "out.cam";
        fout = $fopen(fo, "wb");
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
    end

    // the camera: VSYNC blank, then the lines
    int pdiv = 0, px_b = 0, ln = -1, blank = 0, fr = 0;
    bit done = 0;
    logic [15:0] cpx;
    always @(posedge clk) if (rst_n && !done) begin
        pdiv <= (pdiv == 7) ? 0 : pdiv + 1;
        if (pdiv == 0) pclk <= 1'b1;
        if (pdiv == 4) begin
            automatic int nlines = (fr == cut) ? cut_lines : 240;
            automatic int npx = (fr == shortf && ln == short_line) ? short_px : 320;
            pclk <= 1'b0;
            if (ln < 0) begin
                blank <= blank + 1;
                vsync <= blank < 64;
                if (blank == 128) begin ln <= 0; px_b <= 0; blank <= 0; end
            end else if (px_b < 2 * npx) begin
                cpx = mem[fr * 76800 + ln * 320 + px_b / 2];
                href <= 1'b1;
                d <= (px_b % 2 == 0) ? cpx[15:8] : cpx[7:0];
                px_b <= px_b + 1;
            end else begin
                href <= 1'b0;
                px_b <= px_b + 1;
                if (px_b >= 2 * npx + 16) begin
                    px_b <= 0;
                    if (ln == nlines - 1) begin
                        ln <= -1; blank <= 0;
                        if (fr == nfr - 1) done <= 1; else fr <= fr + 1;
                    end else ln <= ln + 1;
                end
            end
        end
    end
    // run low from the off_at frame's blank to its line 20
    always @(posedge clk) run <= !(fr == off_at && (ln < 20));

    // the pairs out
    int nb = 0;
    always @(posedge clk) if (rst_n && vin_valid) begin
        if (vin_sop) begin
            if (nb != 0 && nb != 960) $display("ERROR: pair of %0d bytes", nb);
            if (nb != 0) $fwrite(fout, "\n");
            $fwrite(fout, "P %0d %0d %0d\n", vin_pair, vin_newf, vin_news);
            nb = 0;
        end
        $fwrite(fout, "%02x", vin_data);
        nb++;
    end

    initial begin
        wait (done);
        repeat (3000) @(posedge clk);
        $display("END pairs %0d busy %0d cam_frames %0d", n_pairs, n_busy, n_frames);
        $fwrite(fout, "\n");
        $fclose(fout);
        $finish;
    end
endmodule
