// Testbench for the keyword spotter's feature engine (default) or the whole front end from the
// mic pin (+define+IO: kws_io, driven through its bus port). dv/test_kws.py writes the stimulus,
// runs this and checks the logs against model/kwsmodel.py bit for bit.
//
// Engine: +samples=<file>  one hex 16-bit sample per line, one every +period=<n> clocks
//         +en_off=<n> +en_on=<n>: drop en after n samples, raise it again m clocks later
// IO:     +pdm=<file>      one hex digit per PDM clock: bit 0 = the line while the mic clock is
//                          high, bit 1 = while it's low.  +ctrl=<hex> CTRL value written at start
// Logs:   feat.txt ("frame band value" per feature byte written), status.txt, and in IO mode
//         ram.txt (the whole feature RAM read over the bus at the end, one word per line),
//         regs.txt (ID CTRL FRAMES STATUS SAMPLES read over the bus), audio.txt (+kws_samples)
`timescale 1ns/1ps
module kws_tb;
    parameter COEF_INIT = "fir_coef.hex";
    parameter HANN_INIT = "sp_hann.hex";
    parameter TW_INIT   = "sp_twiddle.hex";
    parameter MEL_INIT  = "kws_mel.hex";

    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;

    task automatic tick();
        @(posedge clk);
        #1;
    endtask

    localparam int MAXS = 1 << 23;
    logic [15:0] smem [MAXS];
    int nst = 0, period = 40;
    string out_dir;
    int f_feat;

    logic        o_we;
    logic [31:0] o_frame, frames;
    logic [4:0]  o_band, level;
    logic [7:0]  o_val, ovr;

`ifdef IO
    logic        stb = 1'b0, we = 1'b0, ack;
    logic [31:0] adr = '0, dat_w = '0, dat_r;
    logic        m_clk, m_data = 1'b0;
    kws_io #(.COEF_INIT (COEF_INIT), .HANN_INIT (HANN_INIT), .TW_INIT (TW_INIT),
             .MEL_INIT (MEL_INIT)) dut (
        .clk, .rst_n, .stb, .we, .adr, .dat_w, .sel (4'hF), .ack, .dat_r,
        .pdm_clk (m_clk), .pdm_dat (m_data));
    assign o_we = dut.o_we; assign o_frame = dut.o_frame; assign o_band = dut.o_band;
    assign o_val = dut.o_val; assign frames = dut.frames; assign ovr = dut.overruns;

    task automatic bus(input logic w, input logic [31:0] a, input logic [31:0] d,
                       output logic [31:0] q);
        stb = 1'b1; we = w; adr = a; dat_w = d;
        tick();
        stb = 1'b0; we = 1'b0;
        assert (ack) else $fatal(1, "no ack");
        q = dat_r;
        tick();
        assert (!ack) else $fatal(1, "ack held");
    endtask
`else
    logic               en = 1'b1;
    logic               s_v = 1'b0;
    logic signed [15:0] s_x = '0;
    kws_engine #(.HANN_INIT (HANN_INIT), .TW_INIT (TW_INIT), .MEL_INIT (MEL_INIT)) dut (
        .clk, .rst_n, .en, .s_v, .s_x, .out_we (o_we), .out_frame (o_frame), .out_band (o_band),
        .out_val (o_val), .frames, .overruns (ovr), .level);
`endif

    always @(posedge clk) if (o_we) $fwrite(f_feat, "%0d %0d %0d\n", o_frame, o_band, o_val);

    initial begin
        string fn;
        if (!$value$plusargs("out=%s", out_dir)) out_dir = ".";
        if (!$value$plusargs("period=%d", period)) period = 40;
`ifdef IO
        if (!$value$plusargs("pdm=%s", fn)) $fatal(1, "+pdm= missing");
        $readmemh(fn, smem);
`else
        if (!$value$plusargs("samples=%s", fn)) $fatal(1, "+samples= missing");
        $readmemh(fn, smem);
`endif
        begin
            int fd, r;
            string line;
            fd = $fopen(fn, "r");
            while (!$feof(fd)) begin
                r = $fgets(line, fd);
                if (r > 1) nst++;
            end
            $fclose(fd);
        end
        f_feat = $fopen({out_dir, "/feat.txt"}, "w");
        repeat (5) tick();
        rst_n = 1'b1;
    end

`ifdef IO
    // the mic drives the line 20 ns after each clock edge (a MEMS mic's output delay)
    int fi = 0;
    always @(posedge m_clk) if (rst_n && fi < nst) begin
        #20;
        m_data <= smem[fi][0];
    end
    always @(negedge m_clk) if (rst_n && fi < nst) begin
        #20;
        m_data <= smem[fi][1];
        fi = fi + 1;
    end

    initial begin
        logic [31:0] q, ctrl;
        int f;
        if (!$value$plusargs("ctrl=%h", ctrl)) ctrl = 32'h1;
        wait (rst_n);
        repeat (3) tick();
        bus(1'b0, 32'h0, 0, q);
        assert (q == 32'h4B57_5331) else $fatal(1, "ID %h", q);
        bus(1'b1, 32'h4, ctrl, q);
        wait (fi >= nst);
        repeat (40) tick();
        f = $fopen({out_dir, "/regs.txt"}, "w");
        for (int i = 0; i < 5; i++) begin
            bus(1'b0, 32'(4 * i), 0, q);
            $fwrite(f, "%08x\n", q);
        end
        bus(1'b0, 32'h7FC, 0, q);           // an unused register reads 0
        $fwrite(f, "%08x\n", q);
        $fclose(f);
        f = $fopen({out_dir, "/ram.txt"}, "w");
        for (int i = 0; i < 512; i++) begin
            bus(1'b0, 32'h800 + 32'(4 * i), 0, q);
            $fwrite(f, "%08x\n", q);
        end
        $fclose(f);
        // RUN off: frames and samples go back to 0
        bus(1'b1, 32'h4, 32'h0, q);
        bus(1'b0, 32'h8, 0, q);
        assert (q == 0) else $fatal(1, "FRAMES not cleared");
        bus(1'b0, 32'h10, 0, q);
        assert (q == 0) else $fatal(1, "SAMPLES not cleared");
        $fclose(f_feat);
        $finish;
    end
`else
    initial begin
        int en_off, en_on;
        if (!$value$plusargs("en_off=%d", en_off)) en_off = -1;
        if (!$value$plusargs("en_on=%d", en_on)) en_on = 100;
        wait (rst_n);
        repeat (3) tick();
        for (int i = 0; i < nst; i++) begin
            if (i == en_off) begin
                en = 1'b0;
                repeat (en_on) tick();
                en = 1'b1;
            end
            s_v = 1'b1; s_x = smem[i];
            tick();
            s_v = 1'b0;
            repeat (period - 1) tick();
        end
        repeat (20000) tick();
        begin
            int f;
            f = $fopen({out_dir, "/status.txt"}, "w");
            $fwrite(f, "frames %0d\noverruns %0d\nlevel %0d\n", frames, ovr, level);
            $fclose(f);
        end
        $fclose(f_feat);
        $finish;
    end
`endif
endmodule
