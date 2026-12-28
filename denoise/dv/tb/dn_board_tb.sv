// The whole board top from its pins: the mic data pin from a PDM file and the switches; logs the
// chosen mic channel's samples (after the gain switch), each played sample, and the audio pin.
//   +pdm=<file>   one hex digit per mic clock: bit 0 = the line while the clock is high, bit 1
//                 while it's low (after the file: silence)
//   +sw=<hex>     switches       +run=<clocks>       +out=<dir>
// Logs (in out): in.txt (samples into the engine), play.txt ("S x t" per played sample and its
// time in ps, "B ..." the audio pin at each delta-sigma step after it), pre.txt (delta-sigma steps
// before the first played sample), t0.txt (time in ps of the mic clock edge that sends PDM bit 0),
// led.txt (LEDs at the end)
`timescale 1ns/1ps
module dn_board_tb #(parameter MEM = ".", parameter BFMEM = ".")();
    logic clk = 0;
    always #5 clk = !clk;
    logic rst_n = 0;
    logic [15:0] sw = 0;
    logic m_data = 0;
    logic [15:0] led;
    logic [7:0] an;
    logic m_clk, m_lrsel, aud_sd;
    wire  aud_pin;
    pullup (aud_pin);

    nexys_a7_dn_top #(
        .COEF_INIT ({BFMEM, "/fir_coef.hex"}), .WIN_INIT ({MEM, "/dn_win.hex"}),
        .TW_INIT ({MEM, "/dn_tw.hex"}), .W_INIT ({MEM, "/dn_w.hex"}), .B_INIT ({MEM, "/dn_b.hex"}),
        .ACT_INIT ({MEM, "/dn_act.hex"})) dut (
        .CLK100MHZ (clk), .CPU_RESETN (rst_n), .SW (sw), .LED (led), .AN (an),
        .M_CLK (m_clk), .M_DATA (m_data), .M_LRSEL (m_lrsel), .AUD_PWM (aud_pin), .AUD_SD (aud_sd));

    localparam int MAXP = 1 << 24;
    logic [1:0] pmem [MAXP];
    int np = 0;
    longint run_clk;
    string out_dir;
    int f_in, f_play;

    task automatic tick(); @(posedge clk); #1; endtask

    initial begin
        string fn;
        int fd, r, fo;
        int unsigned v;
        if (!$value$plusargs("out=%s", out_dir)) out_dir = ".";
        if (!$value$plusargs("sw=%h", sw)) sw = '0;
        if (!$value$plusargs("run=%d", run_clk)) run_clk = 1000000;
        if ($value$plusargs("pdm=%s", fn)) begin
            fd = $fopen(fn, "r");
            if (fd == 0) $fatal(1, "can't open %s", fn);
            while (!$feof(fd) && np < MAXP) begin
                r = $fscanf(fd, "%h\n", v);
                if (r == 1) begin pmem[np] = 2'(v); np++; end
            end
            $fclose(fd);
        end
        f_in   = $fopen({out_dir, "/in.txt"}, "w");
        f_play = $fopen({out_dir, "/play.txt"}, "w");
        repeat (5) tick();
        rst_n = 1'b1;
        while ($time < run_clk * 10) tick();
        fo = $fopen({out_dir, "/led.txt"}, "w");
        $fwrite(fo, "%04x %0d\n", led, dut.u_core.overruns);
        $fclose(fo);
        $fclose(f_in); $fclose(f_play);
        $finish;
    end

    // ---- mic: drives the line 20 ns after each clock edge (a MEMS mic's output delay) ------------
    int fi = 0;
    always @(posedge m_clk) if (dut.rst_sr[3]) begin
        if (fi == 0) begin
            int fo;
            fo = $fopen({out_dir, "/t0.txt"}, "w");
            $fwrite(fo, "%0t\n", $time);
            $fclose(fo);
        end
        #20;
        m_data <= fi < np ? pmem[fi][0] : 1'b0;
    end
    always @(negedge m_clk) if (dut.rst_sr[3]) begin
        #20;
        m_data <= fi < np ? pmem[fi][1] : (fi & 1);
        fi = fi + 1;
    end

    // ---- logs --------------------------------------------------------------------------------------
    string bits = "";
    int npre = 0;
    logic started = 0;
    logic ds_q = 0;                  // the pin takes a step's bit at the clock edge after ds_stb
    always @(posedge clk) begin
        #2;
        if (ds_q) begin
            if (started) bits = {bits, aud_pin === 1'b1 ? "1" : aud_pin === 1'b0 ? "0" : "x"};
            else npre++;
        end
        ds_q = dut.u_core.ds_stb;
        if (dut.u_core.s_v) $fwrite(f_in, "%0d\n", $signed(dut.u_core.s_x));
        if (dut.u_core.tick) begin
            if (started) $fwrite(f_play, "B %s\n", bits);
            else begin
                int fo;
                fo = $fopen({out_dir, "/pre.txt"}, "w");
                $fwrite(fo, "%0d\n", npre);
                $fclose(fo);
            end
            started = 1;
            bits = "";
            #1;
            $fwrite(f_play, "S %0d %0t\n", $signed(dut.u_core.play), $time);
        end
        if (aud_sd !== 1'b1) $error("AUD_SD must stay high");
    end
endmodule
