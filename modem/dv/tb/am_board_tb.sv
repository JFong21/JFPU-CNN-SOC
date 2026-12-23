// The whole board top from its pins: the mic data pin from a PDM file, the PC's UART line from
// a text file, BTNC, the switches; logs the chosen mic channel's samples, what comes back on
// the UART pin, and the transmitter's samples and audio pin.
//   +pdm=<file>    one hex digit per mic clock: bit 0 = the line while the clock is high, bit 1
//                  while it's low (after the file: silence)
//   +uart=<file>   hex bytes the PC types, sent from +uart_at=<clock>
//   +btn_at=<clk>  press BTNC then          +sw=<hex>  switches
//   +run=<clocks>  how long                 +out=<dir>
// Logs (in out): audio.txt (samples), uart.txt (hex bytes from the board), tx.txt ("S x" per
// transmitter sample period, "B ..." the audio pin at each modulator step of that period)
`timescale 1ns/1ps
module am_board_tb #(parameter MEM = ".", parameter SPMEM = ".", parameter BFMEM = ".")();
    logic clk = 0;
    always #5 clk = !clk;
    logic rst_n = 0;
    logic [15:0] sw = 0;
    logic btn = 0, m_data = 0, uart_in = 1;
    logic [15:0] led;
    logic [7:0] an;
    logic m_clk, m_lrsel, aud_sd, uart_out;
    wire  aud_pin;
    pullup (aud_pin);

    nexys_a7_modem_top #(
        .COEF_INIT ({BFMEM, "/fir_coef.hex"}), .TW_INIT ({SPMEM, "/sp_twiddle.hex"}),
        .COMB_INIT ({MEM, "/am_comb.hex"}), .VDL_INIT ({MEM, "/am_vdl.hex"}),
        .COS_INIT ({MEM, "/am_cos.hex"}),
        .PRE_INIT ({MEM, "/am_pre.hex"}), .REF_INIT ({MEM, "/am_ref.hex"}),
        .ILV_INIT ({MEM, "/am_ilv.hex"}), .DEB_LOG2 (8)) dut (
        .CLK100MHZ (clk), .CPU_RESETN (rst_n), .SW (sw), .BTNC (btn), .LED (led), .AN (an),
        .M_CLK (m_clk), .M_DATA (m_data), .M_LRSEL (m_lrsel), .AUD_PWM (aud_pin),
        .AUD_SD (aud_sd), .UART_TXD_IN (uart_in), .UART_RXD_OUT (uart_out));

    localparam int MAXP = 1 << 24;
    logic [1:0] pmem [MAXP];
    int np = 0;
    logic [7:0] umem [256];
    int nu = 0;
    longint run_clk, uart_at, btn_at;
    string out_dir;
    int f_aud, f_uart, f_tx;

    task automatic tick(); @(posedge clk); #1; endtask

    initial begin
        string fn;
        int fd, r;
        int unsigned v;
        if (!$value$plusargs("out=%s", out_dir)) out_dir = ".";
        if (!$value$plusargs("sw=%h", sw)) sw = '0;
        if (!$value$plusargs("run=%d", run_clk)) run_clk = 1000000;
        if (!$value$plusargs("uart_at=%d", uart_at)) uart_at = -1;
        if (!$value$plusargs("btn_at=%d", btn_at)) btn_at = -1;
        if ($value$plusargs("pdm=%s", fn)) begin
            fd = $fopen(fn, "r");
            if (fd == 0) $fatal(1, "can't open %s", fn);
            while (!$feof(fd) && np < MAXP) begin
                r = $fscanf(fd, "%h\n", v);
                if (r == 1) begin pmem[np] = 2'(v); np++; end
            end
            $fclose(fd);
        end
        if ($value$plusargs("uart=%s", fn)) begin
            fd = $fopen(fn, "r");
            while (!$feof(fd) && nu < 256) begin
                r = $fscanf(fd, "%h\n", v);
                if (r == 1) begin umem[nu] = 8'(v); nu++; end
            end
            $fclose(fd);
        end
        f_aud  = $fopen({out_dir, "/audio.txt"}, "w");
        f_uart = $fopen({out_dir, "/uart.txt"}, "w");
        f_tx   = $fopen({out_dir, "/tx.txt"}, "w");
        repeat (5) tick();
        rst_n = 1'b1;
        while ($time < run_clk * 10) tick();
        $fclose(f_aud); $fclose(f_uart); $fclose(f_tx);
        $finish;
    end

    // ---- mic: drives the line 20 ns after each clock edge (a MEMS mic's output delay) ------
    int fi = 0;
    always @(posedge m_clk) if (dut.rst_sr[3]) begin
        #20;
        m_data <= fi < np ? pmem[fi][0] : 1'b0;
    end
    always @(negedge m_clk) if (dut.rst_sr[3]) begin
        #20;
        m_data <= fi < np ? pmem[fi][1] : (fi & 1);
        fi = fi + 1;
    end

    // ---- the PC typing, 115200 8N1 ---------------------------------------------------------
    initial begin
        wait (rst_n);
        if (uart_at >= 0) begin
            while ($time < uart_at * 10) tick();
            for (int i = 0; i < nu; i++) begin
                logic [9:0] fr;
                fr = {1'b1, umem[i], 1'b0};
                for (int b = 0; b < 10; b++) begin
                    uart_in = fr[b];
                    repeat (dut.UART_DIV) tick();
                end
            end
        end
    end

    // ---- BTNC ----------------------------------------------------------------------------------
    initial begin
        wait (rst_n);
        if (btn_at >= 0) begin
            while ($time < btn_at * 10) tick();
            btn = 1;
            repeat (2000) tick();
            btn = 0;
        end
    end

    // ---- what the board sends to the PC: sample each bit in its middle ----------------------
    initial begin
        wait (rst_n);
        forever begin
            logic [7:0] b;
            @(negedge uart_out);
            repeat (dut.UART_DIV / 2) tick();
            if (uart_out != 0) $error("UART start bit glitch");
            for (int i = 0; i < 8; i++) begin
                repeat (dut.UART_DIV) tick();
                b[i] = uart_out;
            end
            repeat (dut.UART_DIV) tick();
            if (uart_out != 1) $error("UART stop bit missing");
            $fwrite(f_uart, "%02x\n", b);
        end
    end

    // ---- logs -----------------------------------------------------------------------------------
    string bits = "";
    always @(posedge clk) begin
        #2;
        if (dut.u_core.s_v) $fwrite(f_aud, "%0d\n", $signed(dut.u_core.s_x));
        if (dut.u_core.u_tx.smp_v) begin
            if (bits.len() > 0) $fwrite(f_tx, "B %s\n", bits);
            bits = "";
            $fwrite(f_tx, "S %0d\n", $signed(dut.u_core.u_tx.smp));
        end
        if (dut.u_core.u_tx.ds_v) begin
            #1;
            bits = {bits, aud_pin === 1'b1 ? "1" : aud_pin === 1'b0 ? "0" : "x"};
        end
        if (aud_sd !== 1'b1) $error("AUD_SD must stay high");
    end
endmodule
