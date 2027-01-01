// The whole board top on its pins: keys go in as PS/2 frames, the UART lines and VGA frames come
// out. A stimulus file (+stim=, default board.stim) drives it, one command a line:
//   K b0 b1 ..   send PS/2 bytes (hex)        W n   wait n clocks
//   U n          wait until n UART lines in   F     grab the next VGA frame -> frame<i>.vga
//   S            a snapshot line (internal state, for the checks)      E  end
// Writes board.log: "U <line>", "S ...", "F <file>".
`timescale 1ns/1ps
module rl_board_tb;
    logic clk = 1'b0;
    always #5 clk = !clk;
    logic        rstn = 1'b0, kclk = 1'b1, kdat = 1'b1;
    logic [15:0] led;
    logic        txd, ca, cb, cc, cd, ce, cf, cg, dp, hs, vs;
    logic [7:0]  an;
    logic [3:0]  r, g, b;
    localparam int BAUD = 8;
    localparam int CE = 2;                 // clocks a pixel (the top's CLK_HZ 50 MHz: 25 MHz pixels)
    nexys_a7_rl_top #(.SEC_CYCLES (1_000_000), .SEG_REF (6), .BAUD_DIV (BAUD)) dut (
        .CLK100MHZ (clk), .CPU_RESETN (rstn), .SW (16'd0), .LED (led), .PS2_CLK (kclk), .PS2_DATA (kdat),
        .UART_RXD_OUT (txd), .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce), .CF (cf), .CG (cg), .DP (dp),
        .AN (an), .VGA_R (r), .VGA_G (g), .VGA_B (b), .VGA_HS (hs), .VGA_VS (vs));

    int fd, nu = 0, nf = 0;
    longint cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    // ---- UART receiver (8N1, BAUD clocks a bit) -----------------------------------------------
    string line = "";
    initial forever begin
        logic [7:0] ch;
        @(negedge txd);
        repeat (BAUD / 2) @(posedge clk);
        for (int i = 0; i < 8; i++) begin
            repeat (BAUD) @(posedge clk);
            ch[i] = txd;
        end
        repeat (BAUD) @(posedge clk);
        if (ch == 8'h0A) begin
            $fwrite(fd, "U %s\n", line); $fflush(fd);
            line = ""; nu = nu + 1;
        end else if (ch != 8'h0D) line = {line, string'(ch)};
    end

    // ---- PS/2 --------------------------------------------------------------------------------------
    task automatic ps2_byte(input logic [7:0] bt);
        logic [10:0] fr;
        fr = {1'b1, ~^bt, bt, 1'b0};
        for (int i = 0; i < 11; i++) begin
            kdat = fr[i];
            repeat (150) @(posedge clk);
            kclk = 1'b0;
            repeat (300) @(posedge clk);
            kclk = 1'b1;
            repeat (150) @(posedge clk);
        end
        kdat = 1'b1;
        repeat (1000) @(posedge clk);
    endtask

    // ---- VGA: pixel x of line L comes CE (144 + x) clocks after line L-1's hsync starts; line
    // L-1's is the (L + 35)th after the vsync starts
    task automatic grab_vga(input string fn);
        logic hs_q, vs_q;
        int n, fv;
        string s;
        fv = $fopen(fn, "w");
        vs_q = vs;
        @(negedge clk);
        while (!(vs_q && !vs)) begin vs_q = vs; @(negedge clk); end
        n = 0;
        hs_q = hs;
        while (n < 480 + 34) begin
            @(negedge clk);
            if (hs_q && !hs) begin
                if (n >= 34) begin
                    s = "";
                    repeat (CE * 144) @(negedge clk);
                    for (int x = 0; x < 640; x++) begin
                        s = {s, $sformatf("%h%h%h", r, g, b)};
                        repeat (CE) @(negedge clk);
                    end
                    $fwrite(fv, "V %s\n", s);
                end
                n++;
            end
            hs_q = hs;
        end
        $fclose(fv);
    endtask

    task automatic snap();
        $fwrite(fd, "S cyc=%0d t=%0d seed=%0d ready=%0d learning=%0d human=%0d cx=%0d view=%0d speed=%0d paused=%0d dec=%h ai=%h/%h you=%h/%h npts=%0d exam=%0d q=%0d,%0d,%0d led=%h an=%h\n",
                cyc, dut.u_sys.t, dut.u_sys.seed, dut.u_sys.ready, dut.u_sys.learning, dut.u_sys.human,
                dut.u_sys.dg_st[27:20], dut.u_sys.view, dut.u_sys.speed, dut.u_sys.paused, dut.u_sys.dec_bcd,
                dut.u_sys.ai_hit, dut.u_sys.ai_miss, dut.u_sys.you_hit, dut.u_sys.you_miss, dut.u_sys.npts,
                dut.u_sys.exam, dut.u_sys.q_show[0], dut.u_sys.q_show[1], dut.u_sys.q_show[2], led, an);
        $fflush(fd);
    endtask

    initial begin
        string stim, cmd;
        int sf, n, code;
        logic [7:0] bt;
        if (!$value$plusargs("stim=%s", stim)) stim = "board.stim";
        fd = $fopen("board.log", "w");
        sf = $fopen(stim, "r");
        repeat (20) @(posedge clk);
        rstn = 1'b1;
        while (!$feof(sf)) begin
            code = $fscanf(sf, "%s", cmd);
            if (code != 1) break;
            case (cmd)
                "K": begin
                    code = $fscanf(sf, "%d", n);
                    for (int i = 0; i < n; i++) begin
                        code = $fscanf(sf, "%h", bt);
                        ps2_byte(bt);
                    end
                end
                "W": begin code = $fscanf(sf, "%d", n); repeat (n) @(posedge clk); end
                "U": begin code = $fscanf(sf, "%d", n); while (nu < n) @(posedge clk); end
                "F": begin
                    automatic string fn = $sformatf("frame%0d.vga", nf);
                    grab_vga(fn); $fwrite(fd, "F %s\n", fn); nf = nf + 1;
                end
                "S": snap();
                "E": break;
                default: $fatal(1, "bad command %s", cmd);
            endcase
        end
        snap();
        $fclose(fd);
        $finish;
    end
endmodule
