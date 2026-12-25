// Whole-board testbench: nexys_a7_jpeg_top (Xilinx primitives from netstack/dv/xilinx_stubs.sv)
// with a PC on the RMII pins and dv/tb/ov7670_model.sv on the camera pins.
//   +rx=<file>   frames the PC sends: "<clock> <hex bytes of the frame, FCS included>" per line,
//                each sent (preamble, SFD, dibits) once the 50 MHz clock count reaches <clock>
//   +tx=<file>   every frame the board sends: "<clock> <hex bytes, FCS included>"
//   +px=<file>   every pixel the encoder takes: "<hex> <flags>" (flags: 1 sof, 2 sol), to model it
//                ("<clock> sw=XXXX" lines set the switches instead)
//   +cycles=<n>  how long to run (50 MHz clocks)
//   +WORLD=...   the camera's picture (ov7670_model)
// Ends with "N <encoded> <skipped> <stale> <sent> <datagrams> <camera frames> <sccb writes>".
`timescale 1ns/1ps
module jpeg_board_tb #(
    parameter int FRAME_CYCLES = 200_000,
    parameter int PCLK_HALF_NS = 80,
    parameter int SUB_TIMEOUT  = 20_000_000,
    parameter int FIFO_DEPTH   = 16384
);
    logic clk100 = 1'b0;
    always #5 clk100 = !clk100;

    logic [15:0] sw;
    logic [15:0] led;
    logic        ca, cb, cc, cd, ce, cf, cg, dp;
    logic [7:0]  an;
    logic        refclk, eth_rstn, crs_dv = 1'b0, tx_en, mdc;
    logic [1:0]  rxd = 2'b00, txd;
    wire         mdio;
    logic [7:0]  cam_d;
    logic        cam_pclk, cam_href, cam_vsync, cam_xclk, cam_sioc, cam_reset, cam_pwdn;
    wire         cam_siod;

    nexys_a7_jpeg_top #(
        .PHY_RST_CYCLES (100), .ARP_TIMEOUT (20_000), .FLASH_CYCLES (1000), .SCAN_LOG2 (4),
        .FRAME_CYCLES (FRAME_CYCLES), .SUB_TIMEOUT (SUB_TIMEOUT), .CAM_STEP (4), .CAM_WAIT (2000),
        .FIFO_DEPTH (FIFO_DEPTH)
    ) dut (
        .CLK100MHZ (clk100), .CPU_RESETN (1'b1), .SW (sw), .LED (led),
        .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce), .CF (cf), .CG (cg), .DP (dp), .AN (an),
        .ETH_REFCLK (refclk), .ETH_RSTN (eth_rstn), .ETH_CRSDV (crs_dv), .ETH_RXD (rxd),
        .ETH_TXEN (tx_en), .ETH_TXD (txd), .ETH_MDC (mdc), .ETH_MDIO (mdio),
        .CAM_D (cam_d), .CAM_PCLK (cam_pclk), .CAM_HREF (cam_href), .CAM_VSYNC (cam_vsync),
        .CAM_XCLK (cam_xclk), .CAM_SIOC (cam_sioc), .CAM_SIOD (cam_siod), .CAM_RESET (cam_reset),
        .CAM_PWDN (cam_pwdn)
    );

    int cam_frames, sccb_writes, cur_x, cur_y, cur_w, cur_h;
    logic siod_pull, sioc_m;
    // the model's inputs, copied on the 50 MHz clock (one clock late, nothing the model minds):
    // the model waits on their edges, and Verilator 5.020 misses some edges of the top's own
    // flops seen through ports (SCCB was never decoded without this)
    logic rst_m;
    always @(posedge dut.eth_clk) begin
        sioc_m    <= cam_sioc;
        rst_m     <= cam_reset;
        siod_pull <= dut.siod_oe;                             // the board pulls SIOD low
    end
    // A process waiting on the camera's reset pin. Without one, Verilator 5.020 (--timing) runs
    // the model's SCCB decoder and pixel loop wrong (no register write is ever seen): found by
    // bisecting a debug block; this line alone is what made the difference.
    logic cam_up = 1'b0;
    initial begin @(posedge cam_reset); cam_up = 1'b1; end
    logic cur_vga, m_siod_i, m_siod_drv, m_pclk, m_href, m_vsync;
    logic [7:0] m_d;
    int m_frames;
    ov7670_model #(.PCLK_HALF_NS (PCLK_HALF_NS)) u_cam (
        .sioc (sioc_m), .siod_oe (siod_pull), .siod_i (m_siod_i), .siod_drv (m_siod_drv),
        .xclk_on (rst_m), .pan (0), .pclk (m_pclk), .href (m_href), .vsync (m_vsync),
        .d (m_d), .frames (m_frames), .sccb_writes (sccb_writes), .cur_vga (cur_vga),
        .cur_x (cur_x), .cur_y (cur_y), .cur_w (cur_w), .cur_h (cur_h)
    );

`ifdef PROBE
    final $display("n_cam %0d run %0d src %0d done %0d model frames %0d href edges? pclk %0d", dut.n_cam, dut.u_cam.run, dut.src_eff, dut.cam_done, cam_frames, cam_pclk);
`endif
`ifdef DBG
    always @(posedge dut.eth_clk) begin
        if (dut.u_enc.u_strip.q_wr) $display("%0d push slot %0d stale %0d count %0d first %0d last %0d", cyc, dut.u_enc.u_strip.q_din.slot, dut.u_enc.u_strip.q_din.stale, dut.u_enc.u_strip.q_din.count, dut.u_enc.u_strip.q_din.first, dut.u_enc.u_strip.q_din.last);
        if (dut.px_valid && dut.px_sof) $display("%0d sof", cyc);
        if (dut.e_valid && dut.e_ready && dut.e_last) $display("%0d frame end", cyc);
    end
    initial begin @(posedge cam_reset); $display("cam reset released at %0t", $time); end
    int nsioc = 0; always @(posedge cam_sioc) nsioc++;
    final $display("sioc edges %0d, init state %0d done %0d", nsioc, dut.u_init.st, dut.cam_done);
`endif
    wire eclk = dut.eth_clk;

    // ---- the camera's pixels --------------------------------------------------------------------
    // ov7670_model decodes the SCCB writes (and its registers are checked), but its pixel loop
    // runs wrong under Verilator 5.020 here, so the pixels come from this clocked driver instead:
    // once the model's COM7 says QVGA, 320x240 RGB565 frames of the same world picture (every
    // other pixel, as the model's QVGA), PCLK = 50 MHz / PCLK_DIV, HREF per line, VSYNC high in
    // the blank, bytes changing after PCLK falls.
    localparam int PCLK_DIV = 8;                      // 6.25 MHz, what ov7670_init sets
    logic [15:0] world [640 * 480];
    initial begin
        string f;
        if ($value$plusargs("WORLD=%s", f)) $readmemh(f, world);
        else for (int i = 0; i < 640 * 480; i++) world[i] = 16'h7BEF;
    end
    int pdiv = 0, px_b = 0, ln = 0, blank = 0;
    logic [15:0] cpx;
    always @(posedge eclk) begin
        pdiv <= (pdiv == PCLK_DIV - 1) ? 0 : pdiv + 1;
        if (pdiv == 0) cam_pclk <= 1'b1;
        if (pdiv == PCLK_DIV / 2) begin                    // PCLK falls: the next byte
            cam_pclk <= 1'b0;
            if (!cam_reset || u_cam.regs[8'h12] != 8'h14) begin
                cam_vsync <= 1'b0; cam_href <= 1'b0; ln <= -1; blank <= 0;
            end else if (ln < 0) begin                     // VSYNC blank
                blank <= blank + 1;
                cam_vsync <= blank < 64;
                if (blank == 128) begin ln <= 0; px_b <= 0; blank <= 0; cam_frames <= cam_frames + 1; end
            end else if (px_b < 640) begin                 // a line: two bytes a pixel
                cpx = world[(2 * ln) * 640 + 2 * (px_b / 2)];
                cam_href <= 1'b1;
                cam_d <= (px_b % 2 == 0) ? cpx[15:8] : cpx[7:0];
                px_b <= px_b + 1;
            end else begin                                 // the gap after a line
                cam_href <= 1'b0;
                px_b <= px_b + 1;
                if (px_b == 640 + 16) begin
                    px_b <= 0;
                    if (ln == 239) begin ln <= -1; blank <= 0; end else ln <= ln + 1;
                end
            end
        end
    end
    initial begin cam_pclk = 1'b0; cam_href = 1'b0; cam_vsync = 1'b0; cam_d = '0; cam_frames = 0; end
    int  cyc = 0;
    always @(posedge eclk) cyc <= cyc + 1;

    // ---- the board's frames ---------------------------------------------------------------
    int          ftx, fpx;
    logic [7:0]  tbuf [2048];
    int          tn = 0, tdib = 0;
    logic [7:0]  tcur;
    logic        tx_d = 1'b0, in_frame = 1'b0;
    always @(posedge eclk) begin
        tx_d <= tx_en;
        if (tx_en) begin
            tcur = {txd, tcur[7:2]};             // LSB first
            tdib = tdib + 1;
            if (tdib == 4) begin
                tdib = 0;
                if (!in_frame) begin if (tcur == 8'hD5) in_frame = 1'b1; end
                else begin tbuf[tn] = tcur; tn = tn + 1; end
            end
        end else if (tx_d) begin
            if (in_frame) begin
                $fwrite(ftx, "%0d ", cyc);
                for (int i = 0; i < tn; i++) $fwrite(ftx, "%02x", tbuf[i]);
                $fwrite(ftx, "\n");
            end
            tn = 0; tdib = 0; in_frame = 1'b0;
        end else if (!tx_en) begin
            tdib = 0;
            if (!in_frame) tcur = 8'h00;
        end
    end

    // ---- the encoder's input -----------------------------------------------------------------
    always @(posedge eclk) if (dut.px_valid)
        $fdisplay(fpx, "%04x %0d", dut.px_data, {dut.px_sol, dut.px_sof});

    // ---- the PC's frames ------------------------------------------------------------------------
    task automatic send_frame(input logic [7:0] b [], input int n);
        @(negedge eclk);
        crs_dv = 1'b1;
        for (int i = 0; i < 7; i++) for (int k = 0; k < 4; k++) begin rxd = 2'b01; @(negedge eclk); end
        for (int k = 0; k < 4; k++) begin rxd = (k == 3) ? 2'b11 : 2'b01; @(negedge eclk); end
        for (int i = 0; i < n; i++) for (int k = 0; k < 4; k++) begin rxd = b[i][2*k +: 2]; @(negedge eclk); end
        crs_dv = 1'b0; rxd = 2'b00;
        repeat (24) @(negedge eclk);              // the gap
    endtask

    initial begin
        string frx, ftxn, fpxn, line, hex;
        int fr, at, cycles, n;
        logic [7:0] b [];
        if (!$value$plusargs("tx=%s", ftxn)) ftxn = "tx.txt";
        if (!$value$plusargs("px=%s", fpxn)) fpxn = "px.txt";
        if (!$value$plusargs("cycles=%d", cycles)) cycles = 1_000_000;
        if (!$value$plusargs("sw=%h", sw)) sw = 16'h0000;
        ftx = $fopen(ftxn, "w");
        fpx = $fopen(fpxn, "w");
        fork
            begin
                if ($value$plusargs("rx=%s", frx)) begin
                    fr = $fopen(frx, "r");
                    while ($fscanf(fr, "%d %s", at, hex) == 2) begin
                        if (hex.substr(0, 2) == "sw=") begin    // "<clock> sw=XXXX": move the switches
                            while (cyc < at) @(posedge eclk);
                            sw = 16'(hex.substr(3, 6).atohex());
                            continue;
                        end
                        n = hex.len() / 2;
                        b = new[n];
                        for (int i = 0; i < n; i++) b[i] = 8'(hex.substr(2 * i, 2 * i + 1).atohex());
                        while (cyc < at) @(posedge eclk);
                        send_frame(b, n);
                    end
                end
            end
        join_none
        while (cyc < cycles) @(posedge eclk);
        $fdisplay(ftx, "N %0d %0d %0d %0d %0d %0d %0d", dut.n_frames, dut.n_skipped, dut.n_stale,
                  dut.n_sent, dut.n_pkts, cam_frames, sccb_writes);
        $fclose(ftx);
        $fclose(fpx);
        $finish;
    end
endmodule
