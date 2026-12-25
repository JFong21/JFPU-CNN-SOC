// The graphics demo through the board top (board/nexys_a7_gfx_top.sv) with the Xilinx primitives
// and the MIG stubbed (dv/tb/xilinx_stubs.sv: the MIG is mig_ui_model behind its user interface).
// fw/gfx.c runs with SW7..0 = +frames; every VGA frame is grabbed off the board's VGA pins alone
// (frame timing from VGA_VS) into <out>/frameNNN.ppm, as sim/tb_soc.cpp does from vga_sof.
// Ends when the firmware writes SCRATCH (the only hierarchical reference).
//   +out=<dir> +frames=<n>
`timescale 1ns/1ps
module gfx_board_tb;
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;
    logic mmcm_unlock = 1'b0;              // xilinx_stubs' MMCM_UNLOCK hook

    logic [15:0] sw = '0, led;
    logic [7:0]  an;
    logic [3:0]  vr, vg, vb;
    logic        hs, vs, uart_tx;
    wire  [15:0] dq;
    wire  [1:0]  dqs_p, dqs_n;
    nexys_a7_gfx_top #(.FW_HEX (`FW_HEX)) dut (
        .CLK100MHZ (clk), .CPU_RESETN (rst_n), .SW (sw), .BTNC (1'b0), .BTNU (1'b0), .BTNL (1'b0),
        .BTNR (1'b0), .BTND (1'b0), .LED (led), .CA (), .CB (), .CC (), .CD (), .CE (), .CF (),
        .CG (), .DP (), .AN (an), .UART_TXD_IN (1'b1), .UART_RXD_OUT (uart_tx),
        .JA_TCK (1'b0), .JA_TMS (1'b0), .JA_TDI (1'b0), .JA_TDO (),
        .VGA_R (vr), .VGA_G (vg), .VGA_B (vb), .VGA_HS (hs), .VGA_VS (vs),
        .ddr2_dq (dq), .ddr2_dqs_p (dqs_p), .ddr2_dqs_n (dqs_n), .ddr2_addr (), .ddr2_ba (),
        .ddr2_ras_n (), .ddr2_cas_n (), .ddr2_we_n (), .ddr2_ck_p (), .ddr2_ck_n (), .ddr2_cke (),
        .ddr2_cs_n (), .ddr2_dm (), .ddr2_odt ()
    );

    string out;
    int    nf = 0;
    logic  vs_q = 1'b1;
    byte   img [640*480*3];
    // VGA_VS rises with pixel (0, 492), after a 2-line (6400-clock) sync pulse; pixel (0, 0) of
    // the next frame is 33 lines later. Only a rise after a whole sync pulse counts (the pin's
    // first rise out of reset is not the end of one)
    int low = 0;
    always @(posedge clk) begin
        vs_q <= vs;
        low  <= vs ? 0 : low + 1;
        if (vs && !vs_q && low >= 6000) begin
            int fd;
            repeat (4 * 33 * 800) @(posedge clk);
            for (int y = 0; y < 480; y++) begin
                for (int x = 0; x < 640; x++) begin
                    if (x != 0) repeat (4) @(posedge clk);
                    #1;
                    img[(y * 640 + x) * 3]     = byte'(vr * 17);
                    img[(y * 640 + x) * 3 + 1] = byte'(vg * 17);
                    img[(y * 640 + x) * 3 + 2] = byte'(vb * 17);
                end
                if (y != 479) repeat (4 * 161) @(posedge clk);   // the blanking, to pixel (0, y + 1)
            end
            fd = $fopen($sformatf("%s/frame%03d.ppm", out, nf++), "wb");
            $fwrite(fd, "P6\n640 480\n255\n");
            for (int i = 0; i < 640 * 480 * 3; i++) $fwrite(fd, "%c", img[i]);
            $fclose(fd);
        end
    end

    initial begin
        int n;
        if (!$value$plusargs("out=%s", out)) out = ".";
        if (!$value$plusargs("frames=%d", n)) n = 2;
        sw = 16'(n);
        repeat (20) @(posedge clk);
        rst_n = 1'b1;
        wait (dut.u_soc.scratch_we);
        $display("SCRATCH %0d after %0t", dut.u_soc.scratch, $time);
        $finish;
    end
endmodule
