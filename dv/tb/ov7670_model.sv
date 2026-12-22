// A model OV7670 for the SoC testbenches: an SCCB register file and a pixel stream cut from a
// 640x480 "world" picture (+WORLD=<hex>, one RGB565 word per line, row by row).
//
// What it models of the real sensor, and what it doesn't:
//   - SCCB: START/STOP, 9-bit bytes, writes (0x42 reg val) and reads (0x42 reg, then 0x43:
//     the model drives the 8 bits). PID (0x0A) reads 0x76. A write of 0x80 to COM7 is a reset
//     to the power-up state: VGA, the whole 640x480 window.
//   - COM7 bit 4 (QVGA) set: a 320x240 frame, the world shrunk 2x (the top-left pixel of each
//     2x2; the sensor averages). Clear (VGA): the window HSTART..HSTOP, VSTART..VSTOP (in
//     0x17/0x18/0x32 and 0x19/0x1A/0x03, HSTART 158 and VSTART 10 at the world's corner, the
//     Linux driver's VGA values) cut from the world at full size.
//   - The mode and window are taken at the start of each frame, as the sensor latches them.
//   - RGB565, high byte first; data changes after PCLK falls. HREF only on picture lines and
//     a short blank between lines and frames (the real sensor sends whole 784-pixel lines and
//     510-line frames, so its frames are slower).
// Outputs for the test: frames started, the last frame's mode and window, SCCB writes seen.
`timescale 1ns/1ps
module ov7670_model #(
    parameter int PCLK_HALF_NS = 40,      // 12.5 MHz: the fastest rtl/cam_dvp.sv takes
    parameter int HBLANK       = 16,      // PCLKs between lines
    parameter int VBLANK       = 64,      // PCLKs of VSYNC high, and as many after it
    parameter int WORLD_W      = 640      // a wider world is a panorama the camera pans across
)(
    input  logic       sioc,
    input  logic       siod_oe,          // the master pulls SIOD low
    output logic       siod_i,
    output logic       siod_drv,         // the model pulls SIOD low (a pin-level testbench's pad)
    input  logic       xclk_on,          // nothing is sent until the FPGA's clock and reset let it
    input  int         pan,              // world columns the camera looks right of column 0 (taken
                                         // at each frame's start; 0 for a 640-wide world)
    output logic       pclk,
    output logic       href,
    output logic       vsync,
    output logic [7:0] d,
    output int         frames,
    output int         sccb_writes,
    output logic       cur_vga,
    output int         cur_x, cur_y, cur_w, cur_h
);
    logic [15:0] world [WORLD_W * 480];
    logic [7:0]  regs [256];
    task automatic reset_regs();
        for (int i = 0; i < 256; i++) regs[i] = 8'h00;
        regs[8'h0A] = 8'h76; regs[8'h0B] = 8'h73;
        regs[8'h17] = 8'h13; regs[8'h18] = 8'h01; regs[8'h32] = 8'hB6;    // HSTART 158, HSTOP 14
        regs[8'h19] = 8'h02; regs[8'h1A] = 8'h7A; regs[8'h03] = 8'h0A;    // VSTART 10, VSTOP 490
    endtask
    initial begin
        string f;
        reset_regs();
        if ($value$plusargs("WORLD=%s", f)) $readmemh(f, world);
        else for (int i = 0; i < WORLD_W * 480; i++) world[i] = 16'h7BEF;
    end

    // ---- SCCB ------------------------------------------------------------------------------
    logic slave_low = 1'b0;
    wire  siod = !siod_oe && !slave_low;
    assign siod_i = siod;
    assign siod_drv = slave_low;
    int   bitn;                           // bit of the byte, 0..8 (8: the don't-care bit)
    int   byten;                          // byte of the transaction
    logic [7:0] sh, rd_byte;
    logic reading, active;
    logic [7:0] wreg;                     // register a write or a read names
    initial begin bitn = 0; byten = 0; reading = 0; active = 0; sccb_writes = 0; end

    always @(negedge siod) if (sioc) begin    // START
        active = 1; bitn = 0; byten = 0; reading = 0; slave_low = 0;
    end
    always @(posedge siod) if (sioc) begin    // STOP
        active = 0; slave_low = 0;
    end
    always @(posedge sioc) if (active) begin
        if (bitn < 8) sh = {sh[6:0], siod};
        if (bitn == 8) begin                  // a byte done
            if (byten == 0) reading = sh == 8'h43;
            else if (!reading && byten == 1) wreg = sh;
            else if (!reading && byten == 2) begin
                if (wreg == 8'h12 && sh[7]) reset_regs();
                else regs[wreg] = sh;
                sccb_writes++;
            end
            bitn = 0;
            byten++;
            if (reading && byten == 1) rd_byte = regs[wreg];
        end else bitn++;
    end
    // a read: the slave puts each bit on SIOD while SIOC is low
    always @(negedge sioc) begin
        if (active && reading && byten == 1 && bitn < 8) slave_low = !rd_byte[7 - bitn];
        else slave_low = 0;
    end

    // ---- pixels ----------------------------------------------------------------------------
    int px0 = 0;                          // pan, as taken for the frame being sent
    initial begin pclk = 0; href = 0; vsync = 0; d = 0; frames = 0; cur_vga = 0;
                  cur_x = 0; cur_y = 0; cur_w = 0; cur_h = 0; end
    always #(PCLK_HALF_NS) pclk = xclk_on ? !pclk : 1'b0;

    task automatic clocks(int n);
        repeat (n) @(negedge pclk);
    endtask

    initial begin
        int hs, he, vs, ve, ow, oh;
        logic [15:0] px;
        forever begin
            if (!xclk_on) begin @(posedge xclk_on); end
            @(negedge pclk);
            vsync = 1;
            clocks(VBLANK);
            vsync = 0;
            // the frame's mode and window
            cur_vga = !regs[8'h12][4];
            if (cur_vga) begin
                hs = {regs[8'h17], regs[8'h32][2:0]};
                he = {regs[8'h18], regs[8'h32][5:3]};
                vs = {regs[8'h19], regs[8'h03][1:0]};
                ve = {regs[8'h1A], regs[8'h03][3:2]};
                cur_x = (hs - 158 + 784) % 784;
                cur_y = vs - 10;
                cur_w = (he - hs + 784) % 784;
                cur_h = ve - vs;
            end else begin
                cur_x = 0; cur_y = 0; cur_w = 640; cur_h = 480;
            end
            px0 = pan;
            ow = cur_vga ? cur_w : 320;
            oh = cur_vga ? cur_h : 240;
            frames++;
            clocks(VBLANK);
            for (int y = 0; y < oh; y++) begin
                for (int x = 0; x < ow; x++) begin
                    int wx, wy;
                    wx = (cur_vga ? cur_x + x : 2 * x) + px0;
                    wy = cur_vga ? cur_y + y : 2 * y;
                    px = (wx < WORLD_W && wy < 480 && wx >= 0 && wy >= 0) ? world[wy * WORLD_W + wx] : 16'h0000;
                    href = 1; d = px[15:8];
                    @(negedge pclk);
                    d = px[7:0];
                    @(negedge pclk);
                end
                href = 0;
                clocks(HBLANK);
            end
        end
    end
endmodule
