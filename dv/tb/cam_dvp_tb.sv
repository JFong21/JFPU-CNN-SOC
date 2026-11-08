// cam_dvp with a DVP sensor model and a frame RAM model, for dv/tests/test_cam_dvp.py.
//
// The sensor runs on its own PCLK (half period sen_half_ps, any value, unrelated to vclk) and
// repeats one image while sen_on is high: VSYNC high for sen_vs lines, sen_vfp idle lines,
// sen_lines lines of sen_bpl bytes with HREF high, then sen_vbp idle lines; every line is
// sen_bpl + sen_hgap PCLKs. Data changes on PCLK's falling edge, as the OV7670's does. The bytes
// come from sen_mem (byte i of the image in word i / 4), filled with $readmemh from +IMAGE= on
// sen_load. Sizes are taken at the start of each frame.
//
// The frame RAM model takes the camera's byte writes; mem_dump writes it to +MEM= with
// $writememh, mem_clear fills it with A5. SIOD has a pull-up model (siod_pull) behind the
// open-drain driver.
`timescale 1ns/1ps
module cam_dvp_tb (
    input  logic        rst_n,
    input  logic        stb,
    input  logic        we,
    input  logic [31:0] adr,
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    output logic        ack,
    output logic [31:0] dat_r,
    // sensor model
    input  logic        sen_on,
    input  logic [31:0] sen_half_ps,
    input  logic [11:0] sen_bpl,
    input  logic [11:0] sen_hgap,
    input  logic [10:0] sen_lines,
    input  logic [3:0]  sen_vs,
    input  logic [5:0]  sen_vfp,
    input  logic [5:0]  sen_vbp,
    input  logic        sen_load,
    output logic [15:0] sen_frames,        // frames started (VSYNC rises)
    // frame RAM model
    input  logic        mem_dump,
    input  logic        mem_clear,
    output logic        mem_done,          // toggles after a dump or clear
    output logic [31:0] writes,
    // camera outputs, for the pin checks
    output logic        own,
    output logic        frame_tgl,
    output logic [15:0] frame_id,
    output logic        xclk,
    output logic        cam_rst_n,
    output logic        cam_pwdn,
    output logic        sioc,
    output logic        siod_oe,
    input  logic        siod_pull
);
    logic clk = 1'b0, vclk = 1'b0;
    initial forever #5 clk = !clk;
    initial begin #3; forever #10 vclk = !vclk; end

    // ---- sensor -----------------------------------------------------------------------------
    logic [31:0] sen_mem [65536];
    string       image_file, mem_file;
    initial begin
        if (!$value$plusargs("IMAGE=%s", image_file)) image_file = "image.hex";
        if (!$value$plusargs("MEM=%s", mem_file))     mem_file   = "mem.hex";
    end
    logic load_q = 1'b0;
    always @(posedge clk) begin
        load_q <= sen_load;
        if (sen_load != load_q) $readmemh(image_file, sen_mem);
    end

    logic pclk = 1'b0;
    initial begin
        #1;
        forever begin
            if (sen_half_ps == 0) #1;
            else #(sen_half_ps * 1ps) pclk = !pclk;
        end
    end

    logic        href = 1'b0, vsync = 1'b0;
    logic [7:0]  d = 8'd0;
    logic [11:0] p = '0, bpl = '0, hgap = '0;
    logic [10:0] l = '0, lines = '0;
    logic [3:0]  vs = '0;
    logic [5:0]  vfp = '0, vbp = '0;
    logic [19:0] bi;
    initial sen_frames = '0;
    assign bi = 20'(l - 11'(vs) - 11'(vfp)) * 20'(bpl) + 20'(p);
    always @(negedge pclk) begin
        if (!sen_on) begin
            p <= '0; l <= '0; href <= 1'b0; vsync <= 1'b0; d <= 8'd0;
            bpl <= sen_bpl; hgap <= sen_hgap; lines <= sen_lines; vs <= sen_vs; vfp <= sen_vfp; vbp <= sen_vbp;
        end else begin
            vsync <= l < 11'(vs);
            if (l == 11'd0 && p == 12'd0) sen_frames <= sen_frames + 16'd1;
            if (l >= 11'(vs) + 11'(vfp) && l < 11'(vs) + 11'(vfp) + lines && p < bpl) begin
                href <= 1'b1;
                d    <= sen_mem[bi[19:2]][8 * bi[1:0] +: 8];
            end else begin
                href <= 1'b0;
                d    <= 8'h5C;                 // junk outside HREF
            end
            if (p == bpl + hgap - 12'd1) begin
                p <= '0;
                if (l == 11'(vs) + 11'(vfp) + lines + 11'(vbp) - 11'd1) begin
                    l <= '0;
                    bpl <= sen_bpl; hgap <= sen_hgap; lines <= sen_lines;
                    vs <= sen_vs; vfp <= sen_vfp; vbp <= sen_vbp;
                end else l <= l + 11'd1;
            end else p <= p + 12'd1;
        end
    end

    // ---- DUT and frame RAM ----------------------------------------------------------------------
    logic [3:0]  fr_we;
    logic [13:0] fr_addr;
    logic [7:0]  fr_px;
    logic        siod_i;
    assign siod_i = siod_oe ? 1'b0 : siod_pull;

    cam_dvp #(.FW(14)) u_dut (
        .clk, .rst_n, .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r,
        .vclk, .own, .fr_we, .fr_addr, .fr_px, .frame_tgl, .frame_id,
        .pclk, .href, .vsync, .d, .xclk, .cam_rst_n, .cam_pwdn, .sioc, .siod_oe, .siod_i
    );

    logic [31:0] mem [14400];
    logic dump_q = 1'b0, clear_q = 1'b0;
    initial begin mem_done = 1'b0; writes = '0; end
    always @(posedge vclk) begin
        dump_q  <= mem_dump;
        clear_q <= mem_clear;
        for (int i = 0; i < 4; i++)
            if (fr_we[i]) mem[fr_addr][8*i +: 8] <= fr_px;
        if (|fr_we) writes <= writes + 32'd1;
        if (mem_dump != dump_q) begin
            $writememh(mem_file, mem);
            mem_done <= !mem_done;
        end
        if (mem_clear != clear_q) begin
            for (int i = 0; i < 14400; i++) mem[i] = 32'hA5A5A5A5;
            mem_done <= !mem_done;
        end
    end
endmodule
