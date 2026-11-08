// video_sys (video_eth + cam_dvp + vga_overlay on one frame RAM) for dv/tests/test_video_sys.py:
// the PHY model of video_eth_tb.sv on the RMII pins, the sensor model of cam_dvp_tb.sv on the
// camera pins, and the frame dump of vga_overlay_tb.sv on the VGA pins (see those files).
`timescale 1ns/1ps
module video_sys_tb (
    input  logic        rst_n,
    input  logic        stb,
    input  logic        we,
    input  logic [31:0] adr,
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    output logic        ack,
    output logic [31:0] dat_r,
    input  logic        rmii_crs_dv,
    input  logic [1:0]  rmii_rxd,
    output logic        rmii_tx_en,
    output logic [1:0]  rmii_txd,
    output logic        phy_rst_n,
    output logic        mdc,
    output logic        mdio_o,
    output logic        mdio_oe,
    input  logic        mdio_i,
    // PHY model
    input  logic        phy_go,
    input  logic [17:0] phy_len,
    input  logic [7:0]  phy_pre,
    input  logic        phy_toggle_end,
    input  logic [16:0] phy_reps,
    input  logic [7:0]  phy_gap,
    output logic        phy_busy,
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
    output logic [15:0] sen_frames,
    input  logic        siod_pull,
    // VGA dump
    input  logic        dump_go,
    output logic        dump_done,
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs
);
    logic clk = 1'b0, eth_clk = 1'b0;
    initial forever #5 clk = !clk;
    initial begin #3; forever #10 eth_clk = !eth_clk; end

    logic [31:0] phy_mem [32768];


    logic        m_dv;
    logic [1:0]  m_rxd;
    logic        go_q;
    logic [19:0] i;
    logic [16:0] rep;
    logic [19:0] total, k;
    assign total = 20'(phy_pre) + 20'(phy_len) * 20'd4;
    assign k     = i - 20'(phy_pre);       // dibit index in the bytes

    always_ff @(negedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            phy_busy <= 1'b0; m_dv <= 1'b0; m_rxd <= 2'd0; i <= '0; rep <= '0;
            go_q <= phy_go;                // a reset drops the frame in flight, as cutting the cable would
        end else if (phy_go != go_q) begin
            go_q <= phy_go;
            phy_busy <= 1'b1;
            i <= '0;
            rep <= '0;
        end else if (phy_busy) begin
            if (i < total) begin
                m_dv  <= !(phy_toggle_end && total - i <= 20'd12 && (total - i) % 2 == 0);
                m_rxd <= (i < 20'(phy_pre) - 20'd1) ? 2'b01 :
                         (i == 20'(phy_pre) - 20'd1) ? 2'b11 :
                         phy_mem[k[18:4]][8*k[3:2] + 2*k[1:0] +: 2];
            end else begin
                m_dv  <= 1'b0;
                m_rxd <= 2'd0;
            end
            i <= i + 20'd1;
            if (i == total + 20'(phy_gap)) begin
                i <= '0;
                if (rep + 17'd1 < phy_reps) rep <= rep + 17'd1;
                else phy_busy <= 1'b0;
            end
        end
    end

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

    logic cam_xclk, cam_rst_n, cam_pwdn, cam_sioc, cam_siod_oe, sof;
    video_sys u_dut (
        .clk, .rst_n, .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r, .eth_clk,
        .rmii_crs_dv (phy_busy ? m_dv  : rmii_crs_dv),
        .rmii_rxd    (phy_busy ? m_rxd : rmii_rxd),
        .rmii_tx_en, .rmii_txd, .phy_rst_n, .mdc, .mdio_o, .mdio_oe, .mdio_i,
        .cam_pclk (pclk), .cam_href (href), .cam_vsync (vsync), .cam_d (d), .cam_xclk, .cam_rst_n,
        .cam_pwdn, .cam_sioc, .cam_siod_oe, .cam_siod_i (cam_siod_oe ? 1'b0 : siod_pull),
        .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs, .vga_sof (sof)
    );

    // ---- VGA dump, as vga_overlay_tb.sv --------------------------------------------------------
    string dump_file;
    initial if (!$value$plusargs("DUMP=%s", dump_file)) dump_file = "dump.hex";
    int   fd, n;
    logic dgo_q = 1'b0, d_armed = 1'b0, active = 1'b0;
    initial dump_done = 1'b0;
    always @(posedge eth_clk) begin
        dgo_q <= dump_go;
        if (dump_go != dgo_q) d_armed <= 1'b1;
        if (u_dut.u_vga.ce == 1'b0) begin
            if (d_armed && sof) begin
                d_armed <= 1'b0; active <= 1'b1; n = 0;
                fd = $fopen(dump_file, "w");
            end
            if ((d_armed && sof) || active) begin
                $fwrite(fd, "%04x\n", {vga_vs, vga_hs, vga_r, vga_g, vga_b});
                n = n + 1;
                if (n == 800 * 525) begin
                    $fclose(fd);
                    active <= 1'b0;
                    dump_done <= !dump_done;
                end
            end
        end
    end
endmodule
