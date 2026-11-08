// VGA output for the smart camera: the 160x120 frame RAM scaled 4x to 640x480 at 60 Hz, with up
// to 8 rectangles (the detector's boxes, a zone) drawn on top. No frame buffer of its own: it
// reads the frame RAM (video_eth's port B) a line ahead, in the cycles the camera or Ethernet
// isn't writing it, into a two-line buffer.
//
// Registers on the bus clock (clk); the picture runs on vclk, video_eth's eth_clk (50 MHz from
// the same MMCM, so crossings are timed by the tools). The pixel clock is vclk / 2 = 25 MHz:
// 800 x 525 clocks per frame, 59.5 Hz, which every monitor and VGA-to-HDMI adapter takes.
//
// Byte offsets (video_sys puts this at 0x150E_0000):
//   0x00 CTRL    RW [0] VIDEO_ON (0: black, syncs keep running), [1] FRAME_ON (show the frame
//                   RAM; 0: BG colour), [2] TEST (colour bars instead of the frame)
//   0x04 STATUS  R  [0] COMMIT_PENDING, [1] VBLANK, [2] UNDERRUN (sticky: a line's fetch wasn't
//                   done when it was shown), [31:16] frames shown. W 1 to bit 2 clears UNDERRUN
//   0x08 COMMIT  W  any write: copy the rectangle registers into the ones being drawn at the
//                   start of the next vertical blank, so a set of boxes changes all at once
//   0x0C BG      RW [11:0] RGB444 background
//   0x40 + 8i    RECT i POS RW [7:0] x0, [15:8] y0, [23:16] x1, [31:24] y1, frame pixels, inclusive
//   0x44 + 8i    RECT i CFG RW [11:0] RGB444, [16] ENABLE, [17] FILL (solid; else a 2-pixel border)
// Rectangle 0 is drawn over 1, and so on. A rectangle with x1 < x0 or y1 < y0 draws nothing.
//
// Frame RAM layout (video_eth.sv): planar R, G, B, 160x120 bytes each, pixel >> 1 (0..127).
// Shown as the top 4 bits of each 7-bit value.
module vga_overlay #(
    parameter int FW = 14                  // frame RAM word address bits
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          stb,
    input  logic          we,
    input  logic [31:0]   adr,
    input  logic [31:0]   dat_w,
    input  logic [3:0]    sel,
    output logic          ack,
    output logic [31:0]   dat_r,
    // frame RAM read port, on vclk: a request granted in cycle t has its word in cycle t+1
    input  logic          vclk,
    output logic          rd_req,
    output logic [FW-1:0] rd_addr,
    input  logic          rd_gnt,
    input  logic [31:0]   rd_data,
    // pins
    output logic [3:0]    vga_r,
    output logic [3:0]    vga_g,
    output logic [3:0]    vga_b,
    output logic          vga_hs,
    output logic          vga_vs,
    output logic          sof                // testbench: with the outputs of pixel (0, 0)
);
    localparam int NR = 8;
    localparam int H_VIS = 640, H_FP = 16, H_SY = 96, H_TOT = 800;
    localparam int V_VIS = 480, V_FP = 10, V_SY = 2,  V_TOT = 525;
    localparam int PLANE_W = 4800;         // words per plane

    // ---- registers (clk) ---------------------------------------------------------------
    logic [2:0]  ctrl;
    logic [11:0] bg;
    logic [31:0] pos_s [NR];
    logic [13:0] cfg_s [NR];               // [11:0] colour, [12] ENABLE, [13] FILL
    logic        commit_req, commit_ack, underrun_clr_tgl, underrun;
    logic        vblank;
    logic [15:0] frames;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack <= 1'b0; ctrl <= '0; bg <= '0; commit_req <= 1'b0; underrun_clr_tgl <= 1'b0;
            for (int i = 0; i < NR; i++) begin pos_s[i] <= '0; cfg_s[i] <= '0; end
        end else begin
            ack <= stb;
            if (stb && we) begin
                if (adr[6]) begin
                    if (!adr[2]) begin
                        for (int b = 0; b < 4; b++)
                            if (sel[b]) pos_s[adr[5:3]][8*b +: 8] <= dat_w[8*b +: 8];
                    end else begin
                        if (sel[0]) cfg_s[adr[5:3]][7:0]   <= dat_w[7:0];
                        if (sel[1]) cfg_s[adr[5:3]][11:8]  <= dat_w[11:8];
                        if (sel[2]) cfg_s[adr[5:3]][13:12] <= dat_w[17:16];
                    end
                end else case (adr[5:2])
                    4'h0: if (sel[0]) ctrl <= dat_w[2:0];
                    4'h1: if (sel[0] && dat_w[2]) underrun_clr_tgl <= !underrun_clr_tgl;
                    4'h2: commit_req <= !commit_ack;
                    4'h3: begin
                        if (sel[0]) bg[7:0]  <= dat_w[7:0];
                        if (sel[1]) bg[11:8] <= dat_w[11:8];
                    end
                    default: ;
                endcase
            end
        end
    end
    always_ff @(posedge clk) begin
        if (stb && !we) begin
            if (adr[6])
                dat_r <= adr[2] ? {14'd0, cfg_s[adr[5:3]][13:12], 4'd0, cfg_s[adr[5:3]][11:0]} : pos_s[adr[5:3]];
            else case (adr[5:2])
                4'h0:    dat_r <= {29'd0, ctrl};
                4'h1:    dat_r <= {frames, 13'd0, underrun, vblank, commit_req != commit_ack};
                4'h3:    dat_r <= {20'd0, bg};
                default: dat_r <= 32'd0;
            endcase
        end
    end

    // ---- timing (vclk) -----------------------------------------------------------------
    logic        ce;                       // pixel clock enable, every other vclk
    logic [9:0]  hc, vc;
    always_ff @(posedge vclk or negedge rst_n) begin
        if (!rst_n) begin
            ce <= 1'b0; hc <= '0; vc <= '0; frames <= '0;
        end else begin
            ce <= !ce;
            if (ce) begin
                if (hc == 10'(H_TOT - 1)) begin
                    hc <= '0;
                    if (vc == 10'(V_TOT - 1)) vc <= '0;
                    else vc <= vc + 10'd1;
                    if (vc == 10'(V_VIS - 1)) frames <= frames + 16'd1;
                end else hc <= hc + 10'd1;
            end
        end
    end
    assign vblank = vc >= 10'(V_VIS);

    // the rectangles being drawn, loaded at the first pixel clock of the vertical blank
    logic [31:0] pos [NR];
    logic [13:0] cfg [NR];
    logic        blank_start;
    assign blank_start = ce && hc == '0 && vc == 10'(V_VIS);
    always_ff @(posedge vclk or negedge rst_n) begin
        if (!rst_n) begin
            commit_ack <= 1'b0;
            for (int i = 0; i < NR; i++) begin pos[i] <= '0; cfg[i] <= '0; end
        end else if (blank_start && commit_req != commit_ack) begin
            commit_ack <= commit_req;
            for (int i = 0; i < NR; i++) begin pos[i] <= pos_s[i]; cfg[i] <= cfg_s[i]; end
        end
    end

    // ---- line fetch (vclk) ---------------------------------------------------------------
    // Row r (scan lines 4r..4r+3) shows line buffer r & 1 while row r + 1 is fetched into the
    // other one, starting at the first clock of scan line 4r. Row 0 is fetched in the last
    // blank line. 120 words: R, G, B, 40 each.
    logic [15:0] lb_r [80], lb_g [80], lb_b [80];   // [buffer * 40 + word], 4 pixels of 4 bits
    logic        busy, pend;
    logic [6:0]  f_row;                    // row being fetched
    logic [1:0]  f_pl, d_pl;               // plane of the next request / of the word arriving
    logic [5:0]  f_w, d_w;
    logic        d_buf;
    logic        start;
    logic [6:0]  start_row;
    assign start     = ce && hc == '0 && (vc == 10'(V_TOT - 1) || (vc < 10'(V_VIS - 4) && vc[1:0] == 2'd0));
    assign start_row = vc == 10'(V_TOT - 1) ? 7'd0 : 7'(vc[9:2]) + 7'd1;

    // rd_addr walks row * 40 + w through the R plane, then the same words of G and B
    logic [FW-1:0] f_addr;
    assign rd_req  = busy;
    assign rd_addr = f_addr;

    logic [15:0] nib;
    always_comb
        for (int k = 0; k < 4; k++) nib[4*k +: 4] = rd_data[8*k + 3 +: 4];

    // the row each buffer holds, for the underrun check
    logic [6:1]  have [2];                 // buffer b only ever holds rows with row[0] == b
    logic        valid [2];
    always_ff @(posedge vclk or negedge rst_n) begin
        if (!rst_n) begin
            busy <= 1'b0; pend <= 1'b0; f_row <= '0; f_pl <= '0; f_w <= '0; f_addr <= '0;
            have[0] <= '0; have[1] <= '0; valid[0] <= 1'b0; valid[1] <= 1'b0;
        end else begin
            pend <= busy && rd_gnt;
            if (busy && rd_gnt) begin
                f_addr <= f_w == 6'd39 ? f_addr + FW'(PLANE_W - 39) : f_addr + FW'(1);
                if (f_w == 6'd39) begin
                    f_w <= '0;
                    if (f_pl == 2'd2) begin
                        busy <= 1'b0;
                        have[f_row[0]]  <= f_row[6:1];
                        valid[f_row[0]] <= 1'b1;
                    end else f_pl <= f_pl + 2'd1;
                end else f_w <= f_w + 6'd1;
            end
            if (start) begin                   // a fetch still running here has underrun already
                busy <= 1'b1; f_row <= start_row; f_pl <= '0; f_w <= '0;
                f_addr <= FW'({start_row, 5'd0}) + FW'({start_row, 3'd0});   // row * 40
                valid[start_row[0]] <= 1'b0;
            end
        end
    end
    always_ff @(posedge vclk) begin
        if (busy && rd_gnt) begin d_pl <= f_pl; d_w <= f_w; d_buf <= f_row[0]; end
        if (pend) begin
            if (d_pl == 2'd0) lb_r[7'({d_buf, 5'd0}) + 7'({d_buf, 3'd0}) + 7'(d_w)] <= nib;
            if (d_pl == 2'd1) lb_g[7'({d_buf, 5'd0}) + 7'({d_buf, 3'd0}) + 7'(d_w)] <= nib;
            if (d_pl == 2'd2) lb_b[7'({d_buf, 5'd0}) + 7'({d_buf, 3'd0}) + 7'(d_w)] <= nib;
        end
    end

    // UNDERRUN: a visible row starts and its buffer doesn't hold it. Not in the frame a reset
    // lands in, whose row 0 was never fetched
    logic        primed;
    logic        row_start;
    logic [6:0]  row;
    logic        ur_clr_q;
    assign row   = 7'(vc[9:2]);
    assign row_start = ce && hc == '0 && vc < 10'(V_VIS) && vc[1:0] == 2'd0;
    always_ff @(posedge vclk or negedge rst_n) begin
        if (!rst_n) begin underrun <= 1'b0; ur_clr_q <= 1'b0; primed <= 1'b0; end
        else begin
            ur_clr_q <= underrun_clr_tgl;
            if (start && vc == 10'(V_TOT - 1)) primed <= 1'b1;
            if (ur_clr_q != underrun_clr_tgl) underrun <= 1'b0;
            if (row_start && primed && (!valid[row[0]] || have[row[0]] != row[6:1])) underrun <= 1'b1;
        end
    end

    // ---- pixel (vclk, at ce) -----------------------------------------------------------------
    logic        vis;
    logic [7:0]  fx;
    logic [6:0]  lbi;
    logic [1:0]  k;
    logic [11:0] frame_px, bar_px, base_px, px;
    assign vis = hc < 10'(H_VIS) && vc < 10'(V_VIS);
    assign fx  = hc[9:2];
    assign k   = fx[1:0];
    assign lbi = 7'({vc[2], 5'd0}) + 7'({vc[2], 3'd0}) + 7'(fx[7:2]);   // (row & 1) * 40 + fx / 4
    assign frame_px = {lb_r[lbi][4*k +: 4], lb_g[lbi][4*k +: 4], lb_b[lbi][4*k +: 4]};
    // colour bars: 8 bars of 80, white yellow cyan green magenta red blue black
    always_comb begin
        logic [2:0] bar;
        bar = 3'(hc / 10'd80);
        case (bar)
            3'd0: bar_px = 12'hFFF;
            3'd1: bar_px = 12'hFF0;
            3'd2: bar_px = 12'h0FF;
            3'd3: bar_px = 12'h0F0;
            3'd4: bar_px = 12'hF0F;
            3'd5: bar_px = 12'hF00;
            3'd6: bar_px = 12'h00F;
            default: bar_px = 12'h000;
        endcase
    end
    assign base_px = ctrl[2] ? bar_px : ctrl[1] ? frame_px : bg;

    // rectangles, in screen pixels: x0 * 4 .. x1 * 4 + 3
    logic [NR-1:0] hit;
    always_comb begin
        for (int i = 0; i < NR; i++) begin
            logic [9:0] X0, X1, Y0, Y1;
            logic       in, edge_;
            X0 = {pos[i][7:0], 2'b00};
            Y0 = {pos[i][15:8], 2'b00};
            X1 = {pos[i][23:16], 2'b11};
            Y1 = {pos[i][31:24], 2'b11};
            in    = hc >= X0 && hc <= X1 && vc >= Y0 && vc <= Y1;
            edge_ = hc <= X0 + 10'd1 || hc + 10'd1 >= X1 || vc <= Y0 + 10'd1 || vc + 10'd1 >= Y1;
            hit[i] = cfg[i][12] && in && (cfg[i][13] || edge_);
        end
    end
    always_comb begin
        px = base_px;
        for (int i = NR - 1; i >= 0; i--)
            if (hit[i]) px = cfg[i][11:0];
    end

    (* IOB = "TRUE" *) logic [11:0] rgb_o;
    (* IOB = "TRUE" *) logic        hs_o, vs_o;
    always_ff @(posedge vclk or negedge rst_n) begin
        if (!rst_n) begin
            rgb_o <= '0; hs_o <= 1'b1; vs_o <= 1'b1; sof <= 1'b0;
        end else if (ce) begin
            rgb_o <= (vis && ctrl[0]) ? px : 12'd0;
            hs_o  <= !(hc >= 10'(H_VIS + H_FP) && hc < 10'(H_VIS + H_FP + H_SY));
            vs_o  <= !(vc >= 10'(V_VIS + V_FP) && vc < 10'(V_VIS + V_FP + V_SY));
            sof   <= hc == '0 && vc == '0;
        end
    end
    assign {vga_r, vga_g, vga_b} = rgb_o;
    assign vga_hs = hs_o;
    assign vga_vs = vs_o;
endmodule
