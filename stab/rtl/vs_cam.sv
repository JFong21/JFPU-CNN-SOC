// The camera input: an OV7670's RGB565 pixels (from jpeg/rtl/jpeg_cam.sv, QVGA 320x240 set by
// jpeg/rtl/ov7670_init.sv) turned into the stabilizer's video input, the same line-pair byte
// stream vs_udp makes from Ethernet (vs_in.sv describes it). So the core cannot tell the two
// sources apart; the board top picks one (BTNU).
//
// Colour (vs_model.cam_pixels is the spec, bit for bit): RGB565 widened to 8 bits by repeating
// the top bits, then JFIF full range in 8-bit integer weights:
//   Y  = (77 R + 150 G + 29 B + 128) >> 8                       per pixel
//   Cb = 128 + ((-43 sR - 85 sG + 128 sB + 512) >> 10)           per 2x2 block, s = the block's
//   Cr = 128 + ((128 sR - 107 sG - 21 sB + 512) >> 10)           sums (4 pixels), clamped 0..255
//
// A line pair (rows 2p, 2p+1) is collected in one half of a 2 x 1024-byte buffer: luma bytes as
// pixels come, a horizontal pixel pair's RGB sums kept for the even row in csum, the block's
// chroma written with the odd row. When the pair's last pixel is in, the pair goes out at a byte
// a clock (960 clocks, well inside the ~5,000 clocks a camera line takes) while the next pair
// fills the other half. Pair 0 carries "new frame"; the first frame after run rises also "new
// stream". Pixels past column 319 or row 239 are ignored; a frame that restarts (VSYNC) in the
// middle of a pair drops that pair. A pair goes out only when its odd row's last pixel comes, so a
// short odd row loses its pair (vs_in then keeps that pair's older rows); a short even row leaves
// its missing pixels' old bytes. Pixels must come at least 3 clocks apart (jpeg_cam: 16).
module vs_cam (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        run,
    // pixels (jpeg_cam)
    input  logic        px_valid,
    input  logic        px_sof,
    input  logic        px_sol,
    input  logic [15:0] px_data,
    // video input (to vs_in)
    output logic        vin_valid,
    output logic [7:0]  vin_data,
    output logic        vin_sop,
    output logic [6:0]  vin_pair,
    output logic        vin_newf,
    output logic        vin_news,
    output logic [31:0] n_pairs,        // pairs sent
    output logic [31:0] n_busy          // pairs dropped: the previous one still going out
);
    // ---- colour ---------------------------------------------------------------------------------
    logic [7:0] r8, g8, b8;
    assign r8 = {px_data[15:11], px_data[15:13]};
    assign g8 = {px_data[10:5], px_data[10:9]};
    assign b8 = {px_data[4:0], px_data[4:2]};
    logic [16:0] ysum;
    assign ysum = 17'd77 * r8 + 17'd150 * g8 + 17'd29 * b8 + 17'd128;

    // ---- where the pixel goes -----------------------------------------------------------------------
    logic [8:0] col;                    // this pixel's column / row (from the flags)
    logic [8:0] row;
    logic [8:0] ncol, nrow;
    logic       infr;                   // inside a frame (since px_sof, run high)
    logic       news_pend;              // the next frame starts a stream
    logic       frame_news;             // this frame does
    always_comb begin
        ncol = px_sol ? 9'd0 : col + 9'd1;
        nrow = px_sof ? 9'd0 : (px_sol ? row + 9'd1 : row);
    end

    logic        wb;                    // the buffer half being filled
    logic [9:0]  wa;
    logic [7:0]  wd;
    logic        we;
    logic [7:0]  pbuf [2048];
    always_ff @(posedge clk) if (we) pbuf[{wb, wa}] <= wd;

    logic [9:0]  hr, hg, hb;            // the even pixel of a horizontal pair (first of two)
    logic [9:0]  csum_r [160], csum_g [160], csum_b [160];
    logic [10:0] sr, sg, sb;            // the 2x2 block's sums (odd row, odd column)
    logic signed [20:0] cbs, crs;
    logic [7:0]  cbv, crv;
    logic [7:0]  k_q;                   // the block's index (chroma byte place)
    logic [1:0]  cph;                   // chroma writes to do: 2 = Cb next, 1 = Cr next
    logic        pair_end;              // the pair's last chroma write is happening
    logic [6:0]  fill_pair;

    always_comb begin
        cbs = 21'sd512 - 21'sd43 * $signed({1'b0, sr}) - 21'sd85 * $signed({1'b0, sg}) + 21'sd128 * $signed({1'b0, sb});
        crs = 21'sd512 + 21'sd128 * $signed({1'b0, sr}) - 21'sd107 * $signed({1'b0, sg}) - 21'sd21 * $signed({1'b0, sb});
        cbv = clamp8(21'sd128 + (cbs >>> 10));
        crv = clamp8(21'sd128 + (crs >>> 10));
    end
    function automatic logic [7:0] clamp8(logic signed [20:0] v);
        return v < 0 ? 8'd0 : (v > 255 ? 8'd255 : 8'(v));
    endfunction

    // ---- sending ---------------------------------------------------------------------------------
    logic        tx_busy;
    logic        tb;                    // the half being sent
    logic [9:0]  ta;                    // its next byte
    logic        t_v;                   // a byte read last clock
    logic        t_first;
    logic [6:0]  tx_pair;
    logic        tx_news;
    logic [7:0]  rd;
    always_ff @(posedge clk) rd <= pbuf[{tb, ta}];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            col <= '0; row <= '0; infr <= 1'b0; news_pend <= 1'b1; frame_news <= 1'b0;
            wb <= 1'b0; wa <= '0; wd <= '0; we <= 1'b0; hr <= '0; hg <= '0; hb <= '0;
            sr <= '0; sg <= '0; sb <= '0; k_q <= '0; cph <= '0; pair_end <= 1'b0; fill_pair <= '0;
            tx_busy <= 1'b0; tb <= 1'b0; ta <= '0; t_v <= 1'b0; t_first <= 1'b0; tx_pair <= '0; tx_news <= 1'b0;
            vin_valid <= 1'b0; vin_data <= '0; vin_sop <= 1'b0; vin_pair <= '0; vin_newf <= 1'b0; vin_news <= 1'b0;
            n_pairs <= '0; n_busy <= '0;
        end else begin
            we <= 1'b0;
            pair_end <= 1'b0;
            if (!run) begin infr <= 1'b0; news_pend <= 1'b1; end
            // chroma writes after the odd pixel of an odd row
            if (cph == 2'd2) begin
                we <= 1'b1; wa <= 10'd640 + {1'b0, k_q, 1'b0}; wd <= cbv; cph <= 2'd1;
            end else if (cph == 2'd1) begin
                we <= 1'b1; wa <= 10'd641 + {1'b0, k_q, 1'b0}; wd <= crv; cph <= 2'd0;
                if (k_q == 8'd159) pair_end <= 1'b1;
            end
            if (px_valid && run) begin
                if (px_sof) begin
                    infr <= 1'b1; frame_news <= news_pend; news_pend <= 1'b0;
                end
                col <= ncol; row <= nrow;
                if ((infr || px_sof) && ncol < 9'd320 && nrow < 9'd240) begin
                    we <= 1'b1; wa <= nrow[0] ? 10'd320 + 10'(ncol) : 10'(ncol); wd <= ysum[15:8];
                    fill_pair <= nrow[7:1];
                    if (!ncol[0]) begin
                        hr <= {2'b0, r8}; hg <= {2'b0, g8}; hb <= {2'b0, b8};
                    end else if (!nrow[0]) begin
                        csum_r[ncol[8:1]] <= hr + r8; csum_g[ncol[8:1]] <= hg + g8; csum_b[ncol[8:1]] <= hb + b8;
                    end else begin
                        sr <= 11'(csum_r[ncol[8:1]]) + 11'(hr) + 11'(r8);
                        sg <= 11'(csum_g[ncol[8:1]]) + 11'(hg) + 11'(g8);
                        sb <= 11'(csum_b[ncol[8:1]]) + 11'(hb) + 11'(b8);
                        k_q <= ncol[8:1]; cph <= 2'd2;
                    end
                end
            end
            // a whole pair: send it (unless the last one is still going), fill the other half
            if (pair_end) begin
                if (!tx_busy) begin
                    tx_busy <= 1'b1; tb <= wb; ta <= '0; t_first <= 1'b1; tx_pair <= fill_pair;
                    tx_news <= frame_news && fill_pair == 7'd0;
                    wb <= !wb;
                end else n_busy <= n_busy + 1'b1;
            end
            // send: read one byte a clock, present it the next
            t_v <= 1'b0;
            if (tx_busy) begin
                t_v <= 1'b1;
                ta <= ta + 1'b1;
                if (ta == 10'd959) tx_busy <= 1'b0;
            end
            vin_valid <= t_v;
            vin_data  <= rd;
            vin_sop   <= t_v && t_first;
            vin_pair  <= tx_pair;
            vin_newf  <= t_v && t_first && tx_pair == 7'd0;
            vin_news  <= t_v && t_first && tx_news;
            if (t_v && t_first) begin t_first <= 1'b0; n_pairs <= n_pairs + 1'b1; end
        end
    end
endmodule
