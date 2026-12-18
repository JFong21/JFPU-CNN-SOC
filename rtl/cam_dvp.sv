// OV7670-style DVP camera input for the smart camera: RGB565 in, the detector's frame RAM format
// out (160x120, planar R, G, B, pixel >> 1), written through video_eth's frame RAM port B the way
// eth_rx writes it. A completed frame pulses the same FRAME_READY as an Ethernet frame, so the
// firmware's inference path doesn't change.
//
// The camera's pins are sampled on vclk (eth_clk, 50 MHz), not clocked by PCLK: PCLK can go on
// any pin and there is no third clock domain. That needs PCLK <= vclk / 4 (12.5 MHz), so each
// PCLK half period gets about two samples, and one at worst; the firmware sets the sensor's
// clock divider for 6.25 MHz, which leaves a margin. Data is taken on PCLK's rising edge (the
// OV7670 changes it after the falling edge).
//
// A frame is VSYNC high (the blank) to the next VSYNC high. Bytes are counted while HREF is
// high, two per pixel. With DECIM the sensor sends 320x240 (QVGA) and every other pixel of every
// other line is kept; without, it sends 160x120 (QQVGA). Lines and pixels past 160x120 are dropped.
//
// Registers on the bus clock (video_sys puts this at 0x150F_0000):
//   0x00 CTRL    RW [0] RUN (capture every frame), [1] OWN (the camera writes the frame RAM and
//                   raises FRAME_READY; Ethernet video packets don't), [2] DECIM, [3] SWAP (the
//                   two bytes of a pixel come low byte first), [4] XCLK_ON (25 MHz to the sensor),
//                   [8] RESET_N pin, [9] PWDN pin
//   0x04 ARM     W  capture the next whole frame, then stop (single shot; RUN = 0)
//   0x08 STATUS  R  [0] CAPTURING (a frame is being written), [1] ARMED, [2] FAST (sticky: two
//                   PCLK rising edges under 3 vclk apart, PCLK over ~16 MHz: too fast to sample
//                   reliably), [31:16] frames captured. W 1 to bit 2 clears FAST
//   0x0C SIZE    R  of the last frame, captured or not: [10:0] bytes in its last line, [25:16]
//                   lines (both stop at their maximum). Bring-up: QVGA RGB565 reads 640 x 240
//   0x10 SCCB    RW [0] SIOC, [1] SIOD (0 drives the line low, 1 lets the pull-up have it),
//                   R [2] SIOD as the pin reads. Bit-banged by firmware like the PHY's MDIO
//   0x14 SHORT   R  captures that ended before all 120 rows were written (the sensor sends
//                   the wrong size or format). They don't raise FRAME_READY. A capture always
//                   starts at a VSYNC, so turning RUN on or writing ARM mid-frame is safe
module cam_dvp #(
    parameter int FW = 14,                 // frame RAM word address bits
    parameter int W = 160, H = 120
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
    // frame RAM write port and FRAME_READY, on vclk
    input  logic          vclk,
    output logic          own,             // CTRL.OWN (bus clock)
    output logic [3:0]    fr_we,
    output logic [FW-1:0] fr_addr,
    output logic [7:0]    fr_px,
    output logic          frame_tgl,       // toggles when a frame completes
    output logic [15:0]   frame_id,        // frames captured, with frame_tgl
    // pins
    input  logic          pclk,
    input  logic          href,
    input  logic          vsync,
    input  logic [7:0]    d,
    output logic          xclk,
    output logic          cam_rst_n,
    output logic          cam_pwdn,
    output logic          sioc,
    output logic          siod_oe,         // drive SIOD low
    input  logic          siod_i
);
    localparam int PLANE = W * H;

    // ---- registers (clk) ---------------------------------------------------------------
    logic [4:0]  ctrl;
    logic [1:0]  pins;                     // CTRL[9:8]
    logic [1:0]  sccb;
    logic        arm_tgl, ovr_clr_tgl;
    logic        capturing, armed, fast;
    logic [10:0] last_bytes;
    logic [9:0]  last_lines;
    logic [15:0] short_cnt;
    assign own       = ctrl[1];
    assign cam_rst_n = pins[0];
    assign cam_pwdn  = pins[1];
    assign sioc      = sccb[0];
    assign siod_oe   = !sccb[1];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack <= 1'b0; ctrl <= '0; pins <= '0; sccb <= 2'b11; arm_tgl <= 1'b0; ovr_clr_tgl <= 1'b0;
        end else begin
            ack <= stb;
            if (stb && we) case (adr[4:2])
                3'd0: begin
                    if (sel[0]) ctrl <= dat_w[4:0];
                    if (sel[1]) pins <= dat_w[9:8];
                end
                3'd1: arm_tgl <= !arm_tgl;
                3'd2: if (sel[0] && dat_w[2]) ovr_clr_tgl <= !ovr_clr_tgl;
                3'd4: if (sel[0]) sccb <= dat_w[1:0];
                default: ;
            endcase
        end
    end
    logic siod_s1, siod_s2;
    always_ff @(posedge clk) begin
        siod_s1 <= siod_i;
        siod_s2 <= siod_s1;
        if (stb && !we) case (adr[4:2])
            3'd0:    dat_r <= {22'd0, pins, 3'd0, ctrl};
            3'd2:    dat_r <= {frame_id, 13'd0, fast, armed, capturing};
            3'd3:    dat_r <= {6'd0, last_lines, 5'd0, last_bytes};
            3'd4:    dat_r <= {29'd0, siod_s2, sccb};
            3'd5:    dat_r <= {16'd0, short_cnt};
            default: dat_r <= 32'd0;
        endcase
    end

    // ---- pins (vclk) ---------------------------------------------------------------------
    (* IOB = "TRUE" *) logic pclk_i, href_i, vs_i;
    (* IOB = "TRUE" *) logic [7:0] d_i;
    logic       pclk_q, pclk_qq, href_q, vs_q, vs_qq;
    logic       pedge, vs_rise, short_level;
    logic [1:0] since;                     // vclk since the last PCLK rising edge, saturating at 3
    logic [7:0] d_q;
    always_ff @(posedge vclk) begin
        pclk_i <= pclk; href_i <= href; vs_i <= vsync; d_i <= d;
        pclk_q <= pclk_i; href_q <= href_i; vs_q <= vs_i; d_q <= d_i;   // second stage: metastability
        pclk_qq <= pclk_q; vs_qq <= vs_q;
        since   <= pedge ? 2'd0 : since == 2'd3 ? 2'd3 : since + 2'd1;
    end
    assign short_level = pedge && since < 2'd2;   // rising edges under 3 vclk apart
    assign pedge   = pclk_q && !pclk_qq;
    assign vs_rise = vs_q && !vs_qq;

    (* IOB = "TRUE" *) logic xclk_o;
    always_ff @(posedge vclk or negedge rst_n) begin
        if (!rst_n) xclk_o <= 1'b0;
        else        xclk_o <= ctrl[4] ? !xclk_o : 1'b0;
    end
    assign xclk = xclk_o;

    // ---- capture (vclk) ------------------------------------------------------------------------
    logic        arm_q, ovr_clr_q;
    logic        href_d;                   // HREF at the previous PCLK edge
    logic [10:0] nbytes;                   // bytes in this line
    logic [9:0]  nlines;                   // lines in this frame
    logic [7:0]  hi;                       // first byte of the pixel
    logic [6:0]  good_rows;                // rows 0..119 of the output written whole
    logic        decim;
    assign decim = ctrl[2];

    // the pixel completed by this edge's byte
    logic [9:0]  sx, sy;
    logic        keep;
    logic [7:0]  ox;
    logic [6:0]  oy;
    logic [15:0] rgb;
    assign sx   = nbytes[10:1];
    assign sy   = nlines;
    assign ox   = decim ? sx[8:1] : sx[7:0];
    assign oy   = decim ? sy[7:1] : sy[6:0];
    assign keep = capturing && href_q && nbytes[0] &&
                  (decim ? (!sx[0] && !sy[0] && sx < 10'(2 * W) && sy < 10'(2 * H)) : (sx < 10'(W) && sy < 10'(H)));
    assign rgb  = ctrl[3] ? {d_q, hi} : {hi, d_q};

    // three byte writes per pixel: R, G, B planes
    logic [1:0]  wr_n;                     // writes left
    logic [14:0] wr_base;                  // byte address of the pixel in the R plane, < 19200
    logic [6:0]  r7, g7, b7, wr_byte;
    logic [15:0] wr_adr;                   // < 57600
    assign wr_byte = wr_n == 2'd3 ? r7 : wr_n == 2'd2 ? g7 : b7;
    assign wr_adr  = wr_n == 2'd3 ? 16'(wr_base) : wr_n == 2'd2 ? 16'(wr_base) + 16'(PLANE) : 16'(wr_base) + 16'(2 * PLANE);
    assign fr_we   = wr_n != 2'd0 ? 4'd1 << wr_adr[1:0] : 4'd0;
    assign fr_addr = wr_adr[FW+1:2];
    assign fr_px   = {1'b0, wr_byte};

    logic        line_ok;
    assign line_ok = nbytes >= 11'(decim ? 4 * W : 2 * W);
    logic        row_line;                 // this sensor line is a kept output row
    assign row_line = decim ? (!sy[0] && sy < 10'(2 * H)) : (sy < 10'(H));

`ifndef SYNTHESIS
    // the claim above: a pixel never lands on writes in flight
    always_ff @(posedge vclk) if (rst_n && pedge && href_q && href_d && keep)
        assert (wr_n == 2'd0) else $error("cam_dvp: pixel while %0d writes left", wr_n);
`endif

    // the pixel's data path: no reset needed, wr_n says when it's valid
    always_ff @(posedge vclk) if (pedge) begin
        if (href_q && (!nbytes[0] || !href_d)) hi <= d_q;
        if (href_q && href_d && keep) begin
            wr_base <= 15'({oy, 7'd0}) + 15'({oy, 5'd0}) + 15'(ox);   // oy * 160 + ox
            r7 <= {rgb[15:11], rgb[15:14]};
            g7 <= {rgb[10:5], rgb[10]};
            b7 <= {rgb[4:0], rgb[4:3]};
        end
    end

    // a single shot (ARM) that ends short tries again on the next frame, until one is whole
    logic shot, retry;
    assign retry = shot && capturing && good_rows != 7'(H);

    always_ff @(posedge vclk or negedge rst_n) begin
        if (!rst_n) begin
            shot <= 1'b0; arm_q <= 1'b0; ovr_clr_q <= 1'b0; capturing <= 1'b0; armed <= 1'b0; fast <= 1'b0;
            href_d <= 1'b0; nbytes <= '0; nlines <= '0; good_rows <= '0; wr_n <= '0;
            frame_tgl <= 1'b0; frame_id <= '0; last_bytes <= '0; last_lines <= '0; short_cnt <= '0;
        end else begin
            arm_q     <= arm_tgl;
            ovr_clr_q <= ovr_clr_tgl;
            if (arm_q != arm_tgl) armed <= 1'b1;
            if (ovr_clr_q != ovr_clr_tgl) fast <= 1'b0;
            if (short_level) fast <= 1'b1;
            if (wr_n != 2'd0) wr_n <= wr_n - 2'd1;

            if (pedge) begin
                href_d <= href_q;
                if (href_q) begin
                    if (!href_d) nbytes <= 11'd1;                  // first byte of a line
                    else if (nbytes != 11'h7FF) nbytes <= nbytes + 11'd1;
                end else if (href_d) begin                         // line ended
                    if (nlines != 10'h3FF) nlines <= nlines + 10'd1;
                    last_bytes <= nbytes;
                    if (capturing && row_line && line_ok) good_rows <= good_rows + 7'd1;
                end
                // nbytes odd: this is byte 2. PCLK edges are at least 2 vclk apart, so pixels are
                // at least 4: the last pixel's 3 writes are done
                if (href_q && href_d && keep) wr_n <= 2'd3;
            end

            if (vs_rise) begin                                     // a frame ends, the next begins
                last_lines <= nlines;
                if (capturing) begin
                    if (good_rows == 7'(H)) begin
                        frame_tgl <= !frame_tgl;
                        frame_id  <= frame_id + 16'd1;
                    end else if (short_cnt != 16'hFFFF) short_cnt <= short_cnt + 16'd1;
                end
                capturing <= ctrl[0] || armed || (arm_q != arm_tgl) || retry;
                shot      <= !ctrl[0] && (armed || (arm_q != arm_tgl) || retry);
                armed <= 1'b0;
                nlines <= '0; good_rows <= '0; href_d <= 1'b0;
            end
        end
    end
endmodule
