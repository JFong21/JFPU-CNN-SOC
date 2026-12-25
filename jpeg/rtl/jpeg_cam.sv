// OV7670 DVP input for the JPEG camera: the sensor's RGB565 bytes in, one pixel a beat out in
// raster order with first-of-frame / first-of-line flags, for jpeg_enc. No size is assumed:
// the encoder keeps the first w16 x 16 pixels of the first h16 x 16 lines (the sensor is set to
// QVGA, 320x240, by ov7670_init).
//
// As rtl/cam_dvp.sv (the smart camera's input): the pins are sampled on the 50 MHz clock, not
// clocked by PCLK, so PCLK must stay under ~12.5 MHz (ov7670_init sets 6.25 MHz); data is taken
// on PCLK's rising edge, two bytes a pixel, high byte first, while HREF is high. A frame starts
// at VSYNC's rising edge (the sensor's blank); its first pixel carries px_sof. With run low
// nothing comes out (the frame in progress ends at once; the encoder finishes it stale).
module jpeg_cam (
    input  logic        clk,                 // 50 MHz
    input  logic        rst_n,
    input  logic        run,
    input  logic        xclk_on,
    // pins
    input  logic        pclk,
    input  logic        href,
    input  logic        vsync,
    input  logic [7:0]  d,
    output logic        xclk,                // 25 MHz to the sensor
    // pixels
    output logic        px_valid,
    output logic        px_sof,
    output logic        px_sol,
    output logic [15:0] px_data,
    output logic [15:0] n_frames              // VSYNCs seen
);
    (* IOB = "TRUE" *) logic pclk_i, href_i, vs_i;
    (* IOB = "TRUE" *) logic [7:0] d_i;
    logic       pclk_q, pclk_qq, href_q, vs_q, vs_qq;
    logic [7:0] d_q;
    always_ff @(posedge clk) begin
        pclk_i <= pclk; href_i <= href; vs_i <= vsync; d_i <= d;
        pclk_q <= pclk_i; href_q <= href_i; vs_q <= vs_i; d_q <= d_i;
        pclk_qq <= pclk_q; vs_qq <= vs_q;
    end
    logic pedge, vs_rise;
    assign pedge   = pclk_q && !pclk_qq;
    assign vs_rise = vs_q && !vs_qq;

    (* IOB = "TRUE" *) logic xclk_o;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) xclk_o <= 1'b0;
        else        xclk_o <= xclk_on ? !xclk_o : 1'b0;
    end
    assign xclk = xclk_o;

    logic       infr;                        // in a frame we are passing on
    logic       href_d;                      // HREF at the previous PCLK edge
    logic       odd;                         // the next byte is a pixel's second
    logic       first_px, line_px;           // the next pixel is the frame's / the line's first
    logic [7:0] hi;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            infr <= 1'b0; href_d <= 1'b0; odd <= 1'b0; first_px <= 1'b0; line_px <= 1'b0; hi <= '0;
            px_valid <= 1'b0; px_sof <= 1'b0; px_sol <= 1'b0; px_data <= '0; n_frames <= '0;
        end else begin
            px_valid <= 1'b0;
            if (!run) infr <= 1'b0;
            if (vs_rise) begin
                infr <= run; first_px <= 1'b1; href_d <= 1'b0; n_frames <= n_frames + 1'b1;
            end else if (pedge) begin
                href_d <= href_q;
                if (href_q && !href_d) begin odd <= 1'b0; line_px <= 1'b1; end
                if (href_q) begin
                    if (!odd || !href_d) begin
                        hi  <= d_q;
                        odd <= 1'b1;
                    end else begin
                        odd <= 1'b0;
                        if (infr) begin
                            px_valid <= 1'b1; px_data <= {hi, d_q};
                            px_sof <= first_px; px_sol <= line_px;
                        end
                        first_px <= 1'b0; line_px <= 1'b0;
                    end
                end
            end
        end
    end
endmodule
