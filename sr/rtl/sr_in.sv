// The input writer: the video source's bytes into the frame buffer being written (the upscaler's
// version of stab/rtl/vs_in.sv, for 160 x 120 frames).
//
// The video input is a byte stream of LINE PAIRS. A line pair is 480 bytes: luma row 2p (160
// bytes), luma row 2p+1 (160), then chroma row p as 80 (Cb, Cr) pairs. vin_sop comes with a
// pair's first byte, and with it vin_pair = p (0..59) and vin_newf: this pair starts a new frame.
// The bytes of a pair come in order, with any gaps; pairs may be missing (their rows keep
// whatever the buffer held), but a pair, once started, is whole.
//
// A frame opens at a pair with vin_newf (the buffer controller gives a free buffer, or none: then
// the frame's pairs are dropped) and closes after pair 59, or when the next frame opens (in the
// same clock, so there is never a second frame being written).
module sr_in import sr_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        vin_valid,
    input  logic [7:0]  vin_data,
    input  logic        vin_sop,
    input  logic [6:0]  vin_pair,
    input  logic        vin_newf,
    input  logic        vin_news,
    // buffer controller
    output logic        wr_open,
    output logic        wr_news,
    input  logic        wr_grant,
    output logic        wr_close,
    // writes (to the buffer being written)
    output logic        wy_en,
    output logic [14:0] wy_addr,
    output logic [7:0]  wy_data,
    output logic        wc_en,
    output logic [12:0] wc_addr,
    output logic [15:0] wc_data,
    // counters
    output logic [31:0] n_frames,     // frames opened
    output logic [31:0] n_fdrop,      // frames dropped (no free buffer)
    output logic [31:0] n_plost       // pairs missing from closed frames
);
    localparam int LASTB = PAIR_BYTES - 1;
    localparam int LASTP = NPAIR - 1;
    logic       open;
    logic       close_q;
    logic [8:0] cnt;
    logic [6:0] pair;
    logic       in_pair;
    logic [6:0] got;                  // pairs of this frame written
    logic [7:0] cb;

    logic b_keep, b_close_old;
    always_comb begin
        b_close_old = vin_valid && vin_sop && vin_newf && open;
        wr_open     = vin_valid && vin_sop && vin_newf;
        wr_news     = vin_news;
        b_keep      = vin_valid && (vin_sop ? (vin_newf ? wr_grant : open) : (open && in_pair));
    end
    assign wr_close = close_q || b_close_old;

    logic [8:0] c;
    logic [6:0] p;
    assign c = vin_sop ? 9'd0 : cnt;
    assign p = vin_sop ? vin_pair : pair;
    logic last_byte;
    assign last_byte = b_keep && c == 9'(LASTB);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            open <= 1'b0; cnt <= '0; pair <= '0; in_pair <= 1'b0; got <= '0; cb <= '0;
            wy_en <= 1'b0; wy_addr <= '0; wy_data <= '0; wc_en <= 1'b0; wc_addr <= '0; wc_data <= '0;
            close_q <= 1'b0; n_frames <= '0; n_fdrop <= '0; n_plost <= '0;
        end else begin
            wy_en <= 1'b0; wc_en <= 1'b0; close_q <= 1'b0;
            if (b_close_old)
                n_plost <= n_plost + ((got >= 7'(NPAIR)) ? 32'd0 : 32'(7'(NPAIR) - got));
            if (wr_open) begin
                if (wr_grant) begin open <= 1'b1; n_frames <= n_frames + 1'b1; got <= '0; end
                else begin open <= 1'b0; n_fdrop <= n_fdrop + 1'b1; end
            end
            if (vin_valid && vin_sop) begin
                in_pair <= b_keep;
                pair <= vin_pair;
            end
            if (vin_valid) cnt <= (c == 9'(LASTB)) ? 9'd0 : c + 1'b1;
            if (b_keep) begin
                if (c < 9'(2 * W)) begin
                    automatic logic [7:0] col = (c < 9'(W)) ? 8'(c) : 8'(c - 9'(W));
                    automatic logic [7:0] row = {p, c >= 9'(W)};
                    wy_en   <= 1'b1;
                    wy_addr <= 15'(row) * 15'(W) + 15'(col);
                    wy_data <= vin_data;
                end else begin
                    automatic logic [7:0] k = 8'(c - 9'(2 * W));
                    if (!k[0]) cb <= vin_data;
                    else begin
                        wc_en   <= 1'b1;
                        wc_addr <= 13'(p) * 13'(CW) + 13'(k[7:1]);
                        wc_data <= {vin_data, cb};
                    end
                end
            end
            if (last_byte) begin
                if (p == 7'(LASTP)) begin
                    open <= 1'b0;
                    close_q <= 1'b1;
                    n_plost <= n_plost + ((got >= 7'(LASTP)) ? 32'd0 : 32'(7'(LASTP) - got));
                end else if (got != 7'd127) got <= got + 1'b1;
                in_pair <= 1'b0;
            end
        end
    end
endmodule
