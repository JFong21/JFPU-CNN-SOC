// The input writer: the video source's bytes into the frame buffer being written.
//
// The video input (the same for any source: vs_udp from Ethernet, a camera adapter later) is a
// byte stream of LINE PAIRS. A line pair is 960 bytes: luma row 2p (320 bytes), luma row 2p+1
// (320), then chroma row p as 160 (Cb, Cr) pairs. vin_sop comes with a pair's first byte, and
// with it vin_pair = p (0..119) and vin_newf: this pair starts a new frame (vin_news: and a new
// stream). The bytes of a pair come in order, with any gaps; pairs may be missing (their rows
// keep whatever the buffer held), but a pair, once started, is whole.
//
// A frame opens at a pair with vin_newf (the buffer controller gives a free buffer, or none:
// then the frame's pairs are dropped) and closes after pair 119, or when the next frame opens.
module vs_in import vs_pkg::*; (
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
    // writes (to the buffer the controller says is being written)
    output logic        wy_en,
    output logic [13:0] wy_addr,
    output logic [63:0] wy_data,
    output logic        wc_en,
    output logic [14:0] wc_addr,
    output logic [15:0] wc_data,
    // counters
    output logic [31:0] n_frames,     // frames opened
    output logic [31:0] n_fdrop,      // frames dropped (no free buffer)
    output logic [31:0] n_plost       // pairs missing from closed frames
);
    logic       open;
    logic       close_q;              // pair 119 just ended
    logic [9:0] cnt;                  // byte of the pair, 0..959
    logic [6:0] pair;
    logic       in_pair;              // inside a pair we keep
    logic [6:0] got;                  // pairs of this frame written
    logic [55:0] ysh;
    logic [7:0]  cb;

    // what this byte does (combinational, from the registered state)
    logic        b_keep, b_close_old;
    always_comb begin
        b_close_old = vin_valid && vin_sop && vin_newf && open;
        wr_open     = vin_valid && vin_sop && vin_newf;
        wr_news     = vin_news;
        // the byte is written if it belongs to an open frame
        b_keep      = vin_valid && (vin_sop ? (vin_newf ? wr_grant : open) : (open && in_pair));
    end
    // a frame cut short closes in the same clock as the next one opens (the controller handles
    // the close first), so there is never a second frame being written
    assign wr_close = close_q || b_close_old;

    logic [9:0] c;                    // this byte's place in its pair
    logic [6:0] p;
    assign c = vin_sop ? 10'd0 : cnt;
    assign p = vin_sop ? vin_pair : pair;

    logic last_byte;
    assign last_byte = b_keep && c == 10'd959;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            open <= 1'b0; cnt <= '0; pair <= '0; in_pair <= 1'b0; got <= '0; ysh <= '0; cb <= '0;
            wy_en <= 1'b0; wy_addr <= '0; wy_data <= '0; wc_en <= 1'b0; wc_addr <= '0; wc_data <= '0;
            close_q <= 1'b0; n_frames <= '0; n_fdrop <= '0; n_plost <= '0;
        end else begin
            wy_en <= 1'b0; wc_en <= 1'b0; close_q <= 1'b0;
            if (b_close_old) begin
                n_plost <= n_plost + ((got >= 7'd120) ? 32'd0 : 32'(7'd120 - got));
            end
            if (wr_open) begin
                if (wr_grant) begin open <= 1'b1; n_frames <= n_frames + 1'b1; got <= '0; end
                else begin open <= 1'b0; n_fdrop <= n_fdrop + 1'b1; end
            end
            if (vin_valid && vin_sop) begin
                in_pair <= b_keep;
                pair <= vin_pair;
            end
            if (vin_valid) cnt <= (c == 10'd959) ? 10'd0 : c + 1'b1;
            if (b_keep) begin
                if (c < 10'd640) begin
                    automatic logic [8:0] col = (c < 10'd320) ? 9'(c) : 9'(c - 10'd320);
                    automatic logic [7:0] row = {p, c >= 10'd320};
                    ysh <= {vin_data, ysh[55:8]};
                    if (col[2:0] == 3'd7) begin
                        wy_en   <= 1'b1;
                        wy_addr <= 14'(row) * 14'(YWPR) + 14'(col[8:3]);
                        wy_data <= {vin_data, ysh};
                    end
                end else begin
                    automatic logic [8:0] k = 9'(c - 10'd640);
                    if (!k[0]) cb <= vin_data;
                    else begin
                        wc_en   <= 1'b1;
                        wc_addr <= 15'(p) * 15'd160 + 15'(k[8:1]);
                        wc_data <= {vin_data, cb};
                    end
                end
            end
            if (last_byte) begin
                if (p == 7'd119) begin
                    open <= 1'b0;
                    close_q <= 1'b1;
                    n_plost <= n_plost + ((got >= 7'd119) ? 32'd0 : 32'(7'd119 - got));
                end else if (got != 7'd127) got <= got + 1'b1;
                in_pair <= 1'b0;
            end
        end
    end
endmodule
