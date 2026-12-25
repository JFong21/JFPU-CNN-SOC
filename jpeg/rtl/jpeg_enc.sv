// Baseline JPEG encoder, 4:2:0, standard Huffman tables, quality set per frame. RGB565 pixels in
// raster order in; each frame's entropy-coded scan out as bytes (o_last on its last byte), the
// way RTP/JPEG (RFC 2435) carries it: no markers or headers, since the receiver rebuilds them
// from the frame's size and Q. A frame's {ts, q, w16, h16} comes out on info_* before its
// bytes. Bit exact with jpeg/model/jpeg_model.py (encode()).
//
//   pixels -> jpeg_strip -> jpeg_dct -> jpeg_quant -> jpeg_huff -> jpeg_pack -> bytes
//            colour, 16-line  8x8 DCT    quantize,    Huffman     bits to bytes,
//            strips, blocks   rows/cols  zigzag       codes       0xFF stuffing
//
// Throughput: about 65 clocks per 8x8 block when the output keeps up, 6 blocks per 16x16
// pixels: ~1.5 clocks a pixel (640x480 at 30 frames/s needs ~14 M of the 50 M clocks/s).
module jpeg_enc #(
    parameter int MAX_W = 640,
    parameter int MAX_H = 480,
    localparam int W16B = $clog2(MAX_W / 16 + 1),
    localparam int H16B = $clog2(MAX_H / 16 + 1)
)(
    input  logic             clk,
    input  logic             rst_n,
    input  logic [W16B-1:0]  cfg_w16,
    input  logic [H16B-1:0]  cfg_h16,
    input  logic [6:0]       cfg_q,
    input  logic [31:0]      ts_in,
    input  logic             px_valid,
    input  logic             px_sof,
    input  logic             px_sol,
    input  logic [15:0]      px_data,
    output logic             o_valid,
    input  logic             o_ready,
    output logic [7:0]       o_data,
    output logic             o_last,
    output logic             info_valid,
    input  logic             info_ready,
    output logic [31:0]      info_ts,
    output logic [6:0]       info_q,
    output logic [W16B-1:0]  info_w16,
    output logic [H16B-1:0]  info_h16,
    output logic [15:0]      n_frames,
    output logic [15:0]      n_skipped,
    output logic [15:0]      n_stale,
    output logic             building
);
    logic take, blk_start, smp_valid, smp_first, smp_ffirst, smp_flast;
    logic signed [8:0] smp;
    logic [1:0] smp_comp;
    logic [6:0] smp_q;
    jpeg_strip #(.MAX_W (MAX_W), .MAX_H (MAX_H)) u_strip (
        .clk, .rst_n, .cfg_w16, .cfg_h16, .cfg_q, .ts_in, .px_valid, .px_sof, .px_sol, .px_data,
        .take, .blk_start, .smp_valid, .smp, .smp_first, .smp_comp, .smp_ffirst, .smp_flast, .smp_q,
        .info_valid, .info_ready, .info_ts, .info_q, .info_w16, .info_h16,
        .n_frames, .n_skipped, .n_stale
    );

    logic cf_avail, cf_rd, cf_done;
    logic [10:0] cf_tag;
    logic [5:0] cf_addr;
    logic signed [14:0] cf_data;
    jpeg_dct u_dct (
        .clk, .rst_n, .take, .blk_start, .smp_valid, .smp, .smp_first,
        .smp_tag ({smp_comp, smp_ffirst, smp_flast, smp_q}),
        .cf_avail, .cf_tag, .cf_rd, .cf_addr, .cf_data, .cf_done
    );

    logic q_valid, q_ready, q_ff, q_fl;
    logic signed [10:0] q_val;
    logic [5:0] q_k;
    logic [1:0] q_comp;
    jpeg_quant u_quant (
        .clk, .rst_n, .cfg_q, .cf_avail, .cf_tag, .cf_rd, .cf_addr, .cf_data, .cf_done,
        .o_valid (q_valid), .o_ready (q_ready), .o_val (q_val), .o_k (q_k), .o_comp (q_comp),
        .o_ffirst (q_ff), .o_flast (q_fl), .building
    );

    logic h_valid, h_ready, h_flush;
    logic [26:0] h_bits;
    logic [4:0] h_len;
    jpeg_huff u_huff (
        .clk, .rst_n, .i_valid (q_valid), .i_ready (q_ready), .i_val (q_val), .i_k (q_k),
        .i_comp (q_comp), .i_ffirst (q_ff), .i_flast (q_fl),
        .o_valid (h_valid), .o_ready (h_ready), .o_bits (h_bits), .o_len (h_len), .o_flush (h_flush)
    );

    jpeg_pack u_pack (
        .clk, .rst_n, .i_valid (h_valid), .i_ready (h_ready), .i_bits (h_bits), .i_len (h_len),
        .i_flush (h_flush), .o_valid, .o_ready, .o_data, .o_last
    );
endmodule
