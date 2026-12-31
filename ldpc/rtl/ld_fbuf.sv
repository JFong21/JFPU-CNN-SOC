// The two pictures, 320 x 240 x 12 bits each: what the channel delivered (hard decisions) and
// what the decoder made of it. Each is two block RAMs of 76,800 x 6 bits (the first and second
// half of every pixel), written a half pixel at a time by ld_out and read a whole pixel at a time
// (registered) by the VGA side.
module ld_fbuf (
    input  logic        clk,
    input  logic        pw_en,
    input  logic [16:0] pw_pix,
    input  logic        pw_half,
    input  logic [5:0]  pw_raw,
    input  logic [5:0]  pw_dec,
    input  logic [16:0] rd_pix,
    output logic [11:0] rd_raw,
    output logic [11:0] rd_dec
);
    localparam int NPIX = 320 * 240;
    (* ram_style = "block" *) logic [5:0] r0 [NPIX];
    (* ram_style = "block" *) logic [5:0] r1 [NPIX];
    (* ram_style = "block" *) logic [5:0] d0 [NPIX];
    (* ram_style = "block" *) logic [5:0] d1 [NPIX];
    always_ff @(posedge clk) begin
        if (pw_en && !pw_half) begin r0[pw_pix] <= pw_raw; d0[pw_pix] <= pw_dec; end
        if (pw_en && pw_half)  begin r1[pw_pix] <= pw_raw; d1[pw_pix] <= pw_dec; end
    end
    always_ff @(posedge clk) begin
        rd_raw <= {r0[rd_pix], r1[rd_pix]};
        rd_dec <= {d0[rd_pix], d1[rd_pix]};
    end
endmodule
