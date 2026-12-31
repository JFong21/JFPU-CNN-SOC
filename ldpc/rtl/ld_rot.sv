// Rotates Z lanes of W bits left by r (0..Z-1): lane z of out = lane (z + r) mod Z of in.
// Seven stages (1, 2, 4, .. 64), each a true rotation mod Z, so they add up to any r < Z
// (formal/ld_rot proves it for every r and every input).
module ld_rot #(
    parameter int Z = 81,
    parameter int W = 8
)(
    input  logic [Z*W-1:0] in,
    input  logic [6:0]     r,
    output logic [Z*W-1:0] out
);
    for (genvar b = 0; b < 7; b++) begin : g_st
        logic [Z*W-1:0] v;
        logic [Z*W-1:0] prev;
        if (b == 0) begin : g_in
            assign prev = in;
        end else begin : g_prev
            assign prev = g_st[b-1].v;
        end
        for (genvar z = 0; z < Z; z++) begin : g_lane
            assign v[z*W +: W] = r[b] ? prev[((z + (1 << b)) % Z)*W +: W] : prev[z*W +: W];
        end
    end
    assign out = g_st[6].v;
endmodule
