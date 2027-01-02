// The tuner's mixer (fm_model.mix): 8-bit unsigned I/Q -> x = 2u - 255 -> times exp(-j phase).
//   c = sin(idx + 1024), s = sin(idx), idx = phase[15:4] (4096-entry table, Q14)
//   yi = (xi c + xq s + 32) >>> 6,  yq = (xq c - xi s + 32) >>> 6     (18 bits, |y| <= 130560)
//   phase += inc after each sample; inc = tune in kHz x 32 (31.25 Hz steps)
// Pipelined: a sample a clock, out 3 clocks after in.
module fm_mix (
    input  logic               clk,
    input  logic               rst_n,
    input  logic [15:0]        inc,
    input  logic               iv,
    input  logic [7:0]         ui,
    input  logic [7:0]         uq,
    output logic               ov,
    output logic signed [17:0] yi,
    output logic signed [17:0] yq
);
`include "fm_tables.svh"
    logic [15:0]        ph;
    logic signed [15:0] c, s;
    logic signed [9:0]  xi, xq;
    logic               v1, v2;
    logic signed [25:0] pic, pqs, pqc, pis;
    always_ff @(posedge clk) begin
        c <= fm_sin(ph[15:4] + 12'd1024);
        s <= fm_sin(ph[15:4]);
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ph <= '0; xi <= '0; xq <= '0; v1 <= 1'b0; v2 <= 1'b0; ov <= 1'b0;
            pic <= '0; pqs <= '0; pqc <= '0; pis <= '0; yi <= '0; yq <= '0;
        end else begin
            v1 <= iv;
            v2 <= v1;
            ov <= v2;
            if (iv) begin
                ph <= ph + inc;
                xi <= $signed({1'b0, ui, 1'b0}) - 10'sd255;
                xq <= $signed({1'b0, uq, 1'b0}) - 10'sd255;
            end
            if (v1) begin
                pic <= xi * c; pqs <= xq * s; pqc <= xq * c; pis <= xi * s;
            end
            if (v2) begin
                yi <= 18'((27'(pic) + 27'(pqs) + 27'sd32) >>> 6);
                yq <= 18'((27'(pqc) - 27'(pis) + 27'sd32) >>> 6);
            end
        end
    end
endmodule
