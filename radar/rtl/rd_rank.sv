// The N strongest so far, strongest first (rd_model.top: a stable sort by SNR, the earlier first on
// a tie). An insertion lands at the first slot whose entry is weaker (or empty), and everything
// from there down moves one slot (the last falls off). One insertion a clock; clear empties it.
// formal/rd_rank proves it keeps the list sorted and complete.
module rd_rank import rd_pkg::*; #(
    parameter int N = 12
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        clear,
    input  logic        ins,
    input  logic [13:0] key,
    input  det_t        item,            // (its snr field is not used: key is the rank)
    output logic        top_v [N],
    output det_t        top_t [N]
);
    logic [13:0] top_k [N];
    logic        gt [N];
    always_comb for (int k = 0; k < N; k++) gt[k] = !top_v[k] || key > top_k[k];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int k = 0; k < N; k++) top_v[k] <= 1'b0;
        end else if (clear) begin
            for (int k = 0; k < N; k++) top_v[k] <= 1'b0;
        end else if (ins) begin
            for (int k = 0; k < N; k++)
                if (gt[k]) top_v[k] <= (k == 0) ? 1'b1 : (gt[k == 0 ? 0 : k - 1] ? top_v[k == 0 ? 0 : k - 1] : 1'b1);
        end
    end
    always_ff @(posedge clk)
        if (ins && !clear)
            for (int k = 0; k < N; k++)
                if (gt[k]) begin
                    top_t[k] <= (k == 0 || !gt[k == 0 ? 0 : k - 1]) ? item : top_t[k == 0 ? 0 : k - 1];
                    top_k[k] <= (k == 0 || !gt[k == 0 ? 0 : k - 1]) ? key : top_k[k == 0 ? 0 : k - 1];
                end
endmodule
