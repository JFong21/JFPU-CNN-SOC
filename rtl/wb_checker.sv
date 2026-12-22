// Bus protocol checks (spec 9). Simulation only.
//   one request at a time: a new request only once the last one is acked (in its ack cycle at
//     the earliest; the core issues the next request the cycle the ack comes back)
//   every request is acked within MAX_WAIT cycles (1: registers and writes; 2: a read of a BIG
//     memory, whose read data is registered)
//   no ack without a request waiting for it
//   the same per slave, and at most one slave answers at a time
module wb_checker
    import soc_pkg::*;
#(
    parameter int MAX_WAIT = 2
) (
    input logic                clk,
    input logic                rst_n,
    input logic                cyc,
    input logic                stb,
    input logic                ack,
    input logic [N_SLAVES-1:0] s_stb,
    input logic [N_SLAVES-1:0] s_ack
);
    // out: a request is waiting for its ack; wait_n: cycles since that request (1 = the next)
    logic       out_m;
    logic [3:0] wait_m;
    logic [N_SLAVES-1:0] out_s;
    logic [3:0]          wait_s [N_SLAVES];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_m  <= 1'b0;
            wait_m <= '0;
        end else begin
            if (cyc && stb && out_m && !ack)
                $error("wb: a second request while one waits for its ack");
            if (ack && !out_m)
                $error("wb: ack without a request");
            if (out_m && !ack && wait_m >= MAX_WAIT)
                $error("wb: request not acked within %0d cycles", MAX_WAIT);
            if (!$onehot0(s_ack))
                $error("wb: more than one slave acked");
            if (cyc && stb) begin
                out_m  <= 1'b1;
                wait_m <= 4'd1;
            end else if (ack) begin
                out_m  <= 1'b0;
            end else if (out_m && wait_m != '1) begin
                wait_m <= wait_m + 4'd1;
            end
        end
    end

    for (genvar i = 0; i < N_SLAVES; i++) begin : g_s
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                out_s[i]  <= 1'b0;
                wait_s[i] <= '0;
            end else begin
                if (s_stb[i] && out_s[i] && !s_ack[i])
                    $error("wb: slave %0d got a second request while one waits for its ack", i);
                if (s_ack[i] && !out_s[i])
                    $error("wb: slave %0d acked without a request", i);
                if (out_s[i] && !s_ack[i] && wait_s[i] >= MAX_WAIT)
                    $error("wb: slave %0d did not ack within %0d cycles", i, MAX_WAIT);
                if (s_stb[i]) begin
                    out_s[i]  <= 1'b1;
                    wait_s[i] <= 4'd1;
                end else if (s_ack[i]) begin
                    out_s[i]  <= 1'b0;
                end else if (out_s[i] && wait_s[i] != '1) begin
                    wait_s[i] <= wait_s[i] + 4'd1;
                end
            end
        end
    end
endmodule
