// Bus protocol assertions (spec 9). Simulation only.
//   every request is acked the very next cycle:  stb |=> ack
//   no ack without a request the cycle before:   ack |-> $past(stb)
//   the same, per slave, and at most one slave answers at a time
module wb_checker
    import soc_pkg::*;
(
    input logic                clk,
    input logic                rst_n,
    input logic                cyc,
    input logic                stb,
    input logic                ack,
    input logic [N_SLAVES-1:0] s_stb,
    input logic [N_SLAVES-1:0] s_ack
);
    a_ack_next: assert property (@(posedge clk) disable iff (!rst_n) (cyc && stb) |=> ack)
        else $error("wb: request without an ack on the next cycle");
    a_ack_req:  assert property (@(posedge clk) disable iff (!rst_n) ack |-> $past(cyc && stb))
        else $error("wb: ack without a request");
    a_onehot:   assert property (@(posedge clk) disable iff (!rst_n) $onehot0(s_ack))
        else $error("wb: more than one slave acked");

    for (genvar i = 0; i < N_SLAVES; i++) begin : g_s
        a_s_next: assert property (@(posedge clk) disable iff (!rst_n) s_stb[i] |=> s_ack[i])
            else $error("wb: slave %0d missed its next-cycle ack", i);
        a_s_req:  assert property (@(posedge clk) disable iff (!rst_n) s_ack[i] |-> $past(s_stb[i]))
            else $error("wb: slave %0d acked without a request", i);
    end
endmodule
