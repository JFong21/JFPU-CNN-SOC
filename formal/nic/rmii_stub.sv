// The two RMII MAC halves for the formal proofs (nic.sby): what nic.sv sees of them, with the
// wire left out, so a whole frame takes a few eth_clk edges instead of hundreds and the solver
// can fill and empty the rings.
//   rmii_rx: every output free at every step (setundef -anyseq), with no protocol at all: a
//            frame may "start" mid-frame, end without starting, carry any length or verdict.
//            nic.sv must stay safe whatever it is told.
//   rmii_tx: "done" only for a frame that was started (the one promise nic.sv relies on), after
//            any delay; the pins and the buffer address are free.
module rmii_rx #(
    parameter int MIN_FRAME = 64,
    parameter int MAX_FRAME = 1522
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        crs_dv,
    input  logic [1:0]  rxd,
    output logic        sof,
    output logic        sfd,
    output logic        bv,
    output logic [7:0]  bd,
    output logic [10:0] bn,
    output logic        eof,
    output logic        fcs_ok,
    output logic [10:0] len
);
    // free (undriven: nic.sby makes them anyseq before prep)
    logic        f_sof, f_sfd, f_bv, f_eof, f_ok;
    logic [7:0]  f_bd;
    logic [10:0] f_bn, f_len;
    assign {sof, sfd, bv, bd, bn, eof, fcs_ok, len} = {f_sof, f_sfd, f_bv, f_bd, f_bn, f_eof, f_ok, f_len};
endmodule

module rmii_tx #(
    parameter int MIN_LEN = 60
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    input  logic [10:0] len,
    output logic        busy,
    output logic        done,
    output logic        sfd,
    output logic [10:0] rd_addr,
    input  logic [7:0]  rd_data,
    output logic        tx_en,
    output logic [1:0]  txd
);
    logic active, fin;                 // fin: free (undriven), when an active frame ends
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)          active <= 1'b0;
        else if (start)      active <= 1'b1;
        else if (done)       active <= 1'b0;
    assign done = active && fin && !start;
    assign busy = active;
endmodule
