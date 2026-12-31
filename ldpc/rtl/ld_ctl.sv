// Who uses which buffer. Two rings of two, used strictly in turn:
//   banks   (the decoder's APP/RAW memory) the loader fills bank lp, the decoder works on bank dp
//   slots   (ld_out's buffers of decoded bits) the decoder unloads into slot up, ld_out reads op
// A bank is full from the loader's last column until the decoder has unloaded it; a slot from
// the decoder's unloading until ld_out has finished with it. The decoder starts on a full bank
// only when the slot it will unload into is free (so unloading never waits), and codewords stay
// in order end to end. A load in progress (from its first value byte to its last column) also
// stops a new datagram being taken (can_load low), so a datagram that follows straight on is held
// until the bank it will go into is known to be free. formal/ld_ctl proves the rules (no buffer used twice at once, order kept).
module ld_ctl (
    input  logic clk,
    input  logic rst_n,
    // loader
    output logic can_load,
    output logic lp,
    input  logic load_start,
    input  logic load_done,
    // decoder
    output logic start,
    output logic dp,
    input  logic taken,
    input  logic dec_done,
    output logic up,
    // output engine
    output logic out_go,
    output logic op,
    input  logic out_done
);
    logic [1:0] bfull, sfull;
    logic       running;                   // the decoder has taken bank dp
    logic       loading;                   // between a load's first byte and its last column
    assign can_load = !bfull[lp] && !loading;
    assign start    = bfull[dp] && !sfull[up] && !running;
    assign out_go   = sfull[op];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bfull <= '0; sfull <= '0; lp <= 1'b0; dp <= 1'b0; up <= 1'b0; op <= 1'b0; running <= 1'b0;
            loading <= 1'b0;
        end else begin
            if (load_start) loading <= 1'b1;
            if (load_done) begin bfull[lp] <= 1'b1; lp <= !lp; loading <= 1'b0; end
            if (taken) running <= 1'b1;
            if (dec_done) begin
                bfull[dp] <= 1'b0; dp <= !dp; running <= 1'b0;
                sfull[up] <= 1'b1; up <= !up;
            end
            if (out_done) begin sfull[op] <= 1'b0; op <= !op; end
        end
    end
endmodule
