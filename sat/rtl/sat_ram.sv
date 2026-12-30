// Simple dual-port memory: one write port, one read port, read data registered (one clock
// latency, no output register), as block RAM (or LUT RAM when small) infers it. A read of the
// address being written in the same clock returns the old data. ce freezes the memory with the
// rest of the solver (the slow "watch it think" mode): no write, the read data holds.
module sat_ram #(
    parameter int W = 8,
    parameter int D = 256,
    parameter logic [W-1:0] INIT = '0
)(
    input  logic                 clk,
    input  logic                 ce,
    input  logic                 we,
    input  logic [$clog2(D)-1:0] wa,
    input  logic [W-1:0]         wd,
    input  logic [$clog2(D)-1:0] ra,
    output logic [W-1:0]         rd
);
    logic [W-1:0] m [D];
    initial for (int i = 0; i < D; i++) m[i] = INIT;
    always_ff @(posedge clk) begin
        if (ce) begin
            if (we) m[wa] <= wd;
            rd <= m[ra];
        end
    end
endmodule
