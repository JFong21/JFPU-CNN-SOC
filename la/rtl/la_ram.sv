// The analyzer's ring: one write port on the capture clock, one read port (registered) on the
// link clock. Simple dual port, two clocks: block RAM on a 7-series part. Own level of
// hierarchy so Vivado keeps the read register in the RAM (docs/learn/58).
(* keep_hierarchy = "yes" *)
module la_ram #(parameter int AW = 10, parameter int DW = 48) (
    input  logic          wclk,
    input  logic          we,
    input  logic [AW-1:0] wa,
    input  logic [DW-1:0] wd,
    input  logic          rclk,
    input  logic [AW-1:0] ra,
    output logic [DW-1:0] rd
);
    logic [DW-1:0] mem [2 ** AW];
    always_ff @(posedge wclk) if (we) mem[wa] <= wd;
    always_ff @(posedge rclk) rd <= mem[ra];
endmodule
