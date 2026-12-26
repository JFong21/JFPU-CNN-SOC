// nic_ram for the formal proofs: no storage, the read data is left undriven and nic.sby turns
// it into a free input (setundef -anyseq). nic.sby's properties are about which buffer each
// side may touch, never about the bytes in it, and 128 kbit of RAM would swamp the solver.
module nic_ram #(
    parameter int  DEPTH = 2048,
    localparam int AW    = $clog2(DEPTH)
)(
    input  logic          w_clk,
    input  logic          w_en,
    input  logic [3:0]    w_be,
    input  logic [AW-1:0] w_addr,
    input  logic [31:0]   w_data,
    input  logic          r_clk,
    input  logic          r_en,
    input  logic [AW-1:0] r_addr,
    output logic [31:0]   r_data
);
    logic [31:0] f_data;           // free (undriven: nic.sby makes it anyseq before prep)
    assign r_data = f_data;
endmodule
