// Simple dual-port block RAM with two clocks: one write port (per-byte enables) on w_clk, one
// read port on r_clk. Registered read, no output register: an address in cycle t gives its word
// in cycle t+1. Written in Vivado's simple-dual-port template (RAMB18/RAMB36, either clock); a
// write and a read of one address in the same moment read an undefined word, which nic.sv never
// relies on (a buffer is either the MAC's or the CPU's, never both).
module nic_ram #(
    parameter int  DEPTH = 2048,          // 32-bit words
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
    (* ram_style = "block" *) logic [31:0] mem [DEPTH];

    always_ff @(posedge w_clk) begin
        if (w_en)
            for (int i = 0; i < 4; i++)
                if (w_be[i]) mem[w_addr][8*i +: 8] <= w_data[8*i +: 8];
    end

    always_ff @(posedge r_clk) begin
        if (r_en) r_data <= mem[r_addr];
    end
endmodule
