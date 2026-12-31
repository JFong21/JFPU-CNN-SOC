// Block RAMs of the radar processor: registered reads, no reset (contents start unknown; every
// word is written before it is read, except the log map, which the screen shows from power-up).
// rd_ram_sp: one port, read or write.  rd_ram_dp: port A read or write, port B read.
module rd_ram_sp #(parameter int AW = 15, parameter int DW = 36) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] addr,
    input  logic [DW-1:0] wd,
    output logic [DW-1:0] rd
);
    logic [DW-1:0] mem [1 << AW];
    always_ff @(posedge clk) begin
        if (we) mem[addr] <= wd;
        rd <= mem[addr];
    end
endmodule

module rd_ram_dp #(parameter int AW = 15, parameter int DW = 16) (
    input  logic          clk,
    input  logic          a_we,
    input  logic [AW-1:0] a_addr,
    input  logic [DW-1:0] a_wd,
    output logic [DW-1:0] a_rd,
    input  logic [AW-1:0] b_addr,
    output logic [DW-1:0] b_rd
);
    logic [DW-1:0] mem [1 << AW];
    initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
    always_ff @(posedge clk) begin
        if (a_we) mem[a_addr] <= a_wd;
        a_rd <= mem[a_addr];
    end
    always_ff @(posedge clk) b_rd <= mem[b_addr];
endmodule
