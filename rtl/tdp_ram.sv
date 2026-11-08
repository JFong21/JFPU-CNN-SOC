// True dual-port block RAM with per-byte write enables on both ports.
// Plain registered read on both ports (read-first), no output register, so
// a read issued in cycle t has its data in cycle t+1 - the 1-cycle-ack rule.
// Written in the Vivado TDP byte-write template so it infers RAMB18/RAMB36.
module tdp_ram #(
    parameter int    WIDTH  = 32,          // multiple of 8
    parameter int    DEPTH  = 1024,
    parameter        INIT   = "",
    localparam int   NB     = WIDTH / 8,
    localparam int   AW     = $clog2(DEPTH)
)(
    input  logic             clk,
    input  logic             a_en,
    input  logic [NB-1:0]    a_we,
    input  logic [AW-1:0]    a_addr,
    input  logic [WIDTH-1:0] a_wdata,
    output logic [WIDTH-1:0] a_rdata,
    input  logic             b_en,
    input  logic [NB-1:0]    b_we,
    input  logic [AW-1:0]    b_addr,
    input  logic [WIDTH-1:0] b_wdata,
    output logic [WIDTH-1:0] b_rdata
);
    (* ram_style = "block" *) logic [WIDTH-1:0] mem [DEPTH];

    initial begin
        if (INIT != "") $readmemh(INIT, mem);
    end

    // verilator lint_off MULTIDRIVEN
    always @(posedge clk) begin
        if (a_en) begin
            for (int i = 0; i < NB; i++)
                if (a_we[i]) mem[a_addr][8*i +: 8] <= a_wdata[8*i +: 8];
            a_rdata <= mem[a_addr];
        end
    end

    always @(posedge clk) begin
        if (b_en) begin
            for (int i = 0; i < NB; i++)
                if (b_we[i]) mem[b_addr][8*i +: 8] <= b_wdata[8*i +: 8];
            b_rdata <= mem[b_addr];
        end
    end
    // verilator lint_on MULTIDRIVEN
endmodule
