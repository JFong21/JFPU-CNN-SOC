// Test wrapper: wg_aead on a 512-word buffer that the cocotb test fills and reads through a
// second port (wg/dv/test_crypto.py).
module wg_aead_tb (
    input  logic         clk,
    input  logic         rst_n,
    input  logic         start,
    input  logic         enc,
    input  logic [255:0] key,
    input  logic [95:0]  nonce,
    input  logic [8:0]   aad_base,
    input  logic [10:0]  aad_len,
    input  logic [8:0]   dat_base,
    input  logic [10:0]  dat_len,
    output logic         busy,
    output logic         done,
    output logic [127:0] tag,
    input  logic         t_we,
    input  logic [8:0]   t_addr,
    input  logic [31:0]  t_wdata,
    output logic [31:0]  t_rdata
);
    logic [8:0]  b_addr;
    logic        b_we;
    logic [31:0] b_wdata, b_rdata;
    logic [31:0] mem [512];
    wg_aead u_aead (.*);
    always_ff @(posedge clk) begin
        if (b_we) mem[b_addr] <= b_wdata;
        b_rdata <= mem[b_addr];
        if (t_we) mem[t_addr] <= t_wdata;
        t_rdata <= mem[t_addr];
    end
endmodule
