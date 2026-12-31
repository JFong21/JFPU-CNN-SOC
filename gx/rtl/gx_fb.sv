// The framebuffer: 320 x 240 pixels of {colour class, level} (6 bits). Port A is the VGA's (reads,
// and the trail decay written back); port B the renderer's (writes). Data two clocks after the
// address, as gx_ram.
module gx_fb (
    input  logic        clk,
    input  logic [16:0] a_addr,
    input  logic        a_we,
    input  logic [5:0]  a_d,
    output logic [5:0]  a_q,
    input  logic [16:0] b_addr,
    input  logic        b_we,
    input  logic [5:0]  b_d
);
    localparam int D = 320 * 240;
    (* ram_style = "block" *) logic [5:0] mem [D];
    initial for (int i = 0; i < D; i++) mem[i] = 6'd0;
    logic [5:0] a1;
    always_ff @(posedge clk) begin
        if (a_we) mem[a_addr] <= a_d;
        a1  <= mem[a_addr];
        a_q <= a1;
    end
    always_ff @(posedge clk)
        if (b_we) mem[b_addr] <= b_d;
endmodule
