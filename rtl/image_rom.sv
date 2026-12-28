// Image ROM, bus-only (spec 5.2): 100 x 784 int8 images packed into 32-bit
// little-endian words. Image i starts at byte i*784. Reads past the image data
// return 0; writes are acked and dropped.
// RD_REG: the read data is registered once more and a read is acked on the second cycle (the
// core waits for it; soc_bus slow_rd), which takes the block RAM's clock-to-out off the path
// into the CPU (the learning and language-model builds, guide 58). Writes still ack next cycle.
module image_rom #(
    parameter        INIT  = "",
    parameter int    WORDS = 19600,
    parameter bit    RD_REG = 0
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        stb,
    input  logic        we,
    input  logic [31:0] adr,
    output logic        ack,
    output logic [31:0] dat_r
);
    (* rom_style = "block" *) logic [31:0] rom [WORDS];
    initial begin
        if (INIT != "") $readmemh(INIT, rom);
    end

    logic [14:0] idx;
    assign idx = adr[16:2];

    logic rd_q;                         // RD_REG: a read whose data is a cycle away
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack  <= 1'b0;
            rd_q <= 1'b0;
        end else begin
            ack  <= (stb && (we || !RD_REG)) || rd_q;
            rd_q <= stb && !we && RD_REG;
        end
    end

    // a plain registered read, kept unconditional on the index so it maps onto a BRAM
    logic [31:0] q;
    logic        in_range;
    always_ff @(posedge clk) begin
        q        <= rom[(idx < 15'(WORDS)) ? idx : 15'd0];
        in_range <= idx < 15'(WORDS);
    end
    if (RD_REG) begin : g_reg
        always_ff @(posedge clk) dat_r <= in_range ? q : 32'd0;
    end else begin : g_comb
        assign dat_r = in_range ? q : 32'd0;
    end
endmodule
