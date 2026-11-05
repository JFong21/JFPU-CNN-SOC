// Image ROM, bus-only (spec 5.2): 100 x 784 int8 images packed into 32-bit
// little-endian words. Image i starts at byte i*784. Reads past the image data
// return 0; writes are acked and dropped.
module image_rom #(
    parameter        INIT  = "",
    parameter int    WORDS = 19600
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        stb,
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

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) ack <= 1'b0;
        else        ack <= stb;
    end

    // a plain registered read, kept unconditional on the index so it maps onto a BRAM
    logic [31:0] q;
    logic        in_range;
    always_ff @(posedge clk) begin
        q        <= rom[(idx < 15'(WORDS)) ? idx : 15'd0];
        in_range <= idx < 15'(WORDS);
    end
    assign dat_r = in_range ? q : 32'd0;
endmodule
