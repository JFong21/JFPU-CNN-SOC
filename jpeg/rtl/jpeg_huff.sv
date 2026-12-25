// Huffman coder (baseline JPEG, the standard Annex K tables): quantized coefficients in zigzag
// order in, one code a clock out, each code already joined with its value bits:
//   DC:  the difference from the component's previous DC (reset at each frame's first block),
//        coded as its size category, then size bits (a negative value v sends v - 1)
//   AC:  runs of zeros and a value: (run, size) symbol + size bits; ZRL for each 16 zeros
//        before a value; EOB once the rest of the block is zero
// A run of zeros produces nothing and is taken even while the packer is busy. A ZRL is sent
// without taking the coefficient, which waits for the next clock. After the frame's last
// coefficient comes one flush item (o_flush, length 0): the packer pads and ends the frame.
module jpeg_huff (
    input  logic                clk,
    input  logic                rst_n,
    input  logic                i_valid,
    output logic                i_ready,
    input  logic signed [10:0]  i_val,
    input  logic [5:0]          i_k,
    input  logic [1:0]          i_comp,
    input  logic                i_ffirst,
    input  logic                i_flast,
    output logic                o_valid,
    input  logic                o_ready,
    output logic [26:0]         o_bits,      // the code's bits, right aligned, MSB first on the wire
    output logic [4:0]          o_len,       // 0..27
    output logic                o_flush
);
    import jpeg_tables_pkg::*;

    logic signed [10:0] pred [3];
    logic [5:0]         run;
    logic               flush_pend;
    logic               can;
    assign can = !o_valid || o_ready;

    // this coefficient
    logic               dc, chroma, zero, zrl, eob, last_coef;
    logic signed [10:0] p;                    // the predicted DC
    logic signed [11:0] v;                    // the value coded: the DC difference, or the AC value
    logic [10:0]        mag, vb;              // |v|; the value bits sent
    logic [3:0]         size;
    logic [20:0]        rom;
    logic [26:0]        bits;
    logic [4:0]         len;
    always_comb begin
        dc        = i_k == 6'd0;
        chroma    = i_comp != 2'd0;
        zero      = !dc && i_val == 0;
        last_coef = i_k == 6'd63;
        zrl       = !dc && !zero && run > 6'd15;
        eob       = zero && last_coef;
        p         = i_ffirst ? 11'sd0 : pred[i_comp];
        v         = dc ? 12'(i_val) - 12'(p) : 12'(i_val);
        mag       = v < 0 ? 11'(-v) : 11'(v);
        size      = 4'd0;
        for (int b = 0; b < 11; b++) if (mag[b]) size = 4'(b + 1);
        if (dc)        rom = DC_ROM[{chroma, size}];
        else if (eob)  rom = AC_ROM[{chroma, 8'h00}];
        else if (zrl)  rom = AC_ROM[{chroma, 8'hF0}];
        else           rom = AC_ROM[{chroma, run[3:0], size}];
        vb = '0;
        if (eob || zrl) begin
            bits = 27'(rom[15:0]);
            len  = rom[20:16];
        end else begin
            vb   = (v < 0 ? ~mag : mag) & ((11'd1 << size) - 11'd1);
            bits = (27'(rom[15:0]) << size) | 27'(vb);
            len  = rom[20:16] + 5'(size);
        end
    end

    // a zero inside the block makes no code: take it whatever the output is doing
    logic emit;
    assign emit    = i_valid && !flush_pend && can && !(zero && !eob);
    assign i_ready = !flush_pend && ((zero && !eob) || (can && !zrl));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pred[0] <= '0; pred[1] <= '0; pred[2] <= '0;
            run <= '0; flush_pend <= 1'b0;
            o_valid <= 1'b0; o_bits <= '0; o_len <= '0; o_flush <= 1'b0;
        end else begin
            if (can) o_valid <= 1'b0;
            if (flush_pend && can) begin
                o_valid <= 1'b1; o_bits <= '0; o_len <= '0; o_flush <= 1'b1;
                flush_pend <= 1'b0;
            end else if (emit) begin
                o_valid <= 1'b1; o_bits <= bits; o_len <= len; o_flush <= 1'b0;
            end
            if (i_valid && i_ready) begin
                if (dc && i_ffirst) begin pred[1] <= '0; pred[2] <= '0; end
                if (dc) pred[i_comp] <= i_val;
                run <= (zero && !eob) ? run + 1'b1 : 6'd0;
                if (i_flast && last_coef) flush_pend <= 1'b1;
            end else if (emit && zrl) begin
                run <= run - 6'd16;
            end
        end
    end
endmodule
