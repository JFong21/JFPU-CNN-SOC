// ChaCha20 block function (RFC 8439 2.3): 64 bytes of keystream from a 256-bit key, a 32-bit
// block counter and a 96-bit nonce.
//
// Twenty rounds, alternately four column quarter rounds and four diagonal ones, all four in
// parallel. A quarter round is two halves of the same shape,
//     a += b; d ^= a; d <<<= 16; c += d; b ^= c; b <<<= 12     (then 8 and 7)
// and this core does one half per clock: two dependent 32-bit adds on the longest path instead of
// four, for 100 MHz. 40 clocks of rounds and one for the final add of the input words, so `done`
// comes 41 clocks after `start`. key, counter and nonce are sampled at start and may change after.
//
// Words are little-endian as in the RFC: key word i is key bytes 4i..4i+3 with byte 4i in bits
// [7:0], and keystream word i (ks[32i +: 32]) is keystream bytes 4i..4i+3 the same way.
module chacha20_core (
    input  logic         clk,
    input  logic         rst_n,
    input  logic         start,
    input  logic [255:0] key,
    input  logic [31:0]  counter,
    input  logic [95:0]  nonce,
    output logic         busy,
    output logic         done,       // one clock: ks is valid (and stays until the next start)
    output logic [511:0] ks
);
    logic [31:0] x [16];             // working state
    logic [31:0] in [16];            // the starting state, added back at the end
    logic [5:0]  step;               // 0..39: half rounds; round = step / 2
    logic        run, fin;

    function automatic logic [31:0] rotl(input logic [31:0] v, input int c);
        return (v << c) | (v >> (32 - c));
    endfunction

    // the four quarter rounds of this round: column (a, b, c, d) = (i, 4+i, 8+i, 12+i) or
    // diagonal (i, 4+(i+1)%4, 8+(i+2)%4, 12+(i+3)%4)
    logic diag, second;
    assign diag   = step[1];         // rounds 0, 2, 4, ...: column; odd rounds: diagonal
    assign second = step[0];         // second half of the quarter round
    function automatic int ia(input int q);             return q; endfunction
    function automatic int ib(input int q, input logic dg); return 4  + (dg ? (q + 1) % 4 : q); endfunction
    function automatic int ic(input int q, input logic dg); return 8  + (dg ? (q + 2) % 4 : q); endfunction
    function automatic int id(input int q, input logic dg); return 12 + (dg ? (q + 3) % 4 : q); endfunction

    logic [31:0] nx [16];
    always_comb begin
        for (int i = 0; i < 16; i++) nx[i] = x[i];
        for (int q = 0; q < 4; q++) begin
            logic [31:0] a, b, c, d;
            a = x[ia(q)]; b = x[ib(q, diag)]; c = x[ic(q, diag)]; d = x[id(q, diag)];
            a = a + b; d = rotl(d ^ a, second ? 8 : 16);
            c = c + d; b = rotl(b ^ c, second ? 7 : 12);
            nx[ia(q)] = a; nx[ib(q, diag)] = b; nx[ic(q, diag)] = c; nx[id(q, diag)] = d;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            run <= 1'b0; fin <= 1'b0; done <= 1'b0; step <= '0;
        end else begin
            done <= fin;
            fin  <= 1'b0;
            if (start) begin
                run  <= 1'b1;
                step <= '0;
            end else if (run) begin
                step <= step + 6'd1;
                if (step == 6'd39) begin
                    run <= 1'b0;
                    fin <= 1'b1;
                end
            end
        end
    end

    always_ff @(posedge clk) begin
        if (start) begin
            in[0] <= 32'h6170_7865; in[1] <= 32'h3320_646E; in[2] <= 32'h7962_2D32; in[3] <= 32'h6B20_6574;
            for (int i = 0; i < 8; i++) in[4 + i] <= key[32*i +: 32];
            in[12] <= counter;
            for (int i = 0; i < 3; i++) in[13 + i] <= nonce[32*i +: 32];
            x[0] <= 32'h6170_7865; x[1] <= 32'h3320_646E; x[2] <= 32'h7962_2D32; x[3] <= 32'h6B20_6574;
            for (int i = 0; i < 8; i++) x[4 + i] <= key[32*i +: 32];
            x[12] <= counter;
            for (int i = 0; i < 3; i++) x[13 + i] <= nonce[32*i +: 32];
        end else if (run) begin
            for (int i = 0; i < 16; i++) x[i] <= nx[i];
        end
        if (fin)
            for (int i = 0; i < 16; i++) ks[32*i +: 32] <= x[i] + in[i];
    end

    assign busy = run || fin;
endmodule
