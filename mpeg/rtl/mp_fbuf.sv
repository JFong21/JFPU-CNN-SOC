// The four frame buffers: 4 x 115,200 bytes (320x240 Y, then 160x120 Cb, then 160x120 Cr), each
// 29 block RAMs of 4096 bytes (116 of the XC7A100T's 135 RAMB36).
//
// Port A of each buffer belongs to whichever role the buffer has in the picture being decoded:
// written if it is the target, read for the forward or backward prediction if it is a reference
// (mp_bufctl never gives one buffer two roles). Port B of every buffer is the display's.
// Reads take FB_LAT = 4 clocks: address register, block RAM, bank select, buffer select.
module mp_fbuf import mp_pkg::*; (
    input  logic             clk,
    input  logic [1:0]       tgt,
    input  logic [1:0]       fref,
    input  logic [1:0]       bref,
    input  logic [FB_AW-1:0] fa_addr,
    input  logic [FB_AW-1:0] fb_addr,
    output logic [7:0]       fa_data,
    output logic [7:0]       fb_data,
    input  logic             w_en,
    input  logic [FB_AW-1:0] w_addr,
    input  logic [7:0]       w_data,
    input  logic [1:0]       dsel,
    input  logic [FB_AW-1:0] d_addr,
    output logic [7:0]       d_data
);
    logic [FB_AW-1:0] b_addr;
    logic [4:0]       b_bank1;
    logic [1:0]       dsel1, dsel2, dsel3;
    logic [1:0]       fref1, fref2, fref3, bref1, bref2, bref3;
    always_ff @(posedge clk) begin
        b_addr <= d_addr;
        b_bank1 <= b_addr[16:12]; dsel1 <= dsel; dsel2 <= dsel1; dsel3 <= dsel2;
        fref1 <= fref; fref2 <= fref1; fref3 <= fref2;
        bref1 <= bref; bref2 <= bref1; bref3 <= bref2;
    end

    logic [7:0] qa [NBUF];
    logic [7:0] qb [NBUF];
    for (genvar g = 0; g < NBUF; g++) begin : g_buf
        logic [FB_AW-1:0] a_addr;
        logic             a_we;
        logic [7:0]       a_wd;
        logic [4:0]       a_bank1;
        always_ff @(posedge clk) begin
            a_addr  <= (2'(g) == tgt) ? w_addr : (2'(g) == fref) ? fa_addr : fb_addr;
            a_we    <= (2'(g) == tgt) && w_en;
            a_wd    <= w_data;
            a_bank1 <= a_addr[16:12];
        end
        logic [7:0] ra [NBANK];
        logic [7:0] rb [NBANK];
        for (genvar h = 0; h < NBANK; h++) begin : g_bank
            mp_bram u_ram (.clk, .a_we (a_we && a_addr[16:12] == 5'(h)), .a_addr (a_addr[11:0]), .a_wd,
                           .a_rd (ra[h]), .b_addr (b_addr[11:0]), .b_rd (rb[h]));
        end
        always_ff @(posedge clk) begin
            qa[g] <= (a_bank1 < 5'(NBANK)) ? ra[a_bank1] : 8'd0;
            qb[g] <= (b_bank1 < 5'(NBANK)) ? rb[b_bank1] : 8'd0;
        end
    end
    always_ff @(posedge clk) begin
        fa_data <= qa[fref3];
        fb_data <= qa[bref3];
        d_data  <= qb[dsel3];
    end
endmodule

// One 4096 x 8 block RAM (a RAMB36): port A writes and reads (the old byte when it writes), port
// B reads. Its own module, in the vendor's template, so synthesis maps it to one RAMB36: written
// inline in mp_fbuf, Yosys took the reads for write-through and spent two RAMB36s a bank.
module mp_bram (
    input  logic        clk,
    input  logic        a_we,
    input  logic [11:0] a_addr,
    input  logic [7:0]  a_wd,
    output logic [7:0]  a_rd,
    input  logic [11:0] b_addr,
    output logic [7:0]  b_rd
);
    (* ram_style = "block" *) logic [7:0] mem [4096];
    always_ff @(posedge clk) begin
        if (a_we) mem[a_addr] <= a_wd;
        a_rd <= mem[a_addr];
    end
    always_ff @(posedge clk) b_rd <= mem[b_addr];
endmodule
