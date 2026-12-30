// The three frame buffers. Each holds one frame: the LR luma (19200 bytes), the LR chroma (4800
// words {Cr, Cb}) and the network's residuals (38400 words, two 9-bit residuals {x+1, x} of an
// HR row). Every RAM is split into a power-of-two part and the rest (sr_ram2), so none is
// rounded up to the next power of two.
//
// A buffer has one role at a time (stab/rtl/vs_bufctl.sv, reused), and the role picks who drives
// its ports:
//   being written    luma A, chroma A: the input writer (sr_in)
//   being processed  luma A: the engine's reads; residual A: the engine's writes
//   on the screen    luma A and B, chroma A, residual B: the display (sr_disp)
// Reads take FB_LAT = 3 clocks: role select + address register, the RAM, part select + buffer
// select register.
module sr_fbuf import sr_pkg::*; (
    input  logic        clk,
    input  logic [1:0]  wr_buf,     // the buffer being written (3 = none)
    input  logic [1:0]  me_buf,     // the buffer being processed
    input  logic [1:0]  ds_buf,     // the buffer on the screen
    // the writer
    input  logic        wy_en,
    input  logic [14:0] wy_addr,
    input  logic [7:0]  wy_data,
    input  logic        wc_en,
    input  logic [12:0] wc_addr,
    input  logic [15:0] wc_data,
    // the engine
    input  logic [14:0] ey_addr,
    output logic [7:0]  ey_q,
    input  logic        er_en,
    input  logic [15:0] er_addr,
    input  logic [17:0] er_data,
    // the display
    input  logic [14:0] dy_a,
    input  logic [14:0] dy_b,
    output logic [7:0]  dy_qa,
    output logic [7:0]  dy_qb,
    input  logic [12:0] dc_a,
    output logic [15:0] dc_qa,
    input  logic [15:0] dr_b,
    output logic [17:0] dr_qb
);
    localparam int NB = 3;
    logic [7:0]  ya [NB];
    logic [7:0]  yb [NB];
    logic [15:0] ca [NB];
    logic [17:0] rb [NB];
    for (genvar g = 0; g < NB; g++) begin : g_buf
        logic [14:0] ay, by;
        logic [12:0] ac;
        logic [15:0] ar, br;
        logic        ywe, cwe, rwe;
        logic [7:0]  ywd;
        logic [15:0] cwd;
        logic [17:0] rwd;
        always_ff @(posedge clk) begin
            ay  <= (wr_buf == 2'(g)) ? wy_addr : (me_buf == 2'(g)) ? ey_addr : dy_a;
            by  <= dy_b;
            ac  <= (wr_buf == 2'(g)) ? wc_addr : dc_a;
            ar  <= er_addr;
            br  <= dr_b;
            ywe <= (wr_buf == 2'(g)) && wy_en;
            cwe <= (wr_buf == 2'(g)) && wc_en;
            rwe <= (me_buf == 2'(g)) && er_en;
            ywd <= wy_data;
            cwd <= wc_data;
            rwd <= er_data;
        end
        /* verilator lint_off PINCONNECTEMPTY */
        sr_ram2 #(.W (8),  .D0 (16384), .D1 (YWORDS - 16384)) u_y (.clk, .a_we (ywe), .a_addr (ay), .a_wd (ywd),
            .a_rd (ya[g]), .b_addr (by), .b_rd (yb[g]));
        sr_ram2 #(.W (16), .D0 (4096),  .D1 (CWORDS - 4096))  u_c (.clk, .a_we (cwe), .a_addr (ac), .a_wd (cwd),
            .a_rd (ca[g]), .b_addr (13'd0), .b_rd ());
        sr_ram2 #(.W (18), .D0 (32768), .D1 (RWORDS - 32768)) u_r (.clk, .a_we (rwe), .a_addr (ar), .a_wd (rwd),
            .a_rd (), .b_addr (br), .b_rd (rb[g]));
        /* verilator lint_on PINCONNECTEMPTY */
    end
    logic [1:0] me1, me2, ds1, ds2;
    always_ff @(posedge clk) begin
        me1 <= me_buf; me2 <= me1;
        ds1 <= ds_buf; ds2 <= ds1;
        ey_q  <= (me2 < 2'(NB)) ? ya[me2] : '0;
        dy_qa <= (ds2 < 2'(NB)) ? ya[ds2] : '0;
        dy_qb <= (ds2 < 2'(NB)) ? yb[ds2] : '0;
        dc_qa <= (ds2 < 2'(NB)) ? ca[ds2] : '0;
        dr_qb <= (ds2 < 2'(NB)) ? rb[ds2] : '0;
    end
endmodule

// A RAM of D0 + D1 words (D0 a power of two) as two block RAMs, with the same ports as sr_ram:
// reads take one clock (the part select is on the registered address bit).
module sr_ram2 #(
    parameter int W  = 8,
    parameter int D0 = 16384,
    parameter int D1 = 2816,
    localparam int AW = $clog2(D0 + D1),
    localparam int A0 = $clog2(D0),
    localparam int A1 = $clog2(D1)
)(
    input  logic          clk,
    input  logic          a_we,
    input  logic [AW-1:0] a_addr,
    input  logic [W-1:0]  a_wd,
    output logic [W-1:0]  a_rd,
    input  logic [AW-1:0] b_addr,
    output logic [W-1:0]  b_rd
);
    logic          ha, hb;              // the high part, a clock late
    logic [W-1:0]  a0, a1, b0, b1;
    always_ff @(posedge clk) begin ha <= a_addr >= AW'(D0); hb <= b_addr >= AW'(D0); end
    sr_ram #(.W (W), .D (D0)) u_lo (.clk, .a_we (a_we && a_addr < AW'(D0)), .a_addr (a_addr[A0-1:0]), .a_wd,
                                    .a_rd (a0), .b_addr (b_addr[A0-1:0]), .b_rd (b0));
    sr_ram #(.W (W), .D (D1)) u_hi (.clk, .a_we (a_we && a_addr >= AW'(D0)), .a_addr (A1'(a_addr - AW'(D0))),
                                    .a_wd, .a_rd (a1), .b_addr (A1'(b_addr - AW'(D0))), .b_rd (b1));
    assign a_rd = ha ? a1 : a0;
    assign b_rd = hb ? b1 : b0;
endmodule
