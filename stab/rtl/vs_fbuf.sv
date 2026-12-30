// The three frame buffers. Each: luma as 9600 64-bit words (8 pixels, row-major, 40 a row) and
// chroma as 19200 16-bit words ({Cr, Cb} of a 2x2 block, 160 a row). The luma is 8192 + 1408
// words deep and the chroma 16384 + 2816, in separate RAM modules, so no RAM is rounded up to
// the next power of two (gpu/rtl/gp_fb.sv: Vivado made a 9600-deep array 16K x 2).
//
// A buffer has one role at a time (vs_bufctl), and the role picks who drives its ports:
//   being written   luma port A, chroma port A: the input writer (vs_in)
//   being processed luma ports A and B: the motion estimator (vs_me)
//   on the screen   luma ports A and B, chroma ports A and B: the display's warp (vs_disp)
// Reads take FB_LAT = 3 clocks: role select + address register, the RAM, part select + buffer
// select register.
module vs_fbuf import vs_pkg::*; (
    input  logic        clk,
    input  logic [1:0]  wr_buf,     // the buffer being written (3 = none)
    input  logic [1:0]  me_buf,     // the buffer being processed
    input  logic [1:0]  ds_buf,     // the buffer on the screen
    // the writer
    input  logic        wy_en,
    input  logic [13:0] wy_addr,
    input  logic [63:0] wy_data,
    input  logic        wc_en,
    input  logic [14:0] wc_addr,
    input  logic [15:0] wc_data,
    // the motion estimator: two luma reads
    input  logic [13:0] my_a,
    input  logic [13:0] my_b,
    output logic [63:0] my_qa,
    output logic [63:0] my_qb,
    // the display: two luma and two chroma reads
    input  logic [13:0] dy_a,
    input  logic [13:0] dy_b,
    output logic [63:0] dy_qa,
    output logic [63:0] dy_qb,
    input  logic [14:0] dc_a,
    input  logic [14:0] dc_b,
    output logic [15:0] dc_qa,
    output logic [15:0] dc_qb
);
    logic [63:0] ya [NBUF];
    logic [63:0] yb [NBUF];
    logic [15:0] ca [NBUF];
    logic [15:0] cb [NBUF];
    for (genvar g = 0; g < NBUF; g++) begin : g_buf
        logic [13:0] ay, by;
        logic [14:0] ac, bc;
        logic        ywe, cwe;
        logic [63:0] ywd;
        logic [15:0] cwd;
        logic        ysel_a, ysel_b, csel_a, csel_b;
        always_ff @(posedge clk) begin
            ay  <= (wr_buf == 2'(g)) ? wy_addr : (me_buf == 2'(g)) ? my_a : dy_a;
            by  <= (me_buf == 2'(g)) ? my_b : dy_b;
            ac  <= (wr_buf == 2'(g)) ? wc_addr : dc_a;
            bc  <= dc_b;
            ywe <= (wr_buf == 2'(g)) && wy_en;
            cwe <= (wr_buf == 2'(g)) && wc_en;
            ywd <= wy_data;
            cwd <= wc_data;
            ysel_a <= ay[13]; ysel_b <= by[13];
            csel_a <= ac[14]; csel_b <= bc[14];
        end
        logic [63:0] ya0, ya1, yb0, yb1;
        logic [15:0] ca0, ca1, cb0, cb1;
        vs_ram #(.W (64), .D (8192)) u_y0 (.clk, .a_we (ywe && !ay[13]), .a_addr (ay[12:0]), .a_wd (ywd),
                                          .a_rd (ya0), .b_addr (by[12:0]), .b_rd (yb0));
        vs_ram #(.W (64), .D (1408)) u_y1 (.clk, .a_we (ywe && ay[13]), .a_addr (ay[10:0]), .a_wd (ywd),
                                          .a_rd (ya1), .b_addr (by[10:0]), .b_rd (yb1));
        vs_ram #(.W (16), .D (16384)) u_c0 (.clk, .a_we (cwe && !ac[14]), .a_addr (ac[13:0]), .a_wd (cwd),
                                           .a_rd (ca0), .b_addr (bc[13:0]), .b_rd (cb0));
        vs_ram #(.W (16), .D (2816)) u_c1 (.clk, .a_we (cwe && ac[14]), .a_addr (ac[11:0]), .a_wd (cwd),
                                          .a_rd (ca1), .b_addr (bc[11:0]), .b_rd (cb1));
        assign ya[g] = ysel_a ? ya1 : ya0;
        assign yb[g] = ysel_b ? yb1 : yb0;
        assign ca[g] = csel_a ? ca1 : ca0;
        assign cb[g] = csel_b ? cb1 : cb0;
    end
    logic [1:0] me1, me2, ds1, ds2;
    always_ff @(posedge clk) begin
        me1 <= me_buf; me2 <= me1;
        ds1 <= ds_buf; ds2 <= ds1;
        my_qa <= (me2 < 2'(NBUF)) ? ya[me2] : '0;
        my_qb <= (me2 < 2'(NBUF)) ? yb[me2] : '0;
        dy_qa <= (ds2 < 2'(NBUF)) ? ya[ds2] : '0;
        dy_qb <= (ds2 < 2'(NBUF)) ? yb[ds2] : '0;
        dc_qa <= (ds2 < 2'(NBUF)) ? ca[ds2] : '0;
        dc_qb <= (ds2 < 2'(NBUF)) ? cb[ds2] : '0;
    end
endmodule
