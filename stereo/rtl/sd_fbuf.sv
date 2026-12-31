// The frame buffers: 3 disparity buffers ({valid, 4 d + q}, 9 bits a pixel, roles from sd_bufctl)
// and one grey picture (the left camera, written by the engine as it goes; one buffer, so it may
// tear: it is only for looking at). Reads take one clock.
module sd_fbuf import sd_pkg::*; (
    input  logic          clk,
    input  logic          w_we,
    input  logic [1:0]    w_buf,
    input  logic [AB-1:0] w_addr,
    input  logic [8:0]    w_wd,
    input  logic          g_we,
    input  logic [AB-1:0] g_addr,
    input  logic [7:0]    g_wd,
    input  logic          r_en,
    input  logic [1:0]    r_buf,
    input  logic [AB-1:0] r_addr,
    output logic [8:0]    r_d,          // the disparity
    output logic [7:0]    r_g           // the grey
);
    logic [8:0] q [NBUF];
    logic [1:0] rb_q;
    for (genvar b = 0; b < NBUF; b++) begin : g_buf
        sd_ram #(.W (9), .D (NPIX)) u_d (
            .clk, .a_we (w_we && w_buf == 2'(b)), .a_addr (w_addr), .a_wd (w_wd),
            .b_en (r_en), .b_addr (r_addr), .b_rd (q[b])
        );
    end
    sd_ram #(.W (8), .D (NPIX)) u_g (
        .clk, .a_we (g_we), .a_addr (g_addr), .a_wd (g_wd), .b_en (r_en), .b_addr (r_addr), .b_rd (r_g)
    );
    always_ff @(posedge clk) if (r_en) rb_q <= r_buf;
    assign r_d = (rb_q < 2'(NBUF)) ? q[rb_q] : 9'd0;
endmodule
