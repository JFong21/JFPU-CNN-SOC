// The whole GPU without the board: shader core, double framebuffer, VGA scan, UART loader and
// the frame loop. Out of reset it runs the program in IMEM_INIT / CMEM_INIT (the demo).
//
// Frame loop: draw frame T into the back picture -> wait for vertical blanking -> swap ->
// T + 1 (unless `pause`) -> draw ... At most 60 frames a second; 30 when a frame takes
// between one and two vsync periods, and so on.
// 'H' (or an 'I' program write) halts: the core drops its warps, the front picture stays.
// 'G' or `restart` starts again from frame 0, and clears the error bits.
//
// Status words for 'Q' (host/gp_load.py): 0 clocks of the last frame, 1 instructions issued,
// 2 lane-instructions (active threads summed over instructions), 3 stack pops, 4 frames
// shown, 5 {.., running, err[1:0]}, 6 frames shown in the last second, 7 "GPU1".
module gp_gpu
    import gp_pkg::*;
#(
    parameter int    CLK_HZ    = 100_000_000,
    parameter int    W         = 320,
    parameter int    H         = 240,
    parameter int    BAUD_DIV  = CLK_HZ / 1_000_000,
    parameter string IMEM_INIT = "",
    parameter string CMEM_INIT = ""
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic [15:0] sw,
    input  logic [3:0]  btn,
    input  logic        pause,             // keep T (the animation stops, drawing goes on)
    input  logic        restart,           // one clock: start from frame 0
    input  logic        uart_rx,
    output logic        uart_tx,
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs,
    output logic        busy,              // drawing
    output logic        swapped,           // one clock: a new picture went on screen
    output logic [1:0]  err,
    output logic [4:0]  lanes_avg,         // last frame: average active threads per instruction
    output logic [31:0] st_cycles
);
    localparam int NWORD = W * H / NL;
    localparam int AW    = $clog2(NWORD);

    logic        go, stop, done, fb_we, vblank, core_busy;
    logic [AW-1:0] fb_addr, raddr;
    logic [NL*12-1:0] fb_d, rd;
    logic        iw, cw, halt_c, start_c;
    logic [10:0] iwa;
    logic [9:0]  cwa;
    logic [31:0] wd;
    logic [31:0] st_instrs, st_laneops, st_pops, frame_t, shown;
    logic        front;
    logic [1:0]  cerr, cerr_q;           // the core's error bits: they clear at every frame start

    gp_core #(.W (W), .H (H), .IMEM_INIT (IMEM_INIT), .CMEM_INIT (CMEM_INIT)) u_core (
        .clk, .rst_n, .go, .stop, .t (frame_t), .sw, .btn, .busy (core_busy), .done,
        .fb_we, .fb_addr, .fb_d, .iw, .iwa, .iwd (wd), .cw, .cwa, .cwd (wd),
        .st_cycles, .st_instrs, .st_laneops, .st_pops, .err (cerr));
    gp_fb #(.NWORD (NWORD)) u_fb (.clk, .we (fb_we), .wbuf (!front), .waddr (fb_addr), .wd (fb_d),
        .rbuf (front), .raddr, .rd);
    gp_vga #(.CE_DIV (CLK_HZ / 25_000_000), .W (W), .H (H)) u_vga (.clk, .rst_n, .raddr, .rd, .vblank,
        .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs);

    // ---------------- UART + loader
    logic       rx_v, tx_v, tx_busy;
    logic [7:0] rx_d, tx_d;
    logic [31:0] stat [8];
    gp_uart #(.DIV (BAUD_DIV)) u_uart (.clk, .rst_n, .rxd (uart_rx), .rx_v, .rx_d, .tx_v, .tx_d, .tx_busy,
        .txd (uart_tx));
    gp_load #(.TO (CLK_HZ / 100)) u_load (.clk, .rst_n, .rx_v, .rx_d, .tx_v, .tx_d, .tx_busy,
        .iw, .iwa, .cw, .cwa, .wd, .halt (halt_c), .start (start_c), .stat);

    // ---------------- frame loop
    typedef enum logic [1:0] { G_HALT, G_GO, G_DRAW, G_VWAIT } gs_t;
    gs_t gs;
    logic [$clog2(CLK_HZ)-1:0] sec;
    logic [31:0] fcnt, fps;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gs <= G_GO; go <= 1'b0; stop <= 1'b0; front <= 1'b0; frame_t <= '0; shown <= '0;
            swapped <= 1'b0; sec <= '0; fcnt <= '0; fps <= '0;
        end else begin
            go <= 1'b0; stop <= 1'b0; swapped <= 1'b0;
            if (sec == $bits(sec)'(CLK_HZ - 1)) begin
                sec <= '0; fps <= fcnt; fcnt <= '0;
            end else sec <= sec + 1'b1;
            if (halt_c) begin
                stop <= 1'b1;
                gs <= G_HALT;
            end else if (start_c || restart) begin
                stop <= 1'b1;                    // drop a frame in progress
                frame_t <= '0;
                gs <= G_GO;
            end else case (gs)
                G_GO:    begin go <= 1'b1; gs <= G_DRAW; end
                G_DRAW:  if (done) gs <= G_VWAIT;
                G_VWAIT: if (vblank) begin
                    front <= !front;
                    swapped <= 1'b1;
                    shown <= shown + 1'b1;
                    fcnt <= fcnt + 1'b1;
                    if (!pause) frame_t <= frame_t + 1'b1;
                    gs <= G_GO;
                end
                default: ;
            endcase
        end
    end
    assign busy = gs == G_DRAW;

    // error bits held until 'G' / restart: the core clears its own at the start of every frame,
    // so an error in one frame only would otherwise show for a moment. A rising core bit is a
    // new error (the old program's bits stay up until its next frame start, so no false set).
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cerr_q <= '0; err <= '0;
        end else begin
            cerr_q <= cerr;
            if (start_c || restart) err <= '0;
            else                    err <= err | (cerr & ~cerr_q);
        end
    end

    assign stat[0] = st_cycles;
    assign stat[1] = st_instrs;
    assign stat[2] = st_laneops;
    assign stat[3] = st_pops;
    assign stat[4] = shown;
    assign stat[5] = {29'd0, gs != G_HALT, err};
    assign stat[6] = fps;
    assign stat[7] = 32'h47505531;            // "GPU1"

    // ---------------- average active threads per instruction, once a frame:
    // (laneops + instrs / 2) / instrs by repeated subtraction (at most 16 steps)
    logic [31:0] rem;
    logic [4:0]  q;
    logic        dv;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rem <= '0; q <= '0; dv <= 1'b0; lanes_avg <= '0;
        end else if (done) begin
            rem <= st_laneops + (st_instrs >> 1); q <= '0; dv <= st_instrs != '0;
            if (st_instrs == '0) lanes_avg <= '0;
        end else if (dv) begin
            if (rem >= st_instrs && q != 5'd16) begin rem <= rem - st_instrs; q <= q + 1'b1; end
            else begin dv <= 1'b0; lanes_avg <= q; end
        end
    end
endmodule
