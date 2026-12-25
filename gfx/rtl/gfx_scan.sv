// VGA scanout: 640x480 at 60 Hz (25 MHz pixels: one clock in four of the 100 MHz system clock)
// from the 320x240 RGB565 framebuffer in DDR2, every pixel doubled both ways.
//
// Line buffer: two framebuffer rows of 40 words (128 bits, 8 pixels each). Row r shows on VGA
// lines 2r and 2r+1; at the start of line 2r the fetcher asks DDR2 for row r+1 into the other
// half, so a row has two lines (6400 clocks) to arrive. Row 0 is fetched at line 523, in the
// vertical blank. If a row is still arriving when the next fetch is due, that fetch is skipped
// and counted in underflow (the screen shows the old row there).
//
// The framebuffer address (base) changes only at the start of the vertical blank (line 480):
// a new one written by the CPU waits in pending until then, so a frame never tears.
//
// RGB565 -> RGB444 for the board's 4-bit DACs with a 2x2 ordered dither on the VGA coordinates
// (thresholds 0 2 / 3 1): over the 2x2 block that shows one framebuffer pixel, the four outputs
// average to the 5- and 6-bit values.
module gfx_scan
    import gfx_pkg::*;
#(
    parameter int AW     = 23,
    parameter int FLIGHT = 16           // reads in flight at most (the bridge holds 32)
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          link_rst_n,   // the DDR2 bridge's clock side is out of reset
    input  logic          on,           // fetch and show; off = black (syncs keep running)
    input  logic          base_wr,
    input  logic [AW-1:0] base_new,     // framebuffer to show from the next vertical blank
    output logic          pending,
    output logic [31:0]   frames,       // vertical blanks so far
    output logic          vblank,
    output logic [31:0]   underflow,
    // DDR2 reads
    output logic          r_req,
    input  logic          r_gnt,
    output logic [AW-1:0] r_addr,
    input  logic          r_valid,
    input  logic [127:0]  r_data,
    // VGA
    output logic [3:0]    vga_r,
    output logic [3:0]    vga_g,
    output logic [3:0]    vga_b,
    output logic          vga_hs,
    output logic          vga_vs,
    output logic          vga_sof       // high while pixel (0, 0) is on the pins
);
    localparam int H_VIS = 640, H_FP = 16, H_SY = 96, H_TOT = 800;
    localparam int V_VIS = 480, V_FP = 10, V_SY = 2,  V_TOT = 525;

    // ---- timing -------------------------------------------------------------------------------
    logic [1:0] div;
    logic       ce;
    logic [9:0] hc, vc;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            div <= '0;
            hc  <= '0;
            vc  <= '0;
        end else begin
            div <= div + 1'b1;
            if (ce) begin
                if (hc == 10'(H_TOT - 1)) begin
                    hc <= '0;
                    vc <= vc == 10'(V_TOT - 1) ? '0 : vc + 1'b1;
                end else begin
                    hc <= hc + 1'b1;
                end
            end
        end
    end
    assign ce     = div == 2'd3;
    assign vblank = vc >= 10'(V_VIS);

    logic line_start;
    assign line_start = ce && hc == 10'(H_TOT - 1);       // the next clock starts line vc + 1
    logic [9:0] vn;                                       // that line
    assign vn = vc == 10'(V_TOT - 1) ? '0 : vc + 1'b1;

    // ---- the framebuffer address --------------------------------------------------------------
    logic [AW-1:0] base, base_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            base    <= '0;
            base_q  <= '0;
            pending <= 1'b0;
            frames  <= '0;
        end else begin
            if (line_start && vn == 10'(V_VIS)) begin
                frames <= frames + 1'b1;
                if (pending) begin
                    base    <= base_q;
                    pending <= 1'b0;
                end
            end
            if (base_wr) begin
                base_q  <= base_new;
                pending <= 1'b1;
            end
        end
    end

    // ---- row fetcher --------------------------------------------------------------------------
    logic       f_rst_n;
    assign f_rst_n = rst_n && link_rst_n;
    logic       fetching;
    logic [7:0] f_row;
    logic [5:0] ic, rc;                 // words asked for, words back
    logic [4:0] flight;
    logic       trig;
    logic       on_q;               // on for this frame: sampled when row 0 is fetched
    logic [7:0] trig_row;
    always_comb begin
        trig     = 1'b0;
        trig_row = '0;
        if (line_start) begin
            if (vn == 10'(V_TOT - 2)) begin
                trig = on;
            end else if (vn < 10'(V_VIS - 2) && !vn[0]) begin
                trig     = on_q;
                trig_row = 8'(vn[9:1]) + 1'b1;
            end
        end
    end
    assign r_req  = fetching && ic != 6'(ROW_WORDS) && flight != 5'(FLIGHT);
    assign r_addr = base + AW'(f_row * ROW_WORDS) + AW'(ic);

    logic [127:0] lb [128];
    always_ff @(posedge clk) if (r_valid && fetching) lb[{f_row[0], rc}] <= r_data;

    always_ff @(posedge clk or negedge f_rst_n) begin
        if (!f_rst_n) begin
            fetching  <= 1'b0;
            f_row     <= '0;
            ic        <= '0;
            rc        <= '0;
            flight    <= '0;
            underflow <= '0;
        end else begin
            flight <= flight + 5'(r_req && r_gnt) - 5'(r_valid);
            if (r_req && r_gnt) ic <= ic + 1'b1;
            if (r_valid) begin
                rc <= rc + 1'b1;
                if (rc == 6'(ROW_WORDS - 1)) fetching <= 1'b0;
            end
            if (trig) begin
                if (fetching) begin
                    underflow <= underflow + 1'b1;
                end else begin
                    fetching <= 1'b1;
                    f_row    <= trig_row;
                    ic       <= '0;
                    rc       <= '0;
                end
            end
        end
    end

    // ---- pixels -------------------------------------------------------------------------------
    logic [127:0] lbq;
    always_ff @(posedge clk) lbq <= lb[{vc[1], hc[9:4]}];

    logic [15:0] px;
    logic [1:0]  d;
    logic [4:0]  r5, b5;
    logic [5:0]  g6;
    logic [5:0]  r_s, b_s;
    logic [6:0]  g_s;
    always_comb begin
        px  = lbq[16 * hc[3:1] +: 16];
        case ({vc[0], hc[0]})
            2'b00:   d = 2'd0;
            2'b01:   d = 2'd2;
            2'b10:   d = 2'd3;
            default: d = 2'd1;
        endcase
        r5  = px[15:11];
        g6  = px[10:5];
        b5  = px[4:0];
        r_s = (6'(r5) + 6'(d[1])) >> 1;
        g_s = (7'(g6) + 7'(d)) >> 2;
        b_s = (6'(b5) + 6'(d[1])) >> 1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            vga_r   <= '0;
            vga_g   <= '0;
            vga_b   <= '0;
            vga_hs  <= 1'b1;
            vga_vs  <= 1'b1;
            vga_sof <= 1'b0;
            on_q    <= 1'b0;
        end else begin
            if (line_start && vn == 10'(V_TOT - 2)) on_q <= on;
            if (ce) begin
                if (hc < 10'(H_VIS) && vc < 10'(V_VIS) && on_q) begin
                    vga_r <= r_s > 6'd15 ? 4'd15 : r_s[3:0];
                    vga_g <= g_s > 7'd15 ? 4'd15 : g_s[3:0];
                    vga_b <= b_s > 6'd15 ? 4'd15 : b_s[3:0];
                end else begin
                    vga_r <= '0;
                    vga_g <= '0;
                    vga_b <= '0;
                end
                vga_hs  <= !(hc >= 10'(H_VIS + H_FP) && hc < 10'(H_VIS + H_FP + H_SY));
                vga_vs  <= !(vc >= 10'(V_VIS + V_FP) && vc < 10'(V_VIS + V_FP + V_SY));
                vga_sof <= hc == '0 && vc == '0;
            end
        end
    end
endmodule
