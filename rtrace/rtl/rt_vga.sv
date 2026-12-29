// VGA 640 x 480 at 60 Hz (25 MHz pixels: a pixel every CE_DIV clocks) showing the front
// picture of rt_fb, each of its W x H pixels as a 2 x 2 block. Sync pulses active low.
//   h: 640 visible, 16 front porch, 96 sync, 48 back porch (800)
//   v: 480 visible, 10 front porch,  2 sync, 33 back porch (525)
// The framebuffer address is issued on a pixel clock; RAM data, syncs and blanking all come
// out of the same 4-clock delay, so a picture pixel and its syncs leave on the same clock.
module rt_vga #(
    parameter int CE_DIV = 4,
    parameter int W = 320,
    parameter int H = 240
)(
    input  logic        clk,
    input  logic        rst_n,
    output logic [16:0] raddr,             // to rt_fb (front picture)
    input  logic [11:0] rd,                // rt_fb data, 3 clocks after raddr
    output logic        vblank,            // pulse: first clock of the vertical blanking
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs
);
    logic [$clog2(CE_DIV)-1:0] cd;
    logic [9:0] hc, vc;
    wire ce = (cd == '0);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cd <= '0; hc <= '0; vc <= '0;
        end else begin
            cd <= (cd == $bits(cd)'(CE_DIV - 1)) ? '0 : cd + 1'b1;
            if (ce) begin
                if (hc == 10'd799) begin
                    hc <= '0;
                    vc <= (vc == 10'd524) ? 10'd0 : vc + 10'd1;
                end else hc <= hc + 10'd1;
            end
        end
    end
    assign vblank = ce && hc == 10'd0 && vc == 10'd480;

    // address: row start once per line, then + x (the picture is W x H, shown 2x)
    logic [16:0] row;
    always_ff @(posedge clk) begin
        row <= 17'(vc[9:1]) * 17'(W);          // a constant: shifts and adds
        if (ce) raddr <= row + 17'(hc[9:1]);
    end

    // timing of the pixel just addressed, carried beside the RAM's latency
    logic       vis0, hs0, vs0;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            vis0 <= 1'b0; hs0 <= 1'b1; vs0 <= 1'b1;
        end else if (ce) begin
            vis0 <= (hc < 10'd640) && (vc < 10'd480);
            hs0  <= !((hc >= 10'd656) && (hc < 10'd752));
            vs0  <= !((vc >= 10'd490) && (vc < 10'd492));
        end
    end
    logic [3:0] ce_d;
    logic [2:0] t1, t2, t3;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ce_d <= '0; t1 <= 3'b011; t2 <= 3'b011; t3 <= 3'b011;
        end else begin
            ce_d <= {ce_d[2:0], ce};
            t1 <= {vis0, hs0, vs0};
            t2 <= t1;
            t3 <= t2;
        end
    end
    // ce at clock c: raddr valid after c; rd valid after c + 3; capture at c + 4
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            {vga_r, vga_g, vga_b} <= '0; vga_hs <= 1'b1; vga_vs <= 1'b1;
        end else if (ce_d[3]) begin
            {vga_r, vga_g, vga_b} <= t3[2] ? rd : 12'h000;
            vga_hs <= t3[1];
            vga_vs <= t3[0];
        end
    end
endmodule
