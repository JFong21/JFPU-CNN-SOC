// Moving test picture for the JPEG streamer, so it shows video with no camera: colour bars that
// scroll, a grey ramp, a checkerboard whose colours cycle, and a bouncing box, all from the
// pixel's position and a frame count. RGB565 in raster order, a pixel every 2 clocks, a short
// pause after each line; a frame starts every FRAME_CYCLES clocks (30 a second at 50 MHz).
module jpeg_pattern #(
    parameter int FRAME_CYCLES = 1_666_666,
    parameter int LINE_PAUSE   = 64,
    localparam int W16B = 6, H16B = 5
)(
    input  logic            clk,
    input  logic            rst_n,
    input  logic            run,
    input  logic [W16B-1:0] w16,              // taken at each frame's start
    input  logic [H16B-1:0] h16,
    output logic            px_valid,
    output logic            px_sof,
    output logic            px_sol,
    output logic [15:0]     px_data,
    output logic [15:0]     n_frames
);
    localparam int FB = $clog2(FRAME_CYCLES + 1);
    logic [FB-1:0] fcnt;
    logic [9:0]    x, y, wpx, hpx, bx, by;
    logic          bdx, bdy;                  // box moving left / up
    logic          act, ph;                   // drawing; the clock between two pixels
    logic [6:0]    pause;
    logic [7:0]    fr;                        // frame counter's low bits, for the motion

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fcnt <= '0; x <= '0; y <= '0; wpx <= '0; hpx <= '0; act <= 1'b0; ph <= 1'b0;
            pause <= '0; fr <= '0; bx <= 10'd40; by <= 10'd30; bdx <= 1'b0; bdy <= 1'b0;
            n_frames <= '0;
        end else begin
            fcnt <= (fcnt == FB'(FRAME_CYCLES - 1)) ? '0 : fcnt + 1'b1;
            if (fcnt == '0 && run) begin
                act <= 1'b1; x <= '0; y <= '0; ph <= 1'b0; pause <= '0;
                wpx <= {w16, 4'd0}; hpx <= 10'({h16, 4'd0});
                fr <= fr + 1'b1; n_frames <= n_frames + 1'b1;
                // the box: 64 x 64, bouncing off the edges, 3 pixels a frame across, 2 down
                if (bdx) begin if (bx < 10'd3) bdx <= 1'b0; else bx <= bx - 10'd3; end
                else     begin if (bx + 10'd67 > {w16, 4'd0}) bdx <= 1'b1; else bx <= bx + 10'd3; end
                if (bdy) begin if (by < 10'd2) bdy <= 1'b0; else by <= by - 10'd2; end
                else     begin if (by + 10'd66 > 10'({h16, 4'd0})) bdy <= 1'b1; else by <= by + 10'd2; end
            end else if (act) begin
                if (pause != 0) pause <= pause - 1'b1;
                else begin
                    ph <= !ph;
                    if (ph) begin
                        if (x == wpx - 1'b1) begin
                            x <= '0; pause <= 7'(LINE_PAUSE);
                            if (y == hpx - 1'b1) act <= 1'b0;
                            else y <= y + 1'b1;
                        end else x <= x + 1'b1;
                    end
                end
            end
        end
    end

    // the picture at (x, y)
    logic [4:0] r5, b5;
    logic [5:0] g6;
    logic [2:0] bar;
    logic       inbox, edge_b;
    always_comb begin
        bar    = 3'((x + {fr, 1'b0}) >> 6);
        inbox  = x >= bx && x < bx + 10'd64 && y >= by && y < by + 10'd64;
        edge_b = inbox && (x < bx + 10'd4 || x >= bx + 10'd60 || y < by + 10'd4 || y >= by + 10'd60);
        if (y < (hpx >> 1)) begin                            // scrolling bars, white first
            r5 = {5{bar[1] == 1'b0}};
            g6 = {6{bar[2] == 1'b0}};
            b5 = {5{bar[0] == 1'b0}};
        end else if (y < hpx - (hpx >> 2)) begin             // grey ramp across
            r5 = x[9:5] + 5'(y[3:0]);
            g6 = x[9:4];
            b5 = x[9:5];
        end else begin                                       // checkerboard, colours cycling
            r5 = (x[4] ^ y[4]) ? fr[6:2] : 5'd0;
            g6 = (x[4] ^ y[4]) ? 6'd20 : {fr[5:1], 1'b0};
            b5 = (x[4] ^ y[4]) ? 5'd31 - fr[6:2] : 5'd8;
        end
        if (edge_b)     begin r5 = 5'd31; g6 = 6'd0;  b5 = 5'd0;  end
        else if (inbox) begin r5 = 5'd31; g6 = 6'd63; b5 = 5'd31; end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin px_valid <= 1'b0; px_sof <= 1'b0; px_sol <= 1'b0; px_data <= '0; end
        else begin
            px_valid <= act && pause == 0 && ph;
            px_sof   <= x == 0 && y == 0;
            px_sol   <= x == 0;
            px_data  <= {r5, g6, b5};
        end
    end
endmodule
