// The network engine: reads a frame's LR luma from the frame buffer, runs the 4 convolution layers
// as a chain of streaming stages (sr_conv), and writes the residuals of the 2x2 HR pixels of every
// LR pixel into the same frame buffer (sr_model.residual() is the spec).
//
//   reader   one luma byte at a time in raster order (FB_LAT clocks a read), into layer 1
//   layers   1 -> 16 (K 1: 9 steps a pixel), 16 -> 16, 16 -> 16, 16 -> 4 (K 4: 36 steps); the
//            36-step layers set the pace: ~36 clocks an LR pixel, ~0.70 M clocks a frame
//   writer   the last layer's 4 outputs (channel 2 dy + dx) as two 18-bit words {dx 1, dx 0}:
//            HR row 2y (+0) and 2y + 1 at word (2y + dy) * 160 + x; 0 for the outer EDGE LR
//            pixels a side, where the network is worse than bicubic (zero padding, untrained)
// me_start starts a frame (the buffer controller has made a buffer PROC); me_done when the last
// words are written.
module sr_engine import sr_pkg::*; #(
    parameter MEM = "../mem/"
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        me_start,
    output logic        me_idle,
    output logic        me_done,
    // the frame buffer being processed (sr_fbuf: FB_LAT)
    output logic [14:0] ey_addr,
    input  logic [7:0]  ey_q,
    output logic        er_en,
    output logic [15:0] er_addr,
    output logic [17:0] er_data,
    output logic [31:0] cycles      // clocks the last frame took
);
    // ---- reader ------------------------------------------------------------------------------------
    logic [14:0] rcnt;                  // next pixel to read
    logic [FB_LAT:0] rpipe;             // a read in flight (data at FB_LAT)
    logic        l1_v, l1_r;
    logic [7:0]  l1_d;
    logic        running;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin rcnt <= '0; rpipe <= '0; l1_v <= 1'b0; l1_d <= '0; ey_addr <= '0; end
        else if (me_start) begin rcnt <= '0; rpipe <= '0; l1_v <= 1'b0; end
        else begin
            rpipe <= {rpipe[FB_LAT-1:0], 1'b0};
            // one read at a time: issue when nothing is in flight or waiting
            if (running && rcnt != 15'(YWORDS) && rpipe == '0 && !l1_v) begin
                ey_addr <= rcnt; rcnt <= rcnt + 1'b1; rpipe[0] <= 1'b1;
            end
            if (rpipe[FB_LAT]) begin l1_v <= 1'b1; l1_d <= ey_q; end
            else if (l1_v && l1_r) l1_v <= 1'b0;
        end
    end

    // ---- the layers ----------------------------------------------------------------------------------
    logic             v1, r1, v2, r2, v3, r3, v4, r4;
    logic [C*8-1:0]   d1, d2, d3;
    logic [4*9-1:0]   d4;
    sr_conv #(.CIN (1), .COUT (C), .K (1), .RQ (4), .W (W), .H (H), .SH (SH0),
              .WFILE ({MEM, "sr_w0.hex"}), .BFILE ({MEM, "sr_b0.hex"}), .MFILE ({MEM, "sr_m0.hex"})) u_l1 (
        .clk, .rst_n, .start (me_start), .in_valid (l1_v), .in_ready (l1_r), .in_data (l1_d),
        .out_valid (v1), .out_ready (r1), .out_data (d1));
    sr_conv #(.CIN (C), .COUT (C), .K (4), .RQ (1), .W (W), .H (H), .SH (SH1),
              .WFILE ({MEM, "sr_w1.hex"}), .BFILE ({MEM, "sr_b1.hex"}), .MFILE ({MEM, "sr_m1.hex"})) u_l2 (
        .clk, .rst_n, .start (me_start), .in_valid (v1), .in_ready (r1), .in_data (d1),
        .out_valid (v2), .out_ready (r2), .out_data (d2));
    sr_conv #(.CIN (C), .COUT (C), .K (4), .RQ (1), .W (W), .H (H), .SH (SH2),
              .WFILE ({MEM, "sr_w2.hex"}), .BFILE ({MEM, "sr_b2.hex"}), .MFILE ({MEM, "sr_m2.hex"})) u_l3 (
        .clk, .rst_n, .start (me_start), .in_valid (v2), .in_ready (r2), .in_data (d2),
        .out_valid (v3), .out_ready (r3), .out_data (d3));
    sr_conv #(.CIN (C), .COUT (4), .K (4), .RQ (1), .LAST (1'b1), .W (W), .H (H), .SH (SH3),
              .WFILE ({MEM, "sr_w3.hex"}), .BFILE ({MEM, "sr_b3.hex"}), .MFILE ({MEM, "sr_m3.hex"})) u_l4 (
        .clk, .rst_n, .start (me_start), .in_valid (v3), .in_ready (r3), .in_data (d3),
        .out_valid (v4), .out_ready (r4), .out_data (d4));

    // ---- writer --------------------------------------------------------------------------------------
    logic [7:0]  ox;
    logic [6:0]  oy;
    logic        wph;                   // 0: write row 2y, 1: row 2y + 1
    logic        last_px;
    assign r4 = wph && running;         // the pixel leaves with its second word
    assign last_px = ox == 8'(W - 1) && oy == 7'(H - 1);
    logic        edge_px;               // within EDGE LR pixels of the frame's side
    assign edge_px = ox < 8'(EDGE) || ox >= 8'(W - EDGE) || oy < 7'(EDGE) || oy >= 7'(H - EDGE);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ox <= '0; oy <= '0; wph <= 1'b0; er_en <= 1'b0; er_addr <= '0; er_data <= '0;
            running <= 1'b0; me_done <= 1'b0; cycles <= '0;
        end else begin
            er_en <= 1'b0; me_done <= 1'b0;
            if (me_start) begin
                running <= 1'b1; ox <= '0; oy <= '0; wph <= 1'b0; cycles <= 32'd1;
            end else if (running) begin
                cycles <= cycles + 1'b1;
                if (v4) begin
                    er_en   <= 1'b1;
                    er_addr <= 16'(({8'd0, oy, wph}) * 16'(W) + 16'(ox));
                    // the outer EDGE LR pixels keep plain bicubic (sr_model.residual())
                    er_data <= edge_px ? 18'd0 : wph ? d4[35:18] : d4[17:0];
                    wph     <= !wph;
                    if (wph) begin
                        if (ox == 8'(W - 1)) begin ox <= '0; oy <= oy + 1'b1; end
                        else ox <= ox + 1'b1;
                        if (last_px) begin running <= 1'b0; me_done <= 1'b1; end
                    end
                end
            end
        end
    end
    assign me_idle = !running;
endmodule
