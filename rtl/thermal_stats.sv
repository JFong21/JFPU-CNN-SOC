// Per-tile statistics of a Lepton thermal frame, computed as the pixels stream in from
// lepton_vospi.sv, so the CPU never has to touch 19,200 temperatures.
//
// The 160 x 120 picture is cut into an 8 x 8 grid of 20 x 15 pixel tiles (tile t = 8 * row +
// column, row 0 at the top). Two tile rows make exactly one VoSPI segment, so a segment's 16
// tiles are gathered in an accumulator and only written to the frame's table once the segment
// has ended with a good number (packet 20 says which quarter it was, see lepton_vospi.sv). An
// aborted or repeat segment leaves the table alone. For each tile:
//   - the hottest pixel's value and where it is in the tile (the first one, scanning rows)
//   - how many pixels are in the body-temperature band [band_lo, band_hi]
//   - how many are at or above the fire threshold
// Values are whatever the camera sends: with TLinear on, hundredths of a kelvin.
//
// The table is read through rd_idx/rd_dat (one clock later):
//   word 2t     [15:0] hottest value, [20:16] its x in the tile (0..19), [24:21] its y (0..14)
//   word 2t+1   [8:0] band pixels (0..300), [24:16] fire pixels (0..300)
// frame_seq steps when segment 4 is written; seg_mask says which segments were written since
// the step before (4'hF: the whole table is one frame's, or at most a frame older in parts).
module thermal_stats (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        px_valid,
    input  logic [4:0]  px_row,
    input  logic [7:0]  px_x,
    input  logic [15:0] px_val,
    input  logic        seg_start,
    input  logic        seg_abort,
    input  logic        seg_end,
    input  logic [2:0]  seg_num,
    input  logic [15:0] band_lo,
    input  logic [15:0] band_hi,
    input  logic [15:0] fire_thr,
    input  logic [6:0]  rd_idx,
    output logic [31:0] rd_dat,
    output logic [15:0] frame_seq,
    output logic [3:0]  seg_mask,          // of the last finished frame
    output logic [15:0] bad_segs           // repeats (segment 0) and aborted segments, wraps
);
    typedef struct packed {
        logic [15:0] mx;
        logic [4:0]  mx_x;
        logic [3:0]  mx_y;
        logic [8:0]  band;
        logic [8:0]  fire;
        logic        any;                  // a pixel has landed here (mx is meaningful)
    } acc_t;

    acc_t acc [16];
    acc_t tab [64];

    // where the pixel lands: column = x / 20 (x * 205 >> 12 is exact for x < 160)
    logic [2:0] tcol;
    logic [4:0] lx;
    logic [3:0] ly;
    logic [3:0] ai;
    logic [14:0] prod;
    assign prod = 15'(px_x) * 15'd205;
    assign tcol = prod[14:12];
    assign lx   = 5'(px_x - 8'(tcol) * 8'd20);
    assign ly   = px_row >= 5'd15 ? 4'(px_row - 5'd15) : 4'(px_row);
    assign ai   = {px_row >= 5'd15, tcol};

    // commit: copy the 16 accumulators into the table, one a clock
    logic       committing;
    logic [3:0] ci;
    logic [1:0] cseg;                      // segment - 1
    logic [3:0] mask;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < 16; i++) acc[i] <= '0;
            committing <= 1'b0; ci <= '0; cseg <= '0; mask <= '0;
            frame_seq <= '0; seg_mask <= '0; bad_segs <= '0;
        end else begin
            if (seg_start) begin
                for (int i = 0; i < 16; i++) acc[i] <= '0;
            end else if (px_valid) begin
                acc_t a;
                a = acc[ai];
                if (!a.any || px_val > a.mx) begin
                    a.mx = px_val; a.mx_x = lx; a.mx_y = ly;
                end
                a.any = 1'b1;
                if (px_val >= band_lo && px_val <= band_hi) a.band = a.band + 1'b1;
                if (px_val >= fire_thr) a.fire = a.fire + 1'b1;
                acc[ai] <= a;
            end
            if (seg_abort) bad_segs <= bad_segs + 1'b1;
            if (seg_end) begin
                if (seg_num >= 3'd1 && seg_num <= 3'd4) begin
                    committing <= 1'b1;
                    ci   <= '0;
                    cseg <= 2'(seg_num - 3'd1);
                end else begin
                    bad_segs <= bad_segs + 1'b1;
                end
            end
            if (committing) begin
                ci <= ci + 1'b1;
                if (ci == 4'd15) begin
                    committing <= 1'b0;
                    if (cseg == 2'd3) begin
                        frame_seq <= frame_seq + 1'b1;
                        seg_mask  <= mask | 4'b1000;
                        mask      <= '0;
                    end else begin
                        mask[cseg] <= 1'b1;
                    end
                end
            end
        end
    end

    always_ff @(posedge clk) begin
        if (committing) tab[{cseg, ci}] <= acc[ci];
    end

    acc_t r;
    assign r = tab[rd_idx[6:1]];
    always_ff @(posedge clk) begin
        rd_dat <= rd_idx[0] ? {7'd0, r.fire, 7'd0, r.band}
                            : {7'd0, r.mx_y, r.mx_x, r.mx};
    end
endmodule
