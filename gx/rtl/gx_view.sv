// The view: yaw, pitch, zoom, pan and trails, moved by the held keys once a frame, and the
// projection the renderer uses, worked out from them each frame with one multiplier
// (gx_model.view_frame and gx_model.matrix):
//   Z   = zoom x 2^26 = gx_zm(z & 7) << (z >> 3)
//   r00 = Z cos(yaw) >> 16                     r01 = -(Z sin(yaw) >> 16)
//   r10 = Z (cos(pitch) sin(yaw) >> 16) >> 16  r11 = Z (cos(pitch) cos(yaw) >> 16) >> 16
//   r12 = -(Z sin(pitch) >> 16)                ou = Z pu    ov = Z pv
// A frame: `frame` (the VGA's blanking) applies the keys, then nine products (4 clocks each); `ok`
// pulses when the new projection is in (it changes all at once). An edit (set, home, trails) on
// the frame's clock goes first and the frame follows a clock later. A frame takes two clocks (turn
// and zoom, then the pan by the new zoom's step): an edit on the second wins over the first's keys.
module gx_view import gx_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        frame,
    input  logic [9:0]  held,
    input  logic        set,               // take v_in (the network's 'V')
    input  view_t       v_in,
    input  logic        home,              // back to VIEW_DEF
    input  logic        trails_next,
    output view_t       view,
    output logic signed [24:0] r00, r01, r10, r11, r12,
    output logic signed [42:0] ou, ov,
    output logic        ok
);
`include "gx_tables.svh"
    localparam logic signed [17:0] LIM = 18'sd131071;
    logic [1:0] fc;                        // frames: zoom moves every 4th
    logic [3:0] step;                      // 0: idle, 1..9 products
    logic [2:0] ph;
    logic signed [24:0] ma;
    logic signed [17:0] mb;
    logic signed [42:0] mp, mq;
    logic signed [24:0] z;
    logic signed [17:0] cy, sy, cp, sp, ta, tb;
    logic signed [24:0] n00, n01, n10, n11, n12;
    logic signed [42:0] nou, nov;

    function automatic logic signed [17:0] clamp18(input logic signed [19:0] v);
        return (v > 20'(LIM)) ? LIM : (v < -20'(LIM)) ? -LIM : 18'(v);
    endfunction

    view_t vb;                             // the view with this clock's edits
    wire edit = set || home || trails_next;
    always_comb begin
        vb = view;
        if (set)              vb = v_in;
        else if (home)        vb = VIEW_DEF;
        else if (trails_next) vb.trails = view.trails + 1'b1;
    end
    logic fpend, pan;                           // a frame that met an edit waits one clock (timing)

    always_ff @(posedge clk) begin         // the multiplier: inputs, product, output registers
        mp <= 43'(ma) * 43'(mb);
        mq <= mp;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            view <= VIEW_DEF; fpend <= 1'b0; pan <= 1'b0; fc <= '0; step <= '0; ph <= '0; ok <= 1'b0;
            r00 <= '0; r01 <= '0; r10 <= '0; r11 <= '0; r12 <= '0; ou <= '0; ov <= '0;
            ma <= '0; mb <= '0; z <= '0; cy <= '0; sy <= '0; cp <= '0; sp <= '0; ta <= '0; tb <= '0;
            n00 <= '0; n01 <= '0; n10 <= '0; n11 <= '0; n12 <= '0; nou <= '0; nov <= '0;
        end else begin
            ok <= 1'b0;
            if (edit) begin
                view <= vb;
                if (frame) fpend <= 1'b1;
            end else if (frame || fpend) begin           // the frame, 1: turn and zoom
                automatic logic [5:0] zz;
                fpend <= 1'b0;
                view.yaw   <= view.yaw + 8'(held[1]) - 8'(held[0]);
                view.pitch <= view.pitch + 8'(held[2]) - 8'(held[3]);
                zz = view.zoom;
                if (fc == 2'd0) begin
                    if (held[8] && !held[9] && zz != 6'd63) zz = zz + 1'b1;
                    if (held[9] && !held[8] && zz != 6'd0)  zz = zz - 1'b1;
                end
                view.zoom <= zz;
                fc <= fc + 1'b1;
                pan <= 1'b1;
            end else if (pan) begin                      // 2: pan by the new zoom's step; the matrix
                automatic logic signed [19:0] st;
                pan <= 1'b0;
                st = 20'sd1 <<< (11 - int'(view.zoom[5:3]));
                view.pu <= clamp18(20'(view.pu) + (held[5] ? st : 20'sd0) - (held[4] ? st : 20'sd0));
                view.pv <= clamp18(20'(view.pv) + (held[6] ? st : 20'sd0) - (held[7] ? st : 20'sd0));
                step <= 4'd1; ph <= '0;
                z  <= 25'(gx_zm(view.zoom[2:0])) <<< view.zoom[5:3];
                cy <= gx_sin(view.yaw + 8'd64); sy <= gx_sin(view.yaw);
                cp <= gx_sin(view.pitch + 8'd64); sp <= gx_sin(view.pitch);
            end else if (step != 4'd0) begin
                ph <= ph + 1'b1;
                if (ph == 3'd0) begin              // operands for this step's product
                    case (step)
                        4'd1: begin ma <= z; mb <= cy; end
                        4'd2: begin ma <= z; mb <= sy; end
                        4'd3: begin ma <= 25'(cp); mb <= sy; end
                        4'd4: begin ma <= 25'(cp); mb <= cy; end
                        4'd5: begin ma <= z; mb <= ta; end
                        4'd6: begin ma <= z; mb <= tb; end
                        4'd7: begin ma <= z; mb <= sp; end
                        4'd8: begin ma <= z; mb <= view.pu; end
                        default: begin ma <= z; mb <= view.pv; end
                    endcase
                end
                if (ph == 3'd3) begin              // mq = ma mb
                    ph <= '0;
                    case (step)
                        4'd1: n00 <= 25'(mq >>> 16);
                        4'd2: n01 <= -25'(mq >>> 16);
                        4'd3: ta <= 18'(mq >>> 16);
                        4'd4: tb <= 18'(mq >>> 16);
                        4'd5: n10 <= 25'(mq >>> 16);
                        4'd6: n11 <= 25'(mq >>> 16);
                        4'd7: n12 <= -25'(mq >>> 16);
                        4'd8: nou <= mq;
                        default: nov <= mq;
                    endcase
                    if (step == 4'd9) begin
                        step <= '0; ok <= 1'b1;
                        r00 <= n00; r01 <= n01; r10 <= n10; r11 <= n11; r12 <= n12; ou <= nou; ov <= mq;
                    end else step <= step + 1'b1;
                end
            end
        end
    end
endmodule
