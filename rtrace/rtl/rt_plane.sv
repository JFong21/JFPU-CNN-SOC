// Ray-floor test (the plane y = 0): t = oy / -dy if the ray goes down from above the floor and
// meets it within 128 m, else TMAX. Latency LAT = 22. Bit for bit rt_model.plane_t().
//   c0 -> c1   numerator oy << 16 (Q.28 / Q.16 = Q.12), denominator -dy, sign checks
//   c1 -> c2   quotient too big (>= 2^19 = 128 m)? then the answer is TMAX
//   c2 -> c21  restoring divider, one quotient bit per clock
//   c21 -> c22 t > EPS_T?
module rt_plane import rt_pkg::*; (
    input  logic        clk,
    input  pos_t        oy,
    input  dir_t        dy,
    output logic [23:0] t
);
    localparam int LAT = 22, Q = TMAX_PLANE_LOG2;

    logic [39:0] num1;
    logic [17:0] den1;
    logic        ok1;
    always_ff @(posedge clk) begin
        ok1  <= (dy < 0) && (oy > 0);
        num1 <= {16'd0, oy} << 16;
        den1 <= (dy < 0) ? 18'(-dy) : 18'd1;
    end

    logic [39:0] num2;
    logic [17:0] den2;
    logic        ok2;
    always_ff @(posedge clk) begin
        num2 <= num1;
        den2 <= den1;
        ok2  <= ok1 && (num1 < ({22'd0, den1} << Q));
    end

    logic [Q-1:0] q;
    rt_div #(40, 18, Q) dv (.clk, .num (num2), .den (den2), .q (q));
    logic ok21;
    rt_dly #(1, Q) dok (.clk, .d (ok2), .q (ok21));
    always_ff @(posedge clk)
        t <= (ok21 && (q > Q'(EPS_T))) ? 24'(q) : 24'(TMAX);
endmodule
