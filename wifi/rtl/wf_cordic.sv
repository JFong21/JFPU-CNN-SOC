// CORDIC in vectoring mode, one micro-rotation a clock: the angle of (x, y) in units of 2^-16
// turn. Same steps and rounding as wf_model.cordic_angle: pre-rotate by half a turn when x < 0,
// CORDIC_N rotations accumulating 2^-20 turn units, then round to 2^-16. (0, 0) gives 0.
// start -> done is CORDIC_N + 2 clocks.
module wf_cordic import wf_pkg::*; (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               start,
    input  logic signed [23:0] x_in,
    input  logic signed [23:0] y_in,
    output logic               done,
    output logic signed [15:0] angle
);
    localparam int W = CORDIC_W;
    logic signed [W-1:0] x, y;
    logic signed [21:0]  z;
    logic [3:0]          i;
    logic                busy, zero;

    logic signed [21:0] zr;
    assign zr = (z + 22'sd8) >>> 4;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x <= '0; y <= '0; z <= '0; i <= '0; busy <= 1'b0; zero <= 1'b0; done <= 1'b0; angle <= '0;
        end else begin
            done <= 1'b0;
            if (start) begin
                zero <= (x_in == 0) && (y_in == 0);
                if (x_in < 0) begin
                    x <= -W'(x_in); y <= -W'(y_in); z <= 22'sd524288;    // half a turn (2^19)
                end else begin
                    x <= W'(x_in);  y <= W'(y_in);  z <= '0;
                end
                i    <= '0;
                busy <= 1'b1;
            end else if (busy) begin
                if (i == 4'(CORDIC_N)) begin
                    busy  <= 1'b0;
                    done  <= 1'b1;
                    angle <= zero ? 16'sd0 : zr[15:0];
                end else begin
                    if (!y[W-1]) begin
                        x <= x + (y >>> i); y <= y - (x >>> i); z <= z + 22'(ATAN_T[i]);
                    end else begin
                        x <= x - (y >>> i); y <= y + (x >>> i); z <= z - 22'(ATAN_T[i]);
                    end
                    i <= i + 1'b1;
                end
            end
        end
    end
endmodule
