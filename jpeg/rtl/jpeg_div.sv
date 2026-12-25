// Serial restoring divider: q = a / b (unsigned), N clocks after start; done pulses with q.
// b must not be 0. Used to build the quantizer's reciprocal table (jpeg_quant).
module jpeg_div #(
    parameter int N = 20,                    // dividend and quotient bits
    parameter int D = 9                      // divisor bits
)(
    input  logic         clk,
    input  logic         rst_n,
    input  logic         start,
    input  logic [N-1:0] a,
    input  logic [D-1:0] b,
    output logic         done,
    output logic [N-1:0] q
);
    logic [D:0]           rem;
    logic [D-1:0]         div;
    logic [$clog2(N+1)-1:0] cnt;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rem <= '0; div <= '0; cnt <= '0; q <= '0; done <= 1'b0;
        end else begin
            done <= 1'b0;
            if (start) begin
                rem <= '0; div <= b; q <= a; cnt <= ($clog2(N+1))'(N);
            end else if (cnt != 0) begin
                logic [D+1:0] t;
                t = {rem, q[N-1]} - {2'b0, div};
                if (!t[D+1]) rem <= t[D:0];
                else         rem <= {rem[D-1:0], q[N-1]};
                q   <= {q[N-2:0], !t[D+1]};
                cnt <= cnt - 1'b1;
                if (cnt == 1) done <= 1'b1;
            end
        end
    end
endmodule
