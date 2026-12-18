// PDM clock and capture for NMIC microphones, two per data line.
//
// A PDM MEMS mic with its L/R pin strapped one way drives the shared data line during the
// clock's high phase, the other mic during the low phase (each tri-states in the other half).
// So one data line carries two mics. We sample each half just before it ends, where the data
// has had the longest time to settle, and hand out one frame of NMIC bits per PDM clock.
//
//   pdm_clk  ___/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_______________/‾‾‾‾
//   cnt       0 1 ...        15 16 ...        31 0
//   capture                      ^ mic 2p (pin as of the cnt 14/15 edge, ~150 ns in)
//                                                ^ mic 2p+1 (pin as of cnt 30/31), frame out
//
// The data pins are asynchronous to us (they answer a clock we sent out and that came back
// through two pads and the mic), so they go through a 2-flop synchronizer first. Its 2 cycles
// of latency are why the sample lands 2 cycles before the edge.
module pdm_rx import bf_pkg::*; (
    input  logic                  clk,
    input  logic                  rst_n,
    output logic                  pdm_clk,     // to every mic
    input  logic [BF_NMIC/2-1:0]  pdm_dat,     // one line per mic pair
    output logic                  stb,         // one cycle per PDM frame
    output logic [BF_NMIC-1:0]    bits         // bit m: 1 = +1, 0 = -1. Even m = high-phase mic
);
    localparam int HALF = BF_PDM_DIV / 2;
    localparam int CW   = $clog2(BF_PDM_DIV);

    logic [CW-1:0]          cnt;
    logic [BF_NMIC/2-1:0]   d1, d2, a_q;
    logic                   seen_rise, have_a;

    assign pdm_clk = !cnt[CW-1];          // high for cnt 0..HALF-1, straight from a flop

    always_ff @(posedge clk) begin
        d1 <= pdm_dat;
        d2 <= d1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt       <= CW'(HALF);       // start in the low phase: the first rising edge is clean
            seen_rise <= 1'b0;
            have_a    <= 1'b0;
            a_q       <= '0;
            stb       <= 1'b0;
            bits      <= '0;
        end else begin
            cnt <= cnt + 1'b1;
            stb <= 1'b0;
            if (cnt == CW'(HALF) && seen_rise) begin
                a_q    <= d2;
                have_a <= 1'b1;
            end
            if (cnt == '0) begin
                seen_rise <= 1'b1;
                if (have_a) begin
                    for (int p = 0; p < BF_NMIC / 2; p++) begin
                        bits[2 * p]     <= a_q[p];
                        bits[2 * p + 1] <= d2[p];
                    end
                    stb <= 1'b1;
                end
            end
        end
    end
endmodule
