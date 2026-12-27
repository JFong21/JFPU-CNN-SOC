// C/A code generator (IS-GPS-200 3.3.2.3): two 10-stage LFSRs, G1 = 1 + x^3 + x^10 and
// G2 = 1 + x^2 + x^3 + x^6 + x^8 + x^9 + x^10, both starting all ones. The chip is G1's last
// stage XOR two G2 stages picked by the PRN (gps_pkg::g2_mask). Both registers repeat every
// 1023 steps, so stepping past chip 1022 is chip 0 again.
module gps_ca (
    input  logic       clk,
    input  logic       init,       // back to chip 0
    input  logic       step,       // to the next chip
    input  logic [9:0] mask,       // gps_pkg::g2_mask(prn)
    output logic       chip        // 0 = +1, 1 = -1
);
    logic [10:1] g1, g2;
    always_ff @(posedge clk) begin
        if (init) begin
            g1 <= '1;
            g2 <= '1;
        end else if (step) begin
            g1 <= {g1[9:1], g1[3] ^ g1[10]};
            g2 <= {g2[9:1], g2[2] ^ g2[3] ^ g2[6] ^ g2[8] ^ g2[9] ^ g2[10]};
        end
    end
    assign chip = g1[10] ^ (^(g2 & mask));
endmodule
