// ld_rot (ldpc/rtl/ld_rot.sv, guide 82): the decoder's 81-lane rotator. For every rotation
// r < 81 and every input, lane z of the output is lane (z + r) mod 81 of the input. The 81 values
// of r are checked one by one (an instance each, with r tied to it), which covers every r and is
// much quicker for the solver than a free r against a barrel shift. Inputs stay free. W = 1 shows
// the lane mapping; a W = 3 copy shows the bits of a lane move together.
module ld_rot_formal (
    input logic [80:0]  in1,
    input logic [242:0] in3
);
    for (genvar R = 0; R < 81; R++) begin : g_r
        logic [80:0]  out1;
        logic [242:0] out3;
        ld_rot #(.Z (81), .W (1)) u1 (.in (in1), .r (7'(R)), .out (out1));
        ld_rot #(.Z (81), .W (3)) u3 (.in (in3), .r (7'(R)), .out (out3));
        for (genvar z = 0; z < 81; z++) begin : g_z
            always_comb begin
                assert (out1[z] == in1[(z + R) % 81]);
                assert (out3[z*3 +: 3] == in3[((z + R) % 81)*3 +: 3]);
            end
        end
    end
endmodule
