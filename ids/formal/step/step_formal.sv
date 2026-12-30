// formal/step: the matcher's one-step update (rtl/ids_step.sv) against the textbook definition.
// For ANY state D, byte row B and masks I, IA, R, A (F and L derived from A as ids_match does),
// the subtraction trick's D' equals E plus its epsilon closure, the fixpoint of
// C |= (C << 1) & A ("an optional position lights when the one before it is lit"), provided no
// optional position sits at a segment's bit 0 (= no run, with the bit under it, crosses a
// segment edge: ids_rules.py's layout rule). Task "broken" drops that rule and covers a mismatch:
// the rule is needed, not just convenient.
module step_formal #(
    parameter int NPOS   = 64,
    parameter int SEG    = 16,
    parameter bit LAYOUT = 1
)(
    input logic [NPOS-1:0] D, B, I, IA, R, A,
    input logic            first
);
    logic [NPOS-1:0] F, L, E, Dn, C;
    assign F = A & ~(A >> 1);
    assign L = (A & ~(A << 1)) >> 1;
    ids_step #(.NPOS (NPOS), .SEG (SEG)) dut (.D, .B, .first, .I, .IA, .R, .A, .F, .L, .E, .Dn);

    always_comb begin
        C = E;
        for (int k = 0; k < SEG; k++) C = C | ((C << 1) & A);     // a run is shorter than SEG
    end

    logic layout_ok;
    always_comb begin
        layout_ok = 1'b1;
        for (int j = 0; j < NPOS; j += SEG) if (A[j]) layout_ok = 1'b0;
    end

    always_comb begin
        if (LAYOUT) begin
            assume (layout_ok);
            assert (Dn == C);
        end else begin
            cover (Dn != C);
        end
    end
endmodule
