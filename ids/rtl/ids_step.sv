// One step of the bit-parallel matcher (Navarro & Raffinot's extended shift-and), all
// combinational: the state after one byte, from the state before it and the byte's B row.
//
//   E  = (((D << 1) | I | first*IA) & B) | (D & R & B)     move along / start / repeat (x+)
//   Df = E | F ;  X = Df - L, in SEG-bit segments          skip optional positions (x?):
//   D' = E | (A & (~X ^ Df))                               every position of an optional run
//                                                           above the lowest active bit of
//                                                           [the bit under it .. its top] lights
// F = the top of each optional run, L = the bit under it (ids_match derives both from A). The
// subtraction's borrow starts at L and stops at the run's lowest active bit (F at the latest),
// so it never leaves the run: formal/step proves D' is the epsilon closure of E (the textbook
// fixpoint of C |= (C << 1) & A) whenever no run, with the bit under it, crosses a segment edge,
// which is the layout rule ids_rules.py keeps.
module ids_step #(
    parameter int NPOS = 1024,
    parameter int SEG  = 64
)(
    input  logic [NPOS-1:0] D,
    input  logic [NPOS-1:0] B,
    input  logic            first,
    input  logic [NPOS-1:0] I, IA, R, A, F, L,
    output logic [NPOS-1:0] E,
    output logic [NPOS-1:0] Dn
);
    logic [NPOS-1:0] Df, X;
    always_comb begin
        E  = ((({D[NPOS-2:0], 1'b0}) | I | (first ? IA : '0)) & B) | (D & R & B);
        Df = E | F;
        for (int s = 0; s < NPOS / SEG; s++) X[SEG*s +: SEG] = Df[SEG*s +: SEG] - L[SEG*s +: SEG];
        Dn = E | (A & (~X ^ Df));
    end
endmodule
