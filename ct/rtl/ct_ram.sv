// Block RAMs of the CT scanner: one write port, one read port, registered reads, no reset.
// ct_ram_sdp: whole words. INIT 1: the contents start at zero (the screen's memories, which VGA
// shows from power-up; the others are written before they're read).
// ct_ram_half: two 18-bit halves with their own write enables (a lane's filtered view: word i holds
// {q[i], q[i+1]}, written a half at a time as the samples come; a RAMB18 in 512 x 36 mode with
// byte-wide (9-bit) write enables).
module ct_ram_sdp #(parameter int AW = 8, parameter int DW = 18, parameter bit INIT = 1'b0) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] wa,
    input  logic [DW-1:0] wd,
    input  logic [AW-1:0] ra,
    output logic [DW-1:0] rd
);
    logic [DW-1:0] mem [1 << AW];
    if (INIT) begin : g_init
        initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
    end
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= wd;
        rd <= mem[ra];
    end
endmodule

module ct_ram_half #(parameter int AW = 9) (
    input  logic          clk,
    input  logic [1:0]    we,            // [1] the high half, [0] the low
    input  logic [AW-1:0] wa,
    input  logic [17:0]   wd,            // written to whichever halves are enabled
    input  logic [AW-1:0] ra,
    output logic [35:0]   rd
);
    logic [35:0] mem [1 << AW];
    always_ff @(posedge clk) begin
        if (we[1]) mem[wa][35:18] <= wd;
        if (we[0]) mem[wa][17:0]  <= wd;
        rd <= mem[ra];
    end
endmodule
