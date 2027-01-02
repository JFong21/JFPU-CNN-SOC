// Keyboard: PS/2 scan codes (set 2, from the board's USB host chip via sy_ps2) -> ASCII keys.
// E0-prefixed (extended) keys are ignored; F0 marks a release, which only matters for the shift keys.
// A held key repeats (typematic), so it types again. err (a lost frame) drops a pending E0/F0.
// Bit exact with ui.Kbd. Table: tts/mem/tt_kbd.hex ({shift, code} -> ASCII, 0 = no key).
module tt_kbd #(
    parameter KBD_INIT = "tt_kbd.hex"
)(
    input  logic       clk,
    input  logic       rst_n,
    input  logic       byte_v,
    input  logic [7:0] byte_d,
    input  logic       err,
    output logic       key_v,
    output logic [7:0] key
);
    logic [7:0] rom [512];
    initial $readmemh(KBD_INIT, rom);
    logic       e0, f0, b_v;
    logic [1:0] shift;
    logic [7:0] a;
    always_ff @(posedge clk) a <= rom[{|shift, byte_d}];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            e0 <= 1'b0; f0 <= 1'b0; shift <= '0; key_v <= 1'b0; key <= '0; b_v <= 1'b0;
        end else begin
            key_v <= 1'b0;
            b_v   <= 1'b0;
            if (err) begin
                e0 <= 1'b0;
                f0 <= 1'b0;
            end else if (byte_v) begin
                if (byte_d == 8'hE0) e0 <= 1'b1;
                else if (byte_d == 8'hF0) f0 <= 1'b1;
                else begin
                    e0 <= 1'b0;
                    f0 <= 1'b0;
                    if (!e0) begin
                        if (byte_d == 8'h12) shift[0] <= !f0;
                        else if (byte_d == 8'h59) shift[1] <= !f0;
                        else if (!f0) b_v <= 1'b1;   // the ROM answers next clock
                    end
                end
            end
            if (b_v && a != 8'd0) begin
                key_v <= 1'b1;
                key   <= a;
            end
        end
    end
endmodule
