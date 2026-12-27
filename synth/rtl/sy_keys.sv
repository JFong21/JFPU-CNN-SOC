// Keyboard scan codes (set 2, as the board's USB host chip sends them) -> synth events.
// Same rules as symodel.Keys:
//   E0         the next code is an extended key (arrows)
//   F0         the next code is a key release ("break")
//   note keys  press -> EV_ON(key, 12*(octave+1) + offset); release -> EV_OFF(key).
//              A held key repeats its press code ~10 times a second (typematic): only the
//              first press of a held key counts.
//   space      sustain pedal: press -> EV_PDOWN, release -> EV_PUP
//   Esc        EV_PANIC (every sounding voice to release); forgets which keys are held, so a
//              key stuck by a lost release byte sounds again on its next press
//   err        a frame was lost (bad or cut short): drop a pending E0/F0 prefix
//   E0 6B/74   left/right arrow: octave down/up (0..OCT_MAX), no event
// Tables: mem/sy_scan.hex (code -> {kind[1:0], key[5:0]}), mem/sy_kofs.hex (key -> semitones).
module sy_keys import sy_pkg::*; #(
    parameter SCAN_INIT = "sy_scan.hex",
    parameter KOFS_INIT = "sy_kofs.hex"
)(
    input  logic       clk,
    input  logic       rst_n,
    input  logic       byte_v,
    input  logic [7:0] byte_d,
    input  logic       err,
    output logic       ev_v,
    output logic [2:0] ev_t,
    output logic [5:0] ev_k,
    output logic [6:0] ev_n,
    output logic [2:0] octave
);
    logic [7:0] scan [256];
    logic [4:0] kofs [64];
    initial begin
        $readmemh(SCAN_INIT, scan);
        $readmemh(KOFS_INIT, kofs);
    end

    logic       ext, brk, space, b_v;
    logic [7:0] b;
    logic [SY_NKEYS-1:0] held;

    wire [1:0] kind = scan[b][7:6];
    wire [5:0] k    = scan[b][5:0];
    wire [6:0] base = 7'(12) * (7'(octave) + 7'd1);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ext <= 1'b0; brk <= 1'b0; space <= 1'b0; b_v <= 1'b0; b <= '0; held <= '0;
            octave <= 3'(SY_OCT_DEF);
            ev_v <= 1'b0; ev_t <= '0; ev_k <= '0; ev_n <= '0;
        end else begin
            ev_v <= 1'b0;
            b_v  <= byte_v;
            if (byte_v) b <= byte_d;
            if (err) begin
                ext <= 1'b0;
                brk <= 1'b0;
            end else if (b_v) begin
                if (b == 8'hE0) ext <= 1'b1;
                else if (b == 8'hF0) brk <= 1'b1;
                else begin
                    ext <= 1'b0;
                    brk <= 1'b0;
                    if (ext) begin
                        if (!brk && b == 8'(SY_SC_LEFT) && octave != 0) octave <= octave - 3'd1;
                        if (!brk && b == 8'(SY_SC_RIGHT) && octave != 3'(SY_OCT_MAX))
                            octave <= octave + 3'd1;
                    end else begin
                        case (kind)
                            2'd1: begin                                  // note key
                                if (!brk && !held[k]) begin
                                    held[k] <= 1'b1;
                                    ev_v <= 1'b1; ev_t <= EV_ON; ev_k <= k;
                                    ev_n <= base + 7'(kofs[k]);
                                end else if (brk && held[k]) begin
                                    held[k] <= 1'b0;
                                    ev_v <= 1'b1; ev_t <= EV_OFF; ev_k <= k; ev_n <= '0;
                                end
                            end
                            2'd2: begin                                  // space: pedal
                                if (!brk && !space) begin
                                    space <= 1'b1;
                                    ev_v <= 1'b1; ev_t <= EV_PDOWN; ev_k <= '0; ev_n <= '0;
                                end else if (brk && space) begin
                                    space <= 1'b0;
                                    ev_v <= 1'b1; ev_t <= EV_PUP; ev_k <= '0; ev_n <= '0;
                                end
                            end
                            2'd3: if (!brk) begin                        // Esc: panic
                                held <= '0;
                                ev_v <= 1'b1; ev_t <= EV_PANIC; ev_k <= '0; ev_n <= '0;
                            end
                            default: ;
                        endcase
                    end
                end
            end
        end
    end
endmodule
