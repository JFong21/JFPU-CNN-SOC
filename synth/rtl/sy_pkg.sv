// Synthesizer constants. The numbers come from model/symodel.py through sy_cfg.svh.
package sy_pkg;
`include "sy_cfg.svh"
    // engine events (symodel.EV_*)
    localparam logic [2:0] EV_ON = 3'd1, EV_OFF = 3'd2, EV_PDOWN = 3'd3, EV_PUP = 3'd4,
                           EV_PANIC = 3'd5;
    // envelope stages (symodel.ST_*)
    localparam logic [1:0] ST_IDLE = 2'd0, ST_ATT = 2'd1, ST_DEC = 2'd2, ST_REL = 2'd3;
    // waveforms, SW[2:0] (symodel.W_*)
    localparam logic [2:0] W_SINE = 3'd0, W_TRI = 3'd1, W_SAW = 3'd2, W_SQR = 3'd3,
                           W_PUL = 3'd4;      // 5..7: FM

    // one voice's state
    typedef struct packed {
        logic [1:0]               stage;
        logic                     ped;        // note released while the pedal was down
        logic [5:0]               key;        // keyboard key that started it (note off matches it)
        logic [6:0]               note;       // MIDI note
        logic [31:0]              ph;         // carrier phase
        logic [31:0]              ph2;        // FM modulator phase
        logic [23:0]              lvl;        // envelope level
        logic signed [SY_ST_W-1:0] low;       // filter states
        logic signed [SY_ST_W-1:0] band;
    } voice_t;
endpackage
