// Shared types of the talking keyboard (tts/).
package tt_pkg;
    // one frame of synthesizer parameters (tts_model.Prosody.step): amplitudes in dB (0..63),
    // frequencies and bandwidths in Hz, f0 in 1/16 Hz
    typedef struct packed {
        logic [5:0]  av, ah, af;
        logic [11:0] f1, f2, f3;
        logic [9:0]  b1, b2, b3;
        logic [11:0] fz;
        logic [5:0]  a2, a3, a4, a5, a6, ab;
        logic [12:0] f0;
    } tt_frame_t;
endpackage
