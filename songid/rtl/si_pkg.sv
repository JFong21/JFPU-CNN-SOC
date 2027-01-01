// The song recognizer's sizes. songid/model/si_model.py is the specification; its docstring
// explains every name, and gen.py writes si_cfg.svh from it.
package si_pkg;
`include "si_cfg.svh"
    localparam int TBW  = SI_KEYB - SI_HB;             // tag bits in a library entry
    localparam int EW   = 5 + SI_TB + TBW;             // entry: song | t1 | tag = 23 bits
    localparam int EAW  = $clog2(SI_MAXE);             // entry address bits
    localparam int IW   = EAW + 1;                     // a bucket's end, 0 .. MAXE
    localparam int OBW  = $clog2(SI_NOFF);             // offset bin bits
    localparam int DFW  = $clog2(2 * SI_DF + 1);       // df field of a key
    localparam int DTW  = $clog2(SI_DT);               // dt field of a key
    // the configuration registers ('W' region 3, taken when a clip starts)
    typedef struct packed {
        logic [8:0]  thr;                              // a peak's lowest log value
        logic [7:0]  minv;                             // fewest votes for a match
        logic [7:0]  margin;                           // votes ahead of the next song
        logic [8:0]  dfloor;                           // screen: log value drawn black
        logic [2:0]  dshift;                           // screen: log units a colour step = 2^dshift
        logic [5:0]  nsongs;                           // screen: songs in the library
        logic [12:0] win;                              // microphone clip length, frames
    } cfg_t;
    localparam cfg_t CFG_DEF = '{thr: 9'(SI_DEF_THR), minv: 8'(SI_DEF_MINV), margin: 8'(SI_DEF_MARGIN),
                                 dfloor: 9'(SI_DEF_DFLOOR), dshift: 3'(SI_DEF_DSHIFT),
                                 nsongs: 6'(SI_DEF_NSONGS), win: 13'(SI_DEF_WIN)};
    // a clip's result
    typedef struct packed {
        logic        match;
        logic        mic;                              // the clip came from the microphone
        logic [4:0]  s1;
        logic [7:0]  c1;
        logic [4:0]  s2;
        logic [7:0]  c2;
        logic [12:0] off;                              // frames into the song the clip starts
        logic [8:0]  secs;
        logic [15:0] frames;
        logic [15:0] peaks;
        logic [15:0] pairs;
        logic [31:0] hits;
        logic [31:0] votes;
        logic [31:0] cycles;
    } res_t;
endpackage
