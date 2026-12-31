// Sizes and the scoring bundle shared by the DNA search engine (dna/rtl/). dna/model/dn_model.py
// has the same numbers and is the specification.
package dn_pkg;
    localparam int NPE    = 128;          // processing elements = the longest query
    localparam int IW     = 7;            // bits of a row (query position) index
    localparam int SB     = 12;           // score bits: ma * NPE <= 15 * 128 = 1920
    localparam int DIRD   = 1024;         // direction memory words (window columns + NPE)
    localparam int DAW    = 10;
    localparam int WIN    = DIRD - NPE;   // window pass columns (896)
    localparam int RMAX   = 600;          // runs in a result datagram
    localparam int OPD    = 2048;         // run buffer entries (a traceback has < 2 * (NPE + WIN))
    localparam int OAW    = 11;
    localparam logic [15:0] PORT = 16'd28700;

    // the scoring of one query (go + ge precomputed as goe)
    typedef struct packed {
        logic [3:0] ma;                    // match
        logic [4:0] mi;                    // mismatch
        logic [5:0] goe;                   // gap open + extend: a gap of length 1
        logic [4:0] ge;                    // gap extend
        logic [4:0] mn;                    // query N
    } score_t;
endpackage
