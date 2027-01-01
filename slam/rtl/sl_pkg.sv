// The robot mapper's sizes and types (slam/model/sl_model.py is the specification; its docstring
// explains every name here).
package sl_pkg;
    localparam int MAP    = 512;        // cells a side (9-bit cell coordinates)
    localparam int W      = 8;          // shift window -W..W
    localparam int NW     = 2 * W + 1;  // 17 shifts
    localparam int NR     = NW + 2;     // 19: the raw grid (one more each side for the blur)
    localparam int NBMAX  = 720;        // beams a scan
    localparam int KMAX   = 15;
    localparam int PMAX   = MAP * 256 - 1;
    localparam int RAWW   = 17;         // raw grid sums: 720 x 127 < 2^17
    localparam int PSW    = 23;         // blurred (x16) and penalised, signed
    // the configuration ('C' datagram; sl_model.CFG_DEF the defaults)
    typedef struct packed {
        logic [3:0]  k;                 // heading candidates -k..k
        logic [15:0] step;              // between them (1/65536 turn)
        logic [7:0]  lxy;               // penalty a cell of shift, per 16 beams used
        logic [7:0]  lth;               // penalty a heading step, per 16 beams used
        logic [6:0]  locc;              // log-odds added to a hit cell
        logic [6:0]  lfree;             // taken from a cell a beam passes
        logic [6:0]  lmax;              // |L| <= lmax
        logic [15:0] rmin;              // mm
        logic [15:0] rmax;              // mm
        logic        match;             // scan matching on (off: the odometry alone)
        logic        map;               // map updates on (off: localise on the map as it is)
        logic [16:0] sx, sy;            // the start pose after a reset (Q8 cells)
        logic [15:0] sth;
        logic [7:0]  gap;               // join neighbouring wall hits up to gap cells apart (0: off)
        logic [6:0]  ldyn;              // added to a hit on a cell the map has as free (someone walking)
    } cfg_t;
    localparam cfg_t CFG_DEF = '{k: 4'd10, step: 16'd64, lxy: 8'd128, lth: 8'd2, locc: 7'd24, lfree: 7'd3,
                                 lmax: 7'd100, rmin: 16'd150, rmax: 16'd12000, match: 1'b1, map: 1'b1,
                                 sx: 17'd65536, sy: 17'd65536, sth: 16'd0,
                                 gap: 8'd20, ldyn: 7'd2};
    // a scan's header (sl_udp -> sl_core)
    typedef struct packed {
        logic [31:0] seq;
        logic [31:0] ox, oy;            // odometry, mm
        logic [15:0] oth;
        logic [9:0]  n;                 // beams (1..720)
        logic [15:0] a0, da;
    } hdr_t;
    // what a scan's reply says (sl_core -> sl_udp)
    typedef struct packed {
        logic [31:0] seq;
        logic [16:0] x, y;
        logic [15:0] th;
        logic [16:0] drx, dry;
        logic [15:0] drth;
        logic [31:0] score;
        logic [4:0]  dx, dy;            // signed
        logic [4:0]  k;                 // signed
        logic [9:0]  used;
        logic [31:0] clocks;
    } res_t;
endpackage
