// Shared types and sizes of the ADS-B receiver (adsb/model/ab_model.py is the specification).
package ab_pkg;
    localparam int NW      = 40;               // sample index bits (5 days at 2.4 Msps)
    localparam int HW      = 14;               // preamble pulse sum H (<= 24 x 360)
    localparam int TW      = 24;               // table time: sample index >> TSH
    localparam int TSH     = 12;
    localparam int RING    = 2048;             // the sample ring (4 banks of 512)
    localparam int NAC     = 64;               // aircraft
    localparam int W       = 8;                // the preamble peak's half width, ticks
    localparam int K       = 5;                // weakest bits kept for the two-bit correction
    localparam logic [TW-1:0] EXP_T  = TW'((60 * 2400000) >> 12);
    localparam logic [TW-1:0] GONE_T = TW'(2 * ((60 * 2400000) >> 12));   // a slot unheard this long is cleared
    localparam logic [TW-1:0] PAIR_T = TW'((10 * 2400000) >> 12);
    localparam logic [TW-1:0] LOC_T  = TW'((60 * 2400000) >> 12);
    localparam int SEC     = 2400000;          // samples in the messages-per-second counter's second
    localparam int MAP_W = 448, MAP_H = 480, MAP_CX = 224, MAP_CY = 240;

    // the detector's and engine's configuration (ab_model.CFG_DEF)
    typedef struct packed {
        logic [7:0]  ratio;
        logic [15:0] hmin;
        logic [7:0]  skip_sh;                  // 0xFF: never skip
        logic        chase;
        logic        chase_known;
        logic        fix_weak;
        logic [31:0] lat0;
        logic [31:0] lon0;
        logic [15:0] kx;
        logic [15:0] ky;
        logic [15:0] range_nm;
    } cfg_t;
    localparam cfg_t CFG_DEF = '{ratio: 8'd14, hmin: 16'd240, skip_sh: 8'd1, chase: 1'b1, chase_known: 1'b1, fix_weak: 1'b1,
                                 lat0: 32'd0, lon0: 32'd0, kx: 16'd0, ky: 16'd0, range_nm: 16'd200};

    typedef struct packed {
        logic [NW-1:0] n;                      // tick = 5 n + ph
        logic [2:0]    ph;
        logic [HW-1:0] h;
    } cand_t;

    // an accepted message: bit k of the message at bits[111 - k] (a short one in the top 56)
    typedef struct packed {
        logic [111:0]  bits;
        logic          long_m;
        logic [NW-1:0] n;
        logic [2:0]    ph;
        logic [1:0]    corr;
        logic [HW-1:0] h;
        logic [23:0]   icao;                   // AA, or the address/parity's address
    } msg_t;

    // an aircraft (ab_model.blank_ac)
    typedef struct packed {
        logic [23:0] icao;
        logic [23:0] last;
        logic [15:0] msgs;
        logic [47:0] call;
        logic        has_call;
        logic [7:0]  cat;
        logic [10:0] alt;
        logic        has_alt;
        logic [12:0] gs;
        logic [8:0]  trk;
        logic [1:0]  vflag;
        logic [15:0] vr;
        logic        has_vr;
        logic [11:0] sq;
        logic        has_sq;
        logic [16:0] elat, elon;
        logic [23:0] et;
        logic        ev;
        logic [16:0] olat, olon;
        logic [23:0] ot;
        logic        ov;
        logic [31:0] lat, lon;
        logic [23:0] pt;
        logic        has_pos;
        logic [9:0]  sx, sy;
        logic        onmap;
    } rec_t;

    localparam int NSTAT = 16;
endpackage
