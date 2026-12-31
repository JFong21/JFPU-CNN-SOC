// The galaxy simulator's shared numbers and types (gx/model/gx_model.py is the specification).
package gx_pkg;
    localparam int NMAX = 8192;            // stars the memories hold
    localparam int NW   = 14;              // star count width (0 .. 8192)
    localparam int IW   = 13;              // star index width
    localparam int PB   = 18;              // pipeline position bits (x >> 14)
    localparam int XF   = 14;              // fraction bits of a state position
    localparam int ACCW = 48;              // accumulator
    localparam int SH0  = 24;              // sh = max(3h - SH0, 0)
    localparam int MINP = 48;              // shortest pass, clocks
    localparam int W    = 320;             // picture
    localparam int H    = 240;
    localparam logic [15:0] PORT = 16'd28940;

    // the j stream: a star a clock to every pipeline (and the renderer)
    typedef struct packed {
        logic          v;                  // a star for the pipelines (a pass)
        logic          r;                  // a star of a full pass (the renderer may draw it)
        logic          first;              // the pass's first star
        logic          last;               // its last
        logic          sh;                 // pipeline shk takes this star's position for its next pass
        logic [4:0]    shk;
        logic [PB-1:0] x, y, z;
        logic [15:0]   m;
        logic [1:0]    c;
    } jb_t;

    // a star as the PC loads it and reads it back
    typedef struct packed {
        logic [31:0] x, y, z, vx, vy, vz;
        logic [15:0] m;
        logic [1:0]  c;
    } rec_t;

    typedef struct packed {
        logic [31:0] eps2;
        logic [5:0]  ks;
        logic [5:0]  ds;
        logic [2:0]  k;                    // time step exponent (dt = 2^-k)
        logic [7:0]  spf;                  // steps per video frame at most (0: no limit)
    } cfg_t;
    localparam cfg_t CFG_DEF = '{eps2: 32'd262144, ks: 6'd10, ds: 6'd4, k: 3'd0, spf: 8'd0};

    typedef struct packed {
        logic [7:0]  yaw;
        logic [7:0]  pitch;
        logic [5:0]  zoom;
        logic [1:0]  trails;
        logic signed [17:0] pu, pv;        // pan, world units along the screen's axes
    } view_t;
    localparam view_t VIEW_DEF = '{yaw: 8'd0, pitch: 8'd40, zoom: 6'd8, trails: 2'd0, pu: '0, pv: '0};

    // commands from the network side (gx_udp) to the core
    typedef enum logic [3:0] {
        OP_NONE = 4'd0, OP_LOAD = 4'd1, OP_DUMP = 4'd2, OP_SETN = 4'd3, OP_CFG = 4'd4, OP_VIEW = 4'd5,
        OP_GO = 4'd6, OP_PAUSE = 4'd7, OP_STEP = 4'd8
    } op_t;

    function automatic logic [PB-1:0] sat18(input logic signed [PB:0] v);
        if (v > 19'sd131071)       return 18'h1FFFF;
        else if (v < -19'sd131072) return 18'h20000;
        else                       return v[PB-1:0];
    endfunction
endpackage
