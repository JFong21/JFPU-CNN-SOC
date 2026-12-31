// The radar processor's sizes (radar/model/rd_model.py is the specification; its docstring explains
// every name here).
package rd_pkg;
    localparam int NS = 512;            // ADC samples a chirp
    localparam int NC = 128;            // chirps a frame
    localparam int NR = 256;            // range bins kept
    localparam int ND = 128;            // Doppler bins
    localparam int WR = 18;             // range FFT data bits
    localparam int WD = 25;             // Doppler FFT data bits
    localparam logic [15:0] RSCALE = 16'b111100000;   // range FFT stages that halve (5..8)
    localparam logic [15:0] DSCALE = 16'b0;
    localparam int MAXDET = 128;        // targets listed a frame
    localparam int TOPN = 12;           // targets in the text under the map
    // the configuration ('C' datagram; rd_model.CFG_DEF the defaults)
    typedef struct packed {
        logic [15:0] thr_d;             // Doppler pass threshold (1/256 log2)
        logic [15:0] thr_r;             // range pass threshold
        logic [7:0]  rmin;              // nearest range bin reported
        logic [7:0]  notch;             // |d - 64| < notch not reported (0: off)
        logic        go;                // range pass: greatest-of instead of cell averaging
        logic [15:0] dfloor;            // screen: the log level drawn black
        logic [2:0]  dshift;            // screen: log units a colour step = 2^dshift
    } cfg_t;
    localparam cfg_t CFG_DEF = '{thr_d: 16'd1216, thr_r: 16'd1216, rmin: 8'd3, notch: 8'd0, go: 1'b0,
                                 dfloor: 16'd1536, dshift: 3'd4};
    typedef struct packed {
        logic [7:0]  r;
        logic [6:0]  d;
        logic [13:0] l;
        logic [13:0] snr;
    } det_t;                            // 43 bits
endpackage
