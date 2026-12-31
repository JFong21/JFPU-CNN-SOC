// The CT scanner's sizes and records (ct/model/ct_model.py is the specification; its docstring
// explains every name here).
package ct_pkg;
    localparam int ND = 256;            // detectors
    localparam int NI = 256;            // image pixels a side
    localparam int LANES = 16;          // pixels the backprojector does a clock (a row's 16 groups)
    localparam int WF = 25;             // FFT data bits
    localparam logic [15:0] F1SCALE = 16'b000000111;   // forward FFT: stages that halve
    localparam int QS = 3;              // q = 2^QS (p * h)
    localparam logic [15:0] F2SCALE = 16'((1 << (8 - QS)) - 1);
    localparam int WQ = 18;             // filtered view bits
    localparam int WA = 27;             // accumulator bits
    localparam int MAXK = 4095;         // views a scan
    localparam int GSH = 8;             // display gain: (G << GSH) / k, at most 2^23 - 1
    localparam int PSH = 20;            // display: (acc g) >> PSH
    localparam logic [7:0] F_FIRST = 8'd1, F_LAST = 8'd2, F_AIR = 8'd4;
    // the configuration ('C' datagram; ct_model.CFG_DEF the defaults)
    typedef struct packed {
        logic [1:0]         filt;       // ramp window: Ram-Lak, Shepp-Logan, cosine, Hann
        logic [15:0]        g;          // display gain G
        logic signed [15:0] o;          // display offset O
        logic [3:0]         ssh;        // sinogram: grey = p >> ssh
        logic [2:0]         vsh;        // sinogram row = view >> vsh
        logic [15:0]        w;          // window width (HU, for the text)
        logic signed [15:0] l;          // window level (HU, for the text)
    } cfg_t;
    localparam cfg_t CFG_DEF = '{filt: 2'd0, g: 16'd9038, o: -16'sd535, ssh: 4'd7, vsh: 3'd0, w: 16'd400, l: 16'sd40};
    // a view's header as ct_udp hands it to ct_in
    typedef struct packed {
        logic [7:0]         flags;
        logic [15:0]        view;
        logic [15:0]        scan;
        logic signed [31:0] cs;         // cos th, Q.20
        logic signed [31:0] sn;         // sin th, Q.20
        logic [31:0]        ip;         // the sender (the scan's done reply goes to the last view's)
        logic [15:0]        port;
    } vhdr_t;
    // a pair of views between the stages
    typedef struct packed {
        logic               two;        // two views (else view b is empty)
        logic               first;      // the scan's first pair: write the accumulator, don't add
        logic               last;       // the scan's last pair: done after it
        logic [1:0]         filt;       // the ramp window in force when the pair closed
        logic signed [31:0] csa, sna, csb, snb;
        logic [15:0]        scan;
        logic [31:0]        ip;
        logic [15:0]        port;
        logic [31:0]        t0;         // when the scan's first view came (the clock counter)
    } pair_t;
endpackage
