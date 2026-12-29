// The 802.11a/g receiver core: int8 I/Q samples in, decoded frames out, no CPU.
//   wf_front   packet detection, timing, CFO (writes every sample into the ring)
//   ring       1024 samples (one block RAM)
//   wf_engine  windows -> CFO removal -> FFT -> channel estimate -> equaliser -> soft bits
//   wf_dec     deinterleaver -> depuncturer -> Viterbi -> SIGNAL / descrambler -> CRC-32
// Frames come out as a report (rep_*) plus their PSDU in one of two 4 KB output buffers,
// held until the reader says it is done with them (rep_take after reading ob_*).
module wf_rx import wf_pkg::*; (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               in_valid,
    output logic               in_ready,
    input  logic signed [7:0]  in_i,
    input  logic signed [7:0]  in_q,
    // the oldest report not yet taken
    output logic               rep_valid,
    output logic [1:0]         rep_status,
    output logic [5:0]         rep_mbps,
    output logic [11:0]        rep_len,
    output logic [SW-1:0]      rep_npk,
    output logic signed [23:0] rep_cfo,
    output logic [23:0]        rep_signal,
    input  logic               rep_take,       // done with it (and its bytes)
    input  logic [11:0]        ob_raddr,       // its PSDU, byte ob_raddr (one clock later)
    output logic [7:0]         ob_rdata,
    // counters
    output logic [31:0]        n_samples,
    output logic [31:0]        n_det,
    output logic [31:0]        n_false,
    output logic               busy
);
    logic          ring_we;
    logic [9:0]    ring_waddr, ring_raddr;
    logic [15:0]   ring_wdata, ring_rdata;
    logic [SW-1:0] n_acc, pkt_npk, end_idx, eng_low;
    logic          pkt_valid, pkt_ready, end_valid, low_valid;
    logic signed [23:0] pkt_cfo;
    assign n_samples = n_acc;

    wf_front u_front (
        .clk, .rst_n, .in_valid, .in_ready, .in_i, .in_q, .ring_we, .ring_waddr, .ring_wdata, .n_acc,
        .pkt_valid, .pkt_ready, .pkt_npk, .pkt_cfo, .end_valid, .end_idx, .low_valid, .eng_low, .n_det, .n_false
    );

    (* ram_style = "block" *) logic [15:0] ring [RING];
    always_ff @(posedge clk) begin
        if (ring_we) ring[ring_waddr] <= ring_wdata;
        ring_rdata <= ring[ring_raddr];
    end

    logic          dec_ready, dec_start, sym_valid, sym_bank, bank_free, sig_done, sig_ok, eng_busy, dec_busy;
    logic [SW-1:0] dec_npk;
    logic signed [23:0] dec_cfo;
    logic [2:0]    sig_nbpsc;
    logic [15:0]   sig_nsym;
    logic [6:0]    soft_raddr;
    logic [35:0]   soft_rdata;
    wf_engine u_eng (
        .clk, .rst_n, .pkt_valid, .pkt_ready, .pkt_npk, .pkt_cfo, .end_valid, .end_idx, .low_valid, .eng_low,
        .n_acc, .ring_raddr, .ring_rdata, .dec_ready, .dec_start, .dec_npk, .dec_cfo, .sym_valid, .sym_bank,
        .bank_free, .sig_done, .sig_ok, .sig_nbpsc, .sig_nsym, .soft_raddr, .soft_rdata, .busy (eng_busy)
    );

    // output buffers: the decoder fills buffer wb, reports queue up (2 deep, one per buffer)
    logic          ob_we, d_rep, obuf_free;
    logic [11:0]   ob_waddr;
    logic [7:0]    ob_wdata;
    logic [1:0]    d_status;
    logic [5:0]    d_mbps;
    logic [11:0]   d_len;
    logic [SW-1:0] d_npk;
    logic signed [23:0] d_cfo;
    logic [23:0]   d_signal;
    wf_dec u_dec (
        .clk, .rst_n, .start (dec_start), .npk (dec_npk), .cfo (dec_cfo), .sym_valid, .soft_raddr, .soft_rdata,
        .bank_free, .sig_done, .sig_ok, .sig_nbpsc, .sig_nsym, .ob_we, .ob_addr (ob_waddr), .ob_data (ob_wdata),
        .rep_valid (d_rep), .rep_status (d_status), .rep_mbps (d_mbps), .rep_len (d_len), .rep_npk (d_npk),
        .rep_cfo (d_cfo), .rep_signal (d_signal), .obuf_free, .ready (dec_ready), .busy (dec_busy)
    );

    logic          wb, rbuf;                  // buffer being written, buffer of the oldest report
    logic [1:0]    nrep;
    typedef struct packed {
        logic [1:0] status; logic [5:0] mbps; logic [11:0] len; logic [SW-1:0] npk;
        logic signed [23:0] cfo; logic [23:0] signal;
    } rep_t;
    rep_t          rq [2];
    assign obuf_free = nrep != 2'd2;
    (* ram_style = "block" *) logic [7:0] obuf [8192];
    always_ff @(posedge clk) begin
        if (ob_we) obuf[{wb, ob_waddr}] <= ob_wdata;
        ob_rdata <= obuf[{rbuf, ob_raddr}];
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wb <= 1'b0; rbuf <= 1'b0; nrep <= '0;
        end else begin
            if (d_rep) wb <= !wb;
            if (rep_take && nrep != 0) rbuf <= !rbuf;
            nrep <= nrep + (d_rep ? 2'd1 : 2'd0) - ((rep_take && nrep != 0) ? 2'd1 : 2'd0);
        end
    end
    // the report queue's storage: no reset (inside the reset block it would need set/reset flops)
    always_ff @(posedge clk) if (d_rep) rq[wb] <= '{d_status, d_mbps, d_len, d_npk, d_cfo, d_signal};
    assign rep_valid  = nrep != 0;
    assign rep_status = rq[rbuf].status;
    assign rep_mbps   = rq[rbuf].mbps;
    assign rep_len    = rq[rbuf].len;
    assign rep_npk    = rq[rbuf].npk;
    assign rep_cfo    = rq[rbuf].cfo;
    assign rep_signal = rq[rbuf].signal;
    assign busy = eng_busy || dec_busy || nrep != 0;
endmodule
