// Views in: each view's 256 photon counts (from ct_udp, big-endian 16-bit) become line integrals
// p = L(air) - L(count) (ct_model.log2c / line_integrals) in the pair buffer, and its sinogram row
// on the screen; an air view becomes the detectors' L(air). Two views make a pair, which goes on to
// ct_filt (ct_model.Board.feed: the rules for first, last and lone views).
//
// The pair buffer has two banks (a pair each; view a in the real RAM, view b in the imaginary one).
// A view header waits (go low, so ct_udp holds the stack) until it has a slot: the open bank's
// second half, or the next bank once ct_filt has freed it.
//
// Sample pipeline (a sample every second byte at most):
//   s0  count I -> leading one e, the 12 bits below it m
//   s1  LT[m] (ROM) and L(air)[d] (RAM) read
//   s2  L = 4096 e + LT[m], p = L(air) - L
//   s3  writes: the pair buffer or L(air); the sinogram cell
module ct_in import ct_pkg::*; #(
    parameter int VB = 512               // data bytes a view (fewer only in the formal harness)
) (
    input  logic          clk,
    input  logic          rst_n,
    input  logic [31:0]   now,
    /* verilator lint_off UNUSEDSIGNAL */
    input  cfg_t          cfg,           // (ssh, vsh, and filt: a pair keeps the window in force when it closes)
    /* verilator lint_on UNUSEDSIGNAL */
    // from ct_udp
    input  logic          hdr_v,         // a view's header waits (held until go)
    input  vhdr_t         hdr,
    output logic          go,            // (a pulse) take its 512 data bytes
    input  logic          vin_valid,
    input  logic [7:0]    vin_data,
    // the pair buffer's write port
    output logic          pb_we_re,
    output logic          pb_we_im,
    output logic [8:0]    pb_wa,         // {bank, detector}
    output logic [17:0]   pb_wd,
    // banks to ct_filt
    output logic [1:0]    full,
    output pair_t         meta [2],
    input  logic          free_v,        // ct_filt has read bank free_b
    input  logic          free_b,
    // the sinogram's write port
    output logic          sg_we,
    output logic [15:0]   sg_wa,         // {row, detector}
    output logic [3:0]    sg_wd,
    // counters
    output logic [31:0]   n_views,
    output logic [31:0]   n_air,
    output logic [31:0]   n_lost,
    output logic          idle
);
`include "ct_tables.svh"
    typedef enum logic [1:0] {S_IDLE, S_WAIT, S_DATA, S_END} st_t;
    st_t         st;
    vhdr_t       h;
    logic        air, slotb, wb, half;
    logic [9:0]  nb;
    logic [7:0]  hib;
    logic [2:0]  drain;
    logic        exp_v;
    logic [15:0] exp_view;
    logic [31:0] t_first;
    logic        sc_v, hfirst;          // a scan number seen; the waiting view starts a scan
    logic [15:0] sc_cur;                // the scan number of the last view
    assign idle = st == S_IDLE;

    // ---- the sample pipeline -------------------------------------------------------------------------
    logic        v0, v1, v2, v3;
    logic [7:0]  d0, d1, d2, d3;
    logic [15:0] i0;
    logic [3:0]  e1, e2;
    logic [11:0] m1;
    logic [11:0] lt2;
    logic [15:0] li0_rd, l3;
    logic signed [16:0] p3;
    logic        li0_we;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0; end
        else begin v1 <= v0; v2 <= v1; v3 <= v2; end
    end
    // s0 -> s1
    always_ff @(posedge clk) begin
        automatic logic [3:0]  e = 4'd0;
        /* verilator lint_off UNUSEDSIGNAL */
        automatic logic [15:0] n;
        /* verilator lint_on UNUSEDSIGNAL */
        for (int b = 1; b < 16; b++) if (i0[b]) e = 4'(b);
        n = i0 << (4'd15 - e);
        e1 <= e;
        m1 <= n[14:3];
        d1 <= d0;
        // s1 -> s2
        lt2 <= ct_lt(m1);
        e2 <= e1;
        d2 <= d1;
        // s2 -> s3
        l3 <= {e2, lt2};
        p3 <= $signed({1'b0, li0_rd}) - $signed({1'b0, e2, lt2});
        d3 <= d2;
    end
    assign li0_we = v3 && air;
    ct_ram_sdp #(.AW (8), .DW (16), .INIT (1'b1)) u_li0 (     // (0 until an air view: p = -L(count))
        .clk, .we (li0_we), .wa (d3), .wd (l3), .ra (d1), .rd (li0_rd)
    );
    // s3: the writes
    logic [15:0] row;
    logic signed [16:0] ps;
    logic [7:0]  g8;
    logic [3:0]  bay;
    logic [4:0]  g4;
    always_comb begin
        row = h.view >> cfg.vsh;
        ps  = p3 >>> cfg.ssh;
        g8  = (ps < 0) ? 8'd0 : (ps > 17'sd255) ? 8'd255 : 8'(ps);
        bay = ct_bayer(row[1:0], d3[1:0]);
        g4  = 5'((9'(g8) + 9'(bay)) >> 4);
    end
    assign pb_we_re = v3 && !air && !slotb;
    assign pb_we_im = v3 && !air && slotb;
    assign pb_wa    = {wb, d3};
    assign pb_wd    = 18'(p3);
    assign sg_we    = v3 && !air && row < 16'd256;
    assign sg_wa    = {row[7:0], d3};
    assign sg_wd    = (g4 > 5'd15) ? 4'd15 : g4[3:0];

    // ---- views and pairs ------------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; h <= '0; air <= 1'b0; slotb <= 1'b0; wb <= 1'b0; half <= 1'b0; nb <= '0; hib <= '0;
            drain <= '0; exp_v <= 1'b0; exp_view <= '0; t_first <= '0; go <= 1'b0; full <= '0;
            sc_v <= 1'b0; hfirst <= 1'b0; sc_cur <= '0;
            meta[0] <= '0; meta[1] <= '0; v0 <= 1'b0; d0 <= '0; i0 <= '0;
            n_views <= '0; n_air <= '0; n_lost <= '0;
        end else begin
            go <= 1'b0;
            v0 <= 1'b0;
            if (free_v) full[free_b] <= 1'b0;
            case (st)
                S_IDLE: if (hdr_v && !go) begin
                    h <= hdr;
                    nb <= '0;
                    if (hdr.flags[2]) begin
                        air <= 1'b1; go <= 1'b1; st <= S_DATA;
                    end else begin
                        // a view starts a scan with the first flag, or when its scan number isn't
                        // the last view's (the scan's first view was lost on the way)
                        automatic logic nf = hdr.flags[0] || (sc_v && hdr.scan != sc_cur);
                        air <= 1'b0;
                        sc_v <= 1'b1; sc_cur <= hdr.scan; hfirst <= nf;
                        n_views <= n_views + 1'b1;
                        if (exp_v && !nf && hdr.view != exp_view)
                            n_lost <= n_lost + 32'(16'(hdr.view - exp_view));
                        exp_v <= 1'b1;
                        exp_view <= hdr.view + 1'b1;
                        if (nf) t_first <= now;
                        if (half && nf) begin      // close the lone view first
                            full[wb] <= 1'b1;
                            meta[wb].two <= 1'b0;
                            meta[wb].last <= 1'b0;
                            meta[wb].filt <= cfg.filt;
                            wb <= !wb;
                            half <= 1'b0;
                            st <= S_WAIT;
                        end else if (half) begin
                            slotb <= 1'b1;
                            meta[wb].csb <= hdr.cs;
                            meta[wb].snb <= hdr.sn;
                            go <= 1'b1;
                            st <= S_DATA;
                        end else st <= S_WAIT;
                    end
                end
                S_WAIT: if (!full[wb] || (free_v && free_b == wb)) begin
                    slotb <= 1'b0;
                    meta[wb] <= '{two: 1'b0, first: hfirst, last: 1'b0, filt: 2'd0, csa: h.cs, sna: h.sn,
                                  csb: '0, snb: '0, scan: h.scan, ip: h.ip, port: h.port,
                                  t0: t_first};
                    go <= 1'b1;
                    st <= S_DATA;
                end
                S_DATA: if (vin_valid) begin
                    if (!nb[0]) hib <= vin_data;
                    else begin
                        v0 <= 1'b1; i0 <= {hib, vin_data}; d0 <= nb[8:1];
                    end
                    nb <= nb + 1'b1;
                    if (nb == 10'(VB - 1)) begin st <= S_END; drain <= '0; end
                end
                default: begin                                  // S_END: the last sample written
                    drain <= drain + 1'b1;
                    if (drain == 3'd4) begin
                        st <= S_IDLE;
                        if (air) n_air <= n_air + 1'b1;
                        else if (slotb || h.flags[1]) begin
                            full[wb] <= 1'b1;
                            meta[wb].two <= slotb;
                            meta[wb].last <= h.flags[1];
                            meta[wb].filt <= cfg.filt;
                            meta[wb].scan <= h.scan;
                            meta[wb].ip <= h.ip;
                            meta[wb].port <= h.port;
                            wb <= !wb;
                            half <= 1'b0;
                        end else half <= 1'b1;
                    end
                end
            endcase
        end
    end
endmodule
