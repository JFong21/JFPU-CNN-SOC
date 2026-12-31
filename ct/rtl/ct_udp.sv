// The CT scanner's network side on netstack's UDP app interface (ct/README.md "Protocol").
//
// Views: datagrams to port 28900, 528 bytes: 'C' 'T' flags 0, view (16 bits, big-endian), scan
// (16), cos and sin of the angle (32-bit signed, Q.20), then the 256 detectors' photon counts,
// 16-bit big-endian. Flags: 1 the scan's first view, 2 its last, 4 an air (calibration) view.
// Another length or magic is dropped (bad). The header goes to ct_in, which says when it has room
// (go); until then m_tready is low (the stack keeps the datagram, and drops what comes when both
// its buffers are full); n_wait counts those clocks.
// Control: port 28901. 'Q': answered with 'C' 'T' 'S' and 16 32-bit counters (ct_model.STATS).
// 'C' + 12 bytes: a new configuration (ct_model.cfg_bytes), answered the same way. 'I' r n: the
// accumulator rows r .. r + n - 1 (n = 0: 256) back, a datagram a row: 'C' 'T' 'I' 0 row(16) and
// the row's 256 27-bit values as 32-bit big-endian (ct_model.parse_row).
// After a scan's last view: 'C' 'T' 'D' 0 scan(16) views(16) clocks(32) to whoever sent that view
// (from port 28900). If it hasn't started out when the next scan is done, it's dropped (counted).
// A reply waits until no received frame waits in the stack and the last one has gone out (the
// stack takes nothing in while a reply is going out: ldpc/rtl/ld_udp.sv, wifi/'s gotcha). An image
// row asks ct_bp for its read port only then, so a held view can't wait on it.
module ct_udp import ct_pkg::*; #(
    parameter logic [15:0] PORT  = 16'd28900,
    parameter logic [15:0] CPORT = 16'd28901
)(
    input  logic                  clk,
    input  logic                  rst_n,
    input  logic                  m_tvalid,
    output logic                  m_tready,
    input  logic [7:0]            m_tdata,
    input  logic                  m_tlast,
    input  net_pkg::udp_rx_meta_t m_tuser,
    input  logic                  rx_pend,
    output logic                  s_tvalid,
    input  logic                  s_tready,
    output logic [7:0]            s_tdata,
    output logic                  s_tlast,
    output net_pkg::udp_tx_meta_t s_tuser,
    // to ct_in
    output logic                  hdr_v,
    output vhdr_t                 hdr,
    input  logic                  go,
    output logic                  vin_valid,
    output logic [7:0]            vin_data,
    output cfg_t                  cfg,
    // reading the image back (ct_bp)
    output logic                  rb_req,
    input  logic                  rb_gnt,
    output logic [15:0]           rb_addr,
    input  logic signed [WA-1:0]  rb_data,      // two clocks after rb_addr
    // a scan done
    input  logic                  done_v,
    input  logic [15:0]           done_scan,
    input  logic [15:0]           done_k,
    input  logic [31:0]           done_cyc,
    input  logic [31:0]           done_ip,
    input  logic [15:0]           done_port,
    // counters
    input  logic [31:0]           stv [16],
    output logic [31:0]           n_dgram,
    output logic [31:0]           n_bad,
    output logic [31:0]           n_wait,
    output logic [31:0]           n_rep,
    output logic [31:0]           n_skip,
    output logic [31:0]           n_rows
);
    localparam logic [10:0] VLEN = 11'd528;
    typedef enum logic [2:0] {R_FIRST, R_HDR, R_WAIT, R_DATA, R_SKIP} rst_t;
    rst_t        rs;
    logic [3:0]  hi;
    logic [7:0]  hb [15];
    logic        rc, ri, c_apply, i_apply;
    logic [3:0]  ci;
    logic [7:0]  cb [12];
    logic [31:0] cip;
    logic [15:0] cport;
    logic        q_req;
    logic        may_go;
    // image rows asked for
    logic        i_req;
    logic [7:0]  i_row;
    logic [8:0]  i_left;
    logic [31:0] iip;
    logic [15:0] iport;
    assign m_tready = rs != R_WAIT;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= R_FIRST; hi <= '0; rc <= 1'b0; ri <= 1'b0; ci <= '0; c_apply <= 1'b0; i_apply <= 1'b0;
            for (int k = 0; k < 15; k++) hb[k] <= '0;
            for (int k = 0; k < 12; k++) cb[k] <= '0;
            cip <= '0; cport <= '0; q_req <= 1'b0; hdr_v <= 1'b0; hdr <= '0;
            n_dgram <= '0; n_bad <= '0; n_wait <= '0;
            vin_valid <= 1'b0; vin_data <= '0;
            cfg <= CFG_DEF;
            i_req <= 1'b0; i_row <= '0; i_left <= '0; iip <= '0; iport <= '0;
        end else begin
            vin_valid <= 1'b0; c_apply <= 1'b0; i_apply <= 1'b0;
            if (tx_take_q) q_req <= 1'b0;
            if (row_sent) begin
                i_row <= i_row + 1'b1;
                i_left <= i_left - 1'b1;
                if (i_left == 9'd1) i_req <= 1'b0;
            end
            if (c_apply) begin
                cfg <= '{filt: cb[0][1:0], g: {cb[1], cb[2]}, o: {cb[3], cb[4]}, ssh: cb[5][3:0],
                         vsh: cb[6][2:0], w: {cb[7], cb[8]}, l: {cb[9], cb[10]}};
                q_req <= 1'b1;
            end
            if (i_apply) begin
                i_req <= 1'b1; i_row <= cb[0]; i_left <= (cb[1] == 8'd0) ? 9'd256 : {1'b0, cb[1]};
                iip <= cip; iport <= cport;
            end
            if (m_tvalid && !m_tready) n_wait <= n_wait + 1'b1;
            if (rs == R_WAIT && go) begin hdr_v <= 1'b0; rs <= R_DATA; end
            if (m_tvalid && m_tready) begin
                case (rs)
                    R_FIRST: begin
                        rc <= 1'b0; ri <= 1'b0; ci <= '0;
                        if (m_tuser.dport == PORT) begin
                            hb[0] <= m_tdata; hi <= 4'd1;
                            if (m_tuser.len == VLEN) rs <= R_HDR;
                            else begin rs <= R_SKIP; n_bad <= n_bad + 1'b1; end
                        end else begin
                            if (m_tuser.dport == CPORT && m_tdata == "Q") begin
                                q_req <= 1'b1; cip <= m_tuser.sip; cport <= m_tuser.sport;
                            end
                            if (m_tuser.dport == CPORT && m_tdata == "C" && m_tuser.len >= 11'd13) begin
                                rc <= 1'b1; cip <= m_tuser.sip; cport <= m_tuser.sport;
                            end
                            if (m_tuser.dport == CPORT && m_tdata == "I" && m_tuser.len >= 11'd3 && !i_req) begin
                                ri <= 1'b1; cip <= m_tuser.sip; cport <= m_tuser.sport;
                            end
                            rs <= R_SKIP;
                        end
                    end
                    R_HDR: begin
                        if (hi != 4'd15) hb[hi] <= m_tdata;
                        hi <= hi + 1'b1;
                        if (hi == 4'd15) begin
                            if (hb[0] != "C" || hb[1] != "T") begin
                                rs <= R_SKIP; n_bad <= n_bad + 1'b1;
                            end else begin
                                rs <= R_WAIT; n_dgram <= n_dgram + 1'b1;
                                hdr_v <= 1'b1;
                                hdr <= '{flags: hb[2], view: {hb[4], hb[5]}, scan: {hb[6], hb[7]},
                                         cs: {hb[8], hb[9], hb[10], hb[11]}, sn: {hb[12], hb[13], hb[14], m_tdata},
                                         ip: m_tuser.sip, port: m_tuser.sport};
                            end
                        end
                    end
                    R_DATA: begin
                        vin_valid <= 1'b1; vin_data <= m_tdata;
                    end
                    default: if ((rc && ci != 4'd12) || (ri && ci != 4'd2)) begin     // R_SKIP
                        cb[ci] <= m_tdata; ci <= ci + 1'b1;
                    end
                endcase
                if (m_tlast) begin
                    rs <= R_FIRST;
                    c_apply <= rc;               // (its bytes are all in cb a clock later)
                    i_apply <= ri;
                end
            end
        end
    end

    // ---- replies ------------------------------------------------------------------------------------
    typedef enum logic [2:0] {T_IDLE, T_STAT, T_DONE, T_IREQ, T_IROW} tst_t;
    tst_t        tx_st;
    logic        d_req, tx_take_q, row_sent;
    logic [15:0] p_scan, p_k, a_scan, a_k;
    logic [31:0] p_cyc, a_cyc, p_ip;
    logic [15:0] p_port;
    logic [10:0] bi;
    logic [31:0] px;
    logic [7:0]  rx;                     // the next pixel to fetch
    logic        fire;
    logic [12:0] hold;
    assign fire    = s_tvalid && s_tready;
    assign may_go  = !rx_pend && hold == '0;
    assign rb_addr = {i_row, rx};
    localparam int NB = 3 + 16 * 4;          // 67 bytes
    localparam int NI_B = 6 + 4 * 256;       // 1030
    always_comb begin
        automatic logic [6:0]  o = 7'(bi) - 7'd3;
        automatic logic [31:0] v = stv[4'(o >> 2)];
        s_tdata = 8'd0;
        s_tlast = 1'b0;
        case (tx_st)
            T_STAT: begin
                case (bi)
                    11'd0:   s_tdata = "C";
                    11'd1:   s_tdata = "T";
                    11'd2:   s_tdata = "S";
                    default: s_tdata = v[8 * (3 - int'(o[1:0])) +: 8];
                endcase
                s_tlast = bi == 11'(NB - 1);
            end
            T_DONE: begin
                case (bi[3:0])
                    4'd0:  s_tdata = "C";
                    4'd1:  s_tdata = "T";
                    4'd2:  s_tdata = "D";
                    4'd3:  s_tdata = 8'd0;
                    4'd4:  s_tdata = a_scan[15:8];
                    4'd5:  s_tdata = a_scan[7:0];
                    4'd6:  s_tdata = a_k[15:8];
                    4'd7:  s_tdata = a_k[7:0];
                    4'd8:  s_tdata = a_cyc[31:24];
                    4'd9:  s_tdata = a_cyc[23:16];
                    4'd10: s_tdata = a_cyc[15:8];
                    default: s_tdata = a_cyc[7:0];
                endcase
                s_tlast = bi[3:0] == 4'd11;
            end
            default: begin                   // T_IROW
                case (bi)
                    11'd0:   s_tdata = "C";
                    11'd1:   s_tdata = "T";
                    11'd2:   s_tdata = "I";
                    11'd3:   s_tdata = 8'd0;
                    11'd4:   s_tdata = 8'd0;
                    11'd5:   s_tdata = i_row;
                    default: s_tdata = px[8 * (3 - int'(bi[1:0] - 2'd2)) +: 8];
                endcase
                s_tlast = bi == 11'(NI_B - 1);
            end
        endcase
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_st <= T_IDLE; s_tvalid <= 1'b0; s_tuser <= '0; bi <= '0; hold <= '0; px <= '0; rx <= '0;
            d_req <= 1'b0; tx_take_q <= 1'b0; row_sent <= 1'b0; rb_req <= 1'b0;
            p_scan <= '0; p_k <= '0; p_cyc <= '0; p_ip <= '0; p_port <= '0; a_scan <= '0; a_k <= '0; a_cyc <= '0;
            n_rep <= '0; n_skip <= '0; n_rows <= '0;
        end else begin
            tx_take_q <= 1'b0; row_sent <= 1'b0;
            if (done_v) begin
                if (d_req) n_skip <= n_skip + 1'b1;
                d_req <= 1'b1; p_scan <= done_scan; p_k <= done_k; p_cyc <= done_cyc;
                p_ip <= done_ip; p_port <= done_port;
            end
            case (tx_st)
                T_IDLE: if (may_go) begin
                    if (d_req && !done_v) begin
                        d_req <= 1'b0; n_rep <= n_rep + 1'b1;
                        a_scan <= p_scan; a_k <= p_k; a_cyc <= p_cyc;
                        tx_st <= T_DONE; s_tvalid <= 1'b1; bi <= '0; s_tuser <= '{p_ip, p_port, PORT};
                    end else if (q_req && !tx_take_q) begin
                        tx_take_q <= 1'b1;
                        tx_st <= T_STAT; s_tvalid <= 1'b1; bi <= '0; s_tuser <= '{cip, cport, CPORT};
                    end else if (i_req && !row_sent) begin
                        rb_req <= 1'b1; rx <= '0;
                        tx_st <= T_IREQ;
                    end
                end
                T_IREQ: if (rb_gnt) begin        // (pixel 0's read is out; it's back in 2 clocks)
                    tx_st <= T_IROW; s_tvalid <= 1'b1; bi <= '0; s_tuser <= '{iip, iport, CPORT};
                end
                T_STAT, T_DONE: if (fire) begin
                    bi <= bi + 1'b1;
                    if (s_tlast) begin s_tvalid <= 1'b0; tx_st <= T_IDLE; end
                end
                default: if (fire) begin            // T_IROW
                    bi <= bi + 1'b1;
                    if (bi == 11'd5 || (bi >= 11'd6 && bi[1:0] == 2'd1)) begin
                        px <= 32'(rb_data);           // the next pixel's bytes
                        rx <= rx + 1'b1;
                    end
                    if (s_tlast) begin
                        s_tvalid <= 1'b0; tx_st <= T_IDLE; rb_req <= 1'b0;
                        row_sent <= 1'b1; n_rows <= n_rows + 1'b1;
                    end
                end
            endcase
            // wire time of the frame that just went: (payload + 66) bytes, 4 clocks a byte
            if (fire && s_tlast)
                hold <= (tx_st == T_STAT) ? 13'((NB + 66) * 4) : (tx_st == T_DONE) ? 13'((12 + 66) * 4)
                                                                 : 13'((NI_B + 66) * 4);
            else if (hold != '0) hold <= hold - 1'b1;
        end
    end
endmodule
