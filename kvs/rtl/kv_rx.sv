// Request side of the key-value store: takes every UDP datagram the stack hands over (m_*,
// never waiting: the stack contract), keeps those to port 11211 that carry a memcached UDP frame
// header for a single-datagram request (byte 4..5 = total datagrams = 1, the only kind memcached
// itself accepts), and stores them in one of NSLOT 2 KB slots for kv_cmd, so a client can have a
// few requests on their way at once (the engine is slower than the wire for small requests: a get
// takes a few hundred clocks, a minimum-size frame 34). With every slot full a datagram is dropped
// and counted (stats rx_dropped), as a busy memcached's socket buffer would.
//
// The slots are filled and given back in order: kv_cmd works on slot `cur` (rq_full) and pulses
// rq_done when it is finished with it.
module kv_rx #(
    parameter int NSLOT = 8                   // a power of 2
)(
    input  logic                   clk,
    input  logic                   rst_n,
    input  logic                   m_tvalid,
    output logic                   m_tready,
    input  logic [7:0]             m_tdata,
    input  logic                   m_tlast,
    input  net_pkg::udp_rx_meta_t  m_tuser,
    // to kv_cmd: the current request
    output logic                   rq_full,
    output logic [10:0]            rq_len,      // payload after the 8-byte frame header
    output logic [15:0]            rq_id,       // the frame's request ID (the answer carries it)
    output logic [31:0]            rq_sip,
    output logic [15:0]            rq_sport,
    input  logic                   rq_done,
    input  logic [10:0]            rq_raddr,    // payload byte (after the header)
    output logic [7:0]             rq_rdata,    // ... of the clock before
    output logic                   ev_drop
);
    import kv_pkg::*;
    localparam int SB = $clog2(NSLOT);
    logic [7:0]  ram [NSLOT * 2048];
    logic [SB-1:0] wslot, cur;                // slot being written / being worked on
    logic [NSLOT-1:0] full;
    logic [10:0] cnt;                         // bytes of this datagram so far
    logic        keep;                        // this datagram goes in (decided at its first byte)
    logic        hdr_ok;
    logic [10:0] len   [NSLOT];
    logic [15:0] rid   [NSLOT];
    logic [31:0] sip   [NSLOT];
    logic [15:0] sport [NSLOT];

    assign m_tready = 1'b1;
    logic beat, wr;
    assign beat = m_tvalid;
    // the first byte decides: right port and a free slot
    logic take_now;
    assign take_now = cnt == 0 ? (m_tuser.dport == PORT && !full[wslot]) : keep;
    assign wr = beat && take_now && cnt < 11'd2047;

    always_ff @(posedge clk) begin
        if (wr) ram[{wslot, cnt}] <= m_tdata;
        rq_rdata <= ram[{cur, rq_raddr + 11'd8}];
    end

    assign rq_full  = full[cur];
    assign rq_len   = len[cur];
    assign rq_id    = rid[cur];
    assign rq_sip   = sip[cur];
    assign rq_sport = sport[cur];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wslot <= 1'b0; cur <= 1'b0; full <= '0; cnt <= '0; keep <= 1'b0; hdr_ok <= 1'b1;
            ev_drop <= 1'b0;
            for (int i = 0; i < NSLOT; i++) begin len[i] <= '0; rid[i] <= '0; sip[i] <= '0; sport[i] <= '0; end
        end else begin
            ev_drop <= 1'b0;
            if (rq_done) begin full[cur] <= 1'b0; cur <= cur + 1'b1; end
            if (beat) begin
                if (cnt == 0) begin
                    keep <= take_now;
                    hdr_ok <= 1'b1;
                    // (a full slot drops the datagram: counted once, at its first byte)
                    if (m_tuser.dport == PORT && full[wslot]) ev_drop <= 1'b1;
                end
                if (take_now) begin
                    case (cnt)
                        11'd0: rid[wslot][15:8] <= m_tdata;
                        11'd1: rid[wslot][7:0]  <= m_tdata;
                        11'd4: if (m_tdata != 8'd0) hdr_ok <= 1'b0;
                        11'd5: if (m_tdata != 8'd1) hdr_ok <= 1'b0;
                        default: ;
                    endcase
                end
                cnt <= m_tlast ? '0 : (cnt == 11'h7FF ? cnt : cnt + 1'b1);
                if (m_tlast && take_now) begin
                    // the whole header there, and total = 1
                    if (cnt >= 11'd7 && hdr_ok) begin
                        full[wslot] <= 1'b1;
                        len[wslot]  <= cnt - 11'd7;
                        sip[wslot]  <= m_tuser.sip;
                        sport[wslot] <= m_tuser.sport;
                        wslot <= wslot + 1'b1;
                    end
                end
            end
        end
    end
endmodule
