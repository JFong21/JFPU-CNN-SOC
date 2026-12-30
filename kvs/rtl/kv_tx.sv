// Response side of the key-value store: two 8 KB buffer halves. kv_cmd writes one request's
// whole answer into a half and commits it; this block then sends it as memcached UDP frames:
// pieces of at most 1400 bytes, each behind an 8-byte header {request ID, sequence number,
// total datagrams, 0}, to the address and port the request came from.
//
// Stack contract: s_* stay steady while s_tvalid is up. A datagram only starts when the stack has
// no received frames waiting (rx_pend: an app's datagram goes before received ones) and nothing
// is going out on the wire (tx_wire): the stack would build our frame and then wait in SEND until
// the wire is free, serving no received frame meanwhile, and at line rate its two receive slots
// fill in 70 clocks while a 1400-byte answer takes 5,800 on the wire.
module kv_tx #(
    parameter int PIECE = kv_pkg::MAX_DGRAM      // payload bytes a datagram (smaller in a formal cover)
)(
    input  logic                   clk,
    input  logic                   rst_n,
    // from kv_cmd
    output logic                   rs_free,
    input  logic                   rs_we,
    input  logic [13:0]            rs_waddr,
    input  logic [7:0]             rs_wdata,
    input  logic                   rs_commit,
    input  logic [13:0]            rs_len,
    input  logic [15:0]            rs_id,
    input  logic [31:0]            rs_dip,
    input  logic [15:0]            rs_dport,
    // to the stack
    output logic                   s_tvalid,
    input  logic                   s_tready,
    output logic [7:0]             s_tdata,
    output logic                   s_tlast,
    output net_pkg::udp_tx_meta_t  s_tuser,
    input  logic                   rx_pend,
    input  logic                   tx_wire,
    output logic                   ev_sent      // one clock per datagram sent
);
    import kv_pkg::*;
    logic [7:0]  ram [16384];
    logic [7:0]  q;
    logic        wh, sh;                       // half to write next / to send next
    logic [1:0]  full;
    logic [13:0] len   [2];
    logic [15:0] rid   [2];
    logic [31:0] dip   [2];
    logic [15:0] dport [2];
    logic [2:0]  ntot  [2];

    function automatic logic [2:0] npieces(input logic [13:0] l);
        logic [2:0] n;
        n = 3'd0;
        for (int i = 0; i < 7; i++) if (l > 14'(i * PIECE)) n = n + 3'd1;
        return n;
    endfunction

    logic        sending;
    logic [2:0]  seq;
    logic [13:0] off;                          // this piece's first byte in the half
    logic [10:0] b;                            // byte of the datagram (0..7 = header)
    logic [10:0] plen;                         // this piece's payload bytes
    logic        beat;
    logic [10:0] bn;
    logic [13:0] rlen;
    assign rlen  = len[sh] - off;
    assign beat  = s_tvalid && s_tready;
    assign bn    = beat ? b + 11'd1 : b;

    always_ff @(posedge clk) begin
        if (rs_we) ram[rs_waddr] <= rs_wdata;
        q <= ram[{sh, 13'(off + 14'(bn) - 14'd8)}];
    end

    assign rs_free  = !full[wh];
    assign s_tvalid = sending;
    assign s_tlast  = b == plen + 11'd7;
    assign s_tuser  = '{dip: dip[sh], dport: dport[sh], sport: PORT};
    always_comb begin
        case (b)
            11'd0:   s_tdata = rid[sh][15:8];
            11'd1:   s_tdata = rid[sh][7:0];
            11'd2:   s_tdata = 8'd0;
            11'd3:   s_tdata = {5'd0, seq};
            11'd4:   s_tdata = 8'd0;
            11'd5:   s_tdata = {5'd0, ntot[sh]};
            11'd6:   s_tdata = 8'd0;
            11'd7:   s_tdata = 8'd0;
            default: s_tdata = q;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wh <= 1'b0; sh <= 1'b0; full <= '0; sending <= 1'b0; seq <= '0; off <= '0;
            b <= '0; plen <= '0; ev_sent <= 1'b0;
            for (int i = 0; i < 2; i++) begin
                len[i] <= '0; rid[i] <= '0; dip[i] <= '0; dport[i] <= '0; ntot[i] <= '0;
            end
        end else begin
            ev_sent <= 1'b0;
            if (rs_commit) begin
                full[wh] <= 1'b1; len[wh] <= rs_len; rid[wh] <= rs_id;
                dip[wh] <= rs_dip; dport[wh] <= rs_dport; ntot[wh] <= npieces(rs_len);
                wh <= !wh;
            end
            if (!sending) begin
                if (full[sh] && !rx_pend && !tx_wire) begin
                    sending <= 1'b1; b <= '0;
                    plen <= rlen > 14'(PIECE) ? 11'(PIECE) : 11'(rlen);
                end
            end else if (beat) begin
                b <= b + 1'b1;
                if (s_tlast) begin
                    sending <= 1'b0;
                    ev_sent <= 1'b1;
                    if (seq + 3'd1 == ntot[sh]) begin
                        full[sh] <= 1'b0; sh <= !sh; seq <= '0; off <= '0;
                    end else begin
                        seq <= seq + 1'b1; off <= off + 14'(PIECE);
                    end
                end
            end
        end
    end
endmodule
