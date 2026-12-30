// Shared definitions of the hardware network threat detector (ids/). The reference model
// ids/model/ids_model.py is the spec; docs/learn/79-network-threat-detector.md walks through it.
package ids_pkg;
    localparam logic [15:0] CTL_PORT = 16'd9300;   // control: rule writes, commit, counters
    localparam int NRULE   = 256;                  // rule slots
    localparam int NSTAT   = 16;
    localparam int MAX_REC = 32;                   // alert records per datagram
    // counters (ids_model.py S_*), all 32 bits, wrapping
    localparam int S_FRAMES = 0, S_RING_DROP = 1, S_INSPECTED = 2, S_BYTES = 3, S_ALERTS = 4,
                   S_LOST = 5, S_SKIPPED = 6, S_FRAG = 7, S_MALFORMED = 8, S_GAPS = 9,
                   S_TRIMMED = 10, S_FLOWS = 11, S_EVICT = 12, S_DGRAMS = 13, S_GEN = 14,
                   S_BAD_FCS = 15;
    // regions of the rule image, address [19:16]
    localparam logic [3:0] REG_B = 4'd0, REG_MASK = 4'd1, REG_POS = 4'd2, REG_RULE = 4'd3;
    localparam logic [7:0] K_RULE = 8'd0, K_GAP = 8'd1, K_FRAG = 8'd2;

    // one alert, 24 bytes on the wire in this order (MSB first)
    typedef struct packed {
        logic [7:0]  kind;
        logic [7:0]  proto;
        logic [15:0] rid;
        logic [31:0] sip;
        logic [31:0] dip;
        logic [15:0] sport;
        logic [15:0] dport;
        logic [31:0] off;    // stream offset of the byte the rule matched on (gap: of the next
                             // byte, 0 for a restarted stream; frag: 0)
        logic [31:0] fno;    // frame number: sniffed frames since reset
    } alert_t;

    // the packet the matcher is working on
    typedef struct packed {
        logic [31:0] sip;
        logic [31:0] dip;
        logic [15:0] sport;
        logic [15:0] dport;
        logic [7:0]  proto;
        logic [31:0] fno;
    } pkt_t;

    // the flow table's entry beside the match state (the valid bits are flip-flops)
    typedef struct packed {
        logic [31:0] sip;
        logic [31:0] dip;
        logic [15:0] sport;
        logic [15:0] dport;
        logic [31:0] nxt;    // sequence number of the next byte expected
        logic [31:0] base;   // sequence number of stream offset 0
        logic        anch;   // the stream started at a SYN we saw: ^ rules can match
        logic        closed; // a FIN or RST was seen: the state stays, the way goes first
        logic [31:0] last;   // frame number of the last segment (least recently used goes first)
    } flow_t;

    function automatic logic [31:0] flow_hash32(input logic [31:0] sip, input logic [31:0] dip,
                                                input logic [15:0] sport, input logic [15:0] dport);
        logic [31:0] x;
        x = sip ^ {dip[18:0], dip[31:19]} ^ {sport, dport};
        x = x ^ (x >> 16);
        x = x ^ (x >> 8);
        return x;
    endfunction
endpackage
