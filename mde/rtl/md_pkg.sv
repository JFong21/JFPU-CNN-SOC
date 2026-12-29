// Shared definitions of the hardware market data engine (mde/). The protocol is written out in
// mde/model/md_model.py (the reference model, which is the specification) and guide 69.
package md_pkg;
    localparam logic [15:0] FEED_PORT = 16'd26400;   // MoldUDP64 feed (and re-request answers)
    localparam logic [15:0] CTRL_PORT = 16'd26401;   // 'C' configure, 'Q' counters
    localparam logic [15:0] PUB_PORT  = 16'd26402;   // top-of-book updates go to this port
    localparam logic [31:0] FEED_GROUP = 32'hEF07_0701;   // 239.7.7.1
    localparam logic [31:0] PUB_GROUP  = 32'hEF07_0702;   // 239.7.7.2
    localparam int TICK      = 100;                  // one cent in ITCH price units (4 decimals)
    localparam int NSLOT_CFG = 8;                    // symbol entries in a 'C' datagram
    localparam int CFG_LEN   = 13 + 6 * NSLOT_CFG;   // 61 bytes
    localparam int CAP       = 40;                   // message bytes kept (the longest book type, 'F')
    localparam int NSTAT     = 35;                   // 32-bit counters in a 'q' reply

    // what the parser hands the book, one per applied book message
    typedef enum logic [1:0] {
        OP_ADD  = 2'd0,     // 'A', 'F': add an order (slot from the locate code)
        OP_RED  = 2'd1,     // 'E', 'C', 'X': take n shares off an order
        OP_DEL  = 2'd2,     // 'D': remove an order
        OP_REPL = 2'd3      // 'U': remove an order, add a new one with its slot and side
    } op_t;

    // the counters of a 'q' reply, in order (md_model.STATS)
    typedef enum int {
        S_PKTS = 0, S_APPLIED, S_DUP, S_GAPS, S_REQUESTS, S_BAD_SESSION, S_MALFORMED,
        S_OTHER_TYPE, S_OTHER_SYMBOL, S_REJECTED, S_TABLE_FULL, S_UNKNOWN_REF, S_PUBS,
        S_LAT_N, S_LAT_MIN, S_LAT_MAX, S_LAT_SUM, S_EXPECTED, S_EOS, S_HIST0
    } stat_t;

    // the XOR fold of the 64-bit order reference into HB bits: the order table's bucket
    function automatic logic [15:0] fold_hash(input logic [63:0] r, input int hb);
        logic [15:0] h;
        h = '0;
        for (int i = 0; i < 64; i += hb)
            for (int k = 0; k < hb; k++)
                if (i + k < 64) h[k] = h[k] ^ r[i + k];
        return h;
    endfunction
endpackage
