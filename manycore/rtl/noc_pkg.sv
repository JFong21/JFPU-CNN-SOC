// The many-core chip's network-on-chip: flit format and port numbers (docs/learn/66).
//
// A packet is one or more flits. A flit is 33 bits: {last, data[31:0]}. The first flit of a
// packet is its header; the flit with last = 1 ends it (a header alone is a one-flit packet).
//
// Header word:
//   [31:28] dx   destination column      [27:24] dy   destination row
//   [23:20] sx   source column           [19:16] sy   source row
//   [15:8]  len  payload words that follow (the network ignores it; the NI fills it in)
//   [7:0]   tag  software's own
// Columns grow to the east, rows to the south: row 0 is the north edge.
//
// Links are valid/ready: a flit moves on a clock edge where both are high. Every ready in the
// network comes straight from a flop (an input buffer's "not full"), so no combinational path
// runs further than one router to the next.
package noc_pkg;
    localparam int FW = 33;              // flit width
    typedef logic [FW-1:0] flit_t;

    // router ports
    localparam int P_L = 0;              // local: the tile's network interface
    localparam int P_N = 1;              // north: row y-1
    localparam int P_E = 2;              // east:  column x+1
    localparam int P_S = 3;              // south: row y+1
    localparam int P_W = 4;              // west:  column x-1

    // dimension-order (XY) routing: first along the row to the right column, then along the
    // column to the right row, then out the local port. The output port a header going to
    // (dx, dy) takes at router (x, y)
    function automatic logic [2:0] xy_route(input logic [3:0] dx, input logic [3:0] dy,
                                            input logic [3:0] x, input logic [3:0] y);
        if (dx > x)      return 3'(P_E);
        else if (dx < x) return 3'(P_W);
        else if (dy > y) return 3'(P_S);
        else if (dy < y) return 3'(P_N);
        else             return 3'(P_L);
    endfunction
endpackage
