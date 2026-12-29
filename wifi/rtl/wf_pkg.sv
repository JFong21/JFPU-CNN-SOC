// Constants and small helpers of the 802.11a/g receiver. The numbers come from
// wifi/model/wf_model.py (the bit-exact reference model) through wf_tables.svh.
package wf_pkg;
    `include "wf_tables.svh"

    localparam int SW = 32;                 // sample index width (absolute, wraps after 2^32)

    // |z| approximated as max(|re|, |im|) + min(|re|, |im|) / 2  (wf_model.mag)
    function automatic logic [24:0] mag_approx(input logic signed [23:0] re, input logic signed [23:0] im);
        logic [23:0] a, b;
        a = re[23] ? 24'(-re) : 24'(re);
        b = im[23] ? 24'(-im) : 24'(im);
        return (a > b) ? 25'(a) + 25'(b >> 1) : 25'(b) + 25'(a >> 1);
    endfunction

    // the rate field (R1..R4 as bits 0..3) -> {valid, Mbit/s, bits per subcarrier, puncturing}
    // puncturing: 0 = rate 1/2, 1 = 2/3, 2 = 3/4
    typedef struct packed {
        logic       ok;
        logic [5:0] mbps;
        logic [2:0] nbpsc;
        logic [1:0] punct;
        logic [7:0] ndbps;
    } rate_t;

    function automatic rate_t rate_info(input logic [3:0] code);
        case (code)
            4'b1011: return '{1'b1, 6'd6,  3'd1, 2'd0, 8'd24};
            4'b1111: return '{1'b1, 6'd9,  3'd1, 2'd2, 8'd36};
            4'b1010: return '{1'b1, 6'd12, 3'd2, 2'd0, 8'd48};
            4'b1110: return '{1'b1, 6'd18, 3'd2, 2'd2, 8'd72};
            4'b1001: return '{1'b1, 6'd24, 3'd4, 2'd0, 8'd96};
            4'b1101: return '{1'b1, 6'd36, 3'd4, 2'd2, 8'd144};
            4'b1000: return '{1'b1, 6'd48, 3'd6, 2'd1, 8'd192};
            4'b1100: return '{1'b1, 6'd54, 3'd6, 2'd2, 8'd216};
            default: return '0;
        endcase
    endfunction

    // report status (wf_model.ST_*)
    localparam logic [1:0] ST_OK = 2'd0, ST_FCS = 2'd1, ST_SIGNAL = 2'd2;
endpackage
