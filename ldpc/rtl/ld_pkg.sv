// The LDPC decoder's constants and the per-lane arithmetic (ldpc/model/ld_model.py is the
// specification; its docstring explains every name here).
package ld_pkg;
    localparam int Z    = 81;          // lanes: the block size of 802.11n's n = 1944 codes
    localparam int NB   = 24;          // block columns
    localparam int LB   = 4;           // channel value bits as sent
    localparam int SH   = 1;           // channel value << SH = APP units
    localparam int AB   = 9;           // APP bits
    localparam int QB   = 8;           // Q bits
    localparam int RB   = 5;           // check message magnitude bits
    localparam int RM   = 31;          // largest check message magnitude
    localparam int OFF  = 1;           // the offset
    localparam int DMAX = 20;          // most blocks in a layer (rate 5/6)
    localparam int KBMAX = 20;         // most information blocks
    localparam int CW_BYTES = Z * NB / 2;   // 972 payload bytes: two values a byte

    // saturations
    function automatic logic signed [QB-1:0] sat_q(input logic signed [AB:0] v);
        logic signed [QB-1:0] r;
        if (v > (AB+1)'((1 << (QB - 1)) - 1)) r = QB'((1 << (QB - 1)) - 1);
        else if (v < -(AB+1)'((1 << (QB - 1)) - 1)) r = -QB'((1 << (QB - 1)) - 1);
        else r = QB'(v);
        return r;
    endfunction
    function automatic logic signed [AB-1:0] sat_a(input logic signed [QB:0] v);
        // (|Q| <= 127 and |R| <= 31: the sum always fits AB = 9 bits, nothing to clip)
        return AB'(v);
    endfunction
    // |Q| capped at RM
    function automatic logic [RB-1:0] magcap(input logic signed [QB-1:0] q);
        logic [QB-1:0] a;
        a = q[QB-1] ? QB'(-q) : QB'(q);
        return (a > QB'(RM)) ? RB'(RM) : RB'(a);
    endfunction
    function automatic logic [RB-1:0] offs(input logic [RB-1:0] m);
        return (m > RB'(OFF)) ? m - RB'(OFF) : '0;
    endfunction
endpackage
