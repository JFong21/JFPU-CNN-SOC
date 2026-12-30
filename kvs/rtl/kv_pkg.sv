// Shared definitions of the hardware key-value store (kvs/). The memory layout, the slab
// classes and every rule are the reference model's (kvs/model/kv_model.py, its docstring).
package kv_pkg;
    localparam logic [15:0] PORT     = 16'd11211;
    localparam int          KEY_MAX  = 250;
    localparam int          HDR      = 32;           // item header bytes (two DDR2 words)
    localparam int          ITEM_MAX = 2048;
    localparam int          NCLS     = 11;
    localparam int          MAX_DGRAM = 1400;        // response payload per datagram
    localparam int          RESP_MAX  = 8192;        // response bytes per request (one buffer half)
    localparam int          RESP_SOFT = RESP_MAX - 64;
    localparam int          REALTIME_MAXDELTA = 60 * 60 * 24 * 30;

    // slab class c: slots of CLS_BYTES bytes = cls_words(c) DDR2 words
    function automatic logic [7:0] cls_words(input logic [3:0] c);
        case (c)
            4'd0: return 8'd4;   4'd1: return 8'd6;   4'd2: return 8'd8;   4'd3: return 8'd12;
            4'd4: return 8'd16;  4'd5: return 8'd24;  4'd6: return 8'd32;  4'd7: return 8'd48;
            4'd8: return 8'd64;  4'd9: return 8'd96;  default: return 8'd128;
        endcase
    endfunction
    // the smallest class an item of `size` bytes (<= ITEM_MAX) fits in
    function automatic logic [3:0] cls_of(input logic [11:0] size);
        if (size <= 12'd64)   return 4'd0;
        if (size <= 12'd96)   return 4'd1;
        if (size <= 12'd128)  return 4'd2;
        if (size <= 12'd192)  return 4'd3;
        if (size <= 12'd256)  return 4'd4;
        if (size <= 12'd384)  return 4'd5;
        if (size <= 12'd512)  return 4'd6;
        if (size <= 12'd768)  return 4'd7;
        if (size <= 12'd1024) return 4'd8;
        if (size <= 12'd1536) return 4'd9;
        return 4'd10;
    endfunction

    // kv_store's operations (kv_cmd asks for one at a time)
    typedef enum logic [3:0] {
        OP_LOOKUP  = 4'd0,     // find the key (kv_cmd's key buffer); expired/flushed: unlink, miss
        OP_ALLOC   = 4'd1,     // a slot for `size` bytes, passing over `protect` in a sweep
        OP_WRITE   = 4'd2,     // write the item at `addr`: header from the inputs, key+value from the build buffer
        OP_LINKHIT = 4'd3,     // the last lookup's entry -> `addr`; the old item dies
        OP_LINKNEW = 4'd4,     // a new key -> `addr`: a free entry, or the victim's
        OP_DEL     = 4'd5,     // the last lookup's item out of the index, dead
        OP_KILL    = 4'd6,     // the slot `addr` dead (it is in no entry)
        OP_SETEXP  = 4'd7,     // the last lookup's item gets exptime `exptime`
        OP_SETREF  = 4'd8,     // the last lookup's item gets ref (only written when it was clear)
        OP_RDVAL   = 4'd9      // stream the last lookup's value bytes
    } op_t;

    // counters (stats), in kv_model.COUNTERS order
    typedef enum logic [4:0] {
        C_CURR_ITEMS = 5'd0, C_TOTAL_ITEMS, C_CMD_GET, C_CMD_SET, C_CMD_FLUSH, C_CMD_TOUCH,
        C_GET_HITS, C_GET_MISSES, C_GET_EXPIRED, C_GET_FLUSHED, C_DELETE_MISSES, C_DELETE_HITS,
        C_INCR_MISSES, C_INCR_HITS, C_DECR_MISSES, C_DECR_HITS, C_CAS_MISSES, C_CAS_HITS,
        C_CAS_BADVAL, C_TOUCH_HITS, C_TOUCH_MISSES, C_EVICTIONS, C_RECLAIMED,
        C_CONFLICT_EVICTIONS, C_RX_DROPPED
    } ctr_t;
    localparam int NCTR = 25;
endpackage
