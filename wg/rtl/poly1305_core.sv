// Poly1305 one-time authenticator (RFC 8439 2.5), one multiplier, h and r in 26-bit limbs.
//
// Per 16-byte block m (with the 2^(8 len) bit above its len bytes):
//     h = (h + m) * r  mod 2^130 - 5
// With five limbs, (h + m) * r is 25 limb products; a product that lands at 2^130 or above wraps
// around times 5 (2^130 = 5 mod p), so r's upper limbs are used pre-multiplied by 5. One product a
// clock (a 28 x 29 bit multiplier, a few DSPs), registered, then added into one of five 64-bit
// column sums; then one carry step a clock, which leaves h below 2^130 + a little (partly reduced,
// like poly1305-donna). A block takes 34 clocks: 1 to add m, 25 products + 1 to drain, 7 carries.
// At 100 MHz that is 47 MB/s, four times the 100 Mbit/s Ethernet line rate.
//
// init loads r (clamped) and s from the one-time key and clears h. blk starts a block (m and len
// sampled then; len = 16 for every block of the AEAD, whose padding is part of the message, 1..16
// for a bare Poly1305 message's last block). fin reduces h fully and adds s: tag 6 clocks later.
// busy is high from blk or fin until the result; the inputs are ignored while busy.
module poly1305_core (
    input  logic         clk,
    input  logic         rst_n,
    input  logic         init,
    input  logic [255:0] key,        // r = key[127:0] (little-endian bytes), s = key[255:128]
    input  logic         blk,
    input  logic [127:0] m,          // the block's bytes, byte 0 in [7:0]; bytes >= len ignored
    input  logic [4:0]   len,        // 1..16
    input  logic         fin,
    output logic         busy,
    output logic         done,       // one clock, after fin: tag valid (until the next init)
    output logic [127:0] tag
);
    typedef enum logic [2:0] {IDLE, ADD, MUL, CARRY, RED} st_t;
    st_t st;

    logic [25:0]  r [5];
    logic [28:0]  rr5 [5];           // 5 r_i (r_0's is never used)
    logic [127:0] s;
    logic [27:0]  h [5];             // partly reduced h (limb 1 may reach 27 bits)
    logic [27:0]  hm [5];            // h + m for this block
    logic [63:0]  d [5];             // column sums
    logic [129:0] mv;                // the block with its high bit
    logic [4:0]   k;                 // MUL: product index 0..24 (column i = k / 5, row j = k % 5)
    logic [2:0]   ki, kj;
    logic [2:0]   pi;                // column of the product in prod
    logic         pv;
    logic [56:0]  prod;
    logic [2:0]   cs;                // carry step 0..6
    logic [63:0]  cy;                // carry into the next limb
    logic [2:0]   rs;                // reduction step

    // the clamped r from the key's first 16 bytes, in limbs
    logic [129:0] rc;                // 130 bits so limb 4 (bits 104-129) is all in range
    assign rc = {2'b00, key[127:0] & 128'h0FFF_FFFC_0FFF_FFFC_0FFF_FFFC_0FFF_FFFF};

    // m and its high bit: bytes below len, then a 1 at bit 8 len
    always_comb begin
        mv = '0;
        for (int b = 0; b < 16; b++)
            if (5'(b) < len) mv[8*b +: 8] = m[8*b +: 8];
        mv[{len, 3'b000}] = 1'b1;
    end

    // the product for index k: column i, row j; r_(i-j), or 5 r_(i-j+5) when it wraps
    assign ki = 3'(k / 5'd5);
    assign kj = 3'(k % 5'd5);
    logic [28:0] rsel;
    always_comb begin
        if (ki >= kj) rsel = 29'(r[ki - kj]);
        else          rsel = rr5[3'(ki + 3'd5 - kj)];
    end

    // the final reduction of h (< 2^131) to below p, then + s
    logic [130:0] hf;
    logic [130:0] hred;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; done <= 1'b0; pv <= 1'b0; k <= '0; cs <= '0; rs <= '0;
        end else begin
            done <= 1'b0;
            case (st)
                IDLE: if (blk) st <= ADD;
                      else if (fin) begin st <= RED; rs <= '0; end
                ADD:  begin st <= MUL; k <= '0; end
                MUL:  begin
                    pv <= 1'b1;
                    if (k == 5'd24) begin
                        st <= CARRY; cs <= '0;
                    end
                    k <= k + 5'd1;
                end
                CARRY: begin
                    pv <= 1'b0;
                    cs <= cs + 3'd1;
                    if (cs == 3'd6) st <= IDLE;
                end
                RED: begin
                    rs <= rs + 3'd1;
                    if (rs == 3'd4) begin st <= IDLE; done <= 1'b1; end
                end
                default: st <= IDLE;
            endcase
        end
    end

    always_ff @(posedge clk) begin
        if (init) begin
            for (int i = 0; i < 5; i++) begin
                r[i]   <= rc[26*i +: 26];
                rr5[i] <= 29'(rc[26*i +: 26]) * 29'd5;
                h[i]   <= '0;
            end
            s <= key[255:128];
        end
        case (st)
            IDLE: if (blk) for (int i = 0; i < 5; i++) hm[i] <= h[i] + 28'(mv[26*i +: 26]);
            ADD:  for (int i = 0; i < 5; i++) d[i] <= '0;
            MUL:  ;
            CARRY: begin
                // steps 0-4: limb i takes the carry in and passes its top on; 5: the carry out
                // of limb 4 wraps into limb 0 times 5; 6: limb 0's carry into limb 1
                case (cs)
                    3'd0, 3'd1, 3'd2, 3'd3, 3'd4: begin
                        logic [63:0] t;
                        t = d[cs] + (cs == 3'd0 ? 64'd0 : cy);
                        d[cs] <= {38'd0, t[25:0]};
                        cy    <= t >> 26;
                    end
                    3'd5: begin
                        logic [63:0] t;
                        t = d[0] + cy * 64'd5;
                        d[0] <= {38'd0, t[25:0]};
                        cy   <= t >> 26;
                    end
                    default: begin
                        for (int i = 0; i < 5; i++) h[i] <= 28'(d[i]);
                        h[1] <= 28'(d[1] + cy);
                    end
                endcase
            end
            RED: begin
                case (rs)
                    3'd0: hf <= 131'(h[0]) + (131'(h[1]) << 26) + (131'(h[2]) << 52)
                              + (131'(h[3]) << 78) + (131'(h[4]) << 104);
                    3'd1: hf <= 131'(hf[129:0]) + 131'(hf[130]) * 131'd5;       // < 2^130 + 5
                    3'd2: hf <= 131'(hf[129:0]) + 131'(hf[130]) * 131'd5;       // < 2^130
                    3'd3: begin                                                 // subtract p once if h >= p
                        hred = hf + 131'd5;
                        if (hred[130]) hf <= {1'b0, hred[129:0]};
                    end
                    default: tag <= hf[127:0] + s;
                endcase
            end
            default: ;
        endcase
        // the product pipeline: one product a clock, added into its column the next clock. The
        // last product (column 4) lands in CARRY step 0's clock, which only touches column 0
        if (st == MUL) begin
            prod <= 57'(hm[kj]) * 57'(rsel);
            pi   <= ki;
        end
        if (pv && (st == MUL || (st == CARRY && cs == 3'd0)))
            d[pi] <= d[pi] + 64'(prod);
    end

    assign busy = st != IDLE;
endmodule
