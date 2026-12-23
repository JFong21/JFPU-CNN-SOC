// Soft-decision Viterbi decoder for the rate-1/2, K=7 code (generators 133, 171 octal), one
// block at a time: start in state 0, end in state 0 (the sender adds >= 6 zero bits), then
// trace back from state 0.
//
// State = the last 6 input bits, newest in bit 5. A step with input u goes from state s to
// (u << 5) | (s >> 1) and sends A = parity({u, s} & 133), B = parity({u, s} & 171).
// So new state j (u = 0) and j + 32 (u = 1) both come from old states 2j and 2j + 1: a
// "butterfly". This decoder does one butterfly a clock: 32 clocks a step, plus 3 to fetch the
// step's two soft values. A 1080-bit block takes ~38k clocks (0.4 ms).
//
// Metrics: soft value s > 0 means "bit 0". Branch metric = (A ? -sa : sa) + (B ? -sb : sb);
// the decoder keeps the larger sum. Path metrics are PM_W-bit and wrap around on purpose:
// two metrics are compared by the sign of their wrapped difference, which is right as long as
// all 64 metrics stay within 2**(PM_W-1) of each other (they do: the spread is bounded by a
// few branch metrics, ~1000 at most with soft sums of +-56). So no renormalisation is needed.
//
// Each step's 64 decision bits (which predecessor won) go to a 2048 x 64 RAM. Traceback reads
// them from the last step back to the first, 2 clocks a step, and writes the decoded bits.
module am_vit import am_pkg::*; (
    input  logic                       clk,
    input  logic                       rst_n,
    input  logic                       start,
    input  logic [10:0]                nbits,      // steps (info bits), <= 2047
    output logic [11:0]                soft_addr,  // soft value RAM, data one clock later
    input  logic signed [AM_SOFT_W-1:0] soft_q,
    output logic                       busy,
    output logic                       done,       // one clock, after the last bit is written
    output logic                       bit_we,     // decoded bits, last first
    output logic [10:0]                bit_addr,
    output logic                       bit_d
);
    localparam int PW = AM_PM_W;

    logic [63:0] dram [2048];
    logic        dwe;
    logic [10:0] dwa, dra;
    logic [63:0] dwd, drq;
    always_ff @(posedge clk) begin
        if (dwe) dram[dwa] <= dwd;
        drq <= dram[dra];
    end

    typedef enum logic [3:0] {IDLE, FA, FB, FW, ACS, FIN, TB0, TBW, TB1} st_t;
    st_t         st;
    logic [10:0] t, nb;
    logic [4:0]  bj;
    logic signed [AM_SOFT_W-1:0] sa, sb;
    logic [PW-1:0] pm [64];
    logic [PW-1:0] npm [64];
    logic [63:0] dec;
    logic [5:0]  s;

    assign busy = st != IDLE;

    // branch metric of a step with input u from state sp
    function automatic logic signed [PW-1:0] bm(input logic u, input logic [5:0] sp,
                                                input logic signed [AM_SOFT_W-1:0] a_s,
                                                input logic signed [AM_SOFT_W-1:0] b_s);
        logic [6:0] w;
        logic signed [PW-1:0] ea, eb;
        w  = {u, sp};
        ea = PW'(a_s);
        eb = PW'(b_s);
        return (^(w & 7'(AM_G0)) ? -ea : ea) + (^(w & 7'(AM_G1)) ? -eb : eb);
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; t <= '0; nb <= '0; bj <= '0; sa <= '0; sb <= '0; dec <= '0; s <= '0;
            soft_addr <= '0; done <= 1'b0; bit_we <= 1'b0; bit_addr <= '0; bit_d <= 1'b0;
            dwe <= 1'b0; dwa <= '0; dwd <= '0; dra <= '0;
            for (int i = 0; i < 64; i++) begin
                pm[i]  <= '0;
                npm[i] <= '0;
            end
        end else begin
            done   <= 1'b0;
            bit_we <= 1'b0;
            dwe    <= 1'b0;
            case (st)
                IDLE: if (start) begin
                    nb <= nbits;
                    t  <= '0;
                    for (int i = 0; i < 64; i++) pm[i] <= (i == 0) ? '0 : PW'(AM_PM_INIT);
                    soft_addr <= '0;
                    st <= FA;
                end
                FA: begin                       // soft[2t] in flight
                    soft_addr <= {t, 1'b1};
                    st <= FB;
                end
                FB: begin
                    sa <= soft_q;
                    st <= FW;
                end
                FW: begin
                    sb <= soft_q;
                    bj <= '0;
                    st <= ACS;
                end
                ACS: begin
                    logic [PW-1:0] m00, m01, m10, m11, d0, d1;
                    logic [5:0] s0, s1;
                    s0  = {bj, 1'b0};
                    s1  = {bj, 1'b1};
                    m00 = pm[s0] + bm(1'b0, s0, sa, sb);    // to state bj      from 2bj
                    m01 = pm[s1] + bm(1'b0, s1, sa, sb);    //                  from 2bj+1
                    m10 = pm[s0] + bm(1'b1, s0, sa, sb);    // to state bj + 32 from 2bj
                    m11 = pm[s1] + bm(1'b1, s1, sa, sb);
                    d0  = m00 - m01;                        // wrapped difference: sign = which
                    d1  = m10 - m11;                        // is larger (ties go to 2bj)
                    npm[{1'b0, bj}] <= d0[PW-1] ? m01 : m00;
                    npm[{1'b1, bj}] <= d1[PW-1] ? m11 : m10;
                    dec[{1'b0, bj}] <= d0[PW-1];
                    dec[{1'b1, bj}] <= d1[PW-1];
                    bj <= bj + 1'b1;
                    if (&bj) begin
                        st <= FIN;
                    end
                end
                FIN: begin                       // step done: store decisions, next step
                    for (int i = 0; i < 64; i++) pm[i] <= npm[i];
                    dwe <= 1'b1; dwa <= t; dwd <= dec;
                    t <= t + 1'b1;
                    if (t + 1'b1 == nb) begin
                        s   <= '0;
                        t   <= nb - 1'b1;
                        st  <= TB0;
                    end else begin
                        soft_addr <= {t + 1'b1, 1'b0};
                        st <= FA;
                    end
                end
                TB0: begin                       // the last step's decisions land in the RAM now
                    dra <= t;
                    st  <= TBW;
                end
                TBW: st <= TB1;                   // RAM read
                TB1: begin                        // drq = decisions of step t
                    bit_we   <= 1'b1;
                    bit_addr <= t;
                    bit_d    <= s[5];
                    s        <= {s[4:0], drq[s]};
                    if (t == '0) begin
                        st   <= IDLE;
                        done <= 1'b1;
                    end else begin
                        t   <= t - 1'b1;
                        dra <= t - 1'b1;
                        st  <= TBW;
                    end
                end
                default: st <= IDLE;
            endcase
        end
    end
endmodule
