// One tracking channel: a carrier NCO, a code NCO with its C/A generator, and six correlators
// (early, prompt, late; I and Q). It handles one input sample per `adv`, so all channels see
// the same sample in the same clock.
//
//   sample --x e^-j(carrier NCO)--> I', Q' --x early/prompt/late chip--> 6 accumulators
//
// An epoch is one code period (1023 chips, ~1 ms): at its last sample the sums go to the dump
// registers for the loop engine (dump_v), the accumulators restart, and the NCO words switch
// to the ones the loop engine left in fcw_nx / fcode_nx after the previous epoch. So the loop
// runs one epoch behind whatever the engine's timing, exactly like the Python model.
//
// Code phase: chip index c (0..1022) plus a 32-bit fraction f. The prompt chip is code[c]; the
// early chip (half a chip ahead) is code[c+1] once f passes one half, the late chip code[c-1]
// before it. The generator runs two chips ahead of c and feeds a three-chip window.
//
// Start (start pulse, the cfg_* values held by gps_core): the generator is wound to the start
// chip (c0 + 1025 steps, one per clock: up to ~2,050 clocks), then the channel waits for the
// sample whose number is cfg_at and goes live on it with the given phase and words. If that
// sample has already gone by when the winding ends, `late` is set and the channel stays idle.
module gps_chan
    import gps_pkg::*;
(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               adv,        // a sample is consumed this clock
    input  logic signed [2:0]  si,
    input  logic signed [2:0]  sq,
    input  logic [31:0]        n_now,      // the number of this sample (when adv)
    input  logic [31:0]        n_p1,       // n_now + 1
    input  logic               meas,       // latch the state this sample uses
    // control from gps_core
    input  logic               start,
    input  logic               stop,
    input  logic [5:0]         cfg_prn,
    input  logic [9:0]         cfg_c,
    input  logic [31:0]        cfg_f,
    input  logic [31:0]        cfg_fcw,
    input  logic [31:0]        cfg_fcode,
    input  logic [31:0]        cfg_at,     // latched at start (at_q)
    // loop engine
    input  logic               nx_we,
    input  logic [31:0]        nx_fcw,
    input  logic [31:0]        nx_fcode,
    output logic               dump_v,     // epoch sums waiting for the engine
    input  logic               dump_take,
    output logic signed [15:0] d_ie, d_qe, d_ip, d_qp, d_il, d_ql,
    output logic [15:0]        d_ec,       // epochs counted, this one included
    output logic               d_first,    // the first epoch after a start
    output logic [31:0]        fcw,        // the words in use
    output logic [31:0]        fcode,
    output logic               near,       // an epoch may come within the next two samples
    // status and measurement latch
    output logic [1:0]         state_o,    // 0 idle, 1 winding, 2 waiting, 3 live
    output logic               late,
    output logic               m_active,
    output logic [9:0]         m_c,
    output logic [15:0]        m_f,
    output logic [15:0]        m_ec
);
    typedef enum logic [1:0] {IDLE, WIND, WAIT, LIVE} st_t;
    st_t st;
    logic [31:0] at_q;                     // the start sample
    logic        at_hit;                   // this sample is at_q (n_now == at_q), a flop
    assign state_o = st;

    logic [9:0]  mask;
    logic [9:0]  c;
    logic [31:0] f, th;
    logic [31:0] fcw_nx, fcode_nx;
    logic [15:0] ec;
    logic        first;
    logic [10:0] wind;
    logic        prev, cur, nxt;
    logic        gen_chip, gen_init, gen_step;
    logic signed [15:0] a_ie, a_qe, a_ip, a_qp, a_il, a_ql;

    gps_ca u_ca (.clk, .init (gen_init), .step (gen_step), .mask (mask), .chip (gen_chip));

    // ---- one sample
    logic               live;
    logic signed [4:0]  wi, wq;
    logic               ce, cl;
    logic [32:0]        fsum;
    logic               chip_inc, epoch;
    assign live = (st == LIVE) || (st == WAIT && at_hit);
    assign wi   = wipe_i(si, sq, th[31:29]);
    assign wq   = wipe_q(si, sq, th[31:29]);
    assign ce   = f[31] ? nxt : cur;
    assign cl   = f[31] ? cur : prev;
    assign fsum = {1'b0, f} + {1'b0, fcode};
    assign chip_inc = fsum[32];
    assign epoch    = chip_inc && (c == 10'd1022);
    assign near     = (st == LIVE) && (c >= 10'd1021);

    function automatic logic signed [15:0] cacc(input logic signed [15:0] a, input logic chip,
                                                input logic signed [4:0] w);
        return chip ? a - 16'(w) : a + 16'(w);
    endfunction

    // the start sample, and a clock-ahead test for it: at_hit is n_now == at_q for the sample
    // in front of the channel now (n_p1 if one is taken this clock)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            at_q   <= '0;
            at_hit <= 1'b0;
        end else begin
            at_q   <= start ? cfg_at : at_q;
            at_hit <= ((adv ? n_p1 : n_now) == (start ? cfg_at : at_q));
        end
    end

    assign gen_init = start;
    assign gen_step = (st == WIND) || (adv && live && chip_inc);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; late <= 1'b0; mask <= '0; c <= '0; f <= '0; th <= '0;
            fcw <= '0; fcode <= '0; fcw_nx <= '0; fcode_nx <= '0; ec <= '0; first <= 1'b0;
            wind <= '0; prev <= 1'b0; cur <= 1'b0; nxt <= 1'b0;
            {a_ie, a_qe, a_ip, a_qp, a_il, a_ql} <= '0;
            {d_ie, d_qe, d_ip, d_qp, d_il, d_ql} <= '0;
            d_ec <= '0; d_first <= 1'b0; dump_v <= 1'b0;
            m_active <= 1'b0; m_c <= '0; m_f <= '0; m_ec <= '0;
        end else begin
            if (dump_take) dump_v <= 1'b0;
            if (nx_we) begin
                fcw_nx   <= nx_fcw;
                fcode_nx <= nx_fcode;
            end
            if (adv && meas) begin
                m_active <= live;
                m_c      <= c;
                m_f      <= f[31:16];
                m_ec     <= ec;
            end
            if (start) begin
                st <= WIND; late <= 1'b0; wind <= 11'(cfg_c) + 11'd1025;
                mask <= g2_mask(cfg_prn);
                c <= cfg_c; f <= cfg_f; th <= '0; ec <= '0; first <= 1'b1;
                fcw <= cfg_fcw; fcw_nx <= cfg_fcw; fcode <= cfg_fcode; fcode_nx <= cfg_fcode;
                {a_ie, a_qe, a_ip, a_qp, a_il, a_ql} <= '0;
                dump_v <= 1'b0;
            end else if (stop) begin
                st <= IDLE;
                dump_v <= 1'b0;
            end else begin
                // winding: the window takes the generator's chips; c0 + 1025 steps leave
                // prev, cur, nxt = code[c0-1], code[c0], code[c0+1]
                if (st == WIND) begin
                    {prev, cur, nxt} <= {cur, nxt, gen_chip};
                    wind <= wind - 11'd1;
                    if (wind == 11'd1) st <= WAIT;
                end
                if (st == WAIT && adv && !at_hit && $signed(n_now - at_q) > 0) begin
                    st <= IDLE;
                    late <= 1'b1;
                end
                if (adv && live) begin
                    st <= LIVE;
                    th <= th + fcw;
                    f  <= fsum[31:0];
                    if (chip_inc) begin
                        {prev, cur, nxt} <= {cur, nxt, gen_chip};
                        c <= epoch ? 10'd0 : c + 10'd1;
                    end
                    if (epoch) begin
                        d_ie <= cacc(a_ie, ce, wi);  d_qe <= cacc(a_qe, ce, wq);
                        d_ip <= cacc(a_ip, cur, wi); d_qp <= cacc(a_qp, cur, wq);
                        d_il <= cacc(a_il, cl, wi);  d_ql <= cacc(a_ql, cl, wq);
                        {a_ie, a_qe, a_ip, a_qp, a_il, a_ql} <= '0;
                        d_ec    <= ec + 16'd1;
                        ec      <= ec + 16'd1;
                        d_first <= first;
                        first   <= 1'b0;
                        dump_v  <= 1'b1;
                        fcw     <= fcw_nx;
                        fcode   <= fcode_nx;
                    end else begin
                        a_ie <= cacc(a_ie, ce, wi);  a_qe <= cacc(a_qe, ce, wq);
                        a_ip <= cacc(a_ip, cur, wi); a_qp <= cacc(a_qp, cur, wq);
                        a_il <= cacc(a_il, cl, wi);  a_ql <= cacc(a_ql, cl, wq);
                    end
                end
            end
        end
    end
endmodule
