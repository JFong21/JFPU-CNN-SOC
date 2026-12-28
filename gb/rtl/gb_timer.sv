// DIV / TIMA / TMA / TAC (FF04-FF07), from Pan Docs "Timer and Divider Registers" and
// "Timer obscure behaviour", and Gekkio's reference (TIMA reload timing).
//
//   cnt: the 16-bit system counter, +1 every T-cycle; DIV = cnt[15:8]. Writing DIV clears it.
//   TIMA counts falling edges of (cnt[sel] AND TAC.2), sel = 9, 3, 5, 7 for TAC[1:0] = 0..3,
//   so writing DIV or TAC can itself make an edge (the "obscure" increments).
//   Overflow: TIMA reads 00 for 4 T-cycles (A); then it is loaded from TMA and the timer
//   interrupt is requested. Writing TIMA during A cancels both. During the next 4 T-cycles
//   (B) a TIMA write is ignored and a TMA write goes to TIMA too.
//   Also gives the APU its 512 Hz step (falling edge of cnt[12] = DIV bit 4) and the serial
//   port its 8192 Hz bit clock (falling edge of cnt[8]).
//   Pulse outputs (irq, apu_step, ser_tick) last one T-cycle: set and cleared on ce only, so
//   the console behaves the same whether ce comes every clk (simulation) or every ~24 (board).
//
// CPU writes take effect at mce (the end of the M-cycle).
module gb_timer #(parameter logic [15:0] CNT_INIT = 16'hABC9) (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       ce,
    input  logic       mce,
    input  logic       we,               // CPU write to FF04-FF07, valid at mce
    input  logic [1:0] wa,
    input  logic [7:0] wd,
    input  logic [1:0] ra,
    output logic [7:0] rq,
    input  logic       div_rst,          // STOP
    output logic       irq,              // pulse
    output logic       apu_step,         // pulse, 512 Hz
    output logic       ser_tick,         // pulse, 8192 Hz
    output logic [15:0] cnt_o
);
    logic [15:0] cnt;
    logic [7:0]  tima, tma;
    logic [2:0]  tac;
    logic [2:0]  ovf_t;                  // T-cycles until the reload (A window while != 0)
    logic [2:0]  b_t;                    // T-cycles left in the B window

    function automatic logic sig(input logic [15:0] c, input logic [2:0] t);
        logic b;
        case (t[1:0])
            2'd0: b = c[9];
            2'd1: b = c[3];
            2'd2: b = c[5];
            default: b = c[7];
        endcase
        return b & t[2];
    endfunction

    wire wr_div  = mce && we && wa == 2'd0;
    wire wr_tima = mce && we && wa == 2'd1;
    wire wr_tma  = mce && we && wa == 2'd2;
    wire wr_tac  = mce && we && wa == 2'd3;

    // A DIV write clears the counter as this T-cycle's count happens, so the next read (one
    // M-cycle later) sees 4 (mooneye div_timing). Counter bits 2+ then change one T-cycle
    // before each M-cycle ends: TIMA increments land inside the M-cycle, reads at its end see them.
    wire [15:0] cnt_n = (wr_div || div_rst) ? 16'h0001 : cnt + 16'd1;
    wire [2:0]  tac_n = wr_tac ? wd[2:0] : tac;
    wire        edge_ = sig(cnt, tac) && !sig(cnt_n, tac_n);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt <= CNT_INIT; tima <= 8'h00; tma <= 8'h00; tac <= 3'b000;
            ovf_t <= 3'd0; b_t <= 3'd0; irq <= 1'b0; apu_step <= 1'b0; ser_tick <= 1'b0;
        end else begin
            if (ce) begin
                logic [7:0] t;
                logic [2:0] o, bb;
                irq <= 1'b0;
                cnt <= cnt_n;
                tac <= tac_n;
                apu_step <= cnt[12] && !cnt_n[12];
                ser_tick <= cnt[8]  && !cnt_n[8];
                t  = tima;
                o  = ovf_t;
                bb = (b_t != 3'd0) ? b_t - 3'd1 : 3'd0;
                if (o != 3'd0) begin
                    o = o - 3'd1;
                    if (o == 3'd0) begin                 // reload, 4 T after the overflow
                        t   = tma;
                        irq <= 1'b1;
                        bb  = 3'd4;
                    end
                end
                if (edge_) begin
                    t = tima + 8'd1;
                    // TIMA reads 00 until the reload. Natural edges fall 1 T before mce; an
                    // edge made by a TAC/DIV write lands at mce; its reload comes 2 T later
                    // (calibrated on mooneye rapid_toggle: the interrupt is seen by the
                    // opcode fetch in the M-cycle after the write)
                    if (tima == 8'hFF) o = mce ? 3'd2 : 3'd4;
                end
                if (wr_tima && b_t == 3'd0) begin        // ignored in B; cancels A
                    t = wd;
                    o = 3'd0;
                end
                if (wr_tma) begin
                    tma <= wd;
                    if (b_t != 3'd0) t = wd;             // B: TMA write goes to TIMA too
                end
                tima  <= t;
                ovf_t <= o;
                b_t   <= bb;
            end
        end
    end

    always_comb begin
        case (ra)
            2'd0: rq = cnt[15:8];
            2'd1: rq = tima;
            2'd2: rq = tma;
            default: rq = {5'b11111, tac};
        endcase
    end
    assign cnt_o = cnt;
endmodule
