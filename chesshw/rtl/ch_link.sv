// UART protocol between the board and a PC (host/ch_uci.py turns it into UCI).
//
// PC -> board: a command letter, a fixed payload, then the sum of the payload bytes (mod 256)
//   'P' 64 x piece code (a1..h8), flags (bit 0 black to move, bits 4..1 castling), ep (bit 7
//       valid, bits 5..0 square), halfmove clock (0..127), sum
//                                              -> 'K' (or 'E': bad sum). Sets the position.
//   'H' 64 x piece code, flags, ep, sum         no answer ('E': bad sum). A position of the game
//       before the next 'P', oldest first (the board needs those since the last capture or
//       pawn move, for the repetition rule).
//   'G' depth, nodes (4 bytes, LE), cycles/256 (4 bytes, LE), sum
//       -> 'I' packets (one per finished iteration), then 'B' (the move)
//   'T' depth, sum                             -> 'R' perft count
//   'S'                                         stop the search now ('B' follows)
//   'V'                                         -> "VJFPU-CHESS1"
// board -> PC:
//   'I' / 'B' depth, score (2, LE, signed), nodes (4), cycles (5), move (2: from | to << 6 |
//       promo << 12 | valid << 15), sum of the 14 bytes after the letter
//   'R' count (5), cycles (5), sum
// Replies queue in a 512-byte FIFO; an 'I' that doesn't fit is dropped (never a 'B').
// A command whose bytes stop coming for TO_CLK clocks is dropped (so a lost byte can't
// leave the link reading the next command as payload); any other byte is ignored.
module ch_link #(parameter int DIV = 100, parameter int TO_CLK = DIV * 10000) (
    input  logic          clk,
    input  logic          rst_n,
    input  logic          rxd,
    output logic          txd,
    output logic          pos_v,
    output logic          hist_v,          // pos is a history position ('H')
    output ch_pkg::pos_t  pos,
    output logic          go,
    output logic          perft,
    output logic [5:0]    depth,
    output logic [31:0]   nodes_lim,
    output logic [39:0]   cyc_lim,
    output logic          stop,
    input  logic          info_v,
    input  logic          done,
    input  logic          perft_m,        // the finished request was a perft
    input  ch_pkg::move_t res_move,
    input  logic          res_mv_v,
    input  logic signed [15:0] res_score,
    input  logic [5:0]    res_depth,
    input  logic [31:0]   nodes,
    input  logic [39:0]   cycles,
    input  logic [39:0]   pcount,
    output logic          active          // a byte came in recently (LED)
);
    import ch_pkg::*;
    logic       rx_v, tx_v, tx_busy;
    logic [7:0] rx_d, tx_d;
    ch_uart #(.DIV (DIV)) u_uart (.clk, .rst_n, .rxd, .rx_v, .rx_d, .tx_v, .tx_d, .tx_busy, .txd);

    // ---------------- reply FIFO
    logic [7:0] fifo [512];
    logic [8:0] wp, rp;
    logic       f_we;
    logic [7:0] f_wd;
    wire  [8:0] used = wp - rp;
    always_ff @(posedge clk) if (f_we) fifo[wp] <= f_wd;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rp <= '0; tx_v <= 1'b0; tx_d <= '0;
        end else begin
            tx_v <= 1'b0;
            if (!tx_busy && !tx_v && used != 9'd0) begin
                tx_d <= fifo[rp];
                tx_v <= 1'b1;
                rp   <= rp + 9'd1;
            end
        end
    end

    // ---------------- packets out
    logic [127:0] pk;                      // packet bytes, byte i in bits 8i+7..8i
    logic [4:0]   pn, pi;                  // packet length, next byte
    logic         pk_busy;
    logic         rq_k, rq_e, rq_v;        // replies waiting for the packer
    logic         rq_res, rq_info;
    logic         res_b, res_r, l_mv_v;   // latched report
    move_t        l_move;
    logic [15:0]  l_score;
    logic [5:0]   l_depth;
    logic [31:0]  l_nodes;
    logic [39:0]  l_cycles, l_pcount;

    function automatic logic [7:0] sum14(input logic [7:0] b [16], input int n);
        logic [7:0] s;
        s = '0;
        for (int i = 1; i < 16; i++) if (i < n) s = s + b[i];
        return s;
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pn <= '0; pi <= '0; pk_busy <= 1'b0; f_we <= 1'b0; f_wd <= '0; wp <= '0;
            rq_k <= 1'b0; rq_e <= 1'b0; rq_v <= 1'b0; rq_res <= 1'b0; rq_info <= 1'b0;
            res_b <= 1'b0; res_r <= 1'b0; l_mv_v <= 1'b0; l_move <= '0; l_score <= '0; l_depth <= '0;
            l_nodes <= '0; l_cycles <= '0; l_pcount <= '0;
            pk <= '0;
        end else begin
            f_we <= 1'b0;
            if (f_we) wp <= wp + 9'd1;
            if (pk_busy) begin
                f_we <= 1'b1;
                f_wd <= pk[8*pi[3:0] +: 8];
                pi   <= pi + 5'd1;
                if (pi == pn - 5'd1) pk_busy <= 1'b0;
            end else if (!f_we) begin
                if (rq_res) begin
                    logic [7:0] b [16];
                    logic [15:0] m16;
                    rq_res <= 1'b0;
                    for (int i = 0; i < 16; i++) b[i] = '0;
                    m16 = {l_mv_v, 1'b0, l_move.pr, l_move.t, l_move.f};
                    if (res_r) begin
                        b[0] = "R";
                        for (int i = 0; i < 5; i++) b[1 + i] = l_pcount[8*i +: 8];
                        for (int i = 0; i < 5; i++) b[6 + i] = l_cycles[8*i +: 8];
                        b[11] = sum14(b, 11);
                        pn <= 5'd12;
                    end else begin
                        b[0]  = res_b ? "B" : "I";
                        b[1]  = {2'b00, l_depth};
                        b[2]  = l_score[7:0];
                        b[3]  = l_score[15:8];
                        for (int i = 0; i < 4; i++) b[4 + i] = l_nodes[8*i +: 8];
                        for (int i = 0; i < 5; i++) b[8 + i] = l_cycles[8*i +: 8];
                        b[13] = m16[7:0];
                        b[14] = m16[15:8];
                        b[15] = sum14(b, 15);
                        pn <= 5'd16;
                    end
                    // an info packet is dropped if the FIFO might not hold it
                    if (res_b || used < 9'd400) begin
                        pk <= {b[15], b[14], b[13], b[12], b[11], b[10], b[9], b[8], b[7], b[6], b[5], b[4], b[3], b[2], b[1], b[0]};
                        pi <= '0;
                        pk_busy <= 1'b1;
                    end
                end else if (rq_k || rq_e) begin
                    f_we <= 1'b1; f_wd <= rq_k ? "K" : "E";
                    rq_k <= 1'b0; rq_e <= 1'b0;
                end else if (rq_v) begin
                    rq_v <= 1'b0;
                    pk <= {32'd0, "1SSEHC-UPFJV"};           // "VJFPU-CHESS1", V first
                    pn <= 5'd12; pi <= '0; pk_busy <= 1'b1;
                end
            end
            // latch the engine's report the clock it comes (after the packer: a report that
            // comes the clock the previous one is taken must not be lost)
            if (done || info_v) begin
                rq_res <= 1'b1;
                res_b  <= done;
                res_r  <= done && perft_m;
                l_mv_v <= res_mv_v; l_move <= res_move; l_score <= res_score; l_depth <= res_depth;
                l_nodes <= nodes; l_cycles <= cycles; l_pcount <= pcount;
            end
            if (rx_ok_k) rq_k <= 1'b1;
            if (rx_bad)  rq_e <= 1'b1;
            if (rx_ver)  rq_v <= 1'b1;
        end
    end

    // ---------------- commands in
    logic [7:0] cmd, sum;
    logic [6:0] cnt, need;
    logic [7:0] buf_ [68];
    logic [$clog2(TO_CLK + 1)-1:0] idle;
    logic       rx_ok_k, rx_bad, rx_ver;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cmd <= '0; sum <= '0; cnt <= '0; need <= '0; pos_v <= 1'b0; hist_v <= 1'b0; pos <= '0; go <= 1'b0; idle <= '0;
            perft <= 1'b0; depth <= '0; nodes_lim <= '0; cyc_lim <= '0; stop <= 1'b0;
            rx_ok_k <= 1'b0; rx_bad <= 1'b0; rx_ver <= 1'b0; active <= 1'b0;
        end else begin
            pos_v <= 1'b0; hist_v <= 1'b0; go <= 1'b0; perft <= 1'b0; stop <= 1'b0;
            rx_ok_k <= 1'b0; rx_bad <= 1'b0; rx_ver <= 1'b0;
            if (rx_v || cmd == 8'd0) idle <= '0;
            else if (idle == $bits(idle)'(TO_CLK)) cmd <= '0;     // the rest never came
            else idle <= idle + 1'b1;
            if (rx_v) begin
                active <= !active;
                if (cmd == 8'd0) begin
                    cnt <= '0;
                    sum <= '0;
                    case (rx_d)
                        "P": begin cmd <= rx_d; need <= 7'd68; end
                        "H": begin cmd <= rx_d; need <= 7'd67; end
                        "G": begin cmd <= rx_d; need <= 7'd10; end
                        "T": begin cmd <= rx_d; need <= 7'd2; end
                        "S": stop <= 1'b1;
                        "V": rx_ver <= 1'b1;
                        default: ;
                    endcase
                end else begin
                    buf_[cnt] <= rx_d;
                    cnt <= cnt + 7'd1;
                    if (cnt != need - 7'd1) sum <= sum + rx_d;
                    else begin
                        cmd <= '0;
                        if (sum != rx_d) rx_bad <= 1'b1;
                        else case (cmd)
                            "P", "H": begin
                                for (int s = 0; s < 64; s++) pos.bd[4*s +: 4] <= buf_[s][3:0];
                                pos.stm    <= buf_[64][0];
                                pos.castle <= buf_[64][4:1];
                                pos.ep_v   <= buf_[65][7];
                                pos.ep     <= buf_[65][5:0];
                                pos.hm     <= cmd == "P" ? buf_[66][6:0] : 7'd0;
                                pos_v      <= cmd == "P";
                                hist_v     <= cmd == "H";
                                rx_ok_k    <= cmd == "P";
                            end
                            "G": begin
                                depth     <= buf_[0][5:0];
                                nodes_lim <= {buf_[4], buf_[3], buf_[2], buf_[1]};
                                cyc_lim   <= {buf_[8], buf_[7], buf_[6], buf_[5], 8'd0};
                                go        <= 1'b1;
                            end
                            default: begin
                                depth <= buf_[0][5:0];
                                perft <= 1'b1;
                            end
                        endcase
                    end
                end
            end
        end
    end
endmodule
