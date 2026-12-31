// The board's answers (dna/model/dn_model.py "the protocol"), into dn_udp's transmit FIFO: each
// datagram as the destination IP (4 bytes) and port (2), then the payload; the FIFO entry is
// {last, byte}. After the last byte of a datagram, done_t toggles: dn_udp starts sending a
// datagram only once it is all in the FIFO.
//   result 'r' (dn_engine, first), ack 'a' (dn_cmd), statistics 's' (dn_cmd)
// A result's runs come from the run buffer, last entry first (the traceback wrote them
// backwards): entry nall - 1 - r is run r.
module dn_tx (
    input  logic                  clk,
    input  logic                  rst_n,
    output logic                  w_push,
    output logic [8:0]            w_data,
    input  logic                  w_full,
    output logic                  done_t,
    // the result
    input  logic                  res_v,
    output logic                  res_done,
    input  logic [4:0]            res_flags,
    input  logic [15:0]           res_id,
    input  logic [dn_pkg::SB-1:0] res_s1,
    input  logic [dn_pkg::SB-1:0] res_s2,
    input  logic [31:0]           res_rs,
    input  logic [31:0]           res_re,
    input  logic [6:0]            res_qs,
    input  logic [6:0]            res_qe,
    input  logic [31:0]           res_clk,
    input  logic [9:0]            res_n,
    input  logic [9:0]            res_nall,
    input  logic [31:0]           res_ip,
    input  logic [15:0]           res_port,
    output logic [9:0]            tx_ra,
    input  logic [15:0]           op_rd,       // a clock after tx_ra
    // the ack
    input  logic                  ack_v,
    output logic                  ack_done,
    input  logic [7:0]            ack_type,
    input  logic [31:0]           ack_word,
    input  logic [15:0]           ack_nb,
    // statistics
    input  logic                  st_v,
    output logic                  st_done,
    input  logic [31:0]           a_ip,
    input  logic [15:0]           a_port,
    input  logic [31:0]           stv [16],
    output logic [31:0]           n_res
);
    typedef enum logic [2:0] {X_IDLE, X_HDR, X_RA, X_RW, X_RH, X_RL, X_END, X_GAP} st_t;
    st_t        st;
    typedef enum logic [1:0] {K_RES, K_ACK, K_ST} kind_t;
    kind_t      kind;
    logic [6:0] b;                         // header byte (prefix included)
    logic [6:0] hn;                        // header bytes
    logic [9:0] r;
    logic [31:0] dip;
    logic [15:0] dport;
    logic [7:0]  hb_q;                     // hb a clock later (the header byte mux is long)
    logic        hv;                       // hb_q is for the current b

    // header byte b (0..5: the destination, then the payload)
    logic [7:0] hb;
    always_comb begin
        automatic logic [6:0] p = b - 7'd6;
        automatic logic [31:0] sv = stv[4'((p - 7'd3) >> 2)];
        automatic logic [1:0]  sb = 2'(p - 7'd3);
        hb = 8'h00;
        if (b < 7'd4)      hb = dip[8 * (3 - 32'(b)) +: 8];
        else if (b < 7'd6) hb = dport[8 * (5 - 32'(b)) +: 8];
        else if (p == 7'd0) hb = "D";
        else if (p == 7'd1) hb = "N";
        else case (kind)
            K_RES: case (p)
                7'd2:  hb = "r";
                7'd3:  hb = {3'd0, res_flags};
                7'd4:  hb = res_id[15:8];
                7'd5:  hb = res_id[7:0];
                7'd6:  hb = 8'(res_s1 >> 8);
                7'd7:  hb = res_s1[7:0];
                7'd8:  hb = 8'(res_s2 >> 8);
                7'd9:  hb = res_s2[7:0];
                7'd10: hb = res_rs[31:24]; 7'd11: hb = res_rs[23:16]; 7'd12: hb = res_rs[15:8]; 7'd13: hb = res_rs[7:0];
                7'd14: hb = res_re[31:24]; 7'd15: hb = res_re[23:16]; 7'd16: hb = res_re[15:8]; 7'd17: hb = res_re[7:0];
                7'd18: hb = {1'b0, res_qs};
                7'd19: hb = {1'b0, res_qe};
                7'd20: hb = res_clk[31:24]; 7'd21: hb = res_clk[23:16]; 7'd22: hb = res_clk[15:8]; 7'd23: hb = res_clk[7:0];
                7'd24: hb = 8'(res_n >> 8);
                default: hb = res_n[7:0];
            endcase
            K_ACK: case (p)
                7'd2: hb = "a";
                7'd3: hb = ack_type;
                7'd4: hb = ack_word[31:24]; 7'd5: hb = ack_word[23:16]; 7'd6: hb = ack_word[15:8]; 7'd7: hb = ack_word[7:0];
                7'd8: hb = ack_nb[15:8];
                default: hb = ack_nb[7:0];
            endcase
            default: hb = (p == 7'd2) ? "s" : sv[8 * (3 - 32'(sb)) +: 8];
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= X_IDLE; kind <= K_RES; b <= '0; hn <= '0; r <= '0; dip <= '0; dport <= '0; tx_ra <= '0;
            w_push <= 1'b0; w_data <= '0; done_t <= 1'b0; res_done <= 1'b0; ack_done <= 1'b0; st_done <= 1'b0;
            n_res <= '0; hb_q <= '0; hv <= 1'b0;
        end else begin
            hb_q <= hb; hv <= st == X_HDR;
            w_push <= 1'b0; res_done <= 1'b0; ack_done <= 1'b0; st_done <= 1'b0;
            case (st)
                X_IDLE: begin
                    b <= '0; r <= '0;
                    if (res_v) begin
                        st <= X_HDR; kind <= K_RES; hn <= 7'd32; dip <= res_ip; dport <= res_port;
                    end else if (ack_v) begin
                        st <= X_HDR; kind <= K_ACK; hn <= 7'd16; dip <= a_ip; dport <= a_port;
                    end else if (st_v) begin
                        st <= X_HDR; kind <= K_ST; hn <= 7'(6 + 3 + 4 * 16); dip <= a_ip; dport <= a_port;
                    end
                end
                X_HDR: if (!w_full && !w_push && hv) begin
                    automatic logic lastb = b == hn - 1'b1;
                    w_push <= 1'b1;
                    w_data <= {lastb && !(kind == K_RES && res_n != '0), hb_q};
                    b <= b + 1'b1; hv <= 1'b0;
                    if (lastb) st <= (kind == K_RES && res_n != '0) ? X_RA : X_END;
                end
                X_RA: begin tx_ra <= res_nall - 1'b1 - r; st <= X_RW; end
                X_RW: st <= X_RH;
                X_RH: if (!w_full && !w_push) begin
                    w_push <= 1'b1; w_data <= {1'b0, op_rd[15:8]}; st <= X_RL;
                end
                X_RL: if (!w_full && !w_push) begin
                    w_push <= 1'b1; w_data <= {r == res_n - 1'b1, op_rd[7:0]};
                    r <= r + 1'b1;
                    st <= (r == res_n - 1'b1) ? X_END : X_RA;
                end
                X_END: begin
                    done_t <= !done_t;
                    case (kind)
                        K_RES: begin res_done <= 1'b1; n_res <= n_res + 1'b1; end
                        K_ACK: ack_done <= 1'b1;
                        default: st_done <= 1'b1;
                    endcase
                    st <= X_GAP;
                end
                default: st <= X_IDLE;      // X_GAP: the requester sees its done before IDLE looks again
            endcase
        end
    end
endmodule
