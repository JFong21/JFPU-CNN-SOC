// Library lookup and offset vote (si_model.vote), one pair at a time:
//   MIX  m = key x MIXK mod 2^KEYB: bucket = m's top HB bits, tag = the rest
//   IDX  end = index[bucket], start = index[bucket - 1] (0 for bucket 0)
//   SCAN every entry start .. end-1 {song, t1, tag} (2 clocks each): tag equal -> a hit; the offset
//        off = t_lib - t_query + 2^OBIN / 2; 0 <= off >> OBIN < NOFF -> a vote: the counter
//        {song, off >> OBIN} + 1 (saturating at 255, 3 clocks); the song's best count and bin move
//        up when the counter passes it (the first bin to reach a count keeps it)
// The library memories are written from the network (lw_*): region 0 the bucket ends, 1 the
// entries, regions 2 and 3 are elsewhere. clr: every counter to 0 (65,536 clocks), best and hit
// counts to 0.
module si_match import si_pkg::*; (
    input  logic                clk,
    input  logic                rst_n,
    input  logic                p_v,
    output logic                p_rdy,
    input  logic [SI_KEYB-1:0]  p_key,
    input  logic [12:0]         p_t1,
    input  logic                clr,
    output logic                busy,
    input  logic                lw_we,
    input  logic [1:0]          lw_region,
    input  logic [15:0]         lw_addr,
    input  logic [22:0]         lw_data,
    output logic [7:0]          best_c [SI_SONGS],
    output logic [OBW-1:0]      best_b [SI_SONGS],
    output logic [31:0]         hits,
    output logic [31:0]         votes
);
    localparam int CA = 5 + OBW;         // counter address bits
    typedef enum logic [2:0] {M_IDLE, M_MIX, M_I1, M_I2, M_I3, M_E, M_EC, M_CU} st_t;
    st_t st;

    // ---- memories ---------------------------------------------------------------------------
    logic          i_we, e_we, c_we;
    logic [SI_HB-1:0] i_ra;
    logic [IW-1:0] i_q;
    logic [EAW-1:0] e_ra;
    logic [EW-1:0] e_q;
    logic [CA-1:0] c_ra, c_wa;
    logic [7:0]    c_q, c_wd;
    assign i_we = lw_we && lw_region == 2'd0;
    assign e_we = lw_we && lw_region == 2'd1;
    sp_ram #(.AW (SI_HB), .DW (IW)) u_idx (
        .clk, .we (i_we), .wa (lw_addr[SI_HB-1:0]), .wd (lw_data[IW-1:0]), .re (1'b1), .ra (i_ra), .rq (i_q));
    sp_ram #(.AW (EAW), .DW (EW)) u_ent (
        .clk, .we (e_we), .wa (lw_addr[EAW-1:0]), .wd (lw_data[EW-1:0]), .re (1'b1), .ra (e_ra), .rq (e_q));
    sp_ram #(.AW (CA), .DW (8)) u_cnt (
        .clk, .we (c_we), .wa (c_wa), .wd (c_wd), .re (1'b1), .ra (c_ra), .rq (c_q));

    // ---- the pair being looked up ---------------------------------------------------------------
    logic [SI_KEYB-1:0] key, m;
    logic [12:0]        t1;
    logic [IW-1:0]      e_end;
    logic [IW-1:0]      e;
    logic [CA:0]        clr_a;           // clear address; clr_a[CA] = done
    logic               clearing;
    logic [4:0]         v_song;
    logic [OBW-1:0]     v_bin;
    wire [SI_HB-1:0]    bucket = m[SI_KEYB-1:TBW];
    wire [TBW-1:0]      tag    = m[TBW-1:0];
    wire [4:0]          q_song = e_q[EW-1 -: 5];
    wire [12:0]         q_t    = e_q[TBW +: 13];
    wire [TBW-1:0]      q_tag  = e_q[TBW-1:0];
    wire signed [14:0]  off    = 15'(q_t) - 15'(t1) + 15'((1 << SI_OBIN) / 2);
    wire                in_rng = off >= 0 && (off >>> SI_OBIN) < 15'(SI_NOFF);
    wire [7:0]          newc   = (c_q == 8'd255) ? 8'd255 : c_q + 1'b1;

    assign p_rdy = st == M_IDLE && !clearing;
    assign busy  = st != M_IDLE || clearing;

    always_comb begin
        i_ra = (st == M_I2) ? bucket - 1'b1 : bucket;
        e_ra = e[EAW-1:0];
        c_ra = {q_song, OBW'(off >>> SI_OBIN)};
        c_we = clearing || st == M_CU;
        c_wa = clearing ? clr_a[CA-1:0] : {v_song, v_bin};
        c_wd = clearing ? 8'd0 : newc;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= M_IDLE; key <= '0; m <= '0; t1 <= '0; e_end <= '0; e <= '0; clr_a <= '0; clearing <= 1'b0;
            v_song <= '0; v_bin <= '0; hits <= '0; votes <= '0;
            for (int s = 0; s < SI_SONGS; s++) begin best_c[s] <= '0; best_b[s] <= '0; end
        end else begin
            if (clr) begin
                clearing <= 1'b1; clr_a <= '0; hits <= '0; votes <= '0;
                for (int s = 0; s < SI_SONGS; s++) begin best_c[s] <= '0; best_b[s] <= '0; end
            end else if (clearing) begin
                clr_a <= clr_a + 1'b1;
                if (clr_a == (CA+1)'((1 << CA) - 1)) clearing <= 1'b0;
            end
            case (st)
                M_IDLE: if (p_v && p_rdy) begin key <= p_key; t1 <= p_t1; st <= M_MIX; end
                M_MIX: begin
                    m  <= SI_KEYB'(key * SI_KEYB'(SI_MIXK));
                    st <= M_I1;
                end
                M_I1: st <= M_I2;
                M_I2: begin e_end <= i_q; st <= M_I3; end
                M_I3: begin e <= (bucket == '0) ? '0 : i_q; st <= M_E; end
                M_E: st <= (e == e_end) ? M_IDLE : M_EC;
                M_EC: begin
                    if (q_tag == tag) begin
                        hits <= hits + 1'b1;
                        if (in_rng) begin
                            votes <= votes + 1'b1;
                            v_song <= q_song; v_bin <= OBW'(off >>> SI_OBIN);
                            st <= M_CU;
                        end else begin e <= e + 1'b1; st <= M_E; end
                    end else begin e <= e + 1'b1; st <= M_E; end
                end
                M_CU: begin
                    if (newc > best_c[v_song]) begin best_c[v_song] <= newc; best_b[v_song] <= v_bin; end
                    e <= e + 1'b1; st <= M_E;
                end
                default: st <= M_IDLE;
            endcase
        end
    end
endmodule
