// The traceback (dna/model/dn_model.py traceback() + runs_of()): from the best cell (i1, jn) of
// the window back along the direction bits to where the alignment starts, writing the runs of
// equal operations into the run buffer as it goes, so the buffer holds them last run first.
//
// A step: the cell's direction word is at dmem address i + j (PE i wrote it at that clock of
// the window pass), lane i of it. 4 clocks: address, block RAM, lane select, decide. A change of
// state (H to E or F) stays on the same cell and decides again at once.
//   H: hdir 1 -> '=' / 'X' (the query and reference bases), i - 1, j - 1; 2 -> E; 3 -> F; 0 -> stop
//   E: 'D', j - 1, then E if eb else H         F: 'I', i - 1, then F if fb else H
// It stops at hdir 0 or when i or j goes below 0; the alignment starts at (i + 1, j + 1).
// Runs are {op[1:0], length[13:0]}; op 0 '=', 1 'X', 2 'I', 3 'D'.
module dn_trace (
    input  logic                     clk,
    input  logic                     rst_n,
    input  logic                     go,
    input  logic [6:0]               i1,
    input  logic [9:0]               jn,
    output logic                     done,
    output logic [9:0]               dra,
    input  logic [4*dn_pkg::NPE-1:0] drd,          // a clock after dra
    output logic [6:0]               q_i,          // the strand's query base of row q_i
    input  logic [2:0]               q_b,
    output logic [9:0]               r_j,          // the window's reference base of column r_j
    input  logic [1:0]               r_b,
    output logic                     op_we,
    output logic [9:0]               op_wa,
    output logic [15:0]              op_wd,
    output logic [9:0]               nruns,
    output logic [7:0]               i_s,
    output logic [10:0]              j_s
);
    typedef enum logic [2:0] {T_IDLE, T_A, T_B, T_C, T_D, T_FIN} st_t;
    st_t         st;
    typedef enum logic [1:0] {M_H, M_E, M_F} md_t;
    md_t         md;
    logic signed [7:0]  i;                 // -1 .. 127
    logic signed [10:0] j;                 // -1 .. 1023
    logic [3:0]  lane;
    logic [2:0]  qb;
    logic [1:0]  rb, cur;
    logic [13:0] cnt;
    assign q_i = 7'(i);
    assign r_j = 10'(j);

    // emit op: extend the current run or write it out and start a new one
    task automatic emit(input logic [1:0] op);
        if (cnt != '0 && op == cur) cnt <= cnt + 1'b1;
        else begin
            if (cnt != '0) begin
                op_we <= 1'b1; op_wa <= nruns; op_wd <= {cur, cnt}; nruns <= nruns + 1'b1;
            end
            cur <= op; cnt <= 14'd1;
        end
    endtask

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= T_IDLE; md <= M_H; i <= '0; j <= '0; lane <= '0; qb <= '0; rb <= '0; cur <= '0; cnt <= '0;
            done <= 1'b0; dra <= '0; op_we <= 1'b0; op_wa <= '0; op_wd <= '0; nruns <= '0; i_s <= '0; j_s <= '0;
        end else begin
            done <= 1'b0; op_we <= 1'b0;
            case (st)
                T_IDLE: if (go) begin
                    st <= T_A; md <= M_H; i <= 8'(i1); j <= 11'(jn); cnt <= '0; nruns <= '0;
                end
                T_A: begin dra <= 10'(i) + 10'(j); st <= T_B; end
                T_B: st <= T_C;
                T_C: begin
                    lane <= drd[4 * 32'(i[6:0]) +: 4]; qb <= q_b; rb <= r_b; st <= T_D;
                end
                T_D: begin
                    automatic logic signed [7:0]  ni = i;
                    automatic logic signed [10:0] nj = j;
                    automatic logic moved = 1'b1, stop = 1'b0;
                    case (md)
                        M_H: case (lane[1:0])
                            2'd0: begin stop = 1'b1; moved = 1'b0; end
                            2'd1: begin
                                emit((qb == {1'b0, rb}) ? 2'd0 : 2'd1);
                                ni = i - 1'b1; nj = j - 1'b1;
                            end
                            2'd2: begin md <= M_E; moved = 1'b0; end
                            default: begin md <= M_F; moved = 1'b0; end
                        endcase
                        M_E: begin emit(2'd3); nj = j - 1'b1; md <= lane[2] ? M_E : M_H; end
                        default: begin emit(2'd2); ni = i - 1'b1; md <= lane[3] ? M_F : M_H; end
                    endcase
                    i <= ni; j <= nj;
                    if (stop || ni < 0 || nj < 0) begin
                        st <= T_FIN; i_s <= 8'(ni + 8'sd1); j_s <= 11'(nj + 11'sd1);
                    end else if (moved) st <= T_A;
                    // (a change of state: decide again on the same cell)
                end
                T_FIN: begin                       // the last run
                    if (cnt != '0) begin
                        op_we <= 1'b1; op_wa <= nruns; op_wd <= {cur, cnt}; nruns <= nruns + 1'b1;
                    end
                    done <= 1'b1; st <= T_IDLE;
                end
                default: st <= T_IDLE;
            endcase
        end
    end
endmodule
