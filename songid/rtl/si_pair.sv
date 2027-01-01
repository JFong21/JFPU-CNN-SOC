// Landmark pairs (si_model.pairs): a ring of the last DT frames' peaks {t, f, fan}. For a new
// frame c with peaks in rising bin order:
//   DROP    peaks older than c - DT leave the ring (from its head)
//   SCAN    for each new peak (f2), every ring entry from the oldest: if |f2 - f1| <= DF and the
//           entry has been paired fewer than FAN times, the pair goes out (key, t1) and fan + 1
//   APPEND  the new peaks go in at the tail (fan 0)
// key = f1 | (f2 - f1 + DF) | (c - t1 - 1). The ring holds DT x K = 96 live entries, 128 slots.
// A pair waits in p_* until the matcher takes it (p_v && p_rdy); the scan waits meanwhile.
module si_pair import si_pkg::*; (
    input  logic                clk,
    input  logic                rst_n,
    input  logic                clr,          // a new clip: empty ring
    input  logic                go,
    input  logic [12:0]         c,
    input  logic [1:0]          n,
    input  logic [7:0]          b [SI_K],
    output logic                done,
    output logic                p_v,
    input  logic                p_rdy,
    output logic [SI_KEYB-1:0]  p_key,
    output logic [12:0]         p_t1
);
    localparam int RA = 7;
    logic [12:0] rt [2 ** RA];
    logic [7:0]  rf [2 ** RA];
    logic [2:0]  rfan [2 ** RA];
    logic [RA:0] head, tail, i;
    logic [1:0]  k;
    typedef enum logic [1:0] {P_IDLE, P_DROP, P_SCAN, P_APP} st_t;
    st_t st;

    logic        we;
    logic [RA-1:0] wa;
    logic [12:0] wt;
    logic [7:0]  wf;
    logic [2:0]  wfan;
    always_ff @(posedge clk) if (we) begin rt[wa] <= wt; rf[wa] <= wf; rfan[wa] <= wfan; end

    wire [RA-1:0] ii  = i[RA-1:0];
    wire [12:0]   e_t = rt[ii];
    wire [7:0]    e_f = rf[ii];
    wire [2:0]    e_n = rfan[ii];
    wire [7:0]    f2  = b[k];
    wire [8:0]    adf = (f2 >= e_f) ? 9'(f2 - e_f) : 9'(e_f - f2);
    wire          hit = adf <= 9'(SI_DF) && e_n < 3'(SI_FAN);
    wire [12:0]   age = c - rt[head[RA-1:0]];

    always_comb begin
        we = 1'b0; wa = ii; wt = e_t; wf = e_f; wfan = e_n + 1'b1;
        if (st == P_SCAN && i != tail && hit && (!p_v || p_rdy)) we = 1'b1;
        if (st == P_APP && n != 2'd0) begin
            we = 1'b1; wa = tail[RA-1:0]; wt = c; wf = b[k]; wfan = '0;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= P_IDLE; head <= '0; tail <= '0; i <= '0; k <= '0; done <= 1'b0;
            p_v <= 1'b0; p_key <= '0; p_t1 <= '0;
        end else begin
            done <= 1'b0;
            if (p_v && p_rdy) p_v <= 1'b0;
            case (st)
                P_IDLE: begin
                    if (clr) begin head <= '0; tail <= '0; end
                    else if (go) st <= P_DROP;
                end
                P_DROP: begin
                    if (head != tail && age > 13'(SI_DT)) head <= head + 1'b1;
                    else begin
                        i <= head; k <= '0;
                        st <= (n == 2'd0) ? P_APP : P_SCAN;
                    end
                end
                P_SCAN: begin
                    if (i == tail) begin
                        i <= head;
                        if (k == n - 2'd1) begin k <= '0; st <= P_APP; end
                        else k <= k + 1'b1;
                    end else if (!p_v || p_rdy) begin
                        if (hit) begin
                            p_v   <= 1'b1;
                            p_key <= {e_f, DFW'(9'(f2) - 9'(e_f) + 9'(SI_DF)), DTW'(c - e_t - 13'd1)};
                            p_t1  <= e_t;
                        end
                        i <= i + 1'b1;
                    end
                end
                P_APP: begin
                    if (n == 2'd0) begin done <= 1'b1; st <= P_IDLE; end
                    else begin
                        tail <= tail + 1'b1;
                        if (k == n - 2'd1) begin done <= 1'b1; st <= P_IDLE; k <= '0; end
                        else k <= k + 1'b1;
                    end
                end
                default: st <= P_IDLE;
            endcase
        end
    end
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (rst_n && st == P_APP && n != 0)
        assert (tail - head < 9'(2 ** RA)) else $error("si_pair: ring full");
`endif
endmodule
