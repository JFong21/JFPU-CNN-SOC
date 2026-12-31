// Everything but the network: the engine, the TRNG, the bench loop, the counters and the screen.
//
// Jobs come from the network side (j_go, while it holds the grant) or from the bench. The network
// may ask for key generation, encapsulation (ek in IN), decapsulation (c in IN, with the stored
// key) and loading a decapsulation key (dk in IN); the bench runs keygen -> encaps with its own ek
// -> decaps of that ciphertext, and checks the two shared keys match, over and over (SW14 or the
// 'B' command; SW13:12 the set, 3 = all three in turn).
//
// Checks before a network job runs (the status comes back at once):
//   det (seeds from the PC) without test mode (SW15)        ST_TESTMODE
//   the bench is on                                          ST_BENCH
//   decapsulation with no key of that set stored             ST_NOKEY
//   an unknown job or set                                    ST_BADREQ
// The network side's memory access (W, R, T) needs only the grant: the engine idle and no bench
// job starting; the bench waits while the grant is held.
module mk_core import mk_pkg::*; #(
    parameter int SEC_CYCLES = 50_000_000,
    parameter int TRNG_DIV   = 4
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        test_mode,
    input  logic        bench_sw,
    input  logic [1:0]  bench_set,
    // the network side
    input  logic        na_req,
    output logic        na_gnt,
    input  logic        n_we,
    input  logic [13:0] n_addr,
    input  logic [7:0]  n_wdata,
    output logic [7:0]  n_rdata,
    input  logic [7:0]  t_addr,
    output logic [7:0]  t_data,
    input  logic        j_go,
    input  logic [1:0]  j_ps,
    input  logic [2:0]  j_job,
    input  logic        j_det,
    output logic        j_done,
    output logic [3:0]  j_status,
    output logic [11:0] j_len,
    output logic [31:0] j_cyc,
    output logic [11:0] out_len,         // bytes of OUT the network may read
    input  logic        bench_on,
    input  logic        bench_off,
    output logic        bench,
    // counters for the network's 'Q' and the screen
    output logic [31:0] cnt [3][3],      // jobs done (OK) [set][keygen, encaps, decaps]
    output logic [31:0] last [3][3],     // their last clocks
    output logic [15:0] rate [3][3],     // in the last whole second
    output logic [31:0] n_jobs, n_err, n_ekbad, n_dkbad, n_pass, n_fail,
    output logic        key_v,
    output logic [1:0]  key_ps,
    output logic [2:0]  last_job,
    output logic [1:0]  last_ps,
    output logic [3:0]  last_st,
    output logic [31:0] last_cyc,
    output logic        trng_ok,
    output logic        trng_fail,
    output logic [1:0]  trng_why,
    output logic [31:0] trng_bits,
    output logic [15:0] trng_ones,
    output logic        busy
);
    // ---- TRNG ---------------------------------------------------------------------------------------
    logic [7:0] tr_addr_e, tr_data;
    logic       e_busy;
    mk_trng #(.DIV (TRNG_DIV)) u_trng (
        .clk, .rst_n, .rd_addr (e_busy ? tr_addr_e : t_addr), .rd_data (tr_data),
        .ok (trng_ok), .fail (trng_fail), .n_bits (trng_bits), .n_ones_win (trng_ones), .fail_why (trng_why)
    );
    assign t_data = tr_data;

    // ---- the engine ---------------------------------------------------------------------------------
    logic        e_start, e_det, e_done;
    logic [1:0]  e_ps;
    logic [2:0]  e_job;
    logic [3:0]  e_status;
    logic [11:0] e_len;
    mk_engine u_eng (
        .clk, .rst_n, .start (e_start), .ps (e_ps), .job (e_job), .det (e_det),
        .busy (e_busy), .done (e_done), .status (e_status), .out_len (e_len),
        .trng_ok, .tr_addr (tr_addr_e), .tr_data,
        .n_we (n_we && na_gnt), .n_addr, .n_wdata, .n_rdata
    );
    assign busy = e_busy;

    // ---- who runs next ----------------------------------------------------------------------------------
    typedef enum logic [2:0] {B_IDLE, B_KG, B_ENC, B_DEC, B_NET} bst_t;
    bst_t       bst;
    logic       bcmd;
    logic [1:0] bps, brot;
    logic [31:0] jc;                      // clocks of the running job
    logic       running;
    logic [1:0] r_ps;
    logic [2:0] r_job;
    logic       kv_was;                   // the key before a keygen or load began (put back if it
    logic [1:0] kps_was;                  // fails: KEY is only written after the job's checks pass)
    assign bench = bench_sw || bcmd;

    function automatic logic [1:0] kind(input logic [2:0] j);
        return (j == J_KEYGEN) ? 2'd0 : (j == J_ENC || j == J_ENC_KEY) ? 2'd1 : (j == J_LOAD) ? 2'd3 : 2'd2;
    endfunction

    logic [31:0] win [3][3];
    logic [31:0] sec;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bst <= B_IDLE; bcmd <= 1'b0; bps <= '0; brot <= '0; jc <= '0; running <= 1'b0; r_ps <= '0; r_job <= '0;
            kv_was <= 1'b0; kps_was <= '0;
            na_gnt <= 1'b0; e_start <= 1'b0; e_ps <= '0; e_job <= '0; e_det <= 1'b0;
            j_done <= 1'b0; j_status <= '0; j_len <= '0; j_cyc <= '0; out_len <= '0;
            for (int s = 0; s < 3; s++) for (int k = 0; k < 3; k++) begin
                cnt[s][k] <= '0; last[s][k] <= '0; rate[s][k] <= '0; win[s][k] <= '0;
            end
            sec <= '0;
            n_jobs <= '0; n_err <= '0; n_ekbad <= '0; n_dkbad <= '0; n_pass <= '0; n_fail <= '0;
            key_v <= 1'b0; key_ps <= '0; last_job <= '0; last_ps <= '0; last_st <= '0; last_cyc <= '0;
        end else begin
            e_start <= 1'b0; j_done <= 1'b0;
            if (bench_on) bcmd <= 1'b1;
            if (bench_off) bcmd <= 1'b0;
            if (running) jc <= jc + 1'b1;
            // the per-second rates
            if (sec == 32'(SEC_CYCLES - 1)) begin
                sec <= '0;
                for (int s = 0; s < 3; s++) for (int k = 0; k < 3; k++) begin
                    rate[s][k] <= (win[s][k] > 32'hFFFF) ? 16'hFFFF : 16'(win[s][k]);
                    win[s][k] <= '0;
                end
            end else sec <= sec + 1'b1;

            // a job has finished
            if (e_done) begin
                automatic logic [1:0] kd = kind(r_job);
                running <= 1'b0;
                last_job <= r_job; last_ps <= r_ps; last_st <= e_status; last_cyc <= jc + 1'b1;
                if (e_status == ST_OK && kd != 2'd3) begin
                    cnt[r_ps][kd] <= cnt[r_ps][kd] + 1'b1;
                    last[r_ps][kd] <= jc + 1'b1;
                    if (sec != 32'(SEC_CYCLES - 1)) win[r_ps][kd] <= win[r_ps][kd] + 1'b1;
                end
                if (r_job == J_KEYGEN || r_job == J_LOAD) begin
                    // a refused load (bad hash) or a keygen stopped by the TRNG check never
                    // reaches KEY, so the key that was there is still whole: keep it usable
                    if (e_status == ST_OK) begin key_v <= 1'b1; key_ps <= r_ps; end
                    else begin key_v <= kv_was; key_ps <= kps_was; end
                end
                if (bst == B_NET) begin
                    j_done <= 1'b1; j_status <= e_status; j_len <= e_len; j_cyc <= jc + 1'b1;
                    out_len <= (e_status == ST_OK) ? e_len : 12'd0;
                    n_jobs <= n_jobs + 1'b1;
                    if (e_status != ST_OK) n_err <= n_err + 1'b1;
                    if (e_status == ST_EK_BAD) n_ekbad <= n_ekbad + 1'b1;
                    if (e_status == ST_DK_BAD) n_dkbad <= n_dkbad + 1'b1;
                    bst <= B_IDLE;
                end else begin
                    out_len <= '0;       // OUT holds the bench's data now
                    case (bst)
                        B_KG:  if (e_status == ST_OK) bst <= B_ENC; else begin n_fail <= n_fail + 1'b1; bst <= B_IDLE; end
                        B_ENC: if (e_status == ST_OK) bst <= B_DEC; else begin n_fail <= n_fail + 1'b1; bst <= B_IDLE; end
                        default: begin   // B_DEC
                            if (e_status == ST_OK) n_pass <= n_pass + 1'b1; else n_fail <= n_fail + 1'b1;
                            bst <= B_IDLE;
                            brot <= (brot == 2'd2) ? 2'd0 : brot + 1'b1;
                        end
                    endcase
                end
            end

            // start the next job
            if (!e_busy && !e_start && !e_done && !running) begin
                if (bst == B_ENC || bst == B_DEC) begin
                    if (!na_gnt) begin
                        e_start <= 1'b1; e_ps <= bps; e_job <= (bst == B_ENC) ? J_ENC_KEY : J_DEC_OUT; e_det <= 1'b0;
                        running <= 1'b1; jc <= '0; r_ps <= bps; r_job <= (bst == B_ENC) ? J_ENC_KEY : J_DEC_OUT;
                    end
                end else if (bst == B_IDLE) begin
                    if (na_req) begin
                        na_gnt <= 1'b1;
                    end else if (bench && !na_gnt && trng_ok) begin
                        // (the bench waits for the TRNG's start-up test, and stops if it fails:
                        // a loop of refusals would only count failures that aren't the KEM's)
                        automatic logic [1:0] s = (bench_set == 2'd3) ? brot : bench_set;
                        bps <= s; bst <= B_KG; key_v <= 1'b0; kv_was <= key_v; kps_was <= key_ps;
                        e_start <= 1'b1; e_ps <= s; e_job <= J_KEYGEN; e_det <= 1'b0;
                        running <= 1'b1; jc <= '0; r_ps <= s; r_job <= J_KEYGEN;
                    end
                end
            end
            if (!na_req) na_gnt <= 1'b0;
            // a network job (with the grant held)
            if (j_go && na_gnt) begin
                automatic logic [3:0] pre = ST_OK;
                if (j_ps > 2'd2 || !(j_job == J_KEYGEN || j_job == J_ENC || j_job == J_DEC || j_job == J_LOAD))
                    pre = ST_BADREQ;
                else if (j_det && !test_mode)                          pre = ST_TESTMODE;
                else if (bench)                                        pre = ST_BENCH;
                else if (j_job == J_DEC && !(key_v && key_ps == j_ps)) pre = ST_NOKEY;
                if (pre != ST_OK) begin
                    j_done <= 1'b1; j_status <= pre; j_len <= '0; j_cyc <= '0;
                    n_jobs <= n_jobs + 1'b1; n_err <= n_err + 1'b1;
                end else begin
                    bst <= B_NET;
                    e_start <= 1'b1; e_ps <= j_ps; e_job <= j_job; e_det <= j_det;
                    running <= 1'b1; jc <= '0; r_ps <= j_ps; r_job <= j_job;
                    if (j_job == J_LOAD || j_job == J_KEYGEN) begin             // KEY is being rewritten
                        key_v <= 1'b0; kv_was <= key_v; kps_was <= key_ps;
                    end
                end
            end
        end
    end
endmodule
