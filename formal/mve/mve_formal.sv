// mve (llm/rtl/mve.sv, guide 46): the matrix engine's DDR2 and bookkeeping rules, for any run.
// Small sizes (X 64 bytes, Y 8 rows, M 16, 3 reads in flight, 8-bit DDR2 word addresses); the
// CPU writes any register or buffer whenever it likes and starts ops at will; the bridge takes
// commands when it likes and answers reads, in order, any number of cycles later, with any data.
// Proved:
//   - a command offered to the bridge stays, unchanged, until taken (ddr_bridge relies on it)
//   - never more than MAXF reads in flight; no read left in flight when a MATVEC ends
//   - a MATVEC reads exactly ROWS x COLS/16 words, the ones it should, in order: row r's word b
//     at BASE/16 + r STRIDE/16 + b
//   - it writes Y[YOFF], Y[YOFF+1], ... Y[YOFF+ROWS-1], each once, in that order, and ends right
//     after the last
//   - STORE writes only (no reads) and a MATVEC only reads; nothing is offered while idle
//   - a GO with a bad configuration starts nothing and sets ERR
// Covers: a requantized MATVEC of 2 rows x 2 words with one read held back; a STORE that merges
// bytes into one word.
module mve_formal (
    input logic        clk,
    input logic        stb, we,
    input logic [15:0] a16,
    input logic [31:0] dat_w,
    input logic [3:0]  sel,
    input logic        c_ready,
    input logic        r_valid_in,
    input logic [127:0] r_data
);
    localparam int MAXF = 3, XB = 64, YN = 8, MB = 16, AW = 8;
    // mve's state encoding (st_t)
    localparam logic [2:0] S_DRAIN = 3'd1, S_MV = 3'd2, S_ST_MERGE = 3'd4, S_ST_WR = 3'd5, S_ST_LAST = 3'd6;
    logic init = 1'b1;
    always_ff @(posedge clk) init <= 1'b0;
    logic rst_n;
    assign rst_n = !init;

    logic ack, busy, c_valid, c_we;
    logic [31:0] dat_r;
    logic [AW-1:0] c_addr;
    logic [127:0] c_wdata;
    logic [15:0] c_wbe;
    logic [31:0] adr;
    assign adr = {16'h1800, a16};

    // the bridge answers only reads it has
    logic [3:0] out_n;
    logic r_valid;
    assign r_valid = r_valid_in && out_n != 0;
    always_ff @(posedge clk)
        if (!rst_n) out_n <= '0;
        else out_n <= out_n + 4'(c_valid && c_ready && !c_we) - 4'(r_valid);

    mve #(.AW(AW), .MAXF(MAXF), .XB(XB), .YN(YN), .MB(MB)) dut (
        .clk, .rst_n, .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r,
        .ddr_link_rst_n (rst_n), .ddr_calib (1'b1), .ddr_c_valid (c_valid), .ddr_c_ready (c_ready),
        .ddr_c_we (c_we), .ddr_c_addr (c_addr), .ddr_c_wdata (c_wdata), .ddr_c_wbe (c_wbe),
        .ddr_r_valid (r_valid), .ddr_r_data (r_data), .busy
    );

    // ---- the expected reads and Y writes of the MATVEC in progress
    logic [31:0] e_row, e_beat, e_y, nb, rows;
    logic        mv;
    assign mv = 3'(dut.st) == S_MV;
    assign nb = dut.cols_q >> 4;
    assign rows = dut.rows_q;

    always_ff @(posedge clk) begin
        if (!rst_n || 3'(dut.st) == S_DRAIN) begin
            e_row <= '0; e_beat <= '0; e_y <= '0;
        end else begin
            if (c_valid && c_ready && !c_we) begin
                if (e_beat == nb - 1) begin e_beat <= '0; e_row <= e_row + 1; end
                else e_beat <= e_beat + 1;
            end
            if (dut.y_we) e_y <= e_y + 1;
        end
    end

    logic past_ok = 1'b0;
    always_ff @(posedge clk) past_ok <= rst_n;
    logic [AW+16+128:0] cmd_q;
    logic held_q;
    always_ff @(posedge clk) begin
        held_q <= c_valid && !c_ready;
        cmd_q  <= {c_we, c_addr, c_wbe, c_wdata};
    end

    always_comb if (rst_n) begin
        // configuration registers only change while idle (the CPU's writes then are dropped)
        assert (dut.inflight == out_n);
        assert (dut.inflight <= MAXF);
        if (!busy) assert (!c_valid);
        if (c_valid && !c_we) begin
            assert (mv);
            assert (e_row < rows);
            assert (c_addr == AW'((dut.base_q >> 4) + e_row * (dut.stride_q >> 4) + e_beat));
        end
        if (c_valid && c_we) assert (!mv && (3'(dut.st) == S_ST_WR || 3'(dut.st) == S_ST_LAST));
        // the pipeline's flags: a last/first beat is a beat; empty outside a MATVEC
        assert (!dut.l1 || dut.v1);
        assert (!dut.l2 || dut.v2);
        assert (!dut.l3 || dut.v3);
        if (!mv) begin
            assert (out_n == 0);
            assert (!(dut.v1 || dut.v2 || dut.v3 || dut.v4 || dut.v5 || dut.v6 || dut.v7));
        end
        // registers don't change while busy, so an op's configuration stays the one GO checked
        if (dut.st != 3'd0 && dut.st != 3'd1) assert (dut.op_ok);
        if (dut.st != 3'd0 && dut.st != 3'd1) assert (dut.op_q == (dut.st != 3'd2));
        if (dut.go_q) assert (dut.st == 3'd0);
        if (mv) begin
            assert (e_beat < nb && dut.k_beat < nb);
            assert (e_row <= rows && (e_row < rows || e_beat == 0));
            // the issue counters agree with the shadow; the op's config was valid
            assert (dut.i_row == e_row && dut.i_beat == e_beat);
            assert (dut.i_row_addr == AW'((dut.base_q >> 4) + e_row * (dut.stride_q >> 4)));
            assert (dut.i_addr == AW'(dut.i_row_addr + e_beat));
            assert (dut.i_done == (e_row == rows));
            assert (rows != 0 && rows <= YN && nb != 0 && dut.yoff_q + rows <= YN);
            assert (e_y == dut.w_row && e_y < rows);
            if (dut.y_we) assert (dut.y_wa == 3'(dut.yoff_q + e_y));
            // rows finished in the pipeline never run ahead of the reads
            assert (dut.k_row <= e_row);
            assert (dut.k_row * nb + dut.k_beat + out_n == e_row * nb + e_beat);
            assert (dut.k_row - dut.w_row == 32'(dut.l1) + 32'(dut.l2) + 32'(dut.l3) + 32'(dut.v4) + 32'(dut.v5) + 32'(dut.v6) + 32'(dut.v7));
        end
    end

    always_ff @(posedge clk) if (rst_n && past_ok) begin
        if (held_q) assert (c_valid && {c_we, c_addr, c_wbe, c_wdata} == cmd_q);
        // a MATVEC ends only right after its last Y write, with nothing in flight
        if ($past(mv) && !mv) begin
            assert ($past(dut.y_we) && $past(e_y) == $past(rows) - 1);
            assert (out_n == 0);
        end
        // a bad GO: ERR, nothing starts
        if ($past(dut.go)) assert (dut.go_q && busy && dut.op_ok_q == $past(dut.op_ok));
        if ($past(dut.go_q) && !$past(dut.op_ok_q)) assert (!busy && dut.err_q);
    end

    // ---- covers
    logic saw_req = 1'b0, saw_merge = 1'b0;
    always_ff @(posedge clk) begin
        if (mv && dut.scale_q && rows == 2 && nb == 2 && c_valid && !c_ready) saw_req <= 1'b1;
        if (3'(dut.st) == S_ST_MERGE && dut.pend && dut.st_i == 2) saw_merge <= 1'b1;
    end
    always_ff @(posedge clk) if (rst_n && past_ok) begin
        cover (saw_req && $past(mv) && !mv);
        cover (saw_merge && 3'($past(dut.st)) == S_ST_LAST && !busy);
    end
endmodule
