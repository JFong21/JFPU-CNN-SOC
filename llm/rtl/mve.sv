// The matrix-vector engine of the language-model build (LLM = 1, guide 46): a Wishbone slave in
// slot 8 (0x1800_0000, 64 KB window) with its own DDR2 command port. It streams an int8 matrix
// out of DDR2, 16 bytes a clock, and multiplies it by an int8 vector the CPU left in its X
// buffer; the int32 results land in its Y buffer for the CPU to read. It also writes bytes of
// the X buffer back to DDR2 (STORE), which is how the attention keys and values reach DDR2.
//
//   CPU --x bytes--> X buffer (4 KB) ----------------------+
//                                                         v
//   DDR2 --128-bit beats (row-major matrix)--> 16 x int8 multiply --> adder tree --> acc --+
//                                                                                         v
//        M buffer (per-row multipliers, loaded once) --> requantize (x A x M[r] / 2^(24+K)), ReLU
//                                                         --> Y buffer (1024 x int32) --> CPU
//
// At batch 1 a matrix-vector product uses each weight once, so it is bound by DDR2's bandwidth,
// not by multipliers: 16 multipliers already take every beat the DDR2 can deliver (~0.8 beats a
// clock at 81.25 MHz ui_clk), which is why this is a separate, narrow engine and not the
// detector's 16x16 array (guide 46, "Why not the systolic array"). The requantize step turns each
// row's int32 sum back into the model's fixed point here, as it comes out, because on the core
// that per-element work cost several times the product itself (Amdahl's law, guide 46).
//
// Registers (byte offsets; everything acks the next clock):
//   0x00 W CTRL    bit 0 GO: start OP with the registers below (ignored while BUSY)
//   0x00 R STATUS  0 BUSY (an op asked for or running), 1 DDR2 calibrated, 2 ERR (the last GO
//                  had a bad configuration and did nothing; cleared by the next GO)
//   0x04 RW OP     0 MATVEC: for r < ROWS: Y[YOFF + r] = sum over c < COLS of
//                     int8 DDR2[BASE + r*STRIDE + c] * int8 X[XOFF + c]
//                     (BASE, STRIDE, XOFF multiples of 16; COLS a multiple of 16, 16..4096;
//                     XOFF + COLS <= 4096; 1 <= ROWS, YOFF + ROWS <= 1024)
//                  1 STORE: for i < ROWS: DDR2 byte [BASE + i*STRIDE] = X[XOFF + i]
//                     (any BASE, STRIDE, XOFF; 1 <= ROWS, XOFF + ROWS <= 4096; bytes that fall in
//                     the same 16-byte DDR2 word one after another go in one write)
//   0x08 RW BASE   DDR2 byte address
//   0x0C RW STRIDE bytes from one row (or byte) to the next
//   0x10 RW ROWS
//   0x14 RW COLS
//   0x18 RW XOFF   X buffer byte offset
//   0x1C RW YOFF   Y buffer row
//   0x20 R  CYCLES clocks the last op was busy
//   0x24 R  WAIT   clocks of the last MATVEC with no DDR2 data arriving
//   0x28 R  TOTAL  clocks busy since reset
//   0x2C R  BEATS  DDR2 words read or written since reset
//   0x30 RW AM     requantize multiplier A, 0..32768
//   0x34 RW SCFG   [4:0] K (1..31), [8] SCALE: MATVEC writes requant(sum) instead of the sum,
//                  requant(s) = (mulh(s << 7, (A * M[MOFF + r]) << 1) + 2^(K-1)) >>> K (32-bit
//                  arithmetic, mulh = the high word of the signed 64-bit product: fw/llm_model.h
//                  llm_requant), [9] RELU: negative results written as 0. s << 7 wraps once
//                  |s| reaches 2^24, so a SCALE op is exact only up to COLS = 1024 of int8 x int8
//                  (the model's widest is 512); without SCALE every COLS is exact
//   0x38 RW MOFF   M buffer index of row 0's multiplier (SCALE: MOFF + ROWS <= 8192)
//   0x3C R  MAXABS the largest |Y| the last MATVEC wrote
//   0x2000-0x2FFF W  X buffer (bytes, any width; reads 0)
//   0x4000-0x7FFF R  Y buffer, word r = Y[r] (int32)
//   0x8000-0xBFFF W  M buffer: 8192 int16 multipliers, two a word (low half first; reads 0;
//                    write whole halves: a byte write fills its half from the same lanes)
// The X and M buffers take CPU writes even while BUSY: firmware must wait for BUSY to drop
// before it changes what an op reads. The register writes above are dropped while BUSY.
//
// DDR2: reads keep at most MAXF in flight (the bridge's and ddr_arb's answer FIFOs hold 64);
// answers come back in order with no backpressure. Reads still in flight when the engine is
// reset (the debugger's ndmreset) are counted on the bridge's own reset (ddr_link_rst_n) and a
// new op waits for them to drain, so their answers can't be taken for the new op's.
module mve #(
    parameter bit RD_REG = 0,       // reads answered from a flop, acked on the second cycle (guide 58)
    parameter int AW   = 23,
    parameter int MAXF = 48,
    parameter int XB   = 4096,      // X buffer bytes
    parameter int YN   = 1024,      // Y buffer rows
    parameter int MB   = 8192       // M buffer multipliers
)(
    input  logic          clk,
    input  logic          rst_n,
    // Wishbone slave
    input  logic          stb,
    input  logic          we,
    input  logic [31:0]   adr,
    input  logic [31:0]   dat_w,
    input  logic [3:0]    sel,
    output logic          ack,
    output logic [31:0]   dat_r,
    // DDR2 bridge command port
    input  logic          ddr_link_rst_n,
    input  logic          ddr_calib,
    output logic          ddr_c_valid,
    input  logic          ddr_c_ready,
    output logic          ddr_c_we,
    output logic [AW-1:0] ddr_c_addr,
    output logic [127:0]  ddr_c_wdata,
    output logic [15:0]   ddr_c_wbe,
    input  logic          ddr_r_valid,
    input  logic [127:0]  ddr_r_data,
    output logic          busy
);
    localparam int XW  = XB / 16;                 // X buffer words
    localparam int XA  = $clog2(XW);
    localparam int YA  = $clog2(YN);
    localparam int FW  = $clog2(MAXF + 1);
    localparam int BW  = $clog2(XB / 16 + 1);     // beats per row
    localparam int MA  = $clog2(MB);

    // ---- registers ----------------------------------------------------------------------------
    logic        op_q, err_q;
    logic [31:0] base_q, stride_q, rows_q, cols_q, xoff_q, yoff_q, moff_q;
    logic [16:0] am_q;
    logic [4:0]  k_q;
    logic        scale_q, relu_q;
    logic [31:0] maxabs;
    logic [31:0] cyc_last, wait_last, cyc_total, beats_total;
    logic        go, go_q, op_ok_q;

    typedef enum logic [2:0] {S_IDLE, S_DRAIN, S_MV, S_ST_RD, S_ST_MERGE, S_ST_WR, S_ST_LAST} st_t;
    st_t st;
    assign busy = st != S_IDLE || go_q;     // go_q: the GO's configuration check, one clock

    logic in_x, in_y, in_m;
    assign in_x = adr[15:12] == 4'h2;
    assign in_y = adr[15:14] == 2'b01;
    assign in_m = adr[15:14] == 2'b10;

    // a GO's configuration is checked here (op_ok, registered: its 32-bit compares are a long path)
    // and the op doesn't start if it fails. The registers can't change between GO and the check:
    // busy is already 1 in the clock in between.
    logic op_ok;
    always_comb begin
        if (!op_q)
            op_ok = base_q[3:0] == 0 && stride_q[3:0] == 0 && xoff_q[3:0] == 0 && cols_q[3:0] == 0
                    && cols_q != 0 && cols_q <= 32'(XB) && xoff_q <= 32'(XB) - cols_q
                    && rows_q != 0 && rows_q <= 32'(YN) && yoff_q <= 32'(YN) - rows_q
                    && (!scale_q || (k_q != 0 && am_q <= 17'd32768 && rows_q <= 32'(MB) && moff_q <= 32'(MB) - rows_q));
        else
            op_ok = rows_q != 0 && rows_q <= 32'(XB) && xoff_q <= 32'(XB) - rows_q;
    end

    // Y buffer: the engine writes, the CPU reads (registered: the data is there with the ack)
    logic [31:0]   ymem [YN];
    logic          y_we;
    logic [YA-1:0] y_wa;
    logic [31:0]   y_wd, y_q;
    always_ff @(posedge clk) begin
        if (y_we) ymem[y_wa] <= y_wd;
        y_q <= ymem[adr[YA+1:2]];
    end

    // X buffer: the CPU writes bytes, the engine reads 16 at a time
    logic [127:0]  xmem [XW];
    logic [XA-1:0] x_ra;
    logic [127:0]  x_q;
    logic [15:0]   x_be;
    assign x_be = 16'(sel) << {adr[3:2], 2'b00};
    always_ff @(posedge clk) begin
        if (stb && we && in_x)
            for (int b = 0; b < 16; b++)
                if (x_be[b]) xmem[adr[XA+3:4]][8*b +: 8] <= dat_w[8*b[1:0] +: 8];
        x_q <= xmem[x_ra];
    end

    // M buffer: the CPU writes, the requantize stage reads one multiplier a row
    // stored as 32-bit words, two multipliers each, with a write enable per half: one write
    // port, so Vivado can map it to block RAM (two 16-bit writes a cycle it can't)
    logic [31:0]        mmem [MB / 2];
    logic [MA-1:0]      m_ra;
    logic [31:0]        m_w;
    logic               m_hi;
    logic signed [15:0] m_q;
    always_ff @(posedge clk) begin
        if (stb && we && in_m) begin
            if (sel[0] || sel[1]) mmem[adr[MA:2]][15:0]  <= dat_w[15:0];
            if (sel[2] || sel[3]) mmem[adr[MA:2]][31:16] <= dat_w[31:16];
        end
        m_w  <= mmem[m_ra[MA-1:1]];
        m_hi <= m_ra[0];
    end
    assign m_q = m_hi ? m_w[31:16] : m_w[15:0];

    logic        rd_y_q;
    logic [31:0] reg_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_y_q <= 1'b0; reg_q <= '0;
            op_q <= 1'b0; base_q <= '0; stride_q <= '0; rows_q <= '0; cols_q <= '0;
            xoff_q <= '0; yoff_q <= '0; moff_q <= '0; am_q <= '0; k_q <= '0; scale_q <= 1'b0; relu_q <= 1'b0;
        end else begin
            rd_y_q <= stb && !we && in_y;
            if (stb && we && adr[15:12] == 0 && !busy)
                case (adr[5:2])
                    4'h1: op_q     <= dat_w[0];
                    4'h2: base_q   <= dat_w;
                    4'h3: stride_q <= dat_w;
                    4'h4: rows_q   <= dat_w;
                    4'h5: cols_q   <= dat_w;
                    4'h6: xoff_q   <= dat_w;
                    4'h7: yoff_q   <= dat_w;
                    4'hC: am_q     <= dat_w[16:0];
                    4'hD: {relu_q, scale_q, k_q} <= {dat_w[9], dat_w[8], dat_w[4:0]};
                    4'hE: moff_q   <= dat_w;
                    default: ;
                endcase
            if (stb && !we)
                case ({adr[15:12] != 0 || adr[11:6] != 0, adr[5:2]})
                    5'h00: reg_q <= {29'd0, err_q, ddr_calib, busy};
                    5'h01: reg_q <= {31'd0, op_q};
                    5'h02: reg_q <= base_q;
                    5'h03: reg_q <= stride_q;
                    5'h04: reg_q <= rows_q;
                    5'h05: reg_q <= cols_q;
                    5'h06: reg_q <= xoff_q;
                    5'h07: reg_q <= yoff_q;
                    5'h08: reg_q <= cyc_last;
                    5'h09: reg_q <= wait_last;
                    5'h0A: reg_q <= cyc_total;
                    5'h0B: reg_q <= beats_total;
                    5'h0C: reg_q <= {15'd0, am_q};
                    5'h0D: reg_q <= {22'd0, relu_q, scale_q, 3'd0, k_q};
                    5'h0E: reg_q <= moff_q;
                    5'h0F: reg_q <= maxabs;
                    default: reg_q <= '0;
                endcase
        end
    end
    // RD_REG (soc_fabric, for 100 MHz, guide 58): every read is answered a clock later, from a
    // flop, so the Y buffer's block RAM clock-to-out stops at that flop instead of running on
    // through the bus into the CPU. soc_bus slow_rd acks slot 8's reads on the second cycle then
    if (RD_REG) begin : g_rd_reg
        logic rd_q;
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin ack <= 1'b0; rd_q <= 1'b0; end
            else begin
                ack  <= (stb && we) || rd_q;
                rd_q <= stb && !we;
            end
        end
        always_ff @(posedge clk) dat_r <= rd_y_q ? y_q : reg_q;
    end else begin : g_rd_now
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n) ack <= 1'b0;
            else        ack <= stb;
        assign dat_r = rd_y_q ? y_q : reg_q;
    end
    assign go = stb && we && adr[15:12] == 0 && adr[5:2] == 4'h0 && dat_w[0] && st == S_IDLE && !go_q;

    // ---- reads in flight (reset with the bridge, not with the engine) -------------------------
    logic [FW-1:0] inflight;
    logic          rd_issue;
    always_ff @(posedge clk or negedge ddr_link_rst_n) begin
        if (!ddr_link_rst_n) inflight <= '0;
        else inflight <= inflight + FW'(rd_issue) - FW'(ddr_r_valid);
    end

    // ---- MATVEC: issue side -------------------------------------------------------------------
    logic [BW-1:0] nb;                   // beats per row
    logic [BW-1:0] i_beat;
    logic [31:0]   i_row;
    logic [AW-1:0] i_addr, i_row_addr;
    logic          i_done;
    assign nb = BW'(cols_q >> 4);
    assign rd_issue = st == S_MV && !i_done && inflight < FW'(MAXF) && ddr_c_ready;

    // STORE state
    logic [31:0]   st_i;                // byte being stored
    logic [31:0]   st_addr;             // its DDR2 byte address
    logic          pend;                // a write word being gathered
    logic [AW-1:0] pend_word;
    logic [127:0]  pend_data;
    logic [15:0]   pend_be;
    logic [7:0]    st_byte;

    // ---- MATVEC: consume side (a pipeline, no backpressure): beats 1-3, row sums 3, requantize
    // 4-8 -----------------------------------------------------------------------------------
    logic [BW-1:0] k_beat;
    logic [31:0]   k_row;               // rows whose last beat has arrived
    logic          v1, v2, v3, f1, f2, f3, l1, l2, l3;
    logic [127:0]  d1;
    logic signed [15:0] p2 [16];
    logic signed [17:0] s3 [4];
    logic signed [31:0] acc, acc_n;
    logic [31:0]   w_row;               // rows written to Y
    logic [31:0]   c2;                  // rows whose last beat has passed stage 2 (M read address)
    logic          v4, v5, v6, v7;
    logic signed [31:0] a4, a5, a6, h6, c4, yo, y7, rnd;
    logic signed [63:0] p5;
    logic [31:0]   yabs;
    logic          take;
    assign take = st == S_MV && ddr_r_valid;

    always_comb begin
        x_ra = '0;
        if (st == S_MV) x_ra = XA'((xoff_q >> 4) + 32'(k_beat));
        else            x_ra = XA'((xoff_q + st_i) >> 4);
    end

    always_ff @(posedge clk) begin
        d1 <= ddr_r_data;
        for (int b = 0; b < 16; b++)
            p2[b] <= $signed(d1[8*b +: 8]) * $signed(x_q[8*b +: 8]);
        for (int g = 0; g < 4; g++)
            s3[g] <= 18'(p2[4*g]) + 18'(p2[4*g+1]) + 18'(p2[4*g+2]) + 18'(p2[4*g+3]);
    end
    assign acc_n = (f3 ? 32'sd0 : acc) + 32'(s3[0]) + 32'(s3[1]) + 32'(s3[2]) + 32'(s3[3]);
    // requantize: the row's multiplier is read as its last beat passes stage 2 and is there
    // with the finished sum in stage 3
    assign m_ra = MA'(moff_q + c2);
    always_ff @(posedge clk) begin
        a4 <= acc_n;
        c4 <= $signed({15'd0, am_q}) * m_q;                     // A M < 2^30
        a5 <= a4;
        p5 <= $signed(a4 <<< 7) * $signed(c4 <<< 1);
        a6 <= a5;
        h6 <= p5[63:32];
        rnd <= 32'sd1 <<< (k_q - 1'b1);                         // k_q holds still during an op
        y7 <= yo;                                               // round, shift, ReLU: one stage
    end
    always_comb begin
        yo = scale_q ? (h6 + rnd) >>> k_q : a6;
        if (relu_q && yo < 0) yo = '0;
        yabs = y7 < 0 ? 32'(-y7) : 32'(y7);
    end
    assign y_we  = v7;
    assign y_wa  = YA'(yoff_q + w_row);
    assign y_wd  = y7;

    // ---- STORE -----------------------------------------------------------------------------------
    assign st_byte = x_q[8*((xoff_q[3:0] + st_i[3:0]) & 4'hF) +: 8];

    // ---- DDR2 command ------------------------------------------------------------------------
    assign ddr_c_valid = (st == S_MV && !i_done && inflight < FW'(MAXF)) || st == S_ST_WR || st == S_ST_LAST;
    assign ddr_c_we    = st != S_MV;
    assign ddr_c_addr  = st == S_MV ? i_addr : pend_word;
    assign ddr_c_wdata = pend_data;
    assign ddr_c_wbe   = pend_be;

    // ---- control -------------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; err_q <= 1'b0; go_q <= 1'b0; op_ok_q <= 1'b0;
            i_beat <= '0; i_row <= '0; i_addr <= '0; i_row_addr <= '0; i_done <= 1'b0;
            k_beat <= '0; k_row <= '0; w_row <= '0; acc <= '0; c2 <= '0; maxabs <= '0;
            {v1, v2, v3, f1, f2, f3, l1, l2, l3, v4, v5, v6, v7} <= '0;
            st_i <= '0; st_addr <= '0; pend <= 1'b0; pend_word <= '0; pend_data <= '0; pend_be <= '0;
            cyc_last <= '0; wait_last <= '0; cyc_total <= '0; beats_total <= '0;
        end else begin
            go_q    <= go;
            op_ok_q <= op_ok;
            // the consume pipeline's flags
            v1 <= take;
            f1 <= take && k_beat == 0;
            l1 <= take && k_beat == nb - 1'b1;
            {v2, f2, l2} <= {v1, f1, l1};
            {v3, f3, l3} <= {v2, f2, l2};
            {v4, v5, v6, v7} <= {v3 && l3, v4, v5, v6};
            if (v3) acc <= acc_n;
            if (v2 && l2) c2 <= c2 + 1;
            if (y_we) begin
                w_row <= w_row + 1;
                if (yabs > maxabs) maxabs <= yabs;
            end
            if (take) begin
                if (k_beat == nb - 1'b1) begin
                    k_beat <= '0;
                    k_row  <= k_row + 1;
                end else k_beat <= k_beat + 1'b1;
            end
            if (st != S_IDLE) cyc_total <= cyc_total + 1;
            if (ddr_c_valid && ddr_c_ready) beats_total <= beats_total + 1;

            case (st)
                S_IDLE: if (go_q) begin
                    err_q <= !op_ok_q;
                    if (op_ok_q) begin
                        st <= S_DRAIN;
                        cyc_last <= '0;
                        wait_last <= '0;
                    end
                end
                S_DRAIN: begin
                    cyc_last <= cyc_last + 1;
                    if (inflight == 0) begin
                        i_beat <= '0; i_row <= '0; i_done <= 1'b0;
                        i_addr <= AW'(base_q >> 4); i_row_addr <= AW'(base_q >> 4);
                        k_beat <= '0; k_row <= '0; w_row <= '0; c2 <= '0; maxabs <= '0;
                        st_i <= '0; st_addr <= base_q; pend <= 1'b0;
                        st <= op_q ? S_ST_RD : S_MV;
                    end
                end
                S_MV: begin
                    cyc_last <= cyc_last + 1;
                    if (!ddr_r_valid) wait_last <= wait_last + 1;
                    if (rd_issue) begin
                        if (i_beat == nb - 1'b1) begin
                            i_beat     <= '0;
                            i_row      <= i_row + 1;
                            i_row_addr <= i_row_addr + AW'(stride_q >> 4);
                            i_addr     <= i_row_addr + AW'(stride_q >> 4);
                            if (i_row == rows_q - 1) i_done <= 1'b1;
                        end else begin
                            i_beat <= i_beat + 1'b1;
                            i_addr <= i_addr + 1'b1;
                        end
                    end
                    // done when the last row is in Y
                    if (y_we && w_row == rows_q - 1) st <= S_IDLE;
                end
                // STORE: read the byte (x_q next clock), then merge it or first write what's gathered
                S_ST_RD: begin
                    cyc_last <= cyc_last + 1;
                    st <= S_ST_MERGE;
                end
                S_ST_MERGE: begin
                    cyc_last <= cyc_last + 1;
                    if (pend && pend_word != AW'(st_addr >> 4)) st <= S_ST_WR;
                    else begin
                        pend      <= 1'b1;
                        pend_word <= AW'(st_addr >> 4);
                        pend_data <= ((pend ? pend_data : 128'd0) & ~(128'hFF << {st_addr[3:0], 3'b000}))  // a later byte
                                     | (128'(st_byte) << {st_addr[3:0], 3'b000});          // to the same place wins
                        pend_be   <= (pend ? pend_be : 16'd0) | (16'd1 << st_addr[3:0]);
                        if (st_i == rows_q - 1) st <= S_ST_LAST;
                        else begin
                            st_i    <= st_i + 1;
                            st_addr <= st_addr + stride_q;
                            st      <= S_ST_RD;
                        end
                    end
                end
                S_ST_WR: begin          // write the gathered word, then merge the byte in hand
                    cyc_last <= cyc_last + 1;
                    if (ddr_c_ready) begin
                        pend <= 1'b0;
                        st   <= S_ST_MERGE;
                    end
                end
                S_ST_LAST: begin        // write the last word
                    cyc_last <= cyc_last + 1;
                    if (ddr_c_ready) begin
                        pend <= 1'b0;
                        st   <= S_IDLE;
                    end
                end
                default: st <= S_IDLE;
            endcase
        end
    end

`ifndef SYNTHESIS
    /* verilator lint_off SYNCASYNCNET */
    always_ff @(posedge clk)
        if (ddr_link_rst_n && ddr_r_valid && inflight == 0) $error("mve: DDR2 data with no read in flight");
    /* verilator lint_on SYNCASYNCNET */
`endif
endmodule
