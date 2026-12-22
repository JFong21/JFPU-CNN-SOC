// Formal harness for uart: the transmitter puts every byte on the wire, in order, as a
// correct 8N1 frame, and (in loopback) the receiver gets back exactly what was sent.
//
// Small parameters keep the proofs quick: DIV = 4 clocks per bit, 4-byte FIFOs. The RTL
// is the same for every DIV and depth; only counter widths change.
//
// The solver drives the bus freely. A free input "pick" marks one accepted DATA write as
// the watched byte; proving the properties for a byte the solver may pick anywhere proves
// them for every byte. (Same idea as watching one PE of the systolic array.)
//
// Proved (prove task, any number of cycles):
//   p_ack        ack exactly the cycle after stb
//   p_fifo       FIFO occupancy never exceeds the depth, so TX_FULL and the pointers agree
//   p_idle       the line is high whenever the transmitter is idle
//   p_order      the watched byte is the one the transmitter loads when its turn comes:
//                no byte is lost, duplicated or reordered on the way through the FIFO
//   p_frame      the watched byte goes out as start bit (0), 8 data bits LSB first, stop
//                bit (1), each exactly DIV clocks long
//   p_irq        irq is exactly RX_IE && RX_VALID || TX_IE && TX FIFO <= DEPTH/2 of the flops
//                (nothing combinational from the bus), so it is never late:
//   p_irq_pop    the read that pops the last waiting byte (none arriving, TX_IE off) leaves
//                irq low on that very edge
//   p_irq_off    an IRQ_EN write of 0 leaves irq low on that very edge
//   p_irq_fill   the write that fills the TX FIFO past half (RX_IE off, nothing sent on that
//                edge) leaves irq low on that very edge
// Checked to a bound (loopback task, txd wired to rxd, from reset):
//   p_loopback   the first byte received equals the first byte sent, with no framing error
module uart_formal #(
    parameter int DIV   = 4,
    parameter int DEPTH = 4,
    parameter bit LOOP  = 0
)(
    input logic        clk,
    input logic        rst_n,
    input logic        stb,
    input logic        we,
    input logic [31:0] adr,
    input logic [31:0] dat_w,
    input logic [3:0]  sel,
    input logic        rxd_in,
    input logic        pick
);
    localparam int AW = $clog2(DEPTH);
    localparam int CW = $clog2(DIV + 1);

    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume(!rst_n);

    logic ack, txd, rxd, irq;
    logic [31:0] dat_r;
    assign rxd = LOOP ? txd : rxd_in;
    uart #(.DIV(DIV), .FIFO_DEPTH(DEPTH)) dut (
        .clk(clk), .rst_n(rst_n), .stb(stb), .we(we), .adr(adr), .dat_w(dat_w), .sel(sel),
        .ack(ack), .dat_r(dat_r), .rxd(rxd), .txd(txd), .irq(irq)
    );

    // what the CPU's acknowledgement just did, for the p_irq_* checks one edge later
    logic pop_last_q, en_off_q, fill_q;
    always @(posedge clk) begin
        pop_last_q <= rst_n && dut.pop_rx && (dut.rx_wp - dut.rx_rp) == (AW+1)'(1) && !dut.rx_push
                      && !dut.irq_en[1];
        en_off_q   <= rst_n && stb && we && adr[3] && sel[0] && dat_w[1:0] == 2'b00;
        fill_q     <= rst_n && dut.push_tx && (dut.tx_wp - dut.tx_rp) == (AW+1)'(DEPTH / 2) && !dut.tx_pop
                      && !dut.irq_en[0];
    end

    logic stb_q, rst_q;
    always @(posedge clk) begin
        stb_q <= stb && rst_n;
        rst_q <= rst_n;
    end

    // ---- the watched byte -------------------------------------------------------------
    logic          w_wait;              // picked, not yet loaded into the shifter
    logic          w_send;              // on the wire
    logic [7:0]    w_data;
    logic [AW:0]   w_slot;              // its write pointer value
    logic [6:0]    m;                   // cycles since its start bit began
    logic [9:0]    frame;
    assign frame = {1'b1, w_data, 1'b0};

    always @(posedge clk) begin
        if (!rst_n) begin
            w_wait <= 1'b0;
            w_send <= 1'b0;
        end else begin
            if (dut.push_tx && pick && !w_wait && !w_send) begin
                w_wait <= 1'b1;
                w_data <= dat_w[7:0];
                w_slot <= dut.tx_wp;
            end
            if (w_wait && dut.tx_pop && dut.tx_rp == w_slot) begin
                w_wait <= 1'b0;
                w_send <= 1'b1;
                m      <= '0;
            end
            if (w_send) begin
                m <= m + 7'd1;
                if (m == 7'(10 * DIV - 1)) w_send <= 1'b0;
            end
        end
    end

    // where the frame is: bit b = m / DIV, and the TX counters
    logic [3:0] b;
    assign b = 4'(m / DIV);

    always @(*) begin
        if (rst_n && rst_q && !init) begin
            p_ack:  assert(ack == stb_q);
            p_irq:  assert(irq == ((dut.irq_en[0] && dut.rx_wp != dut.rx_rp)
                                   || (dut.irq_en[1] && (dut.tx_wp - dut.tx_rp) <= (AW+1)'(DEPTH / 2))));
            if (pop_last_q) p_irq_pop:  assert(!irq);
            if (en_off_q)   p_irq_off:  assert(!irq);
            if (fill_q)     p_irq_fill: assert(!irq);
            p_fifo: assert((dut.tx_wp - dut.tx_rp) <= (AW+1)'(DEPTH) && (dut.rx_wp - dut.rx_rp) <= (AW+1)'(DEPTH));
            if (!dut.tx_busy) p_idle: assert(txd);
            if (w_wait && dut.tx_pop && dut.tx_rp == w_slot) p_order: assert(dut.tx_sh[8:1] == w_data);
            if (w_send) p_frame: assert(txd == frame[b]);

            // helpers: the watched byte sits in its slot, inside the FIFO, until its turn
            if (w_wait) begin
                h_slot: assert(dut.txf[w_slot[AW-1:0]] == w_data);
                h_in:   assert((w_slot - dut.tx_rp) < (dut.tx_wp - dut.tx_rp)
                               || (dut.tx_pop && w_slot == dut.tx_rp));
            end
            // ...and once loaded the shifter walks through the frame in step with m
            if (w_send) begin
                h_m:    assert(m < 7'(10 * DIV));
                h_busy: assert(dut.tx_busy && !dut.tx_pop);
                h_bit:  assert(dut.tx_bit == b + 4'd1);
                h_cnt:  assert(dut.tx_cnt == CW'(DIV - 1 - (m % DIV)));
                h_sh:   assert(dut.tx_sh == ((frame >> (b + 4'd1)) | ~(10'h3ff >> (b + 4'd1))));
            end
            if (w_wait && dut.tx_pop && dut.tx_rp == w_slot) begin
                h_load: assert(dut.tx_busy && dut.tx_cnt == 0 && dut.tx_bit == 0);
            end
            if (dut.tx_pop) h_pop: assert(!dut.tx_empty && dut.tx_busy);
            if (dut.tx_busy) h_tb: assert(dut.tx_bit <= 4'd10);
            // the stop bit is loaded as a 1 at the top and ones shift in behind it, so the
            // last two bit periods and the gap before the start bit are all high
            if (dut.tx_busy) h_ones: assert((dut.tx_sh | (10'h3ff >> (dut.tx_bit + 4'd1))) == 10'h3ff);
            else             h_shidle: assert(dut.tx_sh == 10'h3ff);
            if (dut.tx_busy && (dut.tx_bit == 4'd0 || dut.tx_bit == 4'd10)) h_hi: assert(txd);
        end
    end

    // ---- loopback ----------------------------------------------------------------------
    logic [7:0] first_tx;
    logic       sent_one, got_one;
    always @(posedge clk) begin
        if (!rst_n) begin
            sent_one <= 1'b0;
            got_one  <= 1'b0;
        end else begin
            if (dut.tx_pop && !sent_one) begin
                sent_one <= 1'b1;
                first_tx <= dut.tx_sh[8:1];
            end
            if (dut.rx_push) got_one <= 1'b1;
        end
    end
    if (LOOP) begin : g_loop
        always @(*) if (rst_n && !init && dut.rx_push && !got_one) begin
            p_loopback: assert(sent_one && dut.rx_byte == first_tx);
        end
        always @(*) if (rst_n && !init && sent_one) p_noframing: assert(!dut.rx_hold);
        always @(*) c_loop: cover(rst_n && !init && dut.rx_push && dut.rx_byte == 8'hA5);
    end

    always @(*) c_irq: cover(rst_n && !init && pop_last_q && dut.irq_en == 2'b01);
    always @(*) c_frame: cover(rst_n && !init && w_send && m == 7'(10 * DIV - 1) && w_data == 8'h5A);
endmodule
