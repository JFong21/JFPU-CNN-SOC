// UART, 8N1, for talking to a PC over the Nexys A7's USB-serial bridge.
// Base 0x1700_0000:
//   0x00 DATA    W  queue a byte for transmit (dropped if TX_FULL)
//                R  pop the oldest received byte (bits 7:0); 0 if the FIFO is empty
//   0x04 STATUS  R  [0] RX_VALID  a byte is waiting
//                   [1] TX_FULL   the transmit FIFO is full
//                   [2] RX_OVERRUN a byte arrived with the receive FIFO full (sticky)
//                   [3] TX_IDLE   nothing queued and the line is idle
//                W  write 1 to bit 2 to clear RX_OVERRUN
//   0x08 IRQ_EN  RW [0] RX_IE  interrupt while a received byte waits (RX_VALID)
//                   [1] TX_IE  interrupt while the transmit FIFO is at most half full
//                   (reset: IRQ_EN_RESET; anything at 0x0C aliases IRQ_EN)
// Both directions have a FIFO of FIFO_DEPTH bytes. DIV = clock cycles per bit.
// irq (the core's machine external interrupt, ORed with any other device's) is
// RX_IE && RX_VALID || TX_IE && TX FIFO <= FIFO_DEPTH/2: compares of the FIFO pointer and
// enable flops (no other logic), so the access that acknowledges it (the read that pops the
// last byte, the write that fills the FIFO past half, the IRQ_EN write) drops it on the same
// edge, which the core needs (ip/riscv-core/docs/interrupts.md, "Wiring the external interrupt").
module uart #(
    parameter int DIV        = 100,       // 100 MHz / 1 Mbaud
    parameter int FIFO_DEPTH = 64,
    parameter logic [1:0] IRQ_EN_RESET = 2'b01   // the console: RX on, as fw/irqdemo.c expects
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        stb,
    input  logic        we,
    input  logic [31:0] adr,
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    output logic        ack,
    output logic [31:0] dat_r,
    input  logic        rxd,             // from the PC
    output logic        txd,             // to the PC
    output logic        irq
);
    localparam int AW = $clog2(FIFO_DEPTH);
    localparam int CW = $clog2(DIV + 1);

    logic [1:0] off;                     // 0 DATA, 1 STATUS, 2-3 IRQ_EN
    assign off = adr[3:2];

    // ---- FIFOs -------------------------------------------------------------------
    logic [7:0]  rxf [FIFO_DEPTH];
    logic [7:0]  txf [FIFO_DEPTH];
    logic [AW:0] rx_wp, rx_rp, tx_wp, tx_rp;
    logic        rx_empty, rx_full, tx_empty, tx_full;
    assign rx_empty = rx_wp == rx_rp;
    assign rx_full  = (rx_wp - rx_rp) == (AW+1)'(FIFO_DEPTH);
    assign tx_empty = tx_wp == tx_rp;
    assign tx_full  = (tx_wp - tx_rp) == (AW+1)'(FIFO_DEPTH);
    logic [1:0]  irq_en;                 // [0] RX_IE, [1] TX_IE
    logic [AW:0] tx_used;
    assign tx_used  = tx_wp - tx_rp;
    assign irq      = (irq_en[0] && !rx_empty) || (irq_en[1] && tx_used <= (AW+1)'(FIFO_DEPTH / 2));

    logic       rx_push, tx_pop;
    logic [7:0] rx_byte;
    logic       overrun, tx_busy;

    logic pop_rx, push_tx;
    assign pop_rx  = stb && !we && off == 2'd0 && !rx_empty;
    assign push_tx = stb && we && off == 2'd0 && sel[0] && !tx_full;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_wp <= '0; rx_rp <= '0; tx_wp <= '0; tx_rp <= '0;
            overrun <= 1'b0;
            irq_en <= IRQ_EN_RESET;
            ack <= 1'b0;
        end else begin
            ack <= stb;
            if (rx_push) begin
                if (rx_full) overrun <= 1'b1;
                else         rx_wp   <= rx_wp + 1'b1;
            end
            if (pop_rx)  rx_rp <= rx_rp + 1'b1;
            if (push_tx) tx_wp <= tx_wp + 1'b1;
            if (tx_pop)  tx_rp <= tx_rp + 1'b1;
            if (stb && we && off == 2'd1 && sel[0] && dat_w[2]) overrun <= 1'b0;
            if (stb && we && off[1] && sel[0]) irq_en <= dat_w[1:0];
        end
    end
    always_ff @(posedge clk) begin
        if (rx_push && !rx_full) rxf[rx_wp[AW-1:0]] <= rx_byte;
        if (push_tx)             txf[tx_wp[AW-1:0]] <= dat_w[7:0];
    end

    always_ff @(posedge clk) begin
        if (stb && !we)
            dat_r <= off[1]   ? {30'd0, irq_en} :
                     off[0]   ? {28'd0, tx_empty && !tx_busy, overrun, tx_full, !rx_empty} :
                     rx_empty ? 32'd0 : {24'd0, rxf[rx_rp[AW-1:0]]};
    end

    // ---- receiver ------------------------------------------------------------------
    logic       rx_s1, rx_s2;
    logic [CW-1:0] rx_cnt;
    logic [3:0] rx_bit;
    logic [7:0] rx_sh;
    logic       rx_busy;
    logic       rx_hold;                      // after a framing error: wait for the line to idle
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_s1 <= 1'b1; rx_s2 <= 1'b1;
            rx_busy <= 1'b0; rx_push <= 1'b0; rx_hold <= 1'b0;
            rx_cnt <= '0; rx_bit <= '0;
        end else begin
            rx_s1   <= rxd;
            rx_s2   <= rx_s1;
            rx_push <= 1'b0;
            if (rx_hold) begin
                if (rx_s2) rx_hold <= 1'b0;
            end else if (!rx_busy) begin
                if (!rx_s2) begin                     // start bit edge
                    rx_busy <= 1'b1;
                    rx_cnt  <= CW'(DIV / 2);          // sample mid-bit
                    rx_bit  <= '0;
                end
            end else if (rx_cnt != 0) begin
                rx_cnt <= rx_cnt - 1'b1;
            end else begin
                rx_cnt <= CW'(DIV - 1);
                rx_bit <= rx_bit + 4'd1;
                if (rx_bit == 4'd0) begin
                    if (rx_s2) rx_busy <= 1'b0;       // glitch, not a start bit
                end else if (rx_bit <= 4'd8) begin
                    rx_sh <= {rx_s2, rx_sh[7:1]};
                end else begin                        // stop bit
                    rx_busy <= 1'b0;
                    if (rx_s2) begin
                        rx_push <= 1'b1;
                        rx_byte <= rx_sh;
                    end else begin
                        rx_hold <= 1'b1;              // framing error / break: byte dropped
                    end
                end
            end
        end
    end

    // ---- transmitter ---------------------------------------------------------------
    logic [CW-1:0] tx_cnt;
    logic [3:0]    tx_bit;
    logic [9:0]    tx_sh;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            txd <= 1'b1; tx_busy <= 1'b0; tx_pop <= 1'b0;
            tx_cnt <= '0; tx_bit <= '0; tx_sh <= '1;
        end else begin
            tx_pop <= 1'b0;
            if (!tx_busy) begin
                if (!tx_empty && !tx_pop) begin
                    tx_sh   <= {1'b1, txf[tx_rp[AW-1:0]], 1'b0};
                    tx_pop  <= 1'b1;
                    tx_busy <= 1'b1;
                    tx_cnt  <= '0;
                    tx_bit  <= '0;
                end
            end else if (tx_cnt != 0) begin
                tx_cnt <= tx_cnt - 1'b1;
            end else if (tx_bit == 4'd10) begin
                tx_busy <= 1'b0;
            end else begin
                txd    <= tx_sh[0];
                tx_sh  <= {1'b1, tx_sh[9:1]};
                tx_bit <= tx_bit + 4'd1;
                tx_cnt <= CW'(DIV - 1);
            end
        end
    end
endmodule
