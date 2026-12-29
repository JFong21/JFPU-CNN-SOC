// Network interface (docs/learn/66): a tile's CPU sends and receives packets through these
// registers, a Wishbone slave on the core's IO port (base 0x1000_0000 in each tile).
//
//   0x00 TXDATA  W  append a payload word to the packet being built (at most TXW words;
//                   one more sets TX_ERR and is dropped)
//   0x04 SEND    W  [31:28] dx [27:24] dy [7:0] tag: send the packet: a header (this tile as
//                   the source, len = words appended) and then the words. A destination
//                   outside the mesh sets TX_ERR and sends nothing (the words are dropped)
//   0x08 STATUS  R  [0] RX_AVAIL  a received word waits
//                   [1] TX_BUSY   the last packet is still going out
//                   [2] TX_ERR    sticky; write 1 to clear
//                   [3] RX_LAST   the next RXDATA word ends its packet
//                   [31:16] RX_COUNT words waiting
//   0x0C RXDATA  R  pop the next received word (a packet's header, then its payload); 0 if none
//   0x10 ID      R  [31:24] W  [23:16] H  [15:8] this tile's column  [7:0] its row
//   0x14 LED     RW [0] this tile's LED (the board shows which cores are busy)
//
// Packets go out whole: the words wait here until SEND, and then the packet streams out
// without a gap, so a packet never holds a link while its source dawdles (the network's
// liveness proof relies on that). While a packet goes out, a TXDATA or SEND write stalls the
// bus until it has gone. Received words wait in RXW words of block RAM; when that is full the
// network backs up into the mesh, so software must keep reading (docs/learn/66, "the one
// assumption").
module noc_ni import noc_pkg::*; #(
    parameter int W   = 4,
    parameter int H   = 4,
    parameter int X   = 0,
    parameter int Y   = 0,
    parameter int TXW = 64,              // payload words a packet can carry
    parameter int RXW = 512              // receive buffer words
)(
    input  logic        clk,
    input  logic        rst_n,
    // Wishbone slave (the core's IO port, already decoded to this block)
    input  logic        stb,
    input  logic        we,
    input  logic [4:0]  adr,             // byte address bits 4:0
    input  logic [31:0] dat_w,
    output logic        ack,
    output logic [31:0] dat_r,
    output logic        stall,
    // network
    output logic        inj_valid,
    input  logic        inj_ready,
    output flit_t       inj_flit,
    input  logic        ej_valid,
    output logic        ej_ready,
    input  flit_t       ej_flit,
    output logic        led
);
    localparam int TA = $clog2(TXW);

    logic [2:0] off;
    assign off = adr[4:2];
    wire unused_adr = &{1'b0, adr[1:0]};   // word registers

    // ---- transmit -----------------------------------------------------------------------
    logic [31:0]   tx_mem [TXW];
    logic [TA:0]   txn;                  // words appended
    logic [TA:0]   ptr;                  // next payload word to send
    logic          busy, in_hdr;         // a packet is going out; its header hasn't yet
    logic [31:0]   hdr;
    logic          err;

    assign stall = stb && busy && we && (off == 3'd0 || off == 3'd1);
    logic take;                          // a request is taken this cycle
    assign take  = stb && !stall;

    logic        sendw, dataw, bad_dest;
    assign dataw    = take && we && off == 3'd0;
    assign sendw    = take && we && off == 3'd1;
    assign bad_dest = 32'(dat_w[31:28]) >= W || 32'(dat_w[27:24]) >= H;

    assign inj_valid = busy;
    assign inj_flit  = in_hdr ? {txn == '0, hdr}
                              : {ptr == txn - 1'b1, tx_mem[ptr[TA-1:0]]};

    always_ff @(posedge clk)
        if (dataw && txn != (TA+1)'(TXW)) tx_mem[txn[TA-1:0]] <= dat_w;

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            txn <= '0; ptr <= '0; busy <= 1'b0; in_hdr <= 1'b0; hdr <= '0; err <= 1'b0;
        end else begin
            if (dataw) begin
                if (txn != (TA+1)'(TXW)) txn <= txn + 1'b1;
                else                     err <= 1'b1;
            end
            if (sendw) begin
                if (bad_dest) begin
                    err <= 1'b1;
                    txn <= '0;
                end else begin
                    busy   <= 1'b1;
                    in_hdr <= 1'b1;
                    ptr    <= '0;
                    hdr    <= {dat_w[31:24], 4'(X), 4'(Y), 8'(txn), dat_w[7:0]};
                end
            end
            if (take && we && off == 3'd2 && dat_w[2]) err <= 1'b0;
            if (busy && inj_ready) begin
                if (inj_flit[32]) begin
                    busy <= 1'b0;
                    txn  <= '0;
                end
                if (in_hdr) in_hdr <= 1'b0;
                else        ptr    <= ptr + 1'b1;
            end
        end

    // ---- receive ------------------------------------------------------------------------
    logic        rx_full, rx_empty, rx_pop;
    flit_t       rx_head;
    logic [$clog2(RXW+1):0] rx_cnt;
    assign ej_ready = !rx_full;
    assign rx_pop   = take && !we && off == 3'd3;

    noc_fifo #(.WIDTH(FW), .DEPTH(RXW)) u_rx (
        .clk, .rst_n,
        .push(ej_valid), .din(ej_flit), .full(rx_full),
        .pop(rx_pop), .dout(rx_head), .empty(rx_empty), .cnt(rx_cnt));

    // ---- register reads ---------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            ack <= 1'b0; dat_r <= '0; led <= 1'b0;
        end else begin
            ack <= take;
            if (take && we && off == 3'd5) led <= dat_w[0];
            if (take && !we)
                case (off)
                    3'd2:    dat_r <= {16'(rx_cnt), 12'd0, rx_head[32] && !rx_empty, err, busy,
                                       !rx_empty};
                    3'd3:    dat_r <= rx_empty ? 32'd0 : rx_head[31:0];
                    3'd4:    dat_r <= {8'(W), 8'(H), 8'(X), 8'(Y)};
                    3'd5:    dat_r <= {31'd0, led};
                    default: dat_r <= 32'd0;
                endcase
        end
endmodule
