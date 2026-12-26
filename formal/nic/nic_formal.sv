// Formal harness for the Ethernet controller's two rings (nic/rtl/nic.sv, guide 45).
//
// The bus clock and eth_clk are free inputs (sby multiclock): either may tick any number of times
// between two ticks of the other, at any phase, and the reset may come at any moment. The bus
// and the RMII receive pins are free too. What must hold whatever they do:
//   - every Gray pointer is the Gray code of its binary pointer (the binary pointers only ever
//     step by one, so a Gray pointer changes one bit at a time and a synchronizer sampling it
//     mid-change sees the old or the new value, never a third);
//   - receive ring: going round from the CPU's oldest frame, the pointer copies come in order
//     (CPU's read pointer as the MAC sees it <= read pointer <= write pointer as the CPU sees it
//     <= write pointer), spanning at most RX_SLOTS: the MAC can never get a lap ahead;
//   - the MAC writes a buffer only while it is not one the CPU holds (rx_on => a free buffer);
//   - transmit ring: the same chain, at most TX_SLOTS queued; TXSEND never overwrites the length
//     of a queued frame; the MAC sends only a queued frame.
// The proof is k-induction; the chains are the inductive invariant the pointers need.
// cover: a frame is received and kept, the CPU sees and frees it, a frame goes out.
module nic_formal (
    input logic        clk,
    input logic        eth_clk,
    input logic        rst_n,
    input logic        stb,
    input logic        we,
    input logic [31:0] adr,
    input logic [31:0] dat_w,
    input logic [3:0]  sel,
    input logic        crs_dv,
    input logic [1:0]  rxd,
    input logic        mdio_i
);
    localparam int RXS = 8, TXS = 4;
    logic        ack, irq, tx_en, phy_rst_n, mdc, mdio_o, mdio_oe;
    logic [31:0] dat_r;
    logic [1:0]  txd;

    nic #(.RX_SLOTS (RXS), .TX_SLOTS (TXS), .MIN_FRAME (5), .MAX_FRAME (40), .MIN_LEN (4)) dut (
        .clk, .rst_n, .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r, .irq,
        .eth_clk, .rmii_crs_dv (crs_dv), .rmii_rxd (rxd), .rmii_tx_en (tx_en), .rmii_txd (txd),
        .phy_rst_n, .mdc, .mdio_o, .mdio_oe, .mdio_i
    );

    // start in reset, then run. (A reset in mid-run clears both sides together; it is left out
    // here because the solver's model of an asynchronous reset acts a step late, and a reset
    // that reaches the eth_clk side through its synchronizer a step after the bus side shows
    // a mixed state that the hardware never has outside reset.)
    // The reset is held for two edges of each clock, so it has reached both sides.
    logic [1:0] init_c = 2'd0, init_e = 2'd0;
    logic       init;
    always @(posedge clk)     if (init_c != 2'd3) init_c <= init_c + 2'd1;
    always @(posedge eth_clk) if (init_e != 2'd3) init_e <= init_e + 2'd1;
    assign init = init_c != 2'd3 || init_e != 2'd3;
    always @(*) assume (init ? !rst_n : rst_n);

    function automatic logic [3:0] g4(input logic [3:0] b); return b ^ (b >> 1); endfunction
    function automatic logic [2:0] g3(input logic [2:0] b); return b ^ (b >> 1); endfunction
    function automatic logic [3:0] b4(input logic [3:0] g);
        return {g[3], g[3] ^ g[2], g[3] ^ g[2] ^ g[1], g[3] ^ g[2] ^ g[1] ^ g[0]};
    endfunction
    function automatic logic [2:0] b3(input logic [2:0] g);
        return {g[2], g[2] ^ g[1], g[2] ^ g[1] ^ g[0]};
    endfunction
    // distance going forward round the ring from b to a (8 bits wide, so a sum of five can't wrap)
    function automatic logic [7:0] d4(input logic [3:0] a, input logic [3:0] b); return 8'(4'(a - b)); endfunction
    function automatic logic [7:0] d3(input logic [2:0] a, input logic [2:0] b); return 8'(3'(a - b)); endfunction

    // receive ring: rp_e2 <= rp_e1 <= rp <= wp_c2 <= wp_c1 <= wp
    logic [3:0] wp, rp, wc1, wc2, re1, re2;
    assign wp  = dut.rx_wp;
    assign rp  = dut.rx_rp;
    assign wc1 = b4(dut.rx_wpg_1);
    assign wc2 = b4(dut.rx_wpg_2);
    assign re1 = b4(dut.rx_rpg_1);
    assign re2 = b4(dut.rx_rpg_2);
    // transmit ring: rp_c2 <= rp_c1 <= rp <= wp_e2 <= wp_e1 <= wp
    logic [2:0] twp, trp, tc1, tc2, te1, te2;
    assign twp = dut.tx_wp;
    assign trp = dut.tx_rp;
    assign tc1 = b3(dut.tx_rpg_1);
    assign tc2 = b3(dut.tx_rpg_2);
    assign te1 = b3(dut.tx_wpg_1);
    assign te2 = b3(dut.tx_wpg_2);

    // The invariants, as wires. They are checked at every edge of either clock (on the values
    // just before it): every state change happens at one of those edges (or in reset).
    logic i_txgo, i_erst, i_rx_gray, i_tx_gray, i_rx_chain, i_tx_chain, i_rx_free, i_rx_wr, i_tx_push, i_tx_send, i_rx_cnt;
    always @(*) begin
        // the eth_clk reset synchronizer shifts ones in: 00, 01, 11. Until it reads 11 the MAC
        // side is held in reset, and so its pointers' copies on the bus side are still 0
        i_erst = (dut.erst_q != 2'b10 &&
                        (dut.erst_q == 2'b11 || (dut.rx_wpg_1 == '0 && dut.rx_wpg_2 == '0 &&
                                                 dut.tx_rpg_1 == '0 && dut.tx_rpg_2 == '0)));
        // the transmit MAC is busy exactly while nic.sv thinks a frame is going out
        i_txgo = (dut.u_tx.active == dut.t_go);
        i_rx_gray = (dut.rx_wp_g == g4(wp) && dut.rx_rp_g == g4(rp));
        i_tx_gray = (dut.tx_wp_g == g3(twp) && dut.tx_rp_g == g3(trp));
        i_rx_chain = (d4(wp, re2) <= 8'(RXS) &&
                            d4(wp, wc1) + d4(wc1, wc2) + d4(wc2, rp) + d4(rp, re1) + d4(re1, re2) == d4(wp, re2));
        i_tx_chain = (d3(twp, tc2) <= 8'(TXS) &&
                            d3(twp, te1) + d3(te1, te2) + d3(te2, trp) + d3(trp, tc1) + d3(tc1, tc2) == d3(twp, tc2));
        // the buffer the MAC is filling is free even as the MAC sees the ring (its copy of the
        // read pointer lags), and so, by the chain, not one the CPU holds
        i_rx_free = (!dut.rx_on || d4(wp, re2) < 8'(RXS));
        // ... and every byte the MAC writes into the receive RAM goes into that buffer (the RAM's
        // own ports, so a write enable or address that ignores rx_on / rx_wp is caught too)
        i_rx_wr = (!dut.u_rxram.w_en || (d4(wp, re2) < 8'(RXS) && dut.u_rxram.w_addr[11:9] == wp[2:0]));
        // TXSEND only into a free buffer; the MAC only sends a frame it has seen queued (and so,
        // by the chain, one that really is)
        i_tx_push = (!dut.tx_push || d3(twp, trp) < 8'(TXS));
        i_tx_send = (!(dut.t_start || dut.t_go) || d3(te2, trp) != 8'd0);
        // the CPU's frame count is what it may read: never more than the frames really there
        i_rx_cnt = (dut.rx_cnt == 4'(d4(wc2, rp)) && d4(wc2, rp) <= d4(wp, rp));
    end
    always @(*) if (!init) begin
        a_erst: assert (i_erst);
        a_txgo: assert (i_txgo);
        a_rx_gray: assert (i_rx_gray);
        a_tx_gray: assert (i_tx_gray);
        a_rx_chain: assert (i_rx_chain);
        a_tx_chain: assert (i_tx_chain);
        a_rx_free: assert (i_rx_free);
        a_rx_wr: assert (i_rx_wr);
        a_tx_push: assert (i_tx_push);
        a_tx_send: assert (i_tx_send);
        a_rx_cnt: assert (i_rx_cnt);
    end

    always @(*) begin
        c_commit: cover (rst_n && dut.rx_commit);
        c_seen:   cover (rst_n && dut.rx_rdy);
        c_pop:    cover (rst_n && dut.rx_pop);
        c_txgo:   cover (rst_n && dut.t_start);
        c_rxfull: cover (!init && d4(wp, rp) == 8'(RXS));
        c_rxlap:  cover (!init && wp[3] && rp[3] && d4(wp, rp) != 8'd0);
        c_txfull: cover (!init && d3(twp, trp) == 8'(TXS));
        c_txlap:  cover (!init && twp[2] && trp[2] && d3(twp, trp) != 8'd0);
    end
endmodule
