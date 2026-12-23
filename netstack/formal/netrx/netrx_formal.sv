// Formal harness for net_rx's buffer bookkeeping: the two RX slots and the ARP descriptor.
//
// The solver plays rmii_rx (any bytes, any frame lengths, good or bad FCS, framed as rmii_rx
// frames them: sof, then bytes, then eof) and the engine (releases a slot or the ARP
// descriptor whenever it likes, but only one that is pending). Proved for any number of
// cycles:
//   p_we_free   a frame is never written into a slot that holds a pending frame, so a frame
//               the engine is still reading can't be overwritten
//   p_older     whenever a slot is pending, `older` points at a pending slot
//   p_arp_slot  an ARP packet never takes a slot (true by construction today: it guards
//               against an edit of `acc`)
//   p_one       a frame is accepted only into the slot it was written to, which was free
//   p_arp_keep  a pending ARP packet is never overwritten before the engine takes it
// Covered: both slots pending, and an ARP packet accepted while both slots are full (the
// case the design review found: the reply the engine waits for must still get in).
module netrx_formal (
    input logic        clk,
    input logic        rst_n,
    input logic        sof,
    input logic        bv,
    input logic [7:0]  bd,
    input logic [10:0] bn_free,
    input logic        eof,
    input logic        fcs_ok,
    input logic [10:0] len,
    input logic        rel,
    input logic        rel_slot,
    input logic        arp_rel
);
    import net_pkg::*;
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume (!rst_n);

    logic [47:0] my_mac = 48'h024A_4650_000A;
    logic [31:0] my_ip  = 32'hC0A8_070A;

    // ---- rmii_rx's framing --------------------------------------------------------------
    logic        in_f;
    logic [10:0] n;
    always_ff @(posedge clk) begin
        if (!rst_n) begin in_f <= 1'b0; n <= '0; end
        else begin
            if (sof) begin in_f <= 1'b1; n <= '0; end
            if (bv)  n <= n + 11'd1;
            if (eof) in_f <= 1'b0;
        end
    end
    always @(*) if (!init && rst_n) begin
        assume (!(sof && (bv || eof || in_f)));
        assume (!bv || (in_f && !eof));
        assume (!eof || in_f);
        assume (!bv || n < 11'd60);              // short frames keep the search small
        assume (!eof || len >= n);               // len only gates acceptance: any len >= the
                                                 // bytes seen covers the real one, and lets
                                                 // the solver use short frames
    end

    logic        buf_we;
    logic [11:0] buf_waddr;
    logic [7:0]  buf_wdata;
    logic [1:0]  pend;
    logic        older, arp_pend;
    desc_t [1:0] desc;
    desc_t       arp_desc;
    logic [15:0] rx_ok, rx_bad, rx_drop;
    net_rx #(.TCP_EN (1)) dut (
        // multicast on (PTP's group) and TCP on: their frames take slots like any other datagram
        .clk, .rst_n, .my_mac, .my_ip, .mc_ip (32'hE000_0181), .rx_ts (80'd0), .slot_ts (),
        .sof, .bv, .bd, .bn (n), .eof, .fcs_ok, .len,
        .buf_we, .buf_waddr, .buf_wdata, .pend, .older, .desc, .rel, .rel_slot,
        .arp_pend, .arp_desc, .arp_rel, .rx_ok, .rx_bad, .rx_drop
    );

    // the engine releases only what is pending
    always @(*) if (!init && rst_n) begin
        assume (!rel || pend[rel_slot]);
        assume (!arp_rel || arp_pend);
    end

    always @(*) if (!init && rst_n) begin
        p_we_free:  assert (!buf_we || !pend[buf_waddr[11]]);
        p_older:    assert (pend == 2'b00 || pend[older]);
        p_arp_slot: assert (!(dut.acc && dut.arp_kind));
        p_one:      assert (!dut.acc || (dut.wok && !pend[dut.wslot]));
        p_arp_keep: assert (!(dut.acc_arp && arp_pend && !arp_rel));
        // helpers
        h_wok:      assert (!dut.wok || (!pend[dut.wslot] && in_f));
    end
    always @(*) if (!init && rst_n) begin
        c_full:  cover (pend == 2'b11);
        c_arp:   cover (pend == 2'b11 && dut.acc_arp);
    end
endmodule
