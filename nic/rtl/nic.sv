// CPU-driven 10/100 Ethernet controller for the Nexys A7's RMII PHY (guide 45). One Wishbone
// slave (slot 8 of the small build, NIC = 1) with packet buffers inside it: the CPU copies a
// frame into a TX buffer and writes its length; received frames land in a ring of RX buffers
// that the CPU reads and gives back. A receive interrupt (and one for "sent") goes to irq_ext.
//
// Why buffers in the controller and not DMA into DDR2: the CPU's data cache is write-back (or,
// with two harts, write-through) and nothing snoops DMA writes, so a DMA engine would need the
// driver to invalidate and clean cache lines by hand, and the core has no instruction for that
// (guide 37). The buffers sit in the uncached peripheral space, so a driver needs no cache
// care at all and the same code works on one hart or two. The copy costs ~1 CPU cycle per byte
// (lw/sw of words), against 80 cycles of wire time per byte at 100 Mbit/s: under 2% of the
// link's time.
//
// The MAC halves are netstack's rmii_rx and rmii_tx (CRC, preamble, padding, inter-packet gap).
// They run on eth_clk, the 50 MHz RMII reference clock; the registers run on the bus clock.
// The two clocks are treated as unrelated: the only signals that cross are
//   - the ring pointers, Gray-coded, each through a two-flop synchronizer (an async FIFO whose
//     entries are whole frames: Cummings' design, as in rtl/ddr/async_fifo.sv);
//   - per-buffer lengths, written by one side before it moves its pointer and read by the
//     other only after it has seen that pointer, so they are stable whenever they are read;
//   - event toggles (frame counted, frame sent), each through a two-flop synchronizer: events
//     are at least a minimum frame (~270 eth clocks) apart, far more than three bus clocks;
//   - CTRL's RXEN / PROMISC / ALLMULTI (two-flop synchronizers) and the MAC address, which is
//     quasi-static: change it only while RXEN is off.
//
// Receive: each frame's destination decides whether it is taken: our MAC, broadcast, any
// multicast with ALLMULTI, anything with PROMISC. A frame is kept only if its FCS is right and
// 64 <= length <= 1522 bytes (rmii_rx). It is written into the buffer at the write pointer as
// it arrives; only a frame that passed every check moves the pointer, so a bad frame leaves no
// trace but a counter. A frame that starts while every buffer is full is dropped and counted.
// A buffer the CPU has not given back is never written: the MAC only writes the buffer at the
// write pointer, and only while the ring isn't full (formal/nic proves it).
//
// Registers: nic_pkg.sv. Window (64 KB): 0x0000 registers, 0x4000 TX buffers (write-only, reads
// return 0), 0x8000 RX buffers (read-only). Everything acks on the next cycle (registered read
// data, like every slave of soc_bus).
module nic
    import nic_pkg::*;
#(
    parameter int RX_SLOTS  = 8,          // receive buffers, a power of 2
    parameter int TX_SLOTS  = 4,          // transmit buffers, a power of 2
    parameter int MIN_FRAME = 64,         // rmii_rx's limits, FCS included (formal uses smaller)
    parameter int MAX_FRAME = 1522,
    parameter int MIN_LEN   = 60          // rmii_tx's padding target
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        stb,
    input  logic        we,
    /* verilator lint_off UNUSEDSIGNAL */  // adr[31:16]: the bus decodes the slot
    input  logic [31:0] adr,
    /* verilator lint_on UNUSEDSIGNAL */
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    output logic        ack,
    output logic [31:0] dat_r,
    output logic        irq,
    // RMII, on eth_clk
    input  logic        eth_clk,
    input  logic        rmii_crs_dv,
    input  logic [1:0]  rmii_rxd,
    output logic        rmii_tx_en,
    output logic [1:0]  rmii_txd,
    // PHY management, bit-banged by software
    output logic        phy_rst_n,
    output logic        mdc,
    output logic        mdio_o,
    output logic        mdio_oe,
    input  logic        mdio_i
);
    localparam int RA = $clog2(RX_SLOTS);     // buffer index bits
    localparam int TA = $clog2(TX_SLOTS);

    function automatic logic [RA:0] rgray(logic [RA:0] b); return b ^ (b >> 1); endfunction
    function automatic logic [TA:0] tgray(logic [TA:0] b); return b ^ (b >> 1); endfunction
    function automatic logic [RA:0] rbin(logic [RA:0] g);
        logic [RA:0] b;
        b[RA] = g[RA];
        for (int i = RA - 1; i >= 0; i--) b[i] = b[i+1] ^ g[i];
        return b;
    endfunction
    function automatic logic [TA:0] tbin(logic [TA:0] g);
        logic [TA:0] b;
        b[TA] = g[TA];
        for (int i = TA - 1; i >= 0; i--) b[i] = b[i+1] ^ g[i];
        return b;
    endfunction

    // ---- eth_clk reset: asserted with rst_n, released on an eth_clk edge --------------------
    (* ASYNC_REG = "TRUE" *) logic [1:0] erst_q;
    logic erst_n;
    always_ff @(posedge eth_clk or negedge rst_n)
        if (!rst_n) erst_q <= 2'b00;
        else        erst_q <= {erst_q[0], 1'b1};
    assign erst_n = erst_q[1];

    // ======================================================================================
    // bus clock side
    // ======================================================================================
    logic [5:0]  ctrl;
    logic [47:0] mac;
    logic [2:0]  mdio_q;
    // the PHY's MDIO line is asynchronous to clk: two flops before the register reads it (the
    // driver bit-bangs MDC at a few MHz at most, so two clocks of delay don't matter)
    (* ASYNC_REG = "TRUE" *) logic [1:0] mdio_s;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) mdio_s <= 2'b11;
        else        mdio_s <= {mdio_s[0], mdio_i};
    logic        txdone, txerr;
    logic [31:0] c_rxok, c_nobuf, c_bad, c_filt, c_txok;

    // ring pointers: binary + Gray here, the other side's through a synchronizer
    logic [RA:0] rx_rp, rx_rp_g, rx_wp_c;          // rx_wp_c: the MAC's write pointer, as seen here
    logic [TA:0] tx_wp, tx_wp_g, tx_rp_c;
    (* ASYNC_REG = "TRUE" *) logic [RA:0] rx_wpg_1, rx_wpg_2;
    (* ASYNC_REG = "TRUE" *) logic [TA:0] tx_rpg_1, tx_rpg_2;
    logic [RA:0] rx_wp_g;                          // eth side
    logic [TA:0] tx_rp_g;
    assign rx_wp_c = rbin(rx_wpg_2);
    assign tx_rp_c = tbin(tx_rpg_2);

    logic [RA:0] rx_cnt;
    logic [TA:0] tx_used;
    logic        rx_rdy, tx_full;
    assign rx_cnt  = rx_wp_c - rx_rp;
    assign tx_used = tx_wp - tx_rp_c;
    assign rx_rdy  = rx_cnt != '0;
    assign tx_full = tx_used == (TA+1)'(TX_SLOTS);

    // per-buffer lengths: rx written on eth_clk, read here; tx written here, read on eth_clk
    logic [12:0] rx_info [RX_SLOTS];                // [10:0] length, [11] broadcast, [12] multicast
    logic [10:0] tx_len  [TX_SLOTS];

    // events from eth_clk: toggles through two flops, an edge = one event
    logic [3:0] ev_rx;                              // eth side: rxok, nobuf, bad, filt
    logic       ev_tx;                              // eth side: txok
    logic [4:0] ev_t;
    assign ev_t = {ev_tx, ev_rx};
    (* ASYNC_REG = "TRUE" *) logic [4:0] ev_1, ev_2;
    logic [4:0] ev_3, ev;
    assign ev = ev_2 ^ ev_3;

    // decode
    logic sel_reg, sel_tx, sel_rx, wr_reg;
    logic [7:0] ra;
    assign sel_reg = stb && adr[15:14] == 2'b00;
    assign sel_tx  = stb && adr[15:14] == 2'b01;
    assign sel_rx  = stb && adr[15];
    assign wr_reg  = sel_reg && we;
    assign ra      = {adr[7:2], 2'b00};

    // TXSEND / RXPOP
    logic tx_push, tx_bad, rx_pop;
    logic [10:0] send_len;
    assign send_len = dat_w[10:0];
    assign tx_bad   = tx_full || send_len == 11'd0 || send_len > 11'(MAX_TX) || dat_w[31:11] != '0;
    assign tx_push  = wr_reg && ra == R_TXSEND && !tx_bad;
    assign rx_pop   = wr_reg && ra == R_RXPOP && rx_rdy;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ctrl <= '0; mac <= '0; mdio_q <= '0; txdone <= 1'b0; txerr <= 1'b0;
            c_rxok <= '0; c_nobuf <= '0; c_bad <= '0; c_filt <= '0; c_txok <= '0;
            rx_rp <= '0; rx_rp_g <= '0; tx_wp <= '0; tx_wp_g <= '0;
            rx_wpg_1 <= '0; rx_wpg_2 <= '0; tx_rpg_1 <= '0; tx_rpg_2 <= '0;
            ev_1 <= '0; ev_2 <= '0; ev_3 <= '0;
            irq <= 1'b0;
        end else begin
            rx_wpg_1 <= rx_wp_g;  rx_wpg_2 <= rx_wpg_1;
            tx_rpg_1 <= tx_rp_g;  tx_rpg_2 <= tx_rpg_1;
            ev_1 <= ev_t; ev_2 <= ev_1; ev_3 <= ev_2;

            if (ev[0]) c_rxok  <= c_rxok + 32'd1;
            if (ev[1]) c_nobuf <= c_nobuf + 32'd1;
            if (ev[2]) c_bad   <= c_bad + 32'd1;
            if (ev[3]) c_filt  <= c_filt + 32'd1;
            if (ev[4]) begin c_txok <= c_txok + 32'd1; txdone <= 1'b1; end

            if (rx_pop) begin
                rx_rp   <= rx_rp + (RA+1)'(1);
                rx_rp_g <= rgray(rx_rp + (RA+1)'(1));
            end
            if (tx_push) begin
                tx_wp   <= tx_wp + (TA+1)'(1);
                tx_wp_g <= tgray(tx_wp + (TA+1)'(1));
            end
            if (wr_reg && ra == R_TXSEND && tx_bad) txerr <= 1'b1;

            if (wr_reg) begin
                case (ra)
                    R_CTRL:   if (sel[0]) ctrl <= dat_w[5:0];
                    R_STATUS: begin
                        if (dat_w[ST_TXDONE] && !ev[4]) txdone <= 1'b0;
                        if (dat_w[ST_TXERR])            txerr  <= 1'b0;
                    end
                    R_MAC0:   for (int i = 0; i < 4; i++) if (sel[i]) mac[8*i +: 8] <= dat_w[8*i +: 8];
                    R_MAC1:   for (int i = 0; i < 2; i++) if (sel[i]) mac[32 + 8*i +: 8] <= dat_w[8*i +: 8];
                    R_MDIO:   if (sel[0]) mdio_q <= dat_w[2:0];
                    R_RXOK:   c_rxok  <= '0;
                    R_RXNOBUF: c_nobuf <= '0;
                    R_RXBAD:  c_bad   <= '0;
                    R_RXFILT: c_filt  <= '0;
                    R_TXOK:   c_txok  <= '0;
                    default: ;
                endcase
            end
            // from flops only (the core wants its interrupt inputs straight from a flop)
            irq <= (ctrl[CTRL_RXIE] && rx_rdy) || (ctrl[CTRL_TXIE] && txdone);
        end
    end

    always_ff @(posedge clk) begin
        if (tx_push) tx_len[tx_wp[TA-1:0]] <= send_len;
    end

    assign phy_rst_n = ctrl[CTRL_PHYRUN];
    assign mdc       = mdio_q[0];
    assign mdio_o    = mdio_q[1];
    assign mdio_oe   = mdio_q[2];

    // read data: registers into a flop; the RX RAM's own output register for the buffers
    logic [31:0] reg_q, rx_q;
    logic        ack_q, rx_ack;
    logic [12:0] info_rp;
    assign info_rp = rx_info[rx_rp[RA-1:0]];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack_q <= 1'b0; rx_ack <= 1'b0; reg_q <= '0;
        end else begin
            ack_q  <= stb;
            rx_ack <= sel_rx && !we;
            reg_q  <= '0;
            if (sel_reg && !we) begin
                case (ra)
                    R_ID:      reg_q <= NIC_ID;
                    R_CTRL:    reg_q <= 32'(ctrl);
                    R_STATUS:  reg_q <= 32'({irq, txerr, txdone, tx_used == '0, tx_full, rx_rdy});
                    R_MAC0:    reg_q <= mac[31:0];
                    R_MAC1:    reg_q <= {16'd0, mac[47:32]};
                    R_RXPTR:   reg_q <= {12'd0, 4'(rx_cnt), 4'd0, 4'(rx_wp_c), 4'd0, 4'(rx_rp)};
                    R_RXLEN:   reg_q <= {14'd0, info_rp[12:11], 5'd0, info_rp[10:0]};
                    R_TXPTR:   reg_q <= {13'd0, 3'((TA+1)'(TX_SLOTS) - tx_used), 5'd0, 3'(tx_rp_c), 5'd0, 3'(tx_wp)};
                    R_MDIO:    reg_q <= {28'd0, mdio_s[1], mdio_q};
                    R_RXOK:    reg_q <= c_rxok;
                    R_RXNOBUF: reg_q <= c_nobuf;
                    R_RXBAD:   reg_q <= c_bad;
                    R_RXFILT:  reg_q <= c_filt;
                    R_TXOK:    reg_q <= c_txok;
                    default:   reg_q <= '0;
                endcase
            end
        end
    end
    assign ack   = ack_q;
    assign dat_r = rx_ack ? rx_q : reg_q;

    // ======================================================================================
    // eth_clk side
    // ======================================================================================
    logic [2:0] cfg_1, cfg_2;                       // RXEN, PROMISC, ALLMULTI, synchronized
    logic [RA:0] rx_wp, rx_rp_e;
    logic [TA:0] tx_rp, tx_wp_e;
    (* ASYNC_REG = "TRUE" *) logic [RA:0] rx_rpg_1, rx_rpg_2;
    (* ASYNC_REG = "TRUE" *) logic [TA:0] tx_wpg_1, tx_wpg_2;
    assign rx_rp_e = rbin(rx_rpg_2);
    assign tx_wp_e = tbin(tx_wpg_2);

    // ---- receive ---------------------------------------------------------------------------
    logic        r_sof, r_sfd, r_bv, r_eof, r_ok;
    logic [7:0]  r_bd;
    logic [10:0] r_bn, r_len;
    rmii_rx #(.MIN_FRAME (MIN_FRAME), .MAX_FRAME (MAX_FRAME)) u_rx (
        .clk (eth_clk), .rst_n (erst_n), .crs_dv (rmii_crs_dv), .rxd (rmii_rxd),
        .sof (r_sof), .sfd (r_sfd), .bv (r_bv), .bd (r_bd), .bn (r_bn),
        .eof (r_eof), .fcs_ok (r_ok), .len (r_len)
    );

    logic        rx_on;                              // this frame goes into the buffer at rx_wp
    logic        m_uc, m_bc, m_mc, promisc, allmulti;
    logic        rx_full_e, rx_addr_ok, rx_commit;
    assign rx_full_e  = (rx_wp - rx_rp_e) == (RA+1)'(RX_SLOTS);
    assign rx_addr_ok = m_uc || m_bc || (m_mc && allmulti) || promisc;
    assign rx_commit  = r_eof && rx_on && r_ok && rx_addr_ok;
    always_ff @(posedge eth_clk) begin
        if (rx_commit) rx_info[rx_wp[RA-1:0]] <= {m_mc && !m_bc, m_bc, r_len - 11'd4};
    end

    always_ff @(posedge eth_clk or negedge erst_n) begin
        if (!erst_n) begin
            cfg_1 <= '0; cfg_2 <= '0;
            rx_rpg_1 <= '0; rx_rpg_2 <= '0; tx_wpg_1 <= '0; tx_wpg_2 <= '0;
            rx_wp <= '0; rx_wp_g <= '0; rx_on <= 1'b0;
            m_uc <= 1'b0; m_bc <= 1'b0; m_mc <= 1'b0; promisc <= 1'b0; allmulti <= 1'b0;
            ev_rx <= '0;
        end else begin
            cfg_1 <= ctrl[2:0]; cfg_2 <= cfg_1;
            rx_rpg_1 <= rx_rp_g; rx_rpg_2 <= rx_rpg_1;
            tx_wpg_1 <= tx_wp_g; tx_wpg_2 <= tx_wpg_1;
            if (r_sof) begin
                // the ring's state and the filter settings are taken once, at the frame's start
                rx_on    <= cfg_2[CTRL_RXEN] && !rx_full_e;
                if (cfg_2[CTRL_RXEN] && rx_full_e) ev_rx[1] <= !ev_rx[1];
                m_uc     <= 1'b1;
                m_bc     <= 1'b1;
                m_mc     <= 1'b0;
                promisc  <= cfg_2[CTRL_PROMISC];
                allmulti <= cfg_2[CTRL_ALLMULTI];
            end
            if (r_bv && r_bn < 11'd6) begin
                if (r_bd != mac[8*r_bn[2:0] +: 8]) m_uc <= 1'b0;
                if (r_bd != 8'hFF)                 m_bc <= 1'b0;
                if (r_bn == 11'd0)                 m_mc <= r_bd[0];
            end
            if (r_eof && rx_on) begin
                rx_on <= 1'b0;
                if (!r_ok) begin
                    ev_rx[2] <= !ev_rx[2];
                end else if (rx_addr_ok) begin
                    rx_wp   <= rx_wp + (RA+1)'(1);
                    rx_wp_g <= rgray(rx_wp + (RA+1)'(1));
                    ev_rx[0] <= !ev_rx[0];
                end else begin
                    ev_rx[3] <= !ev_rx[3];
                end
            end
        end
    end

    // bytes into the buffer at rx_wp: byte n of the frame at byte n of the buffer. A giant's
    // bytes past 2047 all land on byte 2047 (rmii_rx's offset saturates), inside the buffer
    nic_ram #(.DEPTH (RX_SLOTS * BUF_BYTES / 4)) u_rxram (
        .w_clk (eth_clk), .w_en (rx_on && r_bv), .w_be (4'b0001 << r_bn[1:0]),
        .w_addr ({rx_wp[RA-1:0], r_bn[10:2]}), .w_data ({4{r_bd}}),
        .r_clk (clk), .r_en (sel_rx && !we), .r_addr (adr[RA+10:2]), .r_data (rx_q)
    );

    // ---- transmit --------------------------------------------------------------------------
    logic        t_start, t_busy, t_done, t_go, t_sfd;
    logic [10:0] t_addr;
    logic [1:0]  t_lane;
    logic [31:0] t_word;
    assign t_start = !t_go && tx_rp != tx_wp_e;

    always_ff @(posedge eth_clk or negedge erst_n) begin
        if (!erst_n) begin
            tx_rp <= '0; tx_rp_g <= '0; t_go <= 1'b0; t_lane <= '0; ev_tx <= 1'b0;
        end else begin
            t_lane <= t_addr[1:0];
            if (t_start) t_go <= 1'b1;
            if (t_done) begin
                t_go    <= 1'b0;
                tx_rp   <= tx_rp + (TA+1)'(1);
                tx_rp_g <= tgray(tx_rp + (TA+1)'(1));
                ev_tx <= !ev_tx;
            end
        end
    end

    rmii_tx #(.MIN_LEN (MIN_LEN)) u_tx (
        .clk (eth_clk), .rst_n (erst_n), .start (t_start), .len (tx_len[tx_rp[TA-1:0]]),
        .busy (t_busy), .done (t_done), .sfd (t_sfd),
        .rd_addr (t_addr), .rd_data (t_word[8*t_lane +: 8]),
        .tx_en (rmii_tx_en), .txd (rmii_txd)
    );

    nic_ram #(.DEPTH (TX_SLOTS * BUF_BYTES / 4)) u_txram (
        .w_clk (clk), .w_en (sel_tx && we), .w_be (sel), .w_addr (adr[TA+10:2]), .w_data (dat_w),
        .r_clk (eth_clk), .r_en (1'b1), .r_addr ({tx_rp[TA-1:0], t_addr[10:2]}), .r_data (t_word)
    );

    /* verilator lint_off UNUSEDSIGNAL */
    logic unused;
    assign unused = t_busy ^ r_sfd ^ t_sfd;
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
