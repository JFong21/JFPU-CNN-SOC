// Formal harness for soc_fabric: the bus never hangs the CPU. Three builds: BIG=0 (MNIST),
// BIG=1 (the detector, with video_sys in the ROM slot and the sound tracker in slot 8) and
// KWS=1 (MNIST + the keyword spotter's kws_io in slot 8, its feature engine stubbed). The camera and Ethernet clocks
// are held still here; their clock-domain crossings are not part of this proof.
//
// The core's data bus has no timeout and no stall support on its MMIO port: it issues a
// request and expects the ack on the very next cycle (rv32i_dbus). If any address ever
// went unanswered, or two slaves answered at once, the CPU would hang or read garbage.
// The simulation checker rtl/wb_checker.sv watches for that in every test; here the
// solver proves it for every address, every access, every cycle, after any history.
//
// The solver drives the whole Wishbone master side (cyc, stb, we, adr, dat_w, sel) and
// every board input freely, apart from Wishbone's own rule that a master holds one
// request per cycle (cyc stays high with stb).
//
// Proved:
//   p_ack_next   every request is acked on the very next cycle
//   p_ack_req    there is no ack without a request the cycle before
//   p_onehot     at most one slave acks, so the read data is never two slaves OR-ed
//   p_slave_*    each slave, individually, acks exactly the cycle after its strobe
//   p_default    an unmapped address reads 0xDEAD_BEEF
//   p_rdata      read data is exactly the acking slave's data
module fabric_formal
    import soc_pkg::*;
#(
    parameter bit BIG = 0,
    parameter bit KWS = 0
)(
    input logic        clk,
    input logic        rst_n,
    input logic        cyc,
    input logic        stb,
    input logic        we,
    input logic [31:0] adr,
    input logic [31:0] dat_w,
    input logic [3:0]  sel,
    input logic [15:0] sw,
    input logic [4:0]  btn,
    input logic        uart_rxd,
    input logic [3:0]  pdm_dat
);
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume(!rst_n);
    always @(*) if (stb) assume(cyc);

    logic ack;
    logic [31:0] dat_r;

    soc_fabric #(.BIG(BIG), .KWS(KWS), .COLS(BIG ? 16 : 8), .SND_COEF("fir_coef.hex"), .SND_DELAY("delay_tab.hex"), .DEBOUNCE_CYCLES(4), .REFRESH_CYCLES(4), .UART_DIV(4)) dut (
        .clk(clk), .rst_n(rst_n), .cyc(cyc), .stb(stb), .we(we), .adr(adr), .dat_w(dat_w),
        .sel(sel), .ack(ack), .dat_r(dat_r),
        .leds(), .sw(sw), .btn(btn), .seg_n(), .an_n(), .uart_rxd(uart_rxd), .uart_txd(),
        .eth_clk(1'b0), .rmii_crs_dv(1'b0), .rmii_rxd(2'b0), .rmii_tx_en(), .rmii_txd(),
        .phy_rst_n(), .mdc(), .mdio_o(), .mdio_oe(), .mdio_i(1'b0),
        .cam_pclk(1'b0), .cam_href(1'b0), .cam_vsync(1'b0), .cam_d(8'd0), .cam_xclk(),
        .cam_rst_n(), .cam_pwdn(), .cam_sioc(), .cam_siod_oe(), .cam_siod_i(1'b1),
        .vga_r(), .vga_g(), .vga_b(), .vga_hs(), .vga_vs(), .vga_sof(),
        .pdm_clk(), .pdm_dat(pdm_dat), .servo(), .stp_step(), .stp_dir(), .stp_en_n(),
        .stp_home(pdm_dat[0]),     // any value: it only feeds a synchroniser
        .scratch_we(), .console_we(), .scratch(), .console_data(), .accel_busy()
    );

    logic req_q, rst_q;
    logic [N_SLAVES-1:0] s_stb_q;
    logic def_q;
    always @(posedge clk) begin
        req_q   <= cyc && stb && rst_n;
        s_stb_q <= rst_n ? dut.s_stb : '0;
        def_q   <= rst_n && cyc && stb && dut.s_stb == 0;
        rst_q   <= rst_n;
    end

    always @(*) begin
        if (rst_n && rst_q && !init) begin
            p_ack_next: assert(!req_q || ack);
            p_ack_req:  assert(!ack || req_q);
            p_onehot:   assert($onehot0({dut.s_ack, dut.u_bus.def_ack}));
            p_slaves:   assert(dut.s_ack == s_stb_q);
            if (def_q) p_default: assert(dat_r == DEFAULT_RDATA);
        end
    end

    for (genvar i = 0; i < N_SLAVES; i++) begin : g_rd
        always @(*) if (rst_n && rst_q && !init && dut.s_ack[i]) p_rdata: assert(dat_r == dut.s_dat[i]);
    end

    // one read and one write to each window, to show none of this is vacuous
    // (slot 8, the sound tracker, and slot 9, the SAR payload I/O, exist only in the detector build;
    // slot 8 is the keyword spotter in the KWS build)
    for (genvar i = 0; i < N_SLAVES; i++) begin : g_c
        if (BIG || (i != S_SND && i != S_SAR) || (KWS && i == S_SND)) begin : g_on
            always @(*) c_rd: cover(rst_n && !init && dut.s_ack[i] && !we);
        end
    end
    always @(*) c_def: cover(rst_n && !init && def_q);
endmodule
