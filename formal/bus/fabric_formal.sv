// Formal harness for soc_fabric: the bus never hangs the CPU. Three builds: BIG=0 (MNIST),
// BIG=1 (the detector, with video_sys in the ROM slot and the sound tracker in slot 8) and
// KWS=1 (MNIST + the keyword spotter's kws_io in slot 8, its feature engine stubbed). The camera and Ethernet clocks
// are held still here; their clock-domain crossings are not part of this proof.
//
// The core's data bus has no timeout (rv32i_dbus): it issues a request and stalls the pipeline
// until the ack. Registers, writes and every access in the small builds are acked on the next
// cycle; in the detector build a READ of one of the big memories (the two act buffers, the
// weight and bias buffers, and video_eth's frame, RX and TX RAMs) is acked on the second
// cycle, because their read data is registered (docs/learn/26). If any address ever went
// unanswered, or two slaves answered at once, the CPU would hang or read garbage. The
// simulation checker rtl/wb_checker.sv watches for that in every test; here the solver proves
// it for every address, every access, every cycle, after any history.
//
// The solver drives the whole Wishbone master side (cyc, stb, we, adr, dat_w, sel) and
// every board input freely, apart from Wishbone's own rules: cyc stays high with stb, and one
// request at a time (a new request no earlier than the cycle the last one is acked, which is
// what the core does).
//
// The latency each request should get is worked out here from the address map in soc_pkg and
// video_sys/video_eth (slow_rd below), not read from the RTL, so a slave that answers a cycle
// early or late, or a fast slave that started waiting, fails the proof.
//
// Proved:
//   p_ack_lat    every request is acked exactly when the map says: the next cycle, or the
//                second for a big-memory read in the detector build (never later: no hang)
//   p_ack_req    there is no ack without a request waiting for it
//   p_agree      the master's ack (soc_bus makes it from its own flop, from the same address
//                map) is exactly the OR of the slaves' acks and the default slave's
//   p_onehot     at most one slave acks, so the read data is never two slaves OR-ed
//   p_slaves     each slave, individually, acks exactly when its own request is due
//   p_default    an unmapped address reads 0xDEAD_BEEF
//   p_rdata      read data is exactly the acking slave's data
module fabric_formal
    import soc_pkg::*;
#(
    parameter bit BIG = 0,
    parameter bit KWS = 0,
    parameter bit SD  = 0,
    parameter bit NIC = 0,
    parameter bit LLM = 0,
    parameter bit LEARN = 0,   // the on-device learning engine in slot 8
    parameter bit SB  = 0      // the secure boot unit in slot 10 (SECURE)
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
    input logic [3:0]  pdm_dat,
    input logic        sd_miso,
    input logic        sd_cd_n
);
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume(!rst_n);
    always @(*) if (stb) assume(cyc);

    logic ack;
    logic [31:0] dat_r;

    soc_fabric #(.BIG(BIG), .KWS(KWS), .SD(SD), .NIC(NIC), .LLM(LLM), .LEARN(LEARN), .SECURE(SB), .COLS(BIG ? 16 : 8), .SND_COEF("fir_coef.hex"), .SND_DELAY("delay_tab.hex"), .DEBOUNCE_CYCLES(4), .REFRESH_CYCLES(4), .UART_DIV(4)) dut (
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
        .scratch_we(), .console_we(), .scratch(), .console_data(), .accel_busy(), .cache_ev(5'd0),
        .sd_sck(), .sd_cs_n(), .sd_mosi(), .sd_miso(sd_miso), .sd_pwr_n(), .sd_cd_n(sd_cd_n),
        .sb_dbg_en()
    );

    // ---- the spec: which requests are slow ------------------------------------------------
    // In the detector build, a read inside the window of act0/act1 (64 KB), wbuf (512 KB) or
    // bias (2 KB), or of video_eth's RAMs inside the video slot (frame 0x00000-0x3FFFF, RX
    // 0xA0000-0xBFFFF, TX 0xC0000-0xDFFFF), is acked on the second cycle. Everything else,
    // including the default slave, on the first.
    // The learning, language-model, keyword-spotter and graphics builds (small, RDS) register the
    // same RAM reads (guides 58, 64):
    // a read inside act0/act1 (8 KB), wbuf (8 KB), bias (256 B), the image ROM (128 KB) or slot
    // 8's engine (64 KB; mve, odl: not KWS's kws_io, which answers in one cycle) is acked on the
    // second cycle there.
    localparam bit RDS = !BIG && (LLM || LEARN || KWS);   // (and GFX, a build this harness doesn't make)
    logic [3:0] slot;
    logic       slow_rd;
    assign slot = adr[27:24];
    always @(*) begin
        slow_rd = 1'b0;
        if (BIG && !we) begin
            case (slot)
                4'(S_ACT0), 4'(S_ACT1): slow_rd = adr[23:16] == 8'd0;
                4'(S_WBUF):             slow_rd = adr[23:19] == 5'd0;
                4'(S_BIAS):             slow_rd = adr[23:11] == 13'd0;
                4'(S_ROM):              slow_rd = adr[23:20] == 4'd0 &&
                                                  (adr[19:18] == 2'b00 || adr[19:17] == 3'b101 ||
                                                   adr[19:17] == 3'b110);
                default:                slow_rd = 1'b0;
            endcase
        end
        if (RDS && !we) begin
            case (slot)
                4'(S_ACT0), 4'(S_ACT1),
                4'(S_WBUF):             slow_rd = adr[23:13] == 11'd0;
                4'(S_BIAS):             slow_rd = adr[23:8] == 16'd0;
                4'(S_ROM):              slow_rd = adr[23:17] == 7'd0;
                4'(S_SND):              slow_rd = (LLM || LEARN) && adr[23:16] == 8'd0;
                default:                slow_rd = 1'b0;
            endcase
        end
    end

    // ---- the request in flight -----------------------------------------------------------
    // pend: a request waits for its ack; due: the cycle count after the request at which the
    // ack is due (1 or 2); age: cycles since the request; pend_s: which slave it went to
    // (zero for the default slave); pend_def: it went to the default slave
    logic                pend, pend_def, pend_slow;
    logic [1:0]          age;
    logic [N_SLAVES-1:0] pend_s;
    logic                req;
    assign req = cyc && stb && rst_n;

    // one request at a time: the next one comes in the ack cycle at the earliest
    always @(*) if (pend && !ack) assume(!(cyc && stb));

    always @(posedge clk) begin
        if (!rst_n) begin
            pend <= 1'b0; pend_def <= 1'b0; pend_slow <= 1'b0; age <= '0; pend_s <= '0;
        end else if (req) begin
            pend      <= 1'b1;
            pend_slow <= slow_rd;
            pend_s    <= dut.s_stb;
            pend_def  <= dut.s_stb == 0;
            age       <= 2'd1;
        end else if (ack) begin
            pend <= 1'b0; pend_def <= 1'b0; pend_slow <= 1'b0; age <= '0; pend_s <= '0;
        end else if (pend && age != 2'd3) begin
            age <= age + 2'd1;
        end
    end

    logic due, rst_q;
    assign due = pend && age == (pend_slow ? 2'd2 : 2'd1);
    always @(posedge clk) rst_q <= rst_n;

    always @(*) begin
        if (rst_n && rst_q && !init) begin
            p_ack_lat:  assert(ack == due);
            p_ack_req:  assert(!ack || pend);
            p_agree:    assert(ack == (dut.u_bus.def_ack || |dut.s_ack));
            p_onehot:   assert($onehot0({dut.s_ack, dut.u_bus.def_ack}));
            p_slaves:   assert(dut.s_ack == (due ? pend_s : '0));
            if (due && pend_def) p_default: assert(dat_r == DEFAULT_RDATA);
            p_slow:     assert(!(pend_slow && pend_def));     // slow only ever means a real slave
        end
    end

    for (genvar i = 0; i < N_SLAVES; i++) begin : g_rd
        always @(*) if (rst_n && rst_q && !init && dut.s_ack[i]) p_rdata: assert(dat_r == dut.s_dat[i]);
    end

    // one read and one write to each window, to show none of this is vacuous
    // (slot 8, the sound tracker, and slot 9, the SAR payload I/O, exist only in the detector build;
    // slot 8 is the keyword spotter in the KWS build, the Ethernet controller in the NIC build or the
    // matrix engine in the LLM build, the learning engine in the LEARN build,
    // slot 9 the microSD controller in the SD build, slot 10 the secure boot unit in the SB build)
    for (genvar i = 0; i < N_SLAVES; i++) begin : g_c
        if ((BIG || (i != S_SND && i != S_SAR) || (KWS && i == S_SND) || (NIC && i == S_SND) || (LLM && i == S_SND) || (LEARN && i == S_SND) || (SD && i == S_SAR))
            && (i != S_SB || SB)) begin : g_on
            always @(*) c_rd: cover(rst_n && !init && dut.s_ack[i] && !we);
        end
    end
    always @(*) c_def: cover(rst_n && rst_q && !init && due && pend_def);
    // a slow read of each big memory completes (detector build), and a fast request follows
    // one in its ack cycle
    if (BIG || RDS) begin : g_slow
        for (genvar i = 0; i < N_SLAVES; i++) begin : g_s
            if (i == S_ACT0 || i == S_ACT1 || i == S_WBUF || i == S_BIAS || i == S_ROM ||
                (RDS && (LLM || LEARN) && i == S_SND)) begin : g_on
                always @(*) c_slow: cover(rst_n && rst_q && !init && due && pend_slow && pend_s[i]);
            end
        end
        always @(*) c_b2b: cover(rst_n && rst_q && !init && due && pend_slow && cyc && stb && !slow_rd);
    end
endmodule
