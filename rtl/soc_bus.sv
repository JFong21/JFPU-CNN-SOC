// Wishbone interconnect: one master (the core's MMIO port), N_SLAVES slaves and a
// default slave (spec 5.2).
//
// Every slave sees stb & sel_slave and acks with registered data: the next cycle, or the
// second for a read of a BIG memory, or with RD_REG of a small build's block-RAM slave
// (registered read data; the core waits for it, guide 58).
// Read data is combined AND-OR, each gated by that slave's own ack, so no
// registered select is needed. An address that hits no slave window gets the
// default slave: ack next cycle, read 0xDEAD_BEEF, writes dropped.
//
// The ack the core sees (m_ack) comes from the bus's own flop, not from the slaves' acks.
// Every slave's latency is fixed by the address map: the next cycle, or the second for a read
// of a BIG memory (slow_rd below). So the bus knows on the request which cycle the ack is due
// and registers it. In the core, the ack decides whether the whole pipeline holds this cycle
// (rv32i_dbus stall), which drives every pipeline enable and the next bus strobe, and with the
// slaves' acks OR-ed together in front of it (two to three LUTs across the chip) that was one
// of the two longest paths in the detector build (about 11 ns, estimated). From a flop it is
// the same cycle, so no access gets slower.
// formal/bus proves every slave acks exactly when slow_rd says (p_slaves) and that m_ack
// agrees with the slaves' acks (p_agree); in simulation an `ifndef SYNTHESIS check below
// stops on any difference. A slave whose latency changes must change slow_rd too.
module soc_bus
    import soc_pkg::*;
#(
    parameter bit BIG = 0,
    parameter bit KWS = 0,      // keyword-spotting build (small): slot 8 is kws_io, a 4 KB window
    parameter bit GFX = 0,      // graphics build (small): slot 8 is gfx_unit, a 4 KB window
    parameter bit SD  = 0,      // microSD build (small): slot 9 is sd_spi, a 4 KB window
    parameter bit NIC = 0,      // Ethernet build (small): slot 8 is nic, a 64 KB window
    parameter bit LLM = 0,      // language-model build (small): slot 8 is mve, a 64 KB window
    parameter bit LEARN = 0,    // learning build (small): slot 8 is odl, a 64 KB window
    parameter bit GPS = 0,      // GPS receiver build (small): slot 8 is gps_unit, a 4 KB window
    parameter bit WG  = 0,      // WireGuard build (small): slot 8 is wg_unit, a 64 KB window
    parameter bit SB  = 0,      // secure boot build: slot 10 is sbu, a 4 KB window
    parameter bit RD_REG = 0    // small build with registered RAM reads (soc_fabric RD_REG, guide 58)
)(
    input  logic        clk,
    input  logic        rst_n,
    // from the core
    input  logic        m_cyc,
    input  logic        m_stb,
    input  logic        m_we,
    input  logic [31:0] m_adr,
    output logic        m_ack,
    output logic [31:0] m_dat_r,
    // to the slaves (adr, we, dat_w and sel fan out unchanged)
    output logic [N_SLAVES-1:0] s_stb,
    input  logic [N_SLAVES-1:0] s_ack,
    input  logic [31:0]         s_dat_r [N_SLAVES]
);
    logic                req;
    logic [N_SLAVES-1:0] hit;
    logic                def_ack;

    assign req = m_cyc && m_stb;

    function automatic int win_bits(input int i);
        if (BIG)                return WIN_BITS_BIG[i];
        if ((KWS || GFX || GPS) && i == S_SND) return WIN_BITS_KWS;
        if ((NIC || WG) && i == S_SND)  return WIN_BITS_NIC;
        if (LLM && i == S_SND)          return WIN_BITS_LLM;
        if (LEARN && i == S_SND)        return WIN_BITS_LEARN;
        if (SD && i == S_SAR)           return WIN_BITS_SD;
        return WIN_BITS[i];
    endfunction

    always_comb begin
        for (int i = 0; i < N_SLAVES; i++)
            hit[i] = (m_adr[27:24] == 4'(i)) && ((m_adr[23:0] >> win_bits(i)) == 24'd0)
                     && (BIG || (i != S_SND && i != S_SAR) || ((KWS || GFX || NIC || LLM || LEARN || GPS || WG) && i == S_SND) || (SD && i == S_SAR))
                     && (i != S_SB || SB);
    end

    assign s_stb = {N_SLAVES{req}} & hit;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) def_ack <= 1'b0;
        else        def_ack <= req && (hit == '0);
    end

    // reads acked on the second cycle (BIG only): the two activation buffers, the weight and
    // bias buffers (accel_top), and video_eth's frame, RX and TX RAMs in the video slot
    // (video_sys: 0x00000-0x3FFFF, 0xA0000-0xBFFFF, 0xC0000-0xDFFFF). The windows are the hit
    // windows themselves, apart from the video slot
    // RD_REG (small builds, BIG = 0): the same four memories, the image ROM's whole window and
    // slot 8's engine (mve, odl: every read of it)
    logic slow_rd, slow_pend, ack_q;
    assign slow_rd = (BIG && !m_we &&
                      (hit[S_ACT0] || hit[S_ACT1] || hit[S_WBUF] || hit[S_BIAS] ||
                       (hit[S_ROM] && (m_adr[19:18] == 2'b00 || m_adr[19:17] == 3'b101 ||
                                       m_adr[19:17] == 3'b110)))) ||
                     (!BIG && RD_REG && !m_we &&
                      (hit[S_ROM] || hit[S_ACT0] || hit[S_ACT1] || hit[S_WBUF] || hit[S_BIAS] ||
                       ((LLM || LEARN) && hit[S_SND])));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack_q     <= 1'b0;
            slow_pend <= 1'b0;
        end else begin
            ack_q     <= (req && !slow_rd) || slow_pend;
            slow_pend <= req && slow_rd;
        end
    end
    assign m_ack = ack_q;

`ifndef SYNTHESIS
    always_ff @(posedge clk)
        if (rst_n && m_ack != (def_ack | (|s_ack)))
            $error("soc_bus: predicted ack %0d but the slaves answered %0d (acks %b, default %0d): slow_rd is out of date",
                   m_ack, def_ack | (|s_ack), s_ack, def_ack);
`endif

    always_comb begin
        m_dat_r = {32{def_ack}} & DEFAULT_RDATA;
        for (int i = 0; i < N_SLAVES; i++)
            m_dat_r |= {32{s_ack[i]}} & s_dat_r[i];
    end
endmodule
