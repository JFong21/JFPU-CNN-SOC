// Wishbone interconnect: one master (the core's MMIO port), N_SLAVES slaves and a
// default slave (spec 5.2).
//
// Every slave sees stb & sel_slave and acks with registered data: the next cycle, or the
// second for a read of a BIG memory (registered read data; the core waits for it).
// Responses are combined AND-OR, each gated by that slave's own ack, so no
// registered select is needed. An address that hits no slave window gets the
// default slave: ack next cycle, read 0xDEAD_BEEF, writes dropped.
module soc_bus
    import soc_pkg::*;
#(
    parameter bit BIG = 0,
    parameter bit KWS = 0       // keyword-spotting build (small): slot 8 is kws_io, a 4 KB window
)(
    input  logic        clk,
    input  logic        rst_n,
    // from the core
    input  logic        m_cyc,
    input  logic        m_stb,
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
        if (KWS && i == S_SND)  return WIN_BITS_KWS;
        return WIN_BITS[i];
    endfunction

    always_comb begin
        for (int i = 0; i < N_SLAVES; i++)
            hit[i] = (m_adr[27:24] == 4'(i)) && ((m_adr[23:0] >> win_bits(i)) == 24'd0)
                     && (BIG || (i != S_SND && i != S_SAR) || (KWS && i == S_SND));
    end

    assign s_stb = {N_SLAVES{req}} & hit;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) def_ack <= 1'b0;
        else        def_ack <= req && (hit == '0);
    end

    always_comb begin
        m_ack   = def_ack | (|s_ack);
        m_dat_r = {32{def_ack}} & DEFAULT_RDATA;
        for (int i = 0; i < N_SLAVES; i++)
            m_dat_r |= {32{s_ack[i]}} & s_dat_r[i];
    end
endmodule
