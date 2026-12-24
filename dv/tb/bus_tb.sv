// soc_bus + wb_checker with the slave read data flattened, so cocotb can model
// all eight slaves. BIG=1 checks the detector build's map, KWS=1 the keyword spotter's (slot 8). s_dat_flat[32i +: 32] is slave i's read data.
module bus_tb
    import soc_pkg::*;
#(
    parameter bit BIG = 0,
    parameter bit KWS = 0
)(
    input  logic                  clk,
    input  logic                  rst_n,
    input  logic                  m_cyc,
    input  logic                  m_stb,
    input  logic                  m_we,
    input  logic [31:0]           m_adr,
    output logic                  m_ack,
    output logic [31:0]           m_dat_r,
    output logic [N_SLAVES-1:0]   s_stb,
    input  logic [N_SLAVES-1:0]   s_ack,
    input  logic [32*N_SLAVES-1:0] s_dat_flat
);
    logic [31:0] s_dat [N_SLAVES];
    for (genvar i = 0; i < N_SLAVES; i++) begin : g_d
        assign s_dat[i] = s_dat_flat[32*i +: 32];
    end
    soc_bus #(.BIG(BIG), .KWS(KWS)) dut (.clk, .rst_n, .m_cyc, .m_stb, .m_we, .m_adr, .m_ack, .m_dat_r,
                 .s_stb, .s_ack, .s_dat_r (s_dat));
    wb_checker chk (.clk, .rst_n, .cyc (m_cyc), .stb (m_stb), .ack (m_ack),
                    .s_stb, .s_ack);
endmodule
