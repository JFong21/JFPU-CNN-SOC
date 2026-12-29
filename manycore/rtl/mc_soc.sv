// The many-core chip (docs/learn/66): W x H tiles (an RV32IM core, its memories and a network
// interface each) on a W x H mesh of routers. Every tile starts the same program (HEX) and
// finds out who it is from mhartid; tile 0 also has the UART (0x1700_0000), the console.
module mc_soc import noc_pkg::*; #(
    parameter int W         = 4,
    parameter int H         = 4,
    parameter     HEX       = "",
    parameter int IMEM_WORDS = 2048,
    parameter int DMEM_WORDS = 4096,
    parameter bit M_EXT     = 1'b1,
    parameter int DEPTH     = 2,         // router input buffers
    parameter int UART_DIV  = 100,       // clocks per bit
    parameter int TXW       = 64,
    parameter int RXW       = 512
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          uart_rxd,
    output logic          uart_txd,
    output logic [W*H-1:0] led
);
    localparam int NT = W*H;
    logic  [NT-1:0] inj_valid, inj_ready, ej_valid, ej_ready;
    flit_t [NT-1:0] inj_flit, ej_flit;

    noc_mesh #(.W(W), .H(H), .DEPTH(DEPTH)) u_mesh (
        .clk, .rst_n,
        .inj_valid, .inj_ready, .inj_flit,
        .ej_valid, .ej_ready, .ej_flit);

    // tile 0's other IO: the UART
    logic        u_stb, u_we, u_ack;
    logic [31:0] u_adr, u_dat_w, u_dat_r;
    logic [3:0]  u_sel;

    for (genvar y = 0; y < H; y++) begin : g_row
        for (genvar x = 0; x < W; x++) begin : g_col
            localparam int N = y*W + x;
            if (N == 0) begin : g_t0
                mc_tile #(.W(W), .H(H), .X(x), .Y(y), .HEX(HEX), .IMEM_WORDS(IMEM_WORDS), .DMEM_WORDS(DMEM_WORDS),
                          .M_EXT(M_EXT), .EXT(1'b1), .TXW(TXW), .RXW(RXW)) u_tile (
                    .clk, .rst_n,
                    .inj_valid(inj_valid[N]), .inj_ready(inj_ready[N]), .inj_flit(inj_flit[N]),
                    .ej_valid(ej_valid[N]),   .ej_ready(ej_ready[N]),   .ej_flit(ej_flit[N]),
                    .led(led[N]),
                    .ext_stb(u_stb), .ext_we(u_we), .ext_adr(u_adr), .ext_dat_w(u_dat_w),
                    .ext_sel(u_sel), .ext_ack(u_ack), .ext_dat_r(u_dat_r));
            end else begin : g_t
                mc_tile #(.W(W), .H(H), .X(x), .Y(y), .HEX(HEX), .IMEM_WORDS(IMEM_WORDS), .DMEM_WORDS(DMEM_WORDS),
                          .M_EXT(M_EXT), .EXT(1'b0), .TXW(TXW), .RXW(RXW)) u_tile (
                    .clk, .rst_n,
                    .inj_valid(inj_valid[N]), .inj_ready(inj_ready[N]), .inj_flit(inj_flit[N]),
                    .ej_valid(ej_valid[N]),   .ej_ready(ej_ready[N]),   .ej_flit(ej_flit[N]),
                    .led(led[N]),
                    .ext_stb(), .ext_we(), .ext_adr(), .ext_dat_w(), .ext_sel(),
                    .ext_ack(1'b0), .ext_dat_r(32'd0));
            end
        end
    end

    // only the UART lives at 0x17xx_xxxx; it acks anything else in the window too
    logic u_irq;
    uart #(.DIV(UART_DIV)) u_uart (
        .clk, .rst_n,
        .stb(u_stb), .we(u_we), .adr(u_adr), .dat_w(u_dat_w), .sel(u_sel),
        .ack(u_ack), .dat_r(u_dat_r),
        .rxd(uart_rxd), .txd(uart_txd), .irq(u_irq));

`ifdef MC_UART_LOG
    // simulation: every byte the firmware writes to the UART, as it writes it (and whether the
    // transmit FIFO had room)
    always_ff @(posedge clk)
        if (u_stb && u_we && u_adr[3:2] == 2'd0) begin
            if (u_uart.tx_full) $fwrite(32'h8000_0002, "<FULL>");
            $fwrite(32'h8000_0002, "%c", u_dat_w[7:0]);
        end
`endif

    wire unused = &{1'b0, u_irq};
endmodule
