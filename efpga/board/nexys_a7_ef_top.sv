// The fabric on the Nexys A7: the 8x8 fabric, its loader on the USB-UART, and the board's
// switches, buttons, LEDs and 7-segment display on fixed pads (efpga/flow/device.py board_pins,
// the same table). LED16 shows the loader: green = configured (DONE), red = the last bitstream
// was refused.
//
// Until a bitstream is loaded the outputs are off (LEDs dark, display blank), as a real FPGA keeps
// its I/O pins floating until configuration is done.
module nexys_a7_ef_top #(
    parameter int BIT_CLKS = 100,              // 1 Mbaud at 100 MHz
    parameter int TIMEOUT_BITS = 100000        // a file that stops arriving is abandoned after 0.1 s
) (
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic        UART_TXD_IN,           // from the PC
    output logic        UART_RXD_OUT,          // to the PC
    input  logic [15:0] SW,
    input  logic        BTNC, BTNU, BTNL, BTNR, BTND,
    output logic [15:0] LED,
    output logic [7:0]  AN,
    output logic        CA, CB, CC, CD, CE, CF, CG, DP,
    output logic        LED16_G, LED16_R
);
    localparam int NX = 8, NY = 8, W = 6, N = 4;
    localparam int NPAD = 2 * (NX + NY) * W;
    localparam int NB = NX * NY * (N * 18 + N * 4 * 5 + 4 * W * 5) + NPAD;
    logic clk;
    assign clk = CLK100MHZ;

    (* ASYNC_REG = "TRUE" *) logic [1:0] rst_s;
    always_ff @(posedge clk or negedge CPU_RESETN)
        if (!CPU_RESETN) rst_s <= '0; else rst_s <= {rst_s[0], 1'b1};
    wire rst_n = rst_s[1];

    // device.pad_at for the board pins
    function automatic integer pad_at(input integer s, input integer x, input integer y, input integer t);
        pad_at = (s == 0 ? 0 : s == 1 ? NX * W : s == 2 ? (NX + NY) * W : (2 * NX + NY) * W)
               + ((s % 2) == 0 ? x : y) * W + t;
    endfunction

    // inputs: two-flop synchronizers, then an input register clocked with the fabric (like an
    // FPGA's input flip-flop in the I/O block). So the fabric's inputs change only at fabric clock
    // edges, every path in the fabric starts and ends at an edge of the fabric clock, and one
    // multicycle constraint covers them all (constraints/nexys_a7_ef.xdc). A design sees a pin
    // one fabric clock after it changed.
    (* ASYNC_REG = "TRUE" *) logic [20:0] in_s0, in_s1;
    logic [20:0] in_q;
    always_ff @(posedge clk) begin
        in_s0 <= {BTND, BTNR, BTNL, BTNU, BTNC, SW};
        in_s1 <= in_s0;
        if (ce) in_q <= in_s1;
    end
    logic [NPAD-1:0] pad_in, pad_out, pad_oe;
    always_comb begin
        pad_in = '0;
        for (int i = 0; i < 16; i++) pad_in[pad_at(3, 0, i / 2, i % 2)] = in_q[i];
        for (int i = 0; i < 5; i++)  pad_in[pad_at(0, i + 1, NY - 1, 0)] = in_q[16 + i];
    end

    // loader + fabric
    logic rx_v, tx_v, tx_busy;
    logic [7:0] rx_d, tx_d;
    logic ce, gsr, ghigh, cfg_shift, cfg_din, cfg_dout, done, failed;
    la_uart #(.DIV(BIT_CLKS)) u_uart (
        .clk, .rst_n, .rxd(UART_TXD_IN), .rx_v, .rx_d, .tx_v, .tx_d, .tx_busy, .txd(UART_RXD_OUT));
    ef_loader #(.NX(NX), .NY(NY), .W(W), .N(N), .NB(NB), .BIT_CLKS(BIT_CLKS), .TIMEOUT_BITS(TIMEOUT_BITS)) u_loader (
        .clk, .rst_n, .rx_v, .rx_d, .tx_v, .tx_d, .tx_busy,
        .ce, .gsr, .ghigh, .cfg_shift, .cfg_din, .cfg_dout, .done, .failed);
    ef_fabric #(.NX(NX), .NY(NY), .W(W), .N(N)) u_fab (
        .clk, .ce, .gsr, .ghigh, .cfg_shift, .cfg_din, .cfg_dout, .pad_in, .pad_out, .pad_oe);

    // outputs: a pin follows its pad only when configured (DONE) and the bitstream enables that
    // pad; otherwise it sits at its idle level (LEDs low, display anodes and segments high = off)
    logic [15:0] led_p;
    logic [7:0]  an_p, seg_p;
    always_comb begin
        for (int i = 0; i < 16; i++)
            led_p[i] = pad_oe[pad_at(1, NX - 1, i / 2, i % 2)] && pad_out[pad_at(1, NX - 1, i / 2, i % 2)];
        for (int i = 0; i < 8; i++) begin
            an_p[i]  = !pad_oe[pad_at(2, i, 0, 0)] || pad_out[pad_at(2, i, 0, 0)];
            seg_p[i] = !pad_oe[pad_at(2, i, 0, 1)] || pad_out[pad_at(2, i, 0, 1)];
        end
    end
    // During readback (DONE, but ghigh holds every wire at 0 while the chain rotates) the pins
    // keep their last values: the design is paused, not off.
    always_ff @(posedge clk) begin
        if (!done) begin
            LED <= '0; AN <= '1; {DP, CG, CF, CE, CD, CC, CB, CA} <= '1;
        end else if (!ghigh) begin
            LED <= led_p; AN <= an_p; {DP, CG, CF, CE, CD, CC, CB, CA} <= seg_p;
        end
        LED16_G <= done;
        LED16_R <= failed;
    end
endmodule
