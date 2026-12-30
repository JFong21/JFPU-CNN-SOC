// UART 8N1, DIV clocks a bit (100 at 100 MHz = 1 Mbaud): a received byte comes out as a
// one-clock rx_v; tx_v sends tx_d when not busy.
module gp_uart #(parameter int DIV = 100) (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       rxd,
    output logic       rx_v,
    output logic [7:0] rx_d,
    input  logic       tx_v,
    input  logic [7:0] tx_d,
    output logic       tx_busy,
    output logic       txd
);
    localparam int CW = $clog2(DIV + 1);
    logic [2:0]    rs;
    logic [CW-1:0] rc, tc;
    logic [3:0]    rn, tn;
    logic [7:0]    rsh;
    logic [9:0]    tsh;
    logic          rbusy;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= 3'b111; rc <= '0; rn <= '0; rsh <= '0; rbusy <= 1'b0; rx_v <= 1'b0; rx_d <= '0;
            tc <= '0; tn <= '0; tsh <= '1; tx_busy <= 1'b0; txd <= 1'b1;
        end else begin
            rs   <= {rs[1:0], rxd};
            rx_v <= 1'b0;
            if (!rbusy) begin
                if (!rs[2]) begin rbusy <= 1'b1; rc <= CW'(DIV / 2); rn <= '0; end
            end else if (rc != 0) rc <= rc - 1'b1;
            else begin
                rc <= CW'(DIV - 1);
                rn <= rn + 1'b1;
                if (rn == 4'd0) begin
                    if (rs[2]) rbusy <= 1'b0;             // a glitch, not a start bit
                end else if (rn == 4'd9) begin
                    rbusy <= 1'b0;
                    if (rs[2]) begin rx_v <= 1'b1; rx_d <= rsh; end   // good stop bit
                end else rsh <= {rs[2], rsh[7:1]};
            end
            if (!tx_busy) begin
                if (tx_v) begin tx_busy <= 1'b1; tsh <= {1'b1, tx_d, 1'b0}; tc <= CW'(DIV - 1); tn <= '0; end
            end else if (tc != 0) tc <= tc - 1'b1;
            else begin
                tc  <= CW'(DIV - 1);
                tsh <= {1'b1, tsh[9:1]};
                tn  <= tn + 1'b1;
                if (tn == 4'd9) tx_busy <= 1'b0;
            end
            txd <= tx_busy ? tsh[0] : 1'b1;
        end
    end
endmodule
