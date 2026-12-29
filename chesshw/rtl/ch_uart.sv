// UART, 8N1, DIV clocks per bit. The receiver samples mid-bit after a start bit's falling edge;
// a start bit that is gone at mid-bit is ignored as noise.
module ch_uart #(parameter int DIV = 100) (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       rxd,
    output logic       rx_v,
    output logic [7:0] rx_d,
    input  logic       tx_v,               // send tx_d (only when !tx_busy)
    input  logic [7:0] tx_d,
    output logic       tx_busy,
    output logic       txd
);
    localparam int CW = $clog2(DIV + 1);
    logic [1:0]    rs;
    logic [CW-1:0] rc, tc;
    logic [3:0]    rn, tn;
    logic [7:0]    rsh;
    logic [9:0]    tsh;
    logic          rbusy;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= 2'b11; rc <= '0; rn <= '0; rsh <= '0; rbusy <= 1'b0; rx_v <= 1'b0; rx_d <= '0;
            tc <= '0; tn <= '0; tsh <= '1; tx_busy <= 1'b0; txd <= 1'b1;
        end else begin
            rs   <= {rs[0], rxd};
            rx_v <= 1'b0;
            if (!rbusy) begin
                if (!rs[1]) begin rbusy <= 1'b1; rc <= CW'(DIV / 2); rn <= 4'd0; end
            end else if (rc != '0) begin
                rc <= rc - 1'b1;
            end else begin
                rc <= CW'(DIV - 1);
                rn <= rn + 4'd1;
                if (rn == 4'd0) begin
                    if (rs[1]) rbusy <= 1'b0;                  // start bit vanished: noise
                end else if (rn == 4'd9) begin
                    rbusy <= 1'b0;
                    if (rs[1]) begin rx_v <= 1'b1; rx_d <= rsh; end   // good stop bit
                end else
                    rsh <= {rs[1], rsh[7:1]};
            end

            if (!tx_busy) begin
                if (tx_v) begin
                    tsh <= {1'b1, tx_d, 1'b0}; tx_busy <= 1'b1; tc <= CW'(DIV - 1); tn <= 4'd0;
                    txd <= 1'b0;
                end
            end else if (tc != '0) begin
                tc <= tc - 1'b1;
            end else begin
                tc <= CW'(DIV - 1);
                if (tn == 4'd9) tx_busy <= 1'b0;
                else begin
                    tn  <= tn + 4'd1;
                    tsh <= {1'b1, tsh[9:1]};
                    txd <= tsh[1];
                end
            end
        end
    end
endmodule
