// 8N1 UART for the analyzer's link. DIV = clock cycles per bit. A received byte whose stop bit
// is low (a framing error, or the start of a serial break) is dropped.
module la_uart #(parameter int DIV = 100) (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       rxd,                // synchronized here
    output logic       rx_v,
    output logic [7:0] rx_d,
    input  logic       tx_v,               // send tx_d (ignored while busy)
    input  logic [7:0] tx_d,
    output logic       tx_busy,
    output logic       txd
);
    localparam int CW = $clog2(DIV + 1);
    (* ASYNC_REG = "TRUE" *) logic [1:0] rs;
    logic [CW-1:0] rc, tc;
    logic [3:0]    rn, tn;
    logic [8:0]    rsh;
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
            end else if (rc == '0) begin
                rc  <= CW'(DIV - 1);
                rsh <= {rs[1], rsh[8:1]};
                rn  <= rn + 4'd1;
                if (rn == 4'd9) begin                // start + 8 data + stop sampled
                    rbusy <= 1'b0;
                    if (rs[1] && !rsh[0]) begin rx_v <= 1'b1; rx_d <= rsh[8:1]; end
                end
            end else rc <= rc - CW'(1);

            if (!tx_busy) begin
                if (tx_v) begin tsh <= {1'b1, tx_d, 1'b0}; tx_busy <= 1'b1; tc <= CW'(DIV - 1); tn <= 4'd0; end
            end else if (tc == '0) begin
                tc  <= CW'(DIV - 1);
                tsh <= {1'b1, tsh[9:1]};
                tn  <= tn + 4'd1;
                if (tn == 4'd9) tx_busy <= 1'b0;
            end else tc <= tc - CW'(1);
            txd <= tx_busy ? tsh[0] : 1'b1;
        end
    end
endmodule
