// 8N1 UART, both directions, no FIFOs (the modem reads and writes a byte at a time).
module am_uart #(
    parameter int DIV = 868                  // clocks per bit: 100 MHz / 115200
)(
    input  logic       clk,
    input  logic       rst_n,
    input  logic       rxd,                  // from the PC (idle high)
    output logic       rx_v,                 // one clock: rx_b is a new byte
    output logic [7:0] rx_b,
    input  logic       tx_v,                 // send tx_b (only while !tx_busy)
    input  logic [7:0] tx_b,
    output logic       tx_busy,
    output logic       txd
);
    localparam int CW = $clog2(DIV + 1);

    // ---- receive: sync, wait for a start bit, sample each bit in its middle --------------
    logic        r1, r2;
    logic        r_on;
    logic [CW-1:0] r_cnt;
    logic [3:0]  r_bit;
    logic [7:0]  r_sh;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r1 <= 1'b1; r2 <= 1'b1; r_on <= 1'b0; r_cnt <= '0; r_bit <= '0; r_sh <= '0;
            rx_v <= 1'b0; rx_b <= '0;
        end else begin
            r1 <= rxd;
            r2 <= r1;
            rx_v <= 1'b0;
            if (!r_on) begin
                if (!r2) begin                         // start bit: its middle is DIV/2 away
                    r_on <= 1'b1; r_cnt <= CW'(DIV / 2); r_bit <= '0;
                end
            end else if (r_cnt != 0) begin
                r_cnt <= r_cnt - 1'b1;
            end else begin
                r_cnt <= CW'(DIV - 1);
                r_bit <= r_bit + 1'b1;
                if (r_bit == 4'd0) begin
                    if (r2) r_on <= 1'b0;               // glitch, not a start bit
                end else if (r_bit <= 4'd8) begin
                    r_sh <= {r2, r_sh[7:1]};
                end else begin                          // stop bit
                    r_on <= 1'b0;
                    if (r2) begin
                        rx_v <= 1'b1;
                        rx_b <= r_sh;
                    end
                end
            end
        end
    end

    // ---- transmit: start bit at once, then 8 data bits LSB first, then a full stop bit ------
    logic [8:0]  t_sh;
    logic [3:0]  t_bit;                        // bits still to put on the line
    logic [CW-1:0] t_cnt;                      // clocks left of the bit on the line
    assign tx_busy = t_bit != 0 || t_cnt != 0;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            t_sh <= '1; t_bit <= '0; t_cnt <= '0; txd <= 1'b1;
        end else if (t_cnt != 0) begin
            t_cnt <= t_cnt - 1'b1;
        end else if (t_bit != 0) begin
            txd   <= t_sh[0];
            t_sh  <= {1'b1, t_sh[8:1]};
            t_bit <= t_bit - 1'b1;
            t_cnt <= CW'(DIV - 1);
        end else if (tx_v) begin
            txd   <= 1'b0;
            t_sh  <= {1'b1, tx_b};
            t_bit <= 4'd9;
            t_cnt <= CW'(DIV - 1);
        end
    end
endmodule
