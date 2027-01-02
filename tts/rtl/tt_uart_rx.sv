// UART receiver, 8N1, DIV clocks a bit (868: 115,200 baud at 100 MHz). The line is synchronized, a start
// bit is checked at its middle, data bits sampled at theirs; a missing stop bit drops the byte.
module tt_uart_rx #(
    parameter int DIV = 868
)(
    input  logic       clk,
    input  logic       rst_n,
    input  logic       rx,
    output logic       v,
    output logic [7:0] d
);
    localparam int CW = $clog2(DIV + 1);
    logic [2:0]    sy;
    logic [CW-1:0] c;
    logic [3:0]    n;
    logic          busy;
    logic [7:0]    sh;
    wire           line = sy[2];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sy <= 3'b111; c <= '0; n <= '0; busy <= 1'b0; sh <= '0; v <= 1'b0; d <= '0;
        end else begin
            sy <= {sy[1:0], rx};
            v  <= 1'b0;
            if (!busy) begin
                if (!line) begin
                    busy <= 1'b1;
                    c    <= CW'(DIV / 2);
                    n    <= '0;
                end
            end else if (c != '0) c <= c - 1'b1;
            else begin
                c <= CW'(DIV - 1);
                n <= n + 4'd1;
                if (n == 4'd0) begin
                    if (line) busy <= 1'b0;             // a glitch, not a start bit
                end else if (n <= 4'd8) sh <= {line, sh[7:1]};
                else begin
                    busy <= 1'b0;
                    if (line) begin
                        v <= 1'b1;
                        d <= sh;
                    end
                end
            end
        end
    end
endmodule
