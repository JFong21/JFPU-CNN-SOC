// Serial divider for triangle setup: q = trunc((num << F) / den), modulo 2^QW, one quotient
// bit per clock (restoring division), NW + F clocks after start. gfx_setup runs eight of them
// side by side, one per attribute gradient.
//   num  signed numerator, |num| < 2^(NW-1)
//   den  positive divisor (the triangle's doubled area), < 2^DW
//   q    the quotient truncated toward zero, its low QW bits (the planes are modulo 2^QW)
module gfx_div #(
    parameter int NW = 35,
    parameter int DW = 31,
    parameter int F  = 20,
    parameter int QW = 40
)(
    input  logic                 clk,
    input  logic                 rst_n,
    input  logic                 start,
    input  logic signed [NW-1:0] num,
    input  logic [DW-1:0]        den,
    output logic                 busy,
    output logic [QW-1:0]        q
);
    localparam int BITS = NW - 1 + F;          // dividend magnitude bits
    localparam int CW   = $clog2(BITS + 1);

    logic [BITS-1:0] dvd;                      // dividend bits still to bring down, MSB first
    logic [DW:0]     rem;                      // partial remainder (< 2 den)
    logic [QW-1:0]   qa;                       // quotient magnitude, low QW bits
    logic [DW-1:0]   d;
    logic            neg;
    logic [CW-1:0]   cnt;
    logic [DW:0]     trial;

    assign trial = {rem[DW-1:0], dvd[BITS-1]} - {1'b0, d};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy <= 1'b0;
            cnt  <= '0;
            dvd  <= '0;
            rem  <= '0;
            qa   <= '0;
            d    <= '0;
            neg  <= 1'b0;
        end else if (start) begin
            busy <= 1'b1;
            cnt  <= CW'(BITS);
            dvd  <= BITS'({(num[NW-1] ? NW'(-num) : NW'(num)), F'(0)});   // |num| << F
            rem  <= '0;
            qa   <= '0;
            d    <= den;
            neg  <= num[NW-1];
        end else if (busy) begin
            if (!trial[DW]) begin                // shifted remainder >= d
                rem <= trial;
                qa  <= {qa[QW-2:0], 1'b1};
            end else begin
                rem <= {rem[DW-1:0], dvd[BITS-1]};
                qa  <= {qa[QW-2:0], 1'b0};
            end
            dvd <= dvd << 1;
            cnt <= cnt - 1'b1;
            if (cnt == CW'(1)) busy <= 1'b0;
        end
    end
    assign q = neg ? QW'(-qa) : qa;
endmodule
