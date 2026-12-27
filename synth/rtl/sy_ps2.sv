// PS/2 receiver: the Nexys A7's USB HID host chip (a PIC24) turns a USB keyboard into an
// old-style PS/2 keyboard on two open-drain lines (Digilent reference manual, "USB HID Host").
//
// The keyboard drives both lines; it sends 11-bit frames, data valid on the clock's falling
// edge: start (0), 8 data bits LSB first, odd parity, stop (1). Its clock runs at 10..30 kHz,
// so each half period lasts 15 us or more.
//
//   ps2_clk ─ 2 flops ─ filter: the clock counts as 0 (1) only after FILT samples in a row,
//                       one sample every 16 clocks (FILT = 8: 1.28 us at 100 MHz)
//   falling edge of the filtered clock: shift the (synchronized) data bit in
//   11 bits in: check start, parity, stop -> byte_v (good) or err (bad frame, dropped)
//   no falling edge for TO clocks mid-frame: start over (a lost edge can't shift every
//   later frame by one bit) and pulse err (a byte was lost)
//
// Receive only: the FPGA never pulls the clock low, so it never talks to the keyboard.
module sy_ps2 #(
    parameter int FILT = 8,
    parameter int TO   = 32768             // 328 us at 100 MHz; bits come every 33..100 us
)(
    input  logic       clk,
    input  logic       rst_n,
    input  logic       ps2_clk,
    input  logic       ps2_dat,
    output logic       byte_v,
    output logic [7:0] byte_d,
    output logic       err
);
    logic [1:0] cs, ds;                    // synchronizers
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cs <= 2'b11; ds <= 2'b11;
        end else begin
            cs <= {cs[0], ps2_clk};
            ds <= {ds[0], ps2_dat};
        end
    end

    logic [3:0]      div;
    logic [FILT-1:0] hist;
    logic            cf, cf_q;             // filtered clock, last value
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            div <= '0; hist <= '1; cf <= 1'b1; cf_q <= 1'b1;
        end else begin
            div  <= div + 4'd1;
            cf_q <= cf;
            if (div == 4'd15) begin
                hist <= {hist[FILT-2:0], cs[1]};
                if (&hist)      cf <= 1'b1;
                else if (~|hist) cf <= 1'b0;
            end
        end
    end
    wire fall = cf_q && !cf;

    logic [3:0]  nb;                       // bits in so far
    logic [10:0] sh;                       // newest bit at the top
    logic [$clog2(TO+1)-1:0] idle;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            nb <= '0; sh <= '0; idle <= '0; byte_v <= 1'b0; byte_d <= '0; err <= 1'b0;
        end else begin
            byte_v <= 1'b0;
            err    <= 1'b0;
            if (fall) begin
                idle <= '0;
                sh   <= {ds[1], sh[10:1]};
                if (nb == 4'd10) begin
                    nb <= '0;
                    // sh[1] = start, sh[9:2] = data, sh[10] = parity, ds[1] = stop
                    if (!sh[1] && ds[1] && (^{sh[10:2]})) begin
                        byte_v <= 1'b1;
                        byte_d <= sh[9:2];
                    end else begin
                        err <= 1'b1;
                    end
                end else begin
                    nb <= nb + 4'd1;
                end
            end else if (nb != 0) begin
                if (idle == TO[$bits(idle)-1:0]) begin
                    nb   <= '0;
                    idle <= '0;
                    err  <= 1'b1;
                end else begin
                    idle <= idle + 1'b1;
                end
            end
        end
    end
endmodule
