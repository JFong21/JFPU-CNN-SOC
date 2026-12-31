// The loader: a codeword's 972 value bytes (two 4-bit values a byte, from ld_udp) become the
// 24 block columns of a bank of the decoder's APP memory, one column (81 values) at a time:
// value << SH in each lane, and the value's sign (the channel's hard decision) as the RAW bit.
// 81 is odd, so every other column starts with the low nibble of a byte that ended the last.
// When the 24th column is written, done pulses with the datagram's header (ld_ctl marks the
// bank full). Columns are written in order; nothing is written before the first value byte, so a
// datagram dropped as bad never touches the bank.
module ld_in import ld_pkg::*; (
    input  logic            clk,
    input  logic            rst_n,
    input  logic            vin_valid,
    input  logic [7:0]      vin_data,
    input  logic            vin_sop,
    output logic            lw_en,
    output logic [4:0]      lw_col,
    output logic [Z*AB-1:0] lw_app,
    output logic [Z-1:0]    lw_raw,
    output logic            done          // (a pulse with the last column's write)
);
    logic [Z*LB-1:0] buf_q, buf_n, buf_w;
    logic [6:0]      p;                    // next free lane
    logic [4:0]      col;
    logic            emit, carry;
    logic [6:0]      nb;
    always_comb begin
        nb = vin_sop ? 7'd0 : p;
        buf_n = buf_q;
        buf_w = buf_q;
        emit = 1'b0; carry = 1'b0;
        buf_n[int'(nb)*LB +: LB] = vin_data[7:4];
        if (nb == 7'(Z - 1)) begin
            emit = 1'b1; carry = 1'b1;          // the low nibble starts the next column
            buf_w = buf_n;
        end else begin
            buf_n[(int'(nb) + 1)*LB +: LB] = vin_data[3:0];
            buf_w = buf_n;
            emit = nb + 7'd1 == 7'(Z - 1);
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            buf_q <= '0; p <= '0; col <= '0; lw_en <= 1'b0; lw_col <= '0; lw_app <= '0; lw_raw <= '0;
            done <= 1'b0;
        end else begin
            lw_en <= 1'b0; done <= 1'b0;
            if (vin_valid) begin
                automatic logic [4:0] c = vin_sop ? 5'd0 : col;
                if (emit) begin
                    lw_en <= 1'b1; lw_col <= c;
                    for (int z = 0; z < Z; z++) begin
                        lw_app[z*AB +: AB] <= AB'($signed(buf_w[z*LB +: LB])) <<< SH;
                        lw_raw[z] <= buf_w[z*LB + LB - 1];
                    end
                    done <= c == 5'(NB - 1);
                    col <= c + 1'b1;
                    if (carry) begin
                        buf_q <= '0; buf_q[LB-1:0] <= vin_data[3:0]; p <= 7'd1;
                    end else begin
                        buf_q <= buf_n; p <= 7'd0;
                    end
                end else begin
                    buf_q <= buf_n; p <= nb + 7'd2; col <= c;
                end
            end
        end
    end
endmodule
