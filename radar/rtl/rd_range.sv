// Range processing of one chirp as its datagram streams in: 512 big-endian int16 samples (two
// bytes each, from rd_udp), the Hann window, the 512-point FFT, and the 256 kept bins into the
// corner-turn memory row of the chirp (rd_model.range_fft).
//
//   IDLE   ready for a chirp (idle = 1); a byte with vin_sop starts one
//   LOAD   1024 bytes: each second byte completes a sample -> window -> FFT
//   FLUSH  512 zeros into the window pipeline: the chirp's outputs come out of the FFT while they
//          go in (the FFT delays by N - 1 samples), and the FFT stays aligned to 512-sample blocks
//   WAIT   until the chirp's last output is written; done pulses, back to IDLE
// Window: xw = (x * win[n] + 2^12) >>> 13 (fits 18 bits for any int16). FFT output j (counting
// every output since reset) is block position p = (j - 511) mod 1024 of a chirp's 1024 inputs;
// p < 512 is X[bitrev(p)], kept when bitrev(p) < 256 (p even): CT[chirp][bitrev8(p >> 1)].
module rd_range import rd_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        vin_valid,
    input  logic [7:0]  vin_data,
    input  logic        vin_sop,
    input  logic [6:0]  vin_chirp,
    output logic        idle,
    output logic        done,            // the chirp is in the corner-turn memory
    output logic [6:0]  done_chirp,
    output logic        ct_we,
    output logic [14:0] ct_addr,         // {chirp, range bin}
    output logic [35:0] ct_wd            // {re, im}
);
`include "rd_tables.svh"
    typedef enum logic [1:0] {S_IDLE, S_LOAD, S_FLUSH, S_WAIT} st_t;
    st_t         st;
    logic [9:0]  nb;                     // bytes taken / zeros pushed
    logic [7:0]  hi;
    logic [6:0]  chirp;
    // window pipeline: w0 sample + index, w1 window, w2 product, w3 rounded -> FFT
    logic               w0v, w1v, w2v, fv;
    logic signed [15:0] w0x, w1x;
    logic [8:0]         w0n;
    logic [15:0]        w1w;
    logic signed [31:0] w2p;
    logic signed [WR-1:0] fx;
    logic               last_out;
    assign idle = st == S_IDLE;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; nb <= '0; hi <= '0; chirp <= '0; w0v <= 1'b0; w0x <= '0; w0n <= '0;
        end else begin
            w0v <= 1'b0;
            case (st)
                S_IDLE: if (vin_valid && vin_sop) begin
                    chirp <= vin_chirp; hi <= vin_data; nb <= 10'd1; st <= S_LOAD;
                end
                S_LOAD: if (vin_valid) begin
                    if (!nb[0]) hi <= vin_data;
                    else begin
                        w0v <= 1'b1; w0x <= {hi, vin_data}; w0n <= nb[9:1];
                    end
                    nb <= nb + 1'b1;
                    if (nb == 10'd1023) begin st <= S_FLUSH; nb <= '0; end
                end
                S_FLUSH: begin
                    w0v <= 1'b1; w0x <= '0; w0n <= '0;
                    nb <= nb + 1'b1;
                    if (nb == 10'd511) st <= S_WAIT;
                end
                default: if (done) st <= S_IDLE;     // (idle comes with f_req: no chirp slips in)
            endcase
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin w1v <= 1'b0; w2v <= 1'b0; fv <= 1'b0; end
        else begin w1v <= w0v; w2v <= w1v; fv <= w2v; end
    end
    always_ff @(posedge clk) begin
        w1x <= w0x; w1w <= rd_win_r(w0n);
        w2p <= w1x * $signed({1'b0, w1w});
        fx  <= WR'((w2p + 32'sd4096) >>> 13);
    end

    logic                 ov;
    logic signed [WR-1:0] ore, oim;
    rd_fft #(.LOG2N (9), .W (WR), .SCALE (RSCALE)) u_fft (
        .clk, .rst_n, .in_v (fv), .in_re (fx), .in_im ('0), .out_v (ov), .out_re (ore), .out_im (oim)
    );
    logic [9:0] oc;                      // (j - 511) mod 1024
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)  oc <= 10'd513;
        else if (ov) oc <= oc + 1'b1;
    assign last_out = ov && oc == 10'd511;
    function automatic logic [7:0] rev8(input logic [7:0] x);
        for (int i = 0; i < 8; i++) rev8[i] = x[7 - i];
    endfunction
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ct_we <= 1'b0; ct_addr <= '0; ct_wd <= '0; done <= 1'b0; done_chirp <= '0;
        end else begin
            ct_we   <= ov && !oc[9] && !oc[0];
            ct_addr <= {chirp, rev8(oc[8:1])};
            ct_wd   <= {ore, oim};
            done    <= last_out;
            done_chirp <= chirp;
        end
    end
endmodule
