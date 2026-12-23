// Keyword spotter's microphone and feature front end, a Wishbone slave in SoC slot 8
// (0x1800_0000) of the keyword-spotting build (soc_top KWS = 1; the slot is the sound tracker's
// in the detector build). The firmware (fw/kws.c) reads the newest 48 feature frames from here
// and runs the CNN on the accelerator.
//
//   M_DATA -- pdm_rx -- cic_decim -- fir_dc --(one of 2 channels)-- kws_engine -- feature RAM
//   3.125 MHz          195 kHz       48.8 kHz                      FFT, 24 bands,  64 x 24 bytes
//                                                                  log, every 21 ms
//
// The front end is the beamformer's (beamformer/rtl), built for 2 channels with
// +define+BF_NMIC_OVERRIDE=2 exactly as in spectro/: the board's one mic answers in one half of
// the PDM clock (channel 1 by Digilent's manual; CTRL.CH0 picks the other half).
//
// Registers (word access):
//   0x000 ID       R   0x4B57_5331 ("KWS1")
//   0x004 CTRL     RW  [0] RUN: 0 holds the engine at its start (ring empty, no frames);
//                      1 runs it. [1] CH0: listen in channel 0 (the clock's high half)
//   0x008 FRAMES   R   feature frames finished since RUN went to 1; the newest is in ring slot
//                      (FRAMES - 1) mod 64
//   0x00C STATUS   R   [7:0] overruns (frames skipped, saturating), [12:8] level: bit length of
//                      the loudest sample of the last hop (0..16)
//   0x010 SAMPLES  R   audio samples into the engine since RUN
//   0x800-0xFFF    R   feature RAM: frame slot s (0..63) at 0x800 + 32 s, bands 0..23 in bytes
//                      0..23 (byte b of the word at 0x800 + 32 s + 4 (b / 4)), bytes 24..31 read 0
// Everything acks the cycle after the strobe, reads included (the feature RAM's registered
// output is that cycle's data). Writes to read-only registers are dropped.
//
// Simulation only: +kws_samples=<file> writes every sample the engine takes (hex), so a test can
// run the model on exactly what the hardware heard.
module kws_io import bf_pkg::*, kws_pkg::*; #(
    parameter COEF_INIT = "fir_coef.hex",
    parameter HANN_INIT = "sp_hann.hex",
    parameter TW_INIT   = "sp_twiddle.hex",
    parameter MEL_INIT  = "kws_mel.hex"
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        stb,
    input  logic        we,
    input  logic [31:0] adr,
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    output logic        ack,
    output logic [31:0] dat_r,
    output logic        pdm_clk,
    input  logic        pdm_dat
);
    if (BF_NMIC != 2) begin : g_nmic
        $error("kws_io needs the 2-channel front end: +define+BF_NMIC_OVERRIDE=2");
    end

    // ---- registers ----------------------------------------------------------------------------
    logic run, ch0;
    logic [31:0] samples;

    // ---- front end ----------------------------------------------------------------------------
    logic                         pdm_stb, cic_stb, dc_v;
    logic [BF_NMIC-1:0]           pdm_bits;
    logic signed [BF_CIC_W-1:0]   cic_out [BF_NMIC];
    logic [$clog2(BF_NMIC)-1:0]   dc_ch;
    logic signed [15:0]           dc_y;

    pdm_rx u_pdm (.clk, .rst_n, .pdm_clk, .pdm_dat (pdm_dat), .stb (pdm_stb), .bits (pdm_bits));
    cic_decim u_cic (.clk, .rst_n, .in_stb (pdm_stb), .in_bits (pdm_bits),
                     .out_stb (cic_stb), .out (cic_out));
    fir_dc #(.COEF_INIT (COEF_INIT)) u_fir (
        .clk, .rst_n, .in_stb (cic_stb), .in (cic_out),
        .out_v (dc_v), .out_ch (dc_ch), .out_y (dc_y));

    logic               s_v;
    logic signed [15:0] s_x;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s_v <= 1'b0; s_x <= '0;
        end else begin
            s_v <= dc_v && dc_ch == !ch0 && run;
            s_x <= dc_y;
        end
    end

    // ---- engine and feature RAM -----------------------------------------------------------------
    logic        o_we;
    logic [31:0] o_frame, frames;
    logic [4:0]  o_band, level;
    logic [7:0]  o_val, overruns;

    kws_engine #(.HANN_INIT (HANN_INIT), .TW_INIT (TW_INIT), .MEL_INIT (MEL_INIT)) u_eng (
        .clk, .rst_n, .en (run), .s_v, .s_x,
        .out_we (o_we), .out_frame (o_frame), .out_band (o_band), .out_val (o_val),
        .frames, .overruns, .level);

    localparam int FA = KWS_RING_LOG2 + 3;         // feature RAM word address bits (512 words)
    logic [31:0]   fram [2 ** FA];
    logic [FA-1:0] f_wa, f_ra;
    logic [31:0]   f_q;
    initial for (int i = 0; i < 2 ** FA; i++) fram[i] = '0;
    assign f_wa = {o_frame[KWS_RING_LOG2-1:0], o_band[4:2]};
    assign f_ra = adr[FA+1:2];
    always_ff @(posedge clk) begin
        for (int b = 0; b < 4; b++)
            if (o_we && o_band[1:0] == 2'(b)) fram[f_wa][8*b +: 8] <= o_val;
        f_q <= fram[f_ra];
    end

    // ---- bus ------------------------------------------------------------------------------------
    logic       ram_sel;
    logic [31:0] reg_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack <= 1'b0; run <= 1'b0; ch0 <= 1'b0; samples <= '0; ram_sel <= 1'b0; reg_q <= '0;
        end else begin
            ack     <= stb;
            ram_sel <= adr[11];
            if (!run)     samples <= '0;
            else if (s_v) samples <= samples + 1'b1;
            if (stb) begin
                if (we && !adr[11] && adr[10:2] == 9'd1 && sel[0]) begin
                    run <= dat_w[0];
                    ch0 <= dat_w[1];
                end
                case (adr[10:2])
                    9'd0:    reg_q <= 32'h4B57_5331;
                    9'd1:    reg_q <= {30'b0, ch0, run};
                    9'd2:    reg_q <= frames;
                    9'd3:    reg_q <= {19'b0, level, overruns};
                    9'd4:    reg_q <= samples;
                    default: reg_q <= '0;
                endcase
            end
        end
    end
    assign dat_r = ram_sel ? f_q : reg_q;

`ifndef SYNTHESIS
    int    f_smp = 0;
    string fn;
    initial if ($value$plusargs("kws_samples=%s", fn)) f_smp = $fopen(fn, "w");
    always @(posedge clk) if (f_smp != 0 && s_v) $fwrite(f_smp, "%04x\n", 16'(s_x));
`endif
endmodule
