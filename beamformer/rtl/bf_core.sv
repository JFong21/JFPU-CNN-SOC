// The whole beamformer without the board: PDM in, direction and audio out, UDP over RMII.
//
//   pdm_rx -> cic_decim -> fir_dc -> beamformer -> bf_pkt -> udp_tx -> RMII
//                                         \-> bf_display (LEDs, 7-segment)
//
// Switches: SW4..0 quiet threshold, the display blanks when the loudest beam's mean power is
// below 2**SW[4:0]. SW15 steers the audio by hand to beam SW13..8 (0..36, clamped) instead of
// following the direction estimate. SW14 (wiring check) replaces the audio with one raw
// microphone, SW10..8, straight after its filters: tap a mic and only its channel should jump.
module bf_core import bf_pkg::*; #(
    parameter              COEF_INIT    = "fir_coef.hex",
    parameter              DELAY_INIT   = "delay_tab.hex",
    parameter int          BLOCK_LOG2   = 11,
    parameter int          REFRESH_LOG2 = 18,
    parameter logic [31:0] SRC_IP       = {8'd192, 8'd168, 8'd1, 8'd50}
)(
    input  logic                  clk,        // 100 MHz
    input  logic                  rst_n,      // synchronous release
    input  logic                  eth_clk,    // 50 MHz, from the same MMCM as clk
    input  logic                  eth_rst_n,  // released on eth_clk
    output logic                  pdm_clk,
    input  logic [BF_NMIC/2-1:0]  pdm_dat,
    input  logic [15:0]           sw,
    output logic [15:0]           led,
    output logic [7:0]            seg_n,
    output logic [7:0]            an_n,
    output logic                  rmii_tx_en,
    output logic [1:0]            rmii_txd
);
    /* verilator lint_off UNUSEDSIGNAL */
    logic [15:0] sw1, sw2;              // SW7..5 are spare
    /* verilator lint_on UNUSEDSIGNAL */
    always_ff @(posedge clk) begin
        sw1 <= sw;
        sw2 <= sw1;
    end

    logic                       pdm_stb;
    logic [BF_NMIC-1:0]         pdm_bits;
    logic                       cic_stb;
    logic signed [BF_CIC_W-1:0] cic_out [BF_NMIC];
    logic                       dc_v;
    logic [$clog2(BF_NMIC)-1:0] dc_ch;
    logic signed [15:0]         dc_y;

    pdm_rx u_pdm (.clk, .rst_n, .pdm_clk, .pdm_dat, .stb (pdm_stb), .bits (pdm_bits));
    cic_decim u_cic (.clk, .rst_n, .in_stb (pdm_stb), .in_bits (pdm_bits),
                     .out_stb (cic_stb), .out (cic_out));
    fir_dc #(.COEF_INIT (COEF_INIT)) u_fir (
        .clk, .rst_n, .in_stb (cic_stb), .in (cic_out), .out_v (dc_v), .out_ch (dc_ch), .out_y (dc_y));

    logic               manual, quiet;
    logic [5:0]         man_beam, audio_sel, doa, audio_beam, pow_idx;
    logic [31:0]        doa_pow, pow_q;
    logic               audio_v, pass_done, block_done;
    logic signed [15:0] audio_y;

    assign manual    = sw2[15];
    assign man_beam  = sw2[13:8] > 6'(BF_NBEAM - 1) ? 6'(BF_NBEAM - 1) : sw2[13:8];
    // registered: these feed compares in the beamformer, the display and the packet header,
    // and they only change when a block ends (or a switch moves)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            audio_sel <= 6'(BF_NBEAM / 2);
            quiet     <= 1'b1;
        end else begin
            audio_sel <= manual ? man_beam : doa;
            quiet     <= doa_pow < (32'd1 << sw2[4:0]);
        end
    end

    beamformer #(.DELAY_INIT (DELAY_INIT), .BLOCK_LOG2 (BLOCK_LOG2)) u_bf (
        .clk, .rst_n, .in_v (dc_v), .in_ch (dc_ch), .in_y (dc_y),
        .audio_sel, .audio_v, .audio_y, .audio_beam, .pass_done, .block_done, .doa, .doa_pow,
        .pow_idx, .pow_q, .beam_v (), .beam_b (), .beam_y ());

    // packet audio: the steered beam, or one raw mic (SW14) to check the wiring
    logic               raw, pk_v;
    logic [2:0]         raw_ch;
    logic signed [15:0] pk_y;
    logic [7:0]         pk_src;
    assign raw    = sw2[14];
    assign raw_ch = sw2[10:8];
    assign pk_v   = raw ? (dc_v && dc_ch == raw_ch) : audio_v;
    assign pk_y   = raw ? dc_y : audio_y;
    assign pk_src = raw ? {5'b10000, raw_ch} : {2'b00, audio_beam};

    logic        start_tgl, tx_half;
    logic [10:0] rd_addr;
    logic [7:0]  rd_data;
    bf_pkt u_pkt (
        .clk, .rst_n, .audio_v (pk_v), .audio_y (pk_y), .audio_src (pk_src), .pass_done,
        .block_done, .doa, .quiet, .manual, .raw, .pow_idx, .pow_q, .start_tgl, .tx_half, .eth_clk, .rd_addr, .rd_data);

    udp_tx #(.SRC_IP (SRC_IP), .PAY_LEN (16 + 4 * BF_NBEAM + 2 * BF_AUDIO_N)) u_tx (
        .eth_clk, .rst_n (eth_rst_n), .start_tgl, .half (tx_half), .rd_addr, .rd_data,
        .tx_en (rmii_tx_en), .txd (rmii_txd), .busy (), .dropped ());

    bf_display #(.REFRESH_LOG2 (REFRESH_LOG2)) u_disp (
        .clk, .rst_n, .beam (audio_sel), .quiet, .manual, .pow (doa_pow), .led, .seg_n, .an_n);
endmodule
