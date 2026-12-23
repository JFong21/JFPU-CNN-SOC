// Acoustic modem, whole board function:
//
//   M_DATA -- pdm_rx -- cic_decim -- fir_dc --(one of 2 channels)-- am_rx --> UART to the PC
//   UART from the PC / BTNC canned text --> message buffer -- am_tx --> aud (1-bit audio)
//
// The PDM front end is the beamformer's (beamformer/rtl), built for 2 channels like the
// spectrogram (+define+BF_NMIC_OVERRIDE=2): the board's mic answers in one half of the PDM
// clock, channel 1 by default; SW15 picks channel 0 instead.
//
// PC -> board: type a line; at CR or LF (or 128 bytes) the line goes out as one frame. Bytes
// that arrive while a frame is going out are dropped (the PC script waits for the frame).
// Board -> PC: every message heard, then CR LF; a frame whose header decoded but whose CRC
// failed prints "?" CR LF. The board hears itself too if a speaker is plugged in.
//
// Switches: SW1..0 volume (0 quietest), SW3..2 mode (0: 1 copy per coded bit, fastest .. 3: 8
// copies, slowest and most robust), SW15 mic channel.
// LEDs: 7..0 messages received, 13..8 frames with a bad CRC, 14 receiving, 15 sending.
module am_core import am_pkg::*; #(
    parameter COEF_INIT = "fir_coef.hex",
    parameter TW_INIT   = "sp_twiddle.hex",
    parameter COMB_INIT = "am_comb.hex",
    parameter VDL_INIT  = "am_vdl.hex",
    parameter COS_INIT  = "am_cos.hex",
    parameter PRE_INIT  = "am_pre.hex",
    parameter REF_INIT  = "am_ref.hex",
    parameter ILV_INIT  = "am_ilv.hex",
    parameter int UART_DIV = AM_UART_DIV,
    parameter int DEB_LOG2 = 20                // button debounce: 2**20 clocks = 10 ms
)(
    input  logic        clk,                   // 100 MHz
    input  logic        rst_n,
    output logic        pdm_clk,
    input  logic        pdm_dat,
    input  logic [15:0] sw,
    input  logic        btn,                   // send the canned message
    input  logic        uart_rx,
    output logic        uart_tx,
    output logic        aud,                   // 1: release the pin, 0: pull it low
    output logic [15:0] led
);
    import bf_pkg::*;
    initial begin
        if (BF_NMIC != 2) $error("am_core needs the 2-channel front end: +define+BF_NMIC_OVERRIDE=2");
    end

    // ---- mic front end ----------------------------------------------------------------------
    logic                         pdm_stb, cic_stb, dc_v;
    logic [BF_NMIC-1:0]           pdm_bits;
    logic signed [BF_CIC_W-1:0]   cic_out [BF_NMIC];
    logic [$clog2(BF_NMIC)-1:0]   dc_ch;
    logic signed [15:0]           dc_y;

    pdm_rx u_pdm (.clk, .rst_n, .pdm_clk, .pdm_dat, .stb (pdm_stb), .bits (pdm_bits));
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
            s_v <= dc_v && dc_ch == !sw[15];
            s_x <= dc_y;
        end
    end

    // ---- receiver -------------------------------------------------------------------------------
    logic       hdr_v, hdr_ok, msg_v, msg_ok, in_frame;
    logic [7:0] hdr_len, msg_len, ob_q;
    logic [1:0] hdr_mode;
    logic [6:0] ob_addr;
    am_rx #(.TW_INIT (TW_INIT), .COMB_INIT (COMB_INIT), .VDL_INIT (VDL_INIT)) u_rx (
        .clk, .rst_n, .s_v, .s_x, .hdr_v, .hdr_ok, .hdr_len, .hdr_mode, .msg_v, .msg_ok,
        .msg_len, .ob_addr, .ob_q, .in_frame,
        .det_v (), .det_n (), .det_s (), .ver_v (), .ver_ok (), .ver_c (), .ver_a (), .sym_v (), .sym_j (), .sym_sh (), .sym_zs (),
        .soft_we (), .soft_wa (), .soft_wd ());

    // ---- UART -----------------------------------------------------------------------------------
    logic       rx_v, tx_v, tx_busy;
    logic [7:0] rx_b, tx_b;
    am_uart #(.DIV (UART_DIV)) u_uart (.clk, .rst_n, .rxd (uart_rx), .rx_v, .rx_b, .tx_v, .tx_b,
                                      .tx_busy, .txd (uart_tx));

    // ---- transmitter and what feeds it ---------------------------------------------------------
    localparam int CLEN = 36;
    localparam logic [8*CLEN-1:0] CANNED = "Hello from the Nexys A7, over sound!";

    logic       mw_en, go, t_busy;
    logic [6:0] mw_addr;
    logic [7:0] mw_data, ulen, glen;
    logic       smp_v_unused, ds_v_unused;
    logic signed [15:0] smp_unused;
    am_tx #(.COS_INIT (COS_INIT), .PRE_INIT (PRE_INIT), .REF_INIT (REF_INIT),
            .ILV_INIT (ILV_INIT)) u_tx (
        .clk, .rst_n, .mw_en, .mw_addr, .mw_data, .go, .len (glen), .mode (sw[3:2]),
        .vol (sw[1:0]), .busy (t_busy), .smp_v (smp_v_unused), .smp (smp_unused),
        .ds_v (ds_v_unused), .aud);

    // button: synchronise, debounce (the level must hold for 2**DEB_LOG2 clocks), rising edge
    logic                b1, b2, bst, bst_q;
    logic [DEB_LOG2-1:0] bcnt;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            b1 <= 1'b0; b2 <= 1'b0; bst <= 1'b0; bst_q <= 1'b0; bcnt <= '0;
        end else begin
            b1 <= btn; b2 <= b1; bst_q <= bst;
            if (b2 == bst) bcnt <= '0;
            else begin
                bcnt <= bcnt + 1'b1;
                if (&bcnt) bst <= b2;
            end
        end
    end

    logic       canned;                     // copying the canned text
    logic [6:0] cidx;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mw_en <= 1'b0; mw_addr <= '0; mw_data <= '0; go <= 1'b0; ulen <= '0; glen <= '0;
            canned <= 1'b0; cidx <= '0;
        end else begin
            mw_en <= 1'b0;
            go    <= 1'b0;
            if (canned) begin
                mw_en   <= 1'b1;
                mw_addr <= cidx;
                mw_data <= CANNED[8 * (CLEN - 1 - 32'(cidx)) +: 8];
                cidx    <= cidx + 1'b1;
                if (cidx == 7'(CLEN - 1)) begin
                    canned <= 1'b0;
                    glen   <= 8'(CLEN);
                    go     <= 1'b1;
                end
            end else if (bst && !bst_q && !t_busy && !go) begin
                canned <= 1'b1;
                cidx   <= '0;
                ulen   <= '0;                    // drop a half-typed line
            end else if (rx_v && !t_busy && !go) begin
                if (rx_b == 8'h0D || rx_b == 8'h0A) begin
                    if (ulen != 0) begin
                        glen <= ulen;
                        go   <= 1'b1;
                        ulen <= '0;
                    end
                end else begin
                    mw_en   <= 1'b1;
                    mw_addr <= ulen[6:0];
                    mw_data <= rx_b;
                    if (ulen == 8'(AM_MAXLEN - 1)) begin
                        glen <= 8'(AM_MAXLEN);
                        go   <= 1'b1;
                        ulen <= '0;
                    end else begin
                        ulen <= ulen + 1'b1;
                    end
                end
            end
        end
    end

    // ---- what the receiver heard, to the PC -----------------------------------------------------
    // a message: its bytes then CR LF; a bad CRC: "?" CR LF
    typedef enum logic [2:0] {O_IDLE, O_RD, O_BYTE, O_CR, O_LF} ost_t;
    ost_t       ost;
    logic [7:0] olen, oi;
    logic       obad;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ost <= O_IDLE; olen <= '0; oi <= '0; obad <= 1'b0; tx_v <= 1'b0; tx_b <= '0;
            ob_addr <= '0;
        end else begin
            tx_v <= 1'b0;
            case (ost)
                O_IDLE: if (msg_v) begin
                    olen <= msg_len; oi <= '0; obad <= !msg_ok;
                    ob_addr <= '0;
                    ost <= msg_ok ? O_RD : O_BYTE;
                end
                O_RD: ost <= O_BYTE;            // ob_q follows ob_addr one clock later
                O_BYTE: if (!tx_busy && !tx_v) begin
                    tx_v <= 1'b1;
                    tx_b <= obad ? 8'h3F : ob_q;
                    oi   <= oi + 1'b1;
                    ob_addr <= 7'(oi + 1'b1);
                    if (obad || oi + 1'b1 == olen) ost <= O_CR;
                    else                           ost <= O_RD;
                end
                O_CR: if (!tx_busy && !tx_v) begin
                    tx_v <= 1'b1; tx_b <= 8'h0D; ost <= O_LF;
                end
                O_LF: if (!tx_busy && !tx_v) begin
                    tx_v <= 1'b1; tx_b <= 8'h0A; ost <= O_IDLE;
                end
                default: ost <= O_IDLE;
            endcase
        end
    end

    // ---- LEDs -----------------------------------------------------------------------------------
    logic [7:0] n_good;
    logic [5:0] n_bad;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            n_good <= '0; n_bad <= '0;
        end else if (msg_v) begin
            if (msg_ok) n_good <= n_good + 1'b1;
            else        n_bad  <= n_bad + 1'b1;
        end
    end
    assign led = {t_busy, in_frame, n_bad, n_good};
endmodule
