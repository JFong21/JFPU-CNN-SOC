// Search-and-rescue payload I/O, bus slot 0x1900_0000 (detector build only): the thermal
// camera, the flight controller's MAVLink serial port, the payload release and the beacon.
//
//   lepton_vospi + thermal_stats   FLIR Lepton 3.5 in, per-tile heat statistics out
//   uart (second instance)         MAVLink to/from the flight controller (PX4 / ArduPilot
//                                  TELEM port), MAV_BAUD 8N1
//   drop_guard                     the release servo, behind a hardware arm/fire interlock
//   beacon                         strobe light and siren outputs
//   vd_core (voice/rtl)            hears people shouting under the rotors: the sound tracker's
//                                  mic ring (snd_track.sv's front end) in, a direction out
// Firmware: fw/sar.c (fw/sarcore.h's th_unpack reads the tiles, fw/mavlink.h, fw/geo.h).
//
// Registers (byte offsets in the 4 KB window; anything unlisted reads 0, writes are dropped):
//   0x000 TH_CTRL   RW [0] read the camera (0: CS held high)
//   0x004 TH_STAT   R  [15:0] frames finished, [19:16] segments of the last frame (F = whole),
//                      [20] resyncing (CS high for 185 ms after an error or at start)
//   0x008 TH_BAND   RW [15:0] lowest, [31:16] highest body-band value (reset 27.0 / 40.0 C)
//   0x00C TH_FIRE   RW [15:0] fire threshold (reset 100.0 C)
//   0x010 TH_ERR    R  [15:0] CRC errors, [31:16] packets out of order (both wrap)
//   0x014 TH_BAD    R  [15:0] segments thrown away (repeats, errors)
//   0x01C SAR_ID    R  0x5A52_0001
//   0x200..0x3FC    R  the tile table, word i = thermal_stats word i (2 per tile, 64 tiles)
//   0x400 MAV_DATA, 0x404 MAV_STATUS, 0x408 MAV_IRQ_EN   the MAVLink UART, as uart.sv
//                   (DATA, STATUS, IRQ_EN; both interrupts off at reset): its irq is this
//                   slot's irq, ORed into the core's external interrupt (soc_top)
//   0x600 DROP_ARM  W  ARM_KEY arms for 10 s, 0 disarms
//                   R  [1:0] 0 disarmed, 1 armed, 2 releasing; [2] safety switch on
//   0x604 DROP_FIRE W  FIRE_KEY opens the hook (1.5 s) if armed
//   0x608 BEACON    RW [0] strobe, [1] siren
//   0x800..0x9FC    the voice detector, word i = voice/rtl/vd_core.sv register i (whole-word
//                   writes only): CTRL, CFG, NOTCH_EN, EVENT, FRAMES, LAGMASK, NOTCH_C, the
//                   per-beam table at 0x900
// Temperatures are the camera's TLinear units, hundredths of a kelvin.
module sar_io #(
    parameter int CLK_HZ        = 100_000_000,
    parameter int MAV_BAUD      = 115_200,
    parameter int LEP_SCK_HALF  = 4,
    parameter int LEP_RESYNC    = CLK_HZ / 1000 * 185,
    parameter int DROP_ARM_MS   = 10_000,
    parameter int DROP_OPEN_MS  = 1_500,
    parameter int DROP_PERIOD_US = 20_000,
    parameter int BEACON_CLK_HZ = CLK_HZ          // tests: lower = faster patterns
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
    output logic        irq,             // the MAVLink UART wants the CPU (fw/sar.c's handler)
    // Lepton
    output logic        lep_sck,
    output logic        lep_cs_n,
    input  logic        lep_miso,
    // flight controller
    input  logic        mav_rxd,
    output logic        mav_txd,
    // payload
    input  logic        drop_safe,
    output logic        drop_pwm,
    output logic        strobe,
    output logic        siren,
    // microphones: snd_track's front end (beamformer/rtl/fir_dc.sv), 48.8 kHz, mic 0..7
    input  logic        mic_v,
    input  logic [2:0]  mic_ch,
    input  logic signed [15:0] mic_y
);
    localparam logic [31:0] ID = 32'h5A52_0001;

    logic sel_th, sel_tab, sel_mav, sel_pl, sel_vd;
    assign sel_th  = stb && adr[11:9] == 3'd0;
    assign sel_tab = stb && adr[11:9] == 3'd1;
    assign sel_mav = stb && adr[11:9] == 3'd2;
    assign sel_pl  = stb && adr[11:9] == 3'd3;
    assign sel_vd  = stb && adr[11:9] == 3'd4;

    // ---- thermal camera ----------------------------------------------------------------
    logic        th_en;
    logic [15:0] band_lo, band_hi, fire_thr, n_crc, n_order;
    logic        px_valid, seg_start, seg_abort, seg_end, syncing, crc_err, order_err;
    logic [4:0]  px_row;
    logic [7:0]  px_x;
    logic [15:0] px_val, frame_seq, bad_segs;
    logic [2:0]  seg_num;
    logic [3:0]  seg_mask;
    logic [31:0] tab_dat;

    lepton_vospi #(.SCK_HALF (LEP_SCK_HALF), .RESYNC_CYCLES (LEP_RESYNC)) u_vospi (
        .clk, .rst_n, .en (th_en), .sck (lep_sck), .cs_n (lep_cs_n), .miso (lep_miso),
        .px_valid, .px_row, .px_x, .px_val, .seg_start, .seg_abort, .seg_end, .seg_num,
        .syncing, .crc_err, .order_err
    );

    thermal_stats u_stats (
        .clk, .rst_n, .px_valid, .px_row, .px_x, .px_val, .seg_start, .seg_abort, .seg_end,
        .seg_num, .band_lo, .band_hi, .fire_thr, .rd_idx (adr[8:2]), .rd_dat (tab_dat),
        .frame_seq, .seg_mask, .bad_segs
    );

    // ---- MAVLink serial port -----------------------------------------------------------
    logic        mav_ack;
    logic [31:0] mav_dat;
    uart #(.DIV (CLK_HZ / MAV_BAUD), .FIFO_DEPTH (64), .IRQ_EN_RESET (2'b00)) u_mav (
        .clk, .rst_n, .stb (sel_mav), .we, .adr, .dat_w, .sel, .ack (mav_ack), .dat_r (mav_dat),
        .rxd (mav_rxd), .txd (mav_txd), .irq
    );

    // ---- payload release and beacon -------------------------------------------------------
    logic [1:0] drop_state;
    logic       safe_q, strobe_en, siren_en;
    logic       wr_full;                         // a whole-word write: keys are never partial
    assign wr_full = we && sel == 4'hF;

    drop_guard #(.CLK_HZ (CLK_HZ), .ARM_MS (DROP_ARM_MS), .OPEN_MS (DROP_OPEN_MS),
                 .PERIOD_US (DROP_PERIOD_US)) u_drop (
        .clk, .rst_n, .safe_in (drop_safe),
        .arm_wr  (sel_pl && wr_full && adr[8:2] == 7'd0),
        .fire_wr (sel_pl && wr_full && adr[8:2] == 7'd1),
        .wdata (dat_w), .state (drop_state), .safe (safe_q), .release_o (), .pwm (drop_pwm)
    );

    beacon #(.CLK_HZ (BEACON_CLK_HZ)) u_beacon (
        .clk, .rst_n, .strobe_en, .siren_en, .strobe, .siren
    );

    // ---- voice detector ------------------------------------------------------------------
    logic [31:0] vd_dat;
    vd_core u_vd (
        .clk, .rst_n, .in_v (mic_v), .in_ch (mic_ch), .in_y (mic_y),
        .wr (sel_vd && we && sel == 4'hF), .adr (adr[8:2]), .dat_w, .rd_dat (vd_dat),
        .frame_done (), .s12_done ()
    );

    // ---- registers ---------------------------------------------------------------------
    logic        my_ack, tab_rd;
    logic [31:0] my_dat;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            th_en <= 1'b0;
            band_lo <= 16'd30015;                    // 27.0 C
            band_hi <= 16'd31315;                    // 40.0 C
            fire_thr <= 16'd37315;                   // 100.0 C
            n_crc <= '0; n_order <= '0;
            strobe_en <= 1'b0; siren_en <= 1'b0;
            my_ack <= 1'b0; tab_rd <= 1'b0; my_dat <= '0;
        end else begin
            if (crc_err)   n_crc   <= n_crc + 1'b1;
            if (order_err) n_order <= n_order + 1'b1;
            my_ack <= (stb && !sel_mav);
            tab_rd <= sel_tab;
            if (sel_th && we) begin
                case (adr[4:2])
                3'd0: if (sel[0]) th_en <= dat_w[0];
                3'd2: begin
                    if (sel[1:0] == 2'b11) band_lo <= dat_w[15:0];
                    if (sel[3:2] == 2'b11) band_hi <= dat_w[31:16];
                end
                3'd3: if (sel[1:0] == 2'b11) fire_thr <= dat_w[15:0];
                default: ;
                endcase
            end
            if (sel_pl && we && adr[8:2] == 7'd2 && sel[0]) begin
                strobe_en <= dat_w[0];
                siren_en  <= dat_w[1];
            end
            my_dat <= '0;
            if (sel_th && !we) begin
                case (adr[4:2])
                3'd0: my_dat <= {31'd0, th_en};
                3'd1: my_dat <= {11'd0, syncing, seg_mask, frame_seq};
                3'd2: my_dat <= {band_hi, band_lo};
                3'd3: my_dat <= {16'd0, fire_thr};
                3'd4: my_dat <= {n_order, n_crc};
                3'd5: my_dat <= {16'd0, bad_segs};
                3'd7: my_dat <= ID;
                default: ;
                endcase
            end
            if (sel_vd && !we) my_dat <= vd_dat;
            if (sel_pl && !we) begin
                case (adr[8:2])
                7'd0: my_dat <= {29'd0, safe_q, drop_state};
                7'd2: my_dat <= {30'd0, siren_en, strobe_en};
                default: ;
                endcase
            end
        end
    end

    assign ack   = my_ack | mav_ack;
    assign dat_r = mav_ack ? mav_dat : tab_rd ? tab_dat : my_dat;
endmodule
