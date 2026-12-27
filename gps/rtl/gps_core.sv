// The GPS receiver's hardware: sample intake, 12 tracking channels, the loop engine, the
// acquisition engine and the CPU's registers (a Wishbone slave in SoC slot 8).
//
//   bytes (2 samples each) ─► intake ─┬─► snapshot (16 ms) ─► gps_acq ─► peak, delay, bin
//                                     └─► gps_chan x 12 ─► dumps ─► gps_loop ─► NCO words
//                                                                         └─► nav record FIFO
//
// The intake takes a sample when `run` is set and nothing has to wait for it: no channel may
// reach an epoch while its last dump is still with the loop engine, the record FIFO keeps
// room for one record per channel, and a measurement latch the CPU hasn't read yet is never
// overwritten. With a recording that can wait (the simulation's file source) this is
// lossless; on the board the UDP input's FIFO absorbs the short waits.
//
// Register map (byte offsets in the 4 KB window; fw/gps_hw.h has the same):
//   0x000 ID 'GPS1'                     0x004 CTRL [0] run
//   0x008 STATUS [0] acq busy [1] capturing [2] meas waiting [3] records waiting [4] loop busy
//         [5] the source can wait (simulation file) [6] a start was late (any channel)
//   0x00C COUNT_LO (reading it latches COUNT_HI)   0x010 COUNT_HI: samples taken
//   0x014 MEAS_PERIOD  0x018 MEAS_NEXT (sample number of the next latch)  0x01C MEAS_ACK (w)
//   0x020 MEAS_N_LO / 0x024 MEAS_N_HI: sample number of the latch waiting
//   0x028 IFW  0x02C PULL_MS  0x030 SYNC_TH  0x034 FCODE0  0x038 KA  0x03C BIT_EN [0]
//   0x040..0x07C loop gains: pull KP1 KP2 KF1 KC, track KP1 KP2 KF1 KC, bit loop KP1 KP2 KF1 KC;
//         the last 4 unused.
//         each word: K (18-bit signed) in [17:0], its shift in [28:24]
//   0x080 NAV_HI (head record [63:32])  0x084 NAV_LO ([31:0], reading pops)  0x088 NAV_COUNT
//   0x090 ACQ_PRN 0x094 ACQ_K 0x098 ACQ_FSTART 0x09C ACQ_FSTEP 0x0A0 ACQ_NBINS 0x0A4 ACQ_DSTART
//   0x0A8 ACQ_NBLK 0x0AC ACQ_CMD (w: 1 capture a snapshot, 2 search)
//   0x0B0 ACQ_PEAK 0x0B4 ACQ_PD 0x0B8 ACQ_PB 0x0BC ACQ_SUM_LO 0x0C0 ACQ_SUM_HI
//   0x0C4 SNAP_N (sample number of the snapshot's first sample)
//   0x0D0 ST_PRN 0x0D4 ST_C 0x0D8 ST_F 0x0DC ST_FCW 0x0E0 ST_FCODE 0x0E4 ST_AT: a channel start
//   0x0E8 CH_CMD (w: [3:0] channel, [8] start with the ST_* values, [9] stop)
//   0x0F0 STALL_LO: clocks a sample was offered but not taken   0x0F4 SRC0 / 0x0F8 SRC1: input stats
//   0x100 + 16 * ch: +0 STATE {late, state[1:0]}, +4 MEAS0 {active, 5'b0, chip[9:0], frac[15:0]},
//                    +8 MEAS1 epoch count, +C FCW in use
module gps_core
    import gps_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,
    // Wishbone slave (single-cycle strobe, ack the next clock)
    input  logic        stb,
    input  logic        we,
    input  logic [11:0] adr,
    input  logic [31:0] dat_w,
    output logic        ack,
    output logic [31:0] dat_r,
    // sample bytes: low nibble first, each {I sign, I mag, Q sign, Q mag}
    input  logic        s_valid,
    input  logic [7:0]  s_data,
    output logic        s_ready,
    input  logic        src_can_wait,
    input  logic [31:0] src_stat0,
    input  logic [31:0] src_stat1,
    output logic [NCH-1:0] locked      // channels live (for the LEDs)
);
    localparam logic [31:0] ID = 32'h4750_5331;   // "GPS1"

    // ---- registers
    logic        run;
    logic [31:0] meas_period, meas_next, ifw, fcode0;
    logic [15:0] pull_ms;
    logic [7:0]  sync_th;
    logic        bit_en;
    logic signed [17:0] ka;
    logic signed [17:0] gk [16];
    logic [4:0]         gs [16];
    logic [5:0]  acq_prn, acq_nbins;
    logic [4:0]  acq_k, acq_nblk;
    logic [31:0] acq_fstart, acq_fstep;
    logic [10:0] acq_dstart;
    logic [5:0]  st_prn;
    logic [9:0]  st_c;
    logic [31:0] st_f, st_fcw, st_fcode, st_at;
    logic [NCH-1:0] ch_start, ch_stop;
    logic        acq_go, cap_go;

    // ---- intake
    logic        half;               // the byte's high nibble is next
    logic [3:0]  nib;                // the sample in front of the channels (a flop)
    logic        nv, take;           // nib holds a sample; take the next one from the source
    logic        adv, stall;
    logic [47:0] count;
    logic        meas, meas_pend;
    logic [47:0] meas_n;
    logic        capturing;
    logic [14:0] cap_a;
    logic [31:0] snap_n;
    logic [31:0] stalls;
    logic [NCH-1:0] dump_v, near;
    logic [8:0]  rec_n;

    // meas: this sample is the measurement sample. It and the channels' start-sample tests are
    // flops, worked out a clock ahead from the count the next sample will have (n_p1 if a sample
    // is taken now), so no 32-bit compare sits in front of adv and its fan-out
    logic [31:0] n_p1, mn_n;
    assign n_p1 = count[31:0] + 32'd1;
    assign mn_n = (stb && we && adr[11:2] == 10'h006) ? dat_w :
                  (adv && meas) ? meas_next + meas_period : meas_next;
    assign stall = (|(dump_v & near)) || (rec_n > 9'd240) || (meas && meas_pend);
    // the sample goes through a one-nibble register (nib) so the channels' wipe and adders start
    // from a flop; take refills it as adv empties it, the byte is popped after its high nibble
    assign adv     = run && nv && !stall;
    assign take    = run && s_valid && (!nv || adv);
    assign s_ready = take && half;

    logic signed [2:0] si, sq;
    assign si = smag(nib[3], nib[2]);
    assign sq = smag(nib[1], nib[0]);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            half <= 1'b0; nv <= 1'b0; nib <= '0; count <= '0; meas_pend <= 1'b0; meas_n <= '0; capturing <= 1'b0;
            cap_a <= '0; snap_n <= '0; stalls <= '0; meas <= 1'b0;
        end else begin
            meas <= ((adv ? n_p1 : count[31:0]) == mn_n);
            if (adv) count <= count + 48'd1;
            if (take) begin
                nib  <= half ? s_data[7:4] : s_data[3:0];
                half <= !half;
                nv   <= 1'b1;
            end else if (adv) nv <= 1'b0;
            if (run && nv && stall) stalls <= stalls + 32'd1;
            if (adv && meas) begin
                meas_pend <= 1'b1;
                meas_n    <= count;
            end else if (stb && we && adr[11:2] == 10'h007) meas_pend <= 1'b0;
            if (cap_go && !capturing) begin
                capturing <= 1'b1;
                cap_a     <= '0;
            end else if (capturing && adv) begin
                if (cap_a == '0) snap_n <= count[31:0];
                cap_a <= cap_a + 15'd1;
                if (cap_a == 15'h7FFF) capturing <= 1'b0;
            end
        end
    end

    // ---- channels
    logic signed [15:0] d_ie [NCH], d_qe [NCH], d_ip [NCH], d_qp [NCH], d_il [NCH], d_ql [NCH];
    logic [15:0]        d_ec [NCH];
    logic [NCH-1:0]     d_first, dump_take, nx_we, late, m_active;
    logic [31:0]        ch_fcw [NCH], ch_fcode [NCH];
    logic [31:0]        nx_fcw, nx_fcode;
    logic [1:0]         ch_state [NCH];
    logic [9:0]         m_c [NCH];
    logic [15:0]        m_f [NCH], m_ec [NCH];

    for (genvar k = 0; k < NCH; k++) begin : g_ch
        gps_chan u_ch (
            .clk, .rst_n, .adv, .si, .sq, .n_now (count[31:0]), .n_p1, .meas,
            .start (ch_start[k]), .stop (ch_stop[k]), .cfg_prn (st_prn), .cfg_c (st_c), .cfg_f (st_f),
            .cfg_fcw (st_fcw), .cfg_fcode (st_fcode), .cfg_at (st_at),
            .nx_we (nx_we[k]), .nx_fcw, .nx_fcode,
            .dump_v (dump_v[k]), .dump_take (dump_take[k]),
            .d_ie (d_ie[k]), .d_qe (d_qe[k]), .d_ip (d_ip[k]), .d_qp (d_qp[k]), .d_il (d_il[k]), .d_ql (d_ql[k]),
            .d_ec (d_ec[k]), .d_first (d_first[k]), .fcw (ch_fcw[k]), .fcode (ch_fcode[k]), .near (near[k]),
            .state_o (ch_state[k]), .late (late[k]),
            .m_active (m_active[k]), .m_c (m_c[k]), .m_f (m_f[k]), .m_ec (m_ec[k])
        );
        assign locked[k] = (ch_state[k] == 2'd3);
    end

    // ---- loop engine and the record FIFO
    logic        rec_push, loop_busy;
    logic [63:0] rec_data;
    gps_loop u_loop (
        .clk, .rst_n, .dump_v, .dump_take, .d_ie, .d_qe, .d_ip, .d_qp, .d_il, .d_ql, .d_ec, .d_first,
        .ch_fcw, .nx_we, .nx_fcw, .nx_fcode, .ifw, .gk, .gs, .pull_ms, .sync_th, .bit_en, .fcode0, .ka,
        .rec_push, .rec_data, .busy (loop_busy)
    );

    logic [63:0] rec_mem [256];
    logic [7:0]  rec_wp, rec_rp;
    logic        rec_pop;
    always_ff @(posedge clk) if (rec_push && rec_n != 9'd256) rec_mem[rec_wp] <= rec_data;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rec_wp <= '0; rec_rp <= '0; rec_n <= '0;
        end else begin
            automatic logic push = rec_push && rec_n != 9'd256;
            automatic logic pop  = rec_pop && rec_n != 9'd0;
            if (push) rec_wp <= rec_wp + 8'd1;
            if (pop)  rec_rp <= rec_rp + 8'd1;
            rec_n <= rec_n + 9'(push) - 9'(pop);
        end
    end
    assign rec_pop = stb && !we && adr[11:2] == 10'h021;

    // ---- acquisition
    logic        acq_busy;
    logic [31:0] acq_peak;
    logic [10:0] acq_pd;
    logic [5:0]  acq_pb;
    logic [47:0] acq_sum;
    gps_acq u_acq (
        .clk, .rst_n, .snap_we (capturing && adv), .snap_wa (cap_a), .snap_wd (nib),
        .go (acq_go), .prn (acq_prn), .k_ms (acq_k), .fstart (acq_fstart), .fstep (acq_fstep),
        .nbins (acq_nbins), .dstart (acq_dstart), .nblk (acq_nblk),
        .busy (acq_busy), .peak (acq_peak), .peak_d (acq_pd), .peak_b (acq_pb), .total (acq_sum)
    );

    // ---- CPU writes
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            run <= 1'b0; meas_period <= 32'd2048000; meas_next <= 32'd2048000; ifw <= '0;
            fcode0 <= 32'd2145386496; pull_ms <= 16'd300; sync_th <= 8'd12; bit_en <= 1'b0; ka <= 18'sd87154;
            for (int i = 0; i < 16; i++) begin gk[i] <= '0; gs[i] <= '0; end
            acq_prn <= 6'd1; acq_k <= 5'd1; acq_fstart <= '0; acq_fstep <= '0; acq_nbins <= 6'd1;
            acq_dstart <= '0; acq_nblk <= 5'd1; st_prn <= 6'd1; st_c <= '0; st_f <= '0; st_fcw <= '0;
            st_fcode <= '0; st_at <= '0; ch_start <= '0; ch_stop <= '0; acq_go <= 1'b0; cap_go <= 1'b0;
        end else begin
            ch_start <= '0;
            ch_stop  <= '0;
            acq_go   <= 1'b0;
            cap_go   <= 1'b0;
            meas_next <= mn_n;
            if (stb && we) begin
                casez (adr[11:2])
                    10'h001: run <= dat_w[0];
                    10'h005: meas_period <= dat_w;
                    10'h00A: ifw <= dat_w;
                    10'h00B: pull_ms <= dat_w[15:0];
                    10'h00C: sync_th <= dat_w[7:0];
                    10'h00D: fcode0 <= dat_w;
                    10'h00E: ka <= dat_w[17:0];
                    10'h00F: bit_en <= dat_w[0];
                    10'b0000_01????: begin gk[adr[5:2]] <= dat_w[17:0]; gs[adr[5:2]] <= dat_w[28:24]; end
                    10'h024: acq_prn <= dat_w[5:0];
                    10'h025: acq_k <= dat_w[4:0];
                    10'h026: acq_fstart <= dat_w;
                    10'h027: acq_fstep <= dat_w;
                    10'h028: acq_nbins <= dat_w[5:0];
                    10'h029: acq_dstart <= dat_w[10:0];
                    10'h02A: acq_nblk <= dat_w[4:0];
                    10'h02B: begin cap_go <= dat_w[0]; acq_go <= dat_w[1]; end
                    10'h034: st_prn <= dat_w[5:0];
                    10'h035: st_c <= dat_w[9:0];
                    10'h036: st_f <= dat_w;
                    10'h037: st_fcw <= dat_w;
                    10'h038: st_fcode <= dat_w;
                    10'h039: st_at <= dat_w;
                    10'h03A: if (dat_w[3:0] < 4'(NCH)) begin
                                 ch_start[dat_w[3:0]] <= dat_w[8];
                                 ch_stop[dat_w[3:0]]  <= dat_w[9];
                             end
                    default: ;
                endcase
            end
        end
    end

    // ---- CPU reads (registered, ack the next clock)
    logic [15:0] count_hi;
    logic [3:0]  rk;
    assign rk = adr[7:4];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack <= 1'b0; dat_r <= '0; count_hi <= '0;
        end else begin
            ack   <= stb;
            dat_r <= '0;
            if (stb && !we) begin
                casez (adr[11:2])
                    10'h000: dat_r <= ID;
                    10'h001: dat_r <= {31'd0, run};
                    10'h002: dat_r <= {25'd0, |late, src_can_wait, loop_busy, rec_n != 0, meas_pend,
                                       capturing, acq_busy};
                    10'h003: begin dat_r <= count[31:0]; count_hi <= count[47:32]; end
                    10'h004: dat_r <= {16'd0, count_hi};
                    10'h005: dat_r <= meas_period;
                    10'h006: dat_r <= meas_next;
                    10'h008: dat_r <= meas_n[31:0];
                    10'h009: dat_r <= {16'd0, meas_n[47:32]};
                    10'h00A: dat_r <= ifw;
                    10'h020: dat_r <= rec_mem[rec_rp][63:32];
                    10'h021: dat_r <= rec_mem[rec_rp][31:0];
                    10'h022: dat_r <= {23'd0, rec_n};
                    10'h02C: dat_r <= acq_peak;
                    10'h02D: dat_r <= {21'd0, acq_pd};
                    10'h02E: dat_r <= {26'd0, acq_pb};
                    10'h02F: dat_r <= acq_sum[31:0];
                    10'h030: dat_r <= {16'd0, acq_sum[47:32]};
                    10'h031: dat_r <= snap_n;
                    10'h03C: dat_r <= stalls;
                    10'h03D: dat_r <= src_stat0;
                    10'h03E: dat_r <= src_stat1;
                    10'b0001??????: if (rk < 4'(NCH)) begin
                        case (adr[3:2])
                            2'd0: dat_r <= {29'd0, late[rk], ch_state[rk]};
                            2'd1: dat_r <= {m_active[rk], 5'd0, m_c[rk], m_f[rk]};
                            2'd2: dat_r <= {16'd0, m_ec[rk]};
                            default: dat_r <= ch_fcw[rk];
                        endcase
                    end
                    default: ;
                endcase
            end
        end
    end
endmodule
