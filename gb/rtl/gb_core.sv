// The console: SM83 CPU, picture unit, sound, timer, joypad, serial port, OAM DMA, cartridge
// mapper, 8 KiB work RAM, 8 KiB video RAM, high RAM. Memory map (Pan Docs "Memory Map"):
//
//   0000-7FFF  cartridge ROM (rom_a/rom_q, outside), writes go to the mapper
//   8000-9FFF  VRAM            (CPU reads FF / writes dropped in mode 3)
//   A000-BFFF  cartridge RAM   (inside, CRAM_AW address bits)
//   C000-DFFF  WRAM, E000-FDFF its echo
//   FE00-FE9F  OAM             (FF / dropped in modes 2-3 and during OAM DMA)
//   FEA0-FEFF  unusable: reads 00 (FF while OAM is blocked)
//   FF00-FF7F  I/O, FF80-FFFE HRAM, FFFF IE
//
// Clocking: everything runs on clk with clock enables. ce = one T-cycle (4.194304 MHz on the
// board, every clk in simulation); every 4th ce is the end of an M-cycle (mce), where the CPU
// samples read data and every register write lands. Memories have registered reads; addresses
// hold for the whole M-cycle, so data is ready long before mce.
//
// OAM DMA (write FF46): one M-cycle later it starts copying 160 bytes, one per M-cycle, from
// XX00 (E000-FFFF read the WRAM) to OAM. While it runs, a CPU read on the same bus as the
// source (cartridge/WRAM bus, or the VRAM bus) gets the DMA's byte; HRAM and I/O are free.
// Writing FF46 during a copy restarts it (the old one runs during the start-up M-cycle).
module gb_core #(
    parameter int  CRAM_AW = 15,            // cartridge RAM 32 KiB
    parameter logic [15:0] DIV_INIT = 16'hABC9
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        ce,
    // cartridge
    input  logic [1:0]  mbc_type,
    input  logic [22:0] rom_mask,
    input  logic [16:0] ram_mask,
    output logic [22:0] rom_a,
    input  logic [7:0]  rom_q,              // registered read of rom_a is fine
    // buttons, 1 = pressed: {start, select, B, A, down, up, left, right}
    input  logic [7:0]  joy,
    // picture
    output logic        pix_we,
    output logic [7:0]  pix_x,
    output logic [7:0]  pix_y,
    output logic [1:0]  pix_c,
    output logic        frame,
    output logic        lcd_on,
    // sound
    output logic signed [9:0]  aud_l,
    output logic signed [9:0]  aud_r,
    output logic signed [10:0] aud_mono,
    // serial port: byte sent (no partner: the byte received is FF)
    output logic        ser_v,
    output logic [7:0]  ser_d,
    // debug / test
    output logic        mce_o,
    output logic        cpu_fetch,          // mce of an opcode fetch
    output logic [15:0] cpu_addr,
    output logic [7:0]  cpu_din,
    output logic        cpu_locked,
    input  logic        st_ld,
    input  logic [95:0] st_in,
    output logic [95:0] st_out
);
    // ---------------------------------------------------------------- time base
    logic [1:0] tph;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) tph <= 2'd0;
        else if (ce) tph <= tph + 2'd1;
    wire mce = ce && tph == 2'd3;
    assign mce_o = mce;

    // ---------------------------------------------------------------- CPU
    logic [15:0] ca;
    logic        crd, cwr;
    logic [7:0]  cdo, cdi;
    logic [4:0]  ints, ack;
    logic        stop_wake, stop_now, fetching;
    gb_cpu u_cpu (
        .clk, .rst_n, .mce, .addr (ca), .rd (crd), .wr (cwr), .dout (cdo), .din (cdi),
        .ints, .int_ack (ack), .stop_wake, .stop_now, .halted (), .locked (cpu_locked),
        .fetching, .st_ld, .st_in, .st_out);
    assign cpu_fetch = mce && fetching;
    assign cpu_addr  = ca;
    assign cpu_din   = cdi;

    // ---------------------------------------------------------------- DMA
    logic       dma_req, dma_act;
    logic [7:0] dma_req_src, dma_src, dma_reg;
    logic [7:0] dma_i;
    wire  [7:0] dma_hi = (dma_src >= 8'hE0) ? dma_src - 8'h20 : dma_src;
    wire [15:0] dma_a  = {dma_hi, dma_i};
    wire        dma_vbus = dma_act && dma_hi[7:5] == 3'b100;           // 8000-9FFF
    wire        dma_ebus = dma_act && !dma_vbus;

    // CPU address regions
    wire c_rom  = !ca[15];
    wire c_vram = ca[15:13] == 3'b100;
    wire c_cram = ca[15:13] == 3'b101;
    wire c_wram = ca[15:14] == 2'b11 && ca < 16'hFE00;
    wire c_oam  = ca[15:8] == 8'hFE;
    wire c_io   = ca[15:8] == 8'hFF;
    wire c_ebus = c_rom || c_cram || c_wram;

    // ---------------------------------------------------------------- cartridge / WRAM bus
    wire [15:0] ea = dma_ebus ? dma_a : ca;
    logic [16:0] cram_a;
    logic        cram_ok, rtc_sel;
    logic [7:0]  wram_q, cram_q;
    gb_mbc u_mbc (
        .clk, .rst_n, .mtype (mbc_type), .rom_mask, .ram_mask,
        .we (mce && cwr && c_rom), .wa (ca), .wd (cdo), .a (ea), .rom_a, .ram_a (cram_a),
        .ram_ok (cram_ok), .rtc_sel);
    gb_spram #(.AW (13)) u_wram (
        .clk, .a (ea[12:0]), .we (mce && cwr && c_wram && !dma_ebus), .wd (cdo), .q (wram_q));
    gb_spram #(.AW (CRAM_AW)) u_cram (
        .clk, .a (cram_a[CRAM_AW-1:0]), .we (mce && cwr && c_cram && cram_ok && !dma_ebus),
        .wd (cdo), .q (cram_q));
    logic [7:0] eq;
    always_comb begin
        if (!ea[15])                eq = rom_q;
        else if (ea[15:13] == 3'b101) eq = rtc_sel ? 8'h00 : cram_ok ? cram_q : 8'hFF;
        else                        eq = wram_q;
    end

    // ---------------------------------------------------------------- VRAM bus, picture unit
    logic [12:0] pv_a;
    logic [7:0]  vq_a, vq_b, ppu_q, oam_q;
    logic        vram_blk, oam_blk, irq_vbl, irq_stat, pix_we_t, frame_t, ser_v_t;
    wire  [12:0] va = dma_vbus ? dma_a[12:0] : ca[12:0];
    gb_dpram #(.AW (13)) u_vram (
        .clk, .aa (va), .we (mce && cwr && c_vram && !vram_blk && !dma_vbus), .wd (cdo),
        .qa (vq_a), .ab (pv_a), .qb (vq_b));

    wire       oam_cpu_ok = !oam_blk && !dma_act;
    wire       oam_we = dma_act ? mce : (mce && cwr && c_oam && oam_cpu_ok);
    wire [7:0] oam_wa = dma_act ? dma_i : ca[7:0];
    wire [7:0] dma_byte = dma_vbus ? vq_a : eq;
    wire [7:0] oam_wd = dma_act ? dma_byte : cdo;
    wire       io_we  = mce && cwr && c_io;

    gb_ppu u_ppu (
        .clk, .rst_n, .ce, .mce, .reg_we (io_we && ca[7:4] == 4'h4 && ca[3:0] <= 4'hB),
        .reg_a (ca[3:0]), .reg_wd (cdo), .reg_q (ppu_q), .vram_a (pv_a), .vram_q (vq_b),
        .oam_we, .oam_wa, .oam_wd, .oam_ra (ca[7:0]), .oam_q, .vram_blk, .oam_blk,
        .irq_vbl, .irq_stat, .pix_we (pix_we_t), .pix_x, .pix_y, .pix_c, .frame (frame_t), .lcd_on);
    // one-T pulses -> one-clk pulses for the outside
    assign pix_we = pix_we_t && ce;
    assign frame  = frame_t && ce;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dma_req <= 1'b0; dma_act <= 1'b0; dma_req_src <= 8'h00; dma_src <= 8'h00;
            dma_reg <= 8'hFF; dma_i <= 8'd0;
        end else if (mce) begin
            if (dma_act) begin
                dma_i <= dma_i + 8'd1;
                if (dma_i == 8'd159) dma_act <= 1'b0;
            end
            if (dma_req) begin
                dma_req <= 1'b0; dma_act <= 1'b1; dma_src <= dma_req_src; dma_i <= 8'd0;
            end
            if (io_we && ca[7:0] == 8'h46) begin
                dma_req <= 1'b1; dma_req_src <= cdo; dma_reg <= cdo;
            end
        end
    end

    // ---------------------------------------------------------------- timer, sound
    logic [7:0] tim_q, apu_q;
    logic signed [9:0]  apu_l, apu_r;
    logic signed [10:0] apu_mono;
    logic       irq_tim, apu_step, ser_tick;
    gb_timer #(.CNT_INIT (DIV_INIT)) u_timer (
        .clk, .rst_n, .ce, .mce, .we (io_we && ca[7:2] == 6'b0000_01), .wa (ca[1:0]),
        .wd (cdo), .ra (ca[1:0]), .rq (tim_q), .div_rst (mce && stop_now), .irq (irq_tim),
        .apu_step, .ser_tick, .cnt_o ());
    gb_apu u_apu (
        .clk, .rst_n, .ce, .mce, .apu_step,
        .we (io_we && ca[7:0] >= 8'h10 && ca[7:0] <= 8'h3F), .wa (6'(ca[7:0] - 8'h10)),
        .wd (cdo), .ra (6'(ca[7:0] - 8'h10)), .rq (apu_q), .l (apu_l), .r (apu_r),
        .mono (apu_mono), .ch_on ());
    // the mix (adds and NR50 multiplies) registered on ce: the board's audio path samples it
    // every 100 MHz clock, and from a flop it is one short path instead of the whole mixer
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aud_l <= '0; aud_r <= '0; aud_mono <= '0;
        end else if (ce) begin
            aud_l <= apu_l; aud_r <= apu_r; aud_mono <= apu_mono;
        end
    end

    // ---------------------------------------------------------------- joypad, serial, IF/IE, HRAM
    logic [1:0] p1_sel;
    logic [3:0] joy_lo, joy_lo_q;
    logic [7:0] sb;
    logic       sc_go, sc_int;
    logic [2:0] sb_n;
    logic       irq_ser;
    logic [4:0] if_r;
    logic [7:0] ie_r;
    logic [7:0] hram [127];
    logic [7:0] joy_s1, joy_s2;

    // joy_s1 is the synchronizer; joy_s2 changes only on ce like every other console register,
    // which the board's multicycle constraint (constraints/nexys_a7_gb.xdc) relies on
    always_ff @(posedge clk) begin
        joy_s1 <= joy;
        if (ce) joy_s2 <= joy_s1;
    end
    always_comb begin
        joy_lo = 4'hF;
        if (!p1_sel[0]) joy_lo = joy_lo & ~joy_s2[3:0];
        if (!p1_sel[1]) joy_lo = joy_lo & ~joy_s2[7:4];
    end
    assign stop_wake = joy_lo != 4'hF;

    always_ff @(posedge clk) if (mce && cwr && ca >= 16'hFF80 && ca != 16'hFFFF) hram[ca[6:0]] <= cdo;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            p1_sel <= 2'b00; joy_lo_q <= 4'hF; sb <= 8'h00; sc_go <= 1'b0; sc_int <= 1'b0;
            sb_n <= 3'd0; irq_ser <= 1'b0; if_r <= 5'h01; ie_r <= 8'h00;
            ser_v_t <= 1'b0; ser_d <= 8'h00;
        end else begin
            logic [4:0] req;
            if (ce) begin irq_ser <= 1'b0; ser_v_t <= 1'b0; joy_lo_q <= joy_lo; end
            // serial: internal clock shifts 8 bits at 8192 Hz, nobody answers (1s come in)
            if (ce && sc_go && sc_int && ser_tick) begin
                sb   <= {sb[6:0], 1'b1};
                sb_n <= sb_n + 3'd1;
                if (sb_n == 3'd7) begin sc_go <= 1'b0; irq_ser <= 1'b1; end
            end
            if (io_we) begin
                case (ca[7:0])
                    8'h00: p1_sel <= cdo[5:4];
                    8'h01: sb <= cdo;
                    8'h02: begin
                        sc_go <= cdo[7]; sc_int <= cdo[0]; sb_n <= 3'd0;
                        if (cdo[7]) begin ser_v_t <= 1'b1; ser_d <= sb; end
                    end
                    default: ;
                endcase
            end
            if (mce && cwr && ca == 16'hFFFF) ie_r <= cdo;
            // requests are one-T pulses; IF changes only on ce (see gb_timer)
            req = {(joy_lo_q & ~joy_lo) != 4'h0, irq_ser, irq_tim, irq_stat, irq_vbl};
            if (io_we && ca[7:0] == 8'h0F) if_r <= cdo[4:0] | req;
            else if (ce)                   if_r <= (if_r & ~ack) | req;
        end
    end
    assign ints  = if_r & ie_r[4:0];
    assign ser_v = ser_v_t && ce;

    // ---------------------------------------------------------------- CPU read mux
    always_comb begin
        cdi = 8'hFF;
        if (c_ebus)
            cdi = eq;                               // on a DMA conflict ea is the DMA's
        else if (c_vram)
            cdi = vram_blk ? 8'hFF : vq_a;
        else if (c_oam)
            cdi = !oam_cpu_ok ? 8'hFF : (ca[7:0] < 8'hA0 ? oam_q : 8'h00);
        else if (ca == 16'hFFFF)
            cdi = ie_r;
        else if (ca[7]) cdi = hram[ca[6:0]];
        else begin
            case (ca[7:0])
                8'h00: cdi = {2'b11, p1_sel, joy_lo};
                8'h01: cdi = sb;
                8'h02: cdi = {sc_go, 6'h3F, sc_int};
                8'h04, 8'h05, 8'h06, 8'h07: cdi = tim_q;
                8'h0F: cdi = {3'b111, if_r};
                8'h46: cdi = dma_reg;
                default: begin
                    if (ca[7:0] >= 8'h10 && ca[7:0] <= 8'h3F) cdi = apu_q;
                    else if (ca[7:4] == 4'h4)                 cdi = ppu_q;
                end
            endcase
        end
    end
endmodule
