// Whole-console bench: a .gb file as the cartridge ROM, one clk = one T-cycle (ce = 1).
//
// plusargs
//   +rom=FILE           cartridge image (header bytes 0147-0149 pick the mapper and sizes)
//   +cycles=N           stop after N M-cycles (default 40M = ~38 s of console time)
//   +mooneye            stop at the first LD B,B (mooneye's "done" breakpoint), print registers
//   +frames=FILE        write every finished frame (160x144 bytes, shade 0-3) to FILE
//   +nframes=N          stop after N frames
//   +serial=FILE        bytes sent on the serial port
//   +audio=FILE         mono sound as int16 at 1/(4*24) of the T-cycle rate (~43.7 kHz)
//   +brk=HEX            print registers at each opcode fetch from this address
//   +joy=FILE           button script: lines "frame mask" (mask = start select B A down up left right)
// prints "REGS a f b c d e h l sp pc" at the end, "LOCKED" if the CPU hit an illegal opcode.
module gb_tb;
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;

    logic [7:0]  rom [8388608];
    logic [22:0] rom_a;
    logic [7:0]  rom_q;
    always_ff @(posedge clk) rom_q <= rom[rom_a];

    logic [1:0]  mbc_type;
    logic [22:0] rom_mask;
    logic [16:0] ram_mask;
    logic [7:0]  joy = 8'h00;
    logic        pix_we, frame, lcd_on, ser_v, mce, fetch, locked;
    logic [7:0]  pix_x, pix_y, ser_d, cdin;
    logic [1:0]  pix_c;
    logic [15:0] caddr;
    logic signed [9:0]  aud_l, aud_r;
    logic signed [10:0] aud_mono;
    logic [95:0] st_out;

    gb_core dut (
        .clk, .rst_n, .ce (1'b1), .mbc_type, .rom_mask, .ram_mask, .rom_a, .rom_q, .joy,
        .pix_we, .pix_x, .pix_y, .pix_c, .frame, .lcd_on, .aud_l, .aud_r, .aud_mono,
        .ser_v, .ser_d, .mce_o (mce), .cpu_fetch (fetch), .cpu_addr (caddr), .cpu_din (cdin),
        .cpu_locked (locked), .st_ld (1'b0), .st_in ('0), .st_out);

    logic [7:0] fb [160*144];
    string  romf, framef, serf, audf, joyf;
    integer fd_fr = 0, fd_ser = 0, fd_aud = 0, fd_joy = 0;
    longint cycles = 40000000, mcyc = 0;
    integer nframes = -1, nfr = 0, moon = 0, bb = 0;
    integer jf = -1, jm = 0;
    integer acc = 0, acn = 0;
    integer brk = -1;

    task automatic dump_regs();
        $display("REGS %02x %02x %02x %02x %02x %02x %02x %02x %04x %04x",
                 st_out[59:52], {st_out[51:48], 4'h0}, st_out[47:40], st_out[39:32],
                 st_out[31:24], st_out[23:16], st_out[15:8], st_out[7:0], st_out[75:60],
                 st_out[91:76]);
    endtask

    task automatic finish();
        dump_regs();
        $display("MCYCLES %0d FRAMES %0d", mcyc, nfr);
        if (fd_fr) $fclose(fd_fr);
        if (fd_ser) $fclose(fd_ser);
        if (fd_aud) $fclose(fd_aud);
        $finish;
    endtask

    initial begin
        integer fd, n, rs;
        if (!$value$plusargs("rom=%s", romf)) $fatal(1, "+rom= missing");
        void'($value$plusargs("cycles=%d", cycles));
        void'($value$plusargs("nframes=%d", nframes));
        moon = $test$plusargs("mooneye");
        void'($value$plusargs("brk=%h", brk));
        for (int i = 0; i < 8388608; i++) rom[i] = 8'hFF;
        fd = $fopen(romf, "rb");
        if (fd == 0) $fatal(1, "cannot open %s", romf);
        n = $fread(rom, fd);
        $fclose(fd);
        case (rom['h147])
            8'h00, 8'h08, 8'h09:                 mbc_type = 2'd0;
            8'h01, 8'h02, 8'h03:                 mbc_type = 2'd1;
            8'h0F, 8'h10, 8'h11, 8'h12, 8'h13:   mbc_type = 2'd2;
            default:                             mbc_type = 2'd3;
        endcase
        rom_mask = (23'd32768 << rom['h148]) - 23'd1;
        case (rom['h149])
            8'h01: ram_mask = 17'h007FF;
            8'h02: ram_mask = 17'h01FFF;
            8'h03, 8'h04, 8'h05: ram_mask = 17'h07FFF;
            default: ram_mask = (mbc_type == 2'd1 && rom['h147] != 8'h01) ? 17'h01FFF : 17'h0;
        endcase
        $display("ROM %s: %0d bytes, type %02x -> mapper %0d, rom mask %h, ram mask %h",
                 romf, n, rom['h147], mbc_type, rom_mask, ram_mask);
        if ($value$plusargs("frames=%s", framef)) fd_fr = $fopen(framef, "wb");
        if ($value$plusargs("serial=%s", serf))  fd_ser = $fopen(serf, "wb");
        if ($value$plusargs("audio=%s", audf))   fd_aud = $fopen(audf, "wb");
        if ($value$plusargs("joy=%s", joyf)) begin
            fd_joy = $fopen(joyf, "r");
            rs = $fscanf(fd_joy, "%d %h", jf, jm);
            if (rs != 2) jf = -1;
        end
        repeat (3) @(posedge clk);
        rst_n = 1'b1;
    end

    always @(posedge clk) if (rst_n) begin
        if (pix_we) fb[pix_y * 160 + pix_x] <= pix_c;
        if (frame) begin
            nfr <= nfr + 1;
            if (fd_fr) for (int i = 0; i < 160*144; i++) $fwrite(fd_fr, "%c", fb[i]);
            if (fd_joy && jf >= 0 && nfr + 1 >= jf) begin
                integer rs;
                joy <= jm[7:0];
                rs = $fscanf(fd_joy, "%d %h", jf, jm);
                if (rs != 2) jf = -1;
            end
            if (nframes > 0 && nfr + 1 >= nframes) finish();
        end
        if (ser_v && fd_ser) $fwrite(fd_ser, "%c", ser_d);
        if (fd_aud) begin
            acc = acc + aud_mono; acn = acn + 1;
            if (acn == 96) begin
                integer s;
                s = acc / 3;                  // 96 samples of +-960 -> +-30720
                $fwrite(fd_aud, "%c%c", s[7:0], s[15:8]);
                acc = 0; acn = 0;
            end
        end
        if (mce) begin
            mcyc <= mcyc + 1;
            if (mcyc >= cycles) finish();
            if (locked) begin $display("LOCKED"); finish(); end
            if (fetch && brk >= 0 && caddr == brk[15:0]) begin $write("BRK %0d ", mcyc); dump_regs(); end
            if (fetch && moon) begin
                if (bb == 1) finish();
                if (cdin == 8'h40) bb <= 1;
            end
        end
    end
endmodule
