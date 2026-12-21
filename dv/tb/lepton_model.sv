// A FLIR Lepton 3.x on the SPI side, for the SAR testbenches: plays a VoSPI byte stream that
// sar/lepton.py made (+LEP=<file>, one hex byte per line) and a list of resync landing points
// (+LEP_SYNC=<file>, one decimal packet index per line).
//
// SPI mode 3: a bit goes out after each falling SCK edge while CS is low (MSB first). When CS
// has been high for at least RESYNC_MIN clocks, the next CS fall lands on the next sync point,
// the way the real camera starts over after the host's 185 ms pause; a shorter CS pulse just
// carries on. The stream loops. pkt is the packet now going out (or about to).
`timescale 1ns/1ps
module lepton_model #(
    parameter int RESYNC_MIN = 1000,
    parameter int MAXB       = 1 << 21,
    parameter int MISO_DELAY = 25   // ns from noticing the fall (a clock after it) to the new bit:
                                    // a slow camera plus wiring, 35 ns after the edge in all
)(
    input  logic clk,
    input  logic sck,
    input  logic cs_n,
    output logic miso,
    output int   pkt,
    output int   n_bytes,
    output int   n_resync          // how many times it landed on a sync point
);
    logic [7:0] mem [MAXB];
    int sync_pts [4096];
    int n_sync;
    string f;
    initial begin
        n_bytes = 0; n_sync = 0; n_resync = 0;
        if ($value$plusargs("LEP=%s", f)) begin
            int fd, r;
            int unsigned v;
            fd = $fopen(f, "r");
            if (fd == 0) $fatal(1, "can't open %s", f);
            while (!$feof(fd) && n_bytes < MAXB) begin
                r = $fscanf(fd, "%h\n", v);
                if (r == 1) begin mem[n_bytes] = 8'(v); n_bytes++; end
            end
            $fclose(fd);
        end
        if ($value$plusargs("LEP_SYNC=%s", f)) begin
            int fd, r, v;
            fd = $fopen(f, "r");
            if (fd == 0) $fatal(1, "can't open %s", f);
            while (!$feof(fd) && n_sync < 4096) begin
                r = $fscanf(fd, "%d\n", v);
                if (r == 1) begin sync_pts[n_sync] = v; n_sync++; end
            end
            $fclose(fd);
        end
    end

    longint pos;                    // bit position in the stream
    int     hi_cnt;
    logic   sck_q, cs_q;
    logic   started;                // nothing goes out before the first resync landing
    initial begin pos = 0; hi_cnt = 0; sck_q = 1; cs_q = 1; miso = 0; started = 0; end
    assign pkt = int'(pos / (164 * 8));

    always @(posedge clk) begin
        sck_q <= sck;
        cs_q  <= cs_n;
        if (cs_n) hi_cnt <= hi_cnt + 1;
        if (!cs_n && cs_q) begin
            // CS fell
            if (hi_cnt >= RESYNC_MIN && n_sync > 0) begin
                int p, best;
                p = int'((pos + 164 * 8 - 1) / (164 * 8));     // the next whole packet
                best = -1;
                for (int i = 0; i < n_sync; i++)
                    if (best < 0 && sync_pts[i] >= p) best = sync_pts[i];
                if (best < 0) best = sync_pts[0];              // past the last: loop
                pos <= longint'(best) * 164 * 8;
                n_resync <= n_resync + 1;
                started <= 1'b1;
            end
            hi_cnt <= 0;
        end
        if (started && !cs_n && cs_q == 1'b0 && sck_q && !sck && n_bytes > 0) begin
            // falling edge: the next bit out, a little after the edge
            longint b;
            b = pos % (longint'(n_bytes) * 8);
            miso <= #(MISO_DELAY) mem[int'(b / 8)][7 - int'(b % 8)];
            pos  <= b + 1;
        end
    end
endmodule
