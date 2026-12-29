// The configuration loader: takes a bitstream file (.jfb, efpga/flow/bitstream.py) from the UART,
// shifts it into the fabric's chain, checks its CRC, and only then lets the fabric run. It also
// generates the fabric clock enable (one host clock in div) and answers a few commands.
//
// Commands from the PC (efpga/host/efprog.py), one byte each, and the replies:
//   'P' <whole .jfb file>   program        -> 'K' | 'E' code
//   'S'                     status         -> 'S' status NX NY W N div_lo div_hi
//   'R'                     readback       -> 'R' then NB/8 bytes of the chain (the design pauses)
//   'G'                     restart design -> 'K'  (global set/reset: every flip-flop to its init)
//   anything else                          -> '?'
// Error codes: 1 bad magic, 2 built for another fabric, 3 wrong bit count, 4 CRC mismatch,
// 5 clock divider below DIV_MIN, 6 the PC stopped sending mid-file. After 1-3 and 5 the loader
// ignores bytes until the line has been quiet for 1000 bit times (the rest of the file).
// Status byte: bit 0 = configured (DONE), bit 1 = the last program failed, bits 7:4 = its error code.
//
// Like a real FPGA: during configuration every flip-flop is held in reset (gsr) and every wire
// at 0 (ghigh); the board top keeps the outputs off until DONE.
module ef_loader #(
    parameter int NX = 8,
    parameter int NY = 8,
    parameter int W  = 6,
    parameter int N  = 4,
    parameter int NB = 17408,
    parameter int DIV_MIN = 4,
    parameter int BIT_CLKS = 100,              // clocks per UART bit (timeouts are in bit times)
    parameter int TIMEOUT_BITS = 100000,       // 0.1 s at 1 Mbaud
    // host clocks the fabric gets to settle after ghigh falls (configured, end of readback) or a
    // restart before its first clock enable (then div more): paths from ghigh, which gates every
    // wire, are longer than the design's own, and a restart reloads every flip-flop at any
    // divider phase. Must match flow/device.py's settle (scripts/fabric_sta.tcl times ghigh paths
    // against settle + div clocks).
    parameter int SETTLE = 1024
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        rx_v,
    input  logic [7:0]  rx_d,
    output logic        tx_v,
    output logic [7:0]  tx_d,
    input  logic        tx_busy,
    // fabric
    output logic        ce,
    output logic        gsr,
    output logic        ghigh,
    output logic        cfg_shift,             // the chain moves at the end of this clock
    output logic        cfg_din,
    input  logic        cfg_dout,
    output logic        done,
    output logic        failed
);
    localparam int NBYTES = NB / 8;
    localparam int TO_CLKS = TIMEOUT_BITS * BIT_CLKS;
    localparam int DRAIN_CLKS = 1000 * BIT_CLKS;
    localparam int TW = $clog2(TO_CLKS + 1);
    // quiet saturates at TO_CLKS: a drain longer than the timeout would never end
    if (TIMEOUT_BITS < 1000) $error("ef_loader: TIMEOUT_BITS must be at least the 1000-bit drain");

    // CRC-32 (zlib's: reflected, polynomial 0xEDB88320) of one more byte
    function automatic [31:0] crc_byte(input [31:0] c0, input [7:0] d);
        reg [31:0] c;
        integer i;
        begin
            c = c0 ^ {24'd0, d};
            for (i = 0; i < 8; i = i + 1) c = c[0] ? (c >> 1) ^ 32'hEDB88320 : c >> 1;
            crc_byte = c;
        end
    endfunction

    typedef enum logic [3:0] {S_IDLE, S_HDR, S_PAY, S_SHIFT, S_CRC, S_DRAIN, S_SEND, S_RB, S_RBSEND} st_t;
    st_t st;
    logic [31:0] crc;
    logic [23:0] crc_in;                       // the first three CRC bytes received
    logic [7:0]  hdr [16];
    logic [4:0]  hcnt;
    logic [$clog2(NBYTES + 1)-1:0] bcnt;
    logic [3:0]  bitc;
    logic [7:0]  sh;
    logic [TW-1:0] quiet;
    logic [15:0] div, dcnt;
    logic [3:0]  ecode;
    logic        hold;                         // readback: design paused
    logic [7:0]  rep [8];
    logic [3:0]  rlen, ridx;
    logic        sent;

    // the chain shifts in S_SHIFT (a payload bit) and S_RB (readback: bit 0 goes round to the top)
    assign cfg_shift = st == S_SHIFT || st == S_RB;
    assign cfg_din   = st == S_RB ? cfg_dout : sh[0];

    // header fields
    wire [31:0] magic = {hdr[3], hdr[2], hdr[1], hdr[0]};
    wire [15:0] hdiv  = {hdr[9], hdr[8]};
    wire [31:0] hbits = {hdr[15], hdr[14], hdr[13], hdr[12]};

    // fabric clock enable. 'R' raises hold and ghigh at the end of this clock, so no enable may
    // be issued in it either: the flip-flops would load in the next clock with every wire at 0.
    wire rb_start = st == S_IDLE && rx_v && rx_d == "R";
    logic [$clog2(SETTLE + 1)-1:0] scnt;     // settle countdown, restarted by ghigh and gsr
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin dcnt <= '0; ce <= 1'b0; scnt <= ($bits(scnt))'(SETTLE); end
        else begin
            ce <= 1'b0;
            if (ghigh || gsr) scnt <= ($bits(scnt))'(SETTLE);
            else if (scnt != '0) scnt <= scnt - 1'b1;
            if (!done || hold || rb_start || gsr || scnt != '0) dcnt <= '0;
            else if (dcnt == div - 16'd1) begin dcnt <= '0; ce <= 1'b1; end
            else dcnt <= dcnt + 16'd1;
        end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; done <= 1'b0; failed <= 1'b0; gsr <= 1'b1; ghigh <= 1'b1; hold <= 1'b0;
            tx_v <= 1'b0; tx_d <= '0;
            crc <= '1; crc_in <= '0; hcnt <= '0; bcnt <= '0; bitc <= '0; sh <= '0; quiet <= '0;
            div <= 16'(DIV_MIN); ecode <= '0; rlen <= '0; ridx <= '0; sent <= 1'b0;
            for (int i = 0; i < 16; i++) hdr[i] <= '0;
            for (int i = 0; i < 8; i++) rep[i] <= '0;
        end else begin
            tx_v      <= 1'b0;
            if (done && !hold) gsr <= 1'b0;
            quiet <= rx_v ? '0 : (quiet == TW'(TO_CLKS) ? quiet : quiet + 1'b1);
            case (st)
            S_IDLE: if (rx_v) begin
                rlen <= 4'd1; ridx <= '0; sent <= 1'b0; st <= S_SEND;
                case (rx_d)
                "P": begin                                     // start of configuration
                    done <= 1'b0; gsr <= 1'b1; ghigh <= 1'b1; failed <= 1'b0;
                    crc <= '1; hcnt <= '0; st <= S_HDR;
                end
                "S": begin
                    rep[0] <= "S"; rep[1] <= {ecode, 2'b00, failed, done};
                    rep[2] <= 8'(NX); rep[3] <= 8'(NY); rep[4] <= 8'(W); rep[5] <= 8'(N);
                    rep[6] <= div[7:0]; rep[7] <= div[15:8]; rlen <= 4'd8;
                end
                "R": begin rep[0] <= "R"; hold <= 1'b1; ghigh <= 1'b1; bcnt <= '0; end
                "G": begin rep[0] <= "K"; if (done) gsr <= 1'b1; end   // released next clock
                default: rep[0] <= "?";
                endcase
            end
            S_HDR: if (rx_v) begin
                hdr[hcnt[3:0]] <= rx_d;
                crc  <= crc_byte(crc, rx_d);
                hcnt <= hcnt + 5'd1;
                if (hcnt == 5'd15) begin
                    st <= S_PAY; bcnt <= '0;
                end
            end else if (quiet == TW'(TO_CLKS)) begin ecode <= 4'd6; failed <= 1'b1; st <= S_SEND; rep[0] <= "E"; rep[1] <= 8'd6; rlen <= 4'd2; ridx <= '0; sent <= 1'b0; end
            S_PAY: begin
                // the header is complete on entry: check it once, before the first payload byte
                if (bcnt == '0 && hcnt == 5'd16) begin
                    hcnt <= 5'd17;
                    if (magic != 32'h3142464A)                           ecode <= 4'd1;
                    else if (hdr[4] != 8'(NX) || hdr[5] != 8'(NY) || hdr[6] != 8'(W) || hdr[7] != 8'(N))
                                                                         ecode <= 4'd2;
                    else if (hbits != 32'(NB))                           ecode <= 4'd3;
                    else if (hdiv < 16'(DIV_MIN))                        ecode <= 4'd5;
                    else                                                 ecode <= 4'd0;
                end else if (hcnt == 5'd17 && ecode != 4'd0) begin
                    failed <= 1'b1; rep[0] <= "E"; rep[1] <= {4'd0, ecode}; rlen <= 4'd2; ridx <= '0; sent <= 1'b0;
                    st <= S_SEND;  // then drain
                    hcnt <= 5'd18;
                end else if (rx_v) begin
                    sh <= rx_d; bitc <= 4'd8; crc <= crc_byte(crc, rx_d); st <= S_SHIFT;
                end else if (quiet == TW'(TO_CLKS)) begin
                    ecode <= 4'd6; failed <= 1'b1; rep[0] <= "E"; rep[1] <= 8'd6; rlen <= 4'd2; ridx <= '0; sent <= 1'b0; st <= S_SEND;
                end
            end
            S_SHIFT: begin
                sh <= sh >> 1; bitc <= bitc - 4'd1;          // chain takes sh[0] (below)
                if (bitc == 4'd1) begin
                    bcnt <= bcnt + 1'b1;
                    if (bcnt == ($bits(bcnt))'(NBYTES - 1)) begin st <= S_CRC; hcnt <= '0; crc_in <= '0; end
                    else st <= S_PAY;
                end
            end
            S_CRC: if (rx_v) begin
                crc_in <= {rx_d, crc_in[23:8]};
                hcnt <= hcnt + 5'd1;
                if (hcnt == 5'd3) begin
                    rlen <= 4'd1; ridx <= '0; sent <= 1'b0; st <= S_SEND;
                    if ({rx_d, crc_in} == ~crc) begin
                        rep[0] <= "K"; done <= 1'b1; ghigh <= 1'b0; div <= hdiv; ecode <= 4'd0;
                    end else begin
                        rep[0] <= "E"; rep[1] <= 8'd4; rlen <= 4'd2; ecode <= 4'd4; failed <= 1'b1;
                    end
                end
            end else if (quiet == TW'(TO_CLKS)) begin
                ecode <= 4'd6; failed <= 1'b1; rep[0] <= "E"; rep[1] <= 8'd6; rlen <= 4'd2; ridx <= '0; sent <= 1'b0; st <= S_SEND;
            end
            S_SEND: begin                                          // send rep[0 .. rlen-1]
                if (!tx_busy && !tx_v && !sent) begin
                    tx_v <= 1'b1; tx_d <= rep[ridx[2:0]]; sent <= 1'b1;
                end else if (sent && !tx_busy && !tx_v) begin
                    sent <= 1'b0;
                    if (ridx == rlen - 4'd1) begin
                        if (rep[0] == "R" && hold)                 st <= S_RB;
                        else if (rep[0] == "E" && rep[1] != 8'd4 && rep[1] != 8'd6) st <= S_DRAIN;
                        else                                        st <= S_IDLE;
                    end else ridx <= ridx + 4'd1;
                end
            end
            S_DRAIN: if (quiet >= TW'(DRAIN_CLKS)) st <= S_IDLE;
            S_RB: begin                                            // rotate 8 bits into sh, then send it
                sh <= {cfg_dout, sh[7:1]};                   // chain bit 0 out, and back in at the top
                bitc <= bitc + 4'd1;
                if (bitc == 4'd7) begin bitc <= '0; st <= S_RBSEND; sent <= 1'b0; end
            end
            S_RBSEND: begin
                if (!tx_busy && !tx_v && !sent) begin
                    tx_v <= 1'b1; tx_d <= sh; sent <= 1'b1;
                end else if (sent && !tx_busy && !tx_v) begin
                    sent <= 1'b0;
                    bcnt <= bcnt + 1'b1;
                    if (bcnt == ($bits(bcnt))'(NBYTES - 1)) begin
                        hold <= 1'b0; ghigh <= !done; st <= S_IDLE;
                    end else st <= S_RB;
                end
            end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule
