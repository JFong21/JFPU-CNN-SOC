// Spectrogram engine: audio samples in, a scrolling spectrogram on VGA out.
//
//   samples -> 1024-sample ring -> every HOP new samples: window the last N -> sp_fft
//           -> power of bins 0..255, summed over 2**f frames -> log -> pixel -> column RAM
//           -> sp_vga
//
// One frame of work, in states:
//   LOAD   read the last 512 samples from the ring, oldest first, times the Hann window
//          (Q15, rounded), into sp_fft. 512 clocks.
//   FFT    wait for sp_fft (about 4,700 clocks).
//   POWER  bins 0..255: p = re^2 + im^2, added to the column's running sum (acc RAM). On the
//          column's last frame the sum goes through the log and the switch mapping into the
//          column RAM instead, and the column becomes the newest one on screen.
// A frame starts every 256 samples (5.2 ms at 48.8 kHz) and is done in ~5,500 clocks (55 us).
// If one is still running when the next is due, that frame is skipped and OVERRUN counts it.
//
// Switches, latched when a frame starts (so a change applies to whole frames):
//   SW[4:0]  floor: log value shown as black = FLOOR0 + 8 * SW[4:0]  (8 = 3 dB of power)
//   SW[6:5]  gain: pixel = (log - floor) << SW[6:5]   (0: 96 dB over the colour map ... 3: 12 dB)
//   SW[8:7]  speed: 2**(FPC_BASE + SW[8:7]) frames per column (4 .. 32: 10.7 s .. 86 s a screen)
//   SW[9]    freeze: columns stop being added (the picture holds still)
//   SW[10]   zoom: show 0 .. 11.4 kHz over the full height instead of 0 .. 22.8 kHz (live)
// Log value: 8 * floor(log2 p) + 3 bits after the leading one, minus 8 * f to undo the sum of
// 2**f frames: a full-scale sine is about 350, a quiet room's mic noise about 140.
//
// LED[15:0]: level meter, the bit length of the loudest sample of each hop as a bar.
module sp_engine import sp_pkg::*; #(
    parameter     HANN_INIT = "sp_hann.hex",
    parameter     TW_INIT   = "sp_twiddle.hex",
    parameter     CMAP_INIT = "sp_cmap.hex",
    parameter int FPC_BASE  = SP_FPC_BASE        // testbench: 0 for one frame per column
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               s_v,
    input  logic signed [15:0] s_x,
    input  logic [10:0]        sw,
    output logic [15:0]        led,
    output logic [7:0]         overruns,         // saturating count of skipped frames
    output logic [3:0]         vga_r,
    output logic [3:0]         vga_g,
    output logic [3:0]         vga_b,
    output logic               vga_hs,
    output logic               vga_vs
);
    localparam int LN = SP_LOG2N;
    localparam int RL = SP_RING_LOG2;
    localparam int NB = LN - 1;                  // bin address bits (256 bins)
    localparam int CL = SP_NCOL_LOG2;
    localparam int AW = SP_ACC_W;

    // ---- sample ring, hop counter, level meter ---------------------------------------------
    logic signed [15:0] ring [2 ** RL];
    logic [RL-1:0]      wp, ring_ra;
    logic signed [15:0] ring_q;
    always_ff @(posedge clk) begin
        if (s_v) ring[wp] <= s_x;
        ring_q <= ring[ring_ra];
    end

    logic [7:0]  hcnt;
    logic        primed;                         // a whole hop already in: next hop end = 512
    logic [15:0] peak;                           // 0 .. 32768
    logic        trig;
    assign trig = s_v && &hcnt && primed;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wp <= '0; hcnt <= '0; primed <= 1'b0; peak <= '0; led <= '0;
        end else if (s_v) begin
            logic [15:0] a, pk;
            a  = s_x[15] ? 16'(-s_x) : 16'(s_x);      // -(-32768) = 32768 as unsigned
            pk = a > peak ? a : peak;
            wp   <= wp + 1'b1;
            hcnt <= hcnt + 1'b1;
            if (&hcnt) begin
                primed <= 1'b1;
                peak   <= '0;
                for (int b = 0; b < 16; b++) led[b] <= pk > 16'((1 << b) - 1);
            end else begin
                peak <= pk;
            end
        end
    end

    // ---- frame state machine --------------------------------------------------------------
    typedef enum logic [2:0] {IDLE, LOAD, FFT, POWER, FINISH} st_t;
    st_t            st;
    logic [RL-9:0]  base;                        // first sample of the frame: {base, 8'b0}
    logic [LN-1:0]  li;                          // LOAD read index
    logic [NB:0]    pk_i;                        // POWER read index, bit NB = all issued
    logic [3:0]     fin;
    logic [4:0]     c_floor_sw;
    logic [1:0]     c_gain;
    logic [2:0]     c_f;                         // log2 frames per column
    logic           c_freeze;
    logic [4:0]     fc;                          // frame within the column (up to 32 frames)
    logic           c_first, c_last;
    logic [CL-1:0]  wcol;                        // newest column on screen
    logic           fft_done;
    logic           fft_busy;                    // (testbench)

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; base <= '0; li <= '0; pk_i <= '0; fin <= '0;
            c_floor_sw <= '0; c_gain <= '0; c_f <= '0; c_freeze <= 1'b0;
            fc <= '0; c_first <= 1'b0; c_last <= 1'b0; wcol <= '1; overruns <= '0;
        end else begin
            if (trig && st != IDLE && overruns != 8'hFF) overruns <= overruns + 1'b1;
            case (st)
                IDLE: if (trig) begin
                    st         <= LOAD;
                    // a hop ends with the sample at wp, so wp + 1 is a multiple of 256 and the
                    // frame's 512 samples start at wp + 1 - 512: only the hop number matters
                    base       <= (RL-8)'((wp + 1'b1) >> 8) - (RL-8)'(SP_N >> 8);
                    li         <= '0;
                    c_floor_sw <= sw[4:0];
                    c_gain     <= sw[6:5];
                    c_f        <= 3'(FPC_BASE) + 3'(sw[8:7]);
                    c_freeze   <= sw[9];
                end
                LOAD: begin
                    li <= li + 1'b1;
                    if (&li) st <= FFT;
                end
                FFT: if (fft_done) begin
                    st      <= POWER;
                    pk_i    <= '0;
                    c_first <= fc == '0;
                    c_last  <= 8'(fc) >= (8'd1 << c_f) - 8'd1;
                end
                POWER: begin
                    if (!pk_i[NB]) pk_i <= pk_i + 1'b1;
                    else begin
                        st  <= FINISH;
                        fin <= 4'd10;                // let the last bin through the pipeline
                    end
                end
                FINISH: begin
                    fin <= fin - 1'b1;
                    if (fin == 4'd1) begin
                        st <= IDLE;
                        if (c_last) begin
                            fc <= '0;
                            if (!c_freeze) wcol <= wcol + 1'b1;
                        end else begin
                            fc <= fc + 1'b1;
                        end
                    end
                end
                default: st <= IDLE;
            endcase
        end
    end

    // ---- LOAD: ring x window -> FFT -----------------------------------------------------------
    logic [15:0] hann [SP_N];
    initial $readmemh(HANN_INIT, hann);
    logic [15:0] hann_q;
    logic        lv1, lv2;
    logic signed [31:0] lprod;
    logic        fin_v;
    logic signed [15:0] fin_x;
    assign ring_ra = {base, 8'b0} + RL'(li);
    always_ff @(posedge clk) hann_q <= hann[li];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lv1 <= 1'b0; lv2 <= 1'b0; fin_v <= 1'b0;
        end else begin
            lv1   <= st == LOAD;
            lv2   <= lv1;
            fin_v <= lv2;
        end
    end
    always_ff @(posedge clk) begin
        logic signed [31:0] r;
        lprod <= ring_q * $signed({1'b0, hann_q[14:0]});
        r = (lprod + 32'sd16384) >>> 15;
        fin_x <= r > 32767 ? 16'sd32767 : r < -32768 ? -16'sd32768 : r[15:0];
    end

    logic [LN-1:0]         fft_ra;
    logic signed [SP_W-1:0] fre, fim;
    sp_fft #(.TW_INIT (TW_INIT)) u_fft (
        .clk, .rst_n, .in_v (fin_v), .in_x (fin_x), .busy (fft_busy), .done (fft_done),
        .rd_addr (fft_ra), .rd_re (fre), .rd_im (fim));

    // ---- POWER: |X|^2, column sums, log, pixel --------------------------------------------------
    logic [AW-1:0] acc [SP_NBIN];
    logic [AW-1:0] acc_q;
    logic [NB-1:0] acc_wa;
    logic          acc_we;
    logic [AW-1:0] acc_wd;
    assign fft_ra = LN'(pk_i[NB-1:0]);
    always_ff @(posedge clk) begin
        if (acc_we) acc[acc_wa] <= acc_wd;
        acc_q <= acc[pk3];                       // read late: arrives with the squares
    end

    // Pipeline, by the clock (pvN) in which bin pkN's value is here:
    //   1 X[k] out of the FFT RAM   2 registered   3 squares (DSP product register)
    //   4 squares again (DSP output register) and the column sum so far: add
    //   5 sum -> acc RAM; leading one   6 log   7 pixel   8 column RAM write
    // The squares are 26 x 26 bits, four DSP48s each: registered in, product and out so the
    // cascade is never one combinational path from the block RAM (it couldn't make 10 ns).
    logic          pv1, pv2, pv3, pv4, pv5, pv6, pv7;
    logic [NB-1:0] pk1, pk2, pk3, pk4, pk5, pk6, pk7;
    logic signed [SP_W-1:0] fre2, fim2;
    logic [2*SP_W-1:0] sq_r3, sq_i3, sq_r, sq_i;
    logic [AW-1:0] s3, s4;
    logic [5:0]    m4;
    logic [8:0]    l5;                            // log value 0 .. 8*50+7

    function automatic logic [5:0] msb(input logic [AW-1:0] x);
        msb = '0;
        for (int i = 0; i < AW; i++) msb = x[i] ? 6'(i) : msb;
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pv1 <= 1'b0; pv2 <= 1'b0; pv3 <= 1'b0; pv4 <= 1'b0; pv5 <= 1'b0;
            pv6 <= 1'b0; pv7 <= 1'b0;
        end else begin
            pv1 <= st == POWER && !pk_i[NB];
            pv2 <= pv1; pv3 <= pv2; pv4 <= pv3; pv5 <= pv4; pv6 <= pv5; pv7 <= pv6;
        end
    end

    always_ff @(posedge clk) begin
        pk1 <= pk_i[NB-1:0]; pk2 <= pk1; pk3 <= pk2; pk4 <= pk3; pk5 <= pk4;
        pk6 <= pk5; pk7 <= pk6;
        // 1: X[k] is here
        fre2 <= fre;
        fim2 <= fim;
        // 2, 3: squares
        sq_r3 <= $unsigned((2*SP_W)'(fre2) * (2*SP_W)'(fre2));   // sign-extend first
        sq_i3 <= $unsigned((2*SP_W)'(fim2) * (2*SP_W)'(fim2));
        sq_r  <= sq_r3;
        sq_i  <= sq_i3;
        // 4: this frame's power plus the column so far
        s3 <= AW'(sq_r) + AW'(sq_i) + (c_first ? AW'(0) : acc_q);
        // 5: leading one
        s4 <= s3;
        m4 <= msb(s3);
        // 6: 3 bits after it
        begin
            logic [AW+2:0] sh;
            sh = (AW+3)'(s4) << 3;
            sh = sh >> m4;
            l5 <= (s4 == '0) ? 9'd0 : 9'({m4, 3'b000}) + 9'(sh[2:0]);
        end
    end
    assign acc_we = pv5 && !c_last;
    assign acc_wa = pk5;
    assign acc_wd = s3;

    // 7: floor, gain, clamp -> registered -> column RAM (the write fans out to 32 block RAMs)
    logic        col_we;
    logic [CL+NB-1:0] col_wa;
    logic [7:0]  col_wd;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) col_we <= 1'b0;
        else        col_we <= pv7 && c_last && !c_freeze;
    end
    always_ff @(posedge clk) begin
        logic signed [12:0] v;
        logic signed [15:0] g;
        v = 13'(l5) - 13'({c_f, 3'b000}) - 13'(SP_FLOOR0) - 13'({c_floor_sw, 3'b000});
        g = 16'(v) <<< c_gain;
        col_wd <= g < 0 ? 8'd0 : g > 255 ? 8'd255 : g[7:0];
        col_wa <= {wcol + 1'b1, pk7};
    end

    sp_vga #(.CMAP_INIT (CMAP_INIT)) u_vga (
        .clk, .rst_n, .wr_en (col_we), .wr_addr (col_wa), .wr_data (col_wd), .wcol, .zoom (sw[10]),
        .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs);
endmodule
