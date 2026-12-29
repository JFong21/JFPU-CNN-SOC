// Board I/O block (spec 7). All registers ack the cycle after the request.
//
//   0x00 LEDS        RW  16 LEDs
//   0x04 CYCLES      R   free-running 32-bit cycle counter
//   0x08 SEG7        RW  8 hex digits, digit 0 = bits 3:0 = rightmost
//   0x0C SEG7_BLANK  RW  [7:0] per-digit blank mask (1 = off)
//   0x10 SWITCHES    R   16 slide switches, 2-FF synchronized
//   0x14 BUTTONS     R   [4:0] debounced level {D,R,L,U,C}, [12:8] sticky pressed
//                    W   write 1 to bits [12:8] to clear the matching sticky bit
//   0x18 SCRATCH     RW  plain register. The simulation testbench ends the run when
//                        firmware writes it (bit 0 = 1 pass, 0xBAD fail)
//   0x1C CONSOLE     W   simulation console: bits 7:0 printed by the testbench.
//                        No effect on hardware
module gpio #(
    parameter int CLK_HZ          = 100_000_000,
    parameter int DEBOUNCE_CYCLES = CLK_HZ / 100,     // 10 ms
    parameter int REFRESH_CYCLES  = CLK_HZ / 8000     // per digit; 1 kHz for all 8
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

    output logic [15:0] leds,
    input  logic [15:0] sw,
    input  logic [4:0]  btn,           // {D,R,L,U,C}, active high
    output logic [7:0]  seg_n,         // {DP,G,F,E,D,C,B,A}, active low
    output logic [7:0]  an_n,          // digit anodes, active low

    // testbench hooks (unconnected on the board)
    output logic        scratch_we,
    output logic        console_we,
    output logic [31:0] scratch,
    output logic [7:0]  console_data,
    // the CPU's cache events (rv32i_core cache_ev): counted in 0x40-0x50, any write there
    // clears all five. Tied to 0 in a build without caches, so the counters trim away
    input  logic [4:0]  cache_ev
);
    logic [4:0]  off;
    logic        wr;
    assign off = adr[6:2];
    assign wr  = stb && we;

    logic [31:0] leds_r, seg7_r, cycles;
    logic [31:0] cnt [5];               // icache access, icache miss, dcache access, miss, write-back
    logic [7:0]  blank_r;
    (* ASYNC_REG = "TRUE" *) logic [15:0] sw_s1, sw_s2;      // two-flop synchronizers
    (* ASYNC_REG = "TRUE" *) logic [4:0]  btn_s1, btn_s2;
    logic [4:0]  btn_db, btn_sticky;

    function automatic logic [31:0] merge(logic [31:0] old, logic [31:0] d, logic [3:0] s);
        for (int i = 0; i < 4; i++) if (s[i]) old[8*i +: 8] = d[8*i +: 8];
        return old;
    endfunction

    // ---- registers --------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack     <= 1'b0;
            leds_r  <= '0;
            seg7_r  <= '0;
            blank_r <= '0;
            scratch <= '0;
            cycles  <= '0;
            for (int i = 0; i < 5; i++) cnt[i] <= '0;
        end else begin
            ack    <= stb;
            cycles <= cycles + 32'd1;
            for (int i = 0; i < 5; i++)
                if (wr && off >= 5'h10 && off <= 5'h14) cnt[i] <= '0;
                else if (cache_ev[i])                   cnt[i] <= cnt[i] + 32'd1;
            if (wr) begin
                case (off)
                    5'h00: leds_r  <= merge(leds_r, dat_w, sel);
                    5'h02: seg7_r  <= merge(seg7_r, dat_w, sel);
                    5'h03: if (sel[0]) blank_r <= dat_w[7:0];
                    5'h06: scratch <= merge(scratch, dat_w, sel);
                    default: ;
                endcase
            end
        end
    end
    assign leds = leds_r[15:0];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            scratch_we <= 1'b0;
            console_we <= 1'b0;
        end else begin
            scratch_we <= wr && off == 5'h06;
            console_we <= wr && off == 5'h07;
        end
    end

    always_ff @(posedge clk) begin
        if (stb && !we) begin
            case (off)
                5'h00:   dat_r <= leds_r;
                5'h01:   dat_r <= cycles;
                5'h02:   dat_r <= seg7_r;
                5'h03:   dat_r <= {24'd0, blank_r};
                5'h04:   dat_r <= {16'd0, sw_s2};
                5'h05:   dat_r <= {19'd0, btn_sticky, 3'd0, btn_db};
                5'h06:   dat_r <= scratch;
                5'h10:   dat_r <= cnt[0];
                5'h11:   dat_r <= cnt[1];
                5'h12:   dat_r <= cnt[2];
                5'h13:   dat_r <= cnt[3];
                5'h14:   dat_r <= cnt[4];
                default: dat_r <= 32'd0;
            endcase
        end
        if (wr && off == 5'h07) console_data <= dat_w[7:0];
    end

    // ---- switches and buttons ----------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sw_s1 <= '0; sw_s2 <= '0; btn_s1 <= '0; btn_s2 <= '0;
        end else begin
            sw_s1 <= sw;  sw_s2 <= sw_s1;
            btn_s1 <= btn; btn_s2 <= btn_s1;
        end
    end

    localparam int DBW = $clog2(DEBOUNCE_CYCLES + 1);
    logic [DBW-1:0] db_cnt [5];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            btn_db     <= '0;
            btn_sticky <= '0;
            for (int i = 0; i < 5; i++) db_cnt[i] <= '0;
        end else begin
            for (int i = 0; i < 5; i++) begin
                if (btn_s2[i] == btn_db[i]) begin
                    db_cnt[i] <= '0;
                end else if (db_cnt[i] == DBW'(DEBOUNCE_CYCLES)) begin
                    db_cnt[i] <= '0;
                    btn_db[i] <= btn_s2[i];
                    if (btn_s2[i]) btn_sticky[i] <= 1'b1;   // press edge
                end else begin
                    db_cnt[i] <= db_cnt[i] + 1'b1;
                end
            end
            if (wr && off == 5'h05 && sel[1])
                btn_sticky <= btn_sticky & ~dat_w[12:8];
        end
    end

    // ---- 7-segment refresh ---------------------------------------------------
    localparam int RW = $clog2(REFRESH_CYCLES + 1);
    logic [RW-1:0] ref_cnt;
    logic [2:0]    digit;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ref_cnt <= '0;
            digit   <= '0;
        end else if (ref_cnt == RW'(REFRESH_CYCLES - 1)) begin
            ref_cnt <= '0;
            digit   <= digit + 3'd1;
        end else begin
            ref_cnt <= ref_cnt + 1'b1;
        end
    end

    function automatic logic [6:0] hex7(logic [3:0] h);   // {G,F,E,D,C,B,A}, active high
        case (h)
            4'h0: return 7'b0111111;  4'h1: return 7'b0000110;
            4'h2: return 7'b1011011;  4'h3: return 7'b1001111;
            4'h4: return 7'b1100110;  4'h5: return 7'b1101101;
            4'h6: return 7'b1111101;  4'h7: return 7'b0000111;
            4'h8: return 7'b1111111;  4'h9: return 7'b1101111;
            4'hA: return 7'b1110111;  4'hB: return 7'b1111100;
            4'hC: return 7'b0111001;  4'hD: return 7'b1011110;
            4'hE: return 7'b1111001;  default: return 7'b1110001;
        endcase
    endfunction

    // registered outputs so the pads see clean edges
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            seg_n <= 8'hFF;
            an_n  <= 8'hFF;
        end else begin
            seg_n <= {1'b1, ~hex7(seg7_r[4*digit +: 4])};
            an_n  <= blank_r[digit] ? 8'hFF : ~(8'd1 << digit);
        end
    end
endmodule
