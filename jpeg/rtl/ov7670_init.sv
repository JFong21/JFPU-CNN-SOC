// Starts an OV7670 with no CPU: releases its reset, then writes its registers over SCCB (the
// sensor's I2C-like bus: START, 0x42, register, value, STOP; nothing is read back) from a table:
// a register reset (COM7 = 0x80), a wait, then QVGA (320x240) RGB565 at PCLK 6.25 MHz, the same
// values fw/ov7670.h uses on the smart camera. SIOD is open drain: siod_oe pulls it low.
// One SCCB step (a third of a bit) every STEP clocks: 250 at 50 MHz = ~67 kbit/s.
module ov7670_init #(
    parameter int STEP      = 250,
    parameter int RST_WAIT  = 500_000,       // clocks with the sensor in reset, then after it (10 ms)
    parameter int COM7_WAIT = 500_000        // clocks after the register reset
)(
    input  logic clk,
    input  logic rst_n,
    output logic cam_rst_n,
    output logic cam_pwdn,
    output logic sioc,
    output logic siod_oe,
    output logic done
);
    localparam int N = 33;
    localparam logic [15:0] TABLE [N] = '{
        16'h1280,                                    // COM7: register reset (then COM7_WAIT)
        16'h1101,                                    // CLKRC: internal clock = XCLK / 2
        16'h1214,                                    // COM7: QVGA, RGB
        16'h0C04,                                    // COM3: DCW (scaling) on
        16'h3E19,                                    // COM14: scaled PCLK, PCLK / 2
        16'h703A, 16'h7135, 16'h7211, 16'h73F1, 16'hA202,   // scaling
        16'h1714, 16'h1802, 16'h32A4,                // HSTART 164, HSTOP 20
        16'h1903, 16'h1A7B, 16'h030A,                // VSTART 14, VSTOP 494
        16'h40D0,                                    // COM15: RGB565, full range
        16'h8C00,                                    // RGB444 off
        16'h3A04,                                    // TSLB
        16'h1500,                                    // COM10: VSYNC high in the blank, HREF on data
        16'h13E7,                                    // COM8: auto exposure, gain, white balance
        16'h4FB3, 16'h50B3, 16'h5100, 16'h523D, 16'h53A7, 16'h54E4,   // RGB matrix
        16'h589E,
        16'h3DC0,                                    // COM13: gamma, UV saturation auto
        16'h0000, 16'h0000, 16'h0000, 16'h0000       // (not sent)
    };
    localparam int NW = 29;                          // entries sent

    localparam int SB = $clog2(STEP + 1);
    localparam int WB = $clog2((RST_WAIT > COM7_WAIT ? RST_WAIT : COM7_WAIT) + 1);
    typedef enum logic [2:0] {S_RST, S_WAKE, S_START, S_BYTE, S_STOP, S_WAIT, S_DONE} st_t;
    st_t         st;
    logic [WB-1:0] wait_n;
    logic [SB-1:0] tick;
    logic [5:0]  idx;                                // table entry
    logic [1:0]  ph;                                 // step in a bit
    logic [3:0]  bitn;                               // bit of the byte, 8 = the don't-care bit
    logic [1:0]  byten;                              // 0 = 0x42, 1 = register, 2 = value
    logic [7:0]  cur;
    logic        step;
    assign step = tick == '0;
    always_comb case (byten)
        2'd0:    cur = 8'h42;
        2'd1:    cur = TABLE[idx][15:8];
        default: cur = TABLE[idx][7:0];
    endcase

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_RST; wait_n <= WB'(RST_WAIT); tick <= '0; idx <= '0; ph <= '0; bitn <= '0;
            byten <= '0; cam_rst_n <= 1'b0; sioc <= 1'b1; siod_oe <= 1'b0; done <= 1'b0;
        end else begin
            tick <= step ? SB'(STEP - 1) : tick - 1'b1;
            case (st)
                S_RST:  if (wait_n == 0) begin st <= S_WAKE; wait_n <= WB'(RST_WAIT); cam_rst_n <= 1'b1; end
                        else wait_n <= wait_n - 1'b1;
                S_WAKE: if (wait_n == 0) begin st <= S_START; ph <= '0; end
                        else wait_n <= wait_n - 1'b1;
                S_START: if (step) begin                // (1,1) (1,0) (0,0)
                    case (ph)
                        2'd0: begin sioc <= 1'b1; siod_oe <= 1'b0; end
                        2'd1: siod_oe <= 1'b1;
                        default: sioc <= 1'b0;
                    endcase
                    ph <= ph + 1'b1;
                    if (ph == 2'd2) begin st <= S_BYTE; ph <= '0; bitn <= '0; byten <= '0; end
                end
                S_BYTE: if (step) begin                 // each bit: (0,b) (1,b) (0,b)
                    siod_oe <= bitn == 4'd8 ? 1'b0 : !cur[3'(4'd7 - bitn)];
                    sioc    <= ph == 2'd1;
                    ph <= ph == 2'd2 ? 2'd0 : ph + 1'b1;
                    if (ph == 2'd2) begin
                        bitn <= bitn == 4'd8 ? 4'd0 : bitn + 1'b1;
                        if (bitn == 4'd8) begin
                            byten <= byten + 1'b1;
                            if (byten == 2'd2) begin st <= S_STOP; ph <= '0; end
                        end
                    end
                end
                S_STOP: if (step) begin                 // (0,0) (1,0) (1,1)
                    case (ph)
                        2'd0: begin sioc <= 1'b0; siod_oe <= 1'b1; end
                        2'd1: sioc <= 1'b1;
                        default: siod_oe <= 1'b0;
                    endcase
                    ph <= ph + 1'b1;
                    if (ph == 2'd2) begin
                        ph <= '0;
                        if (idx == 6'(NW - 1)) st <= S_DONE;
                        else if (idx == 0) begin st <= S_WAIT; wait_n <= WB'(COM7_WAIT); idx <= 6'd1; end
                        else begin st <= S_START; idx <= idx + 1'b1; end
                    end
                end
                S_WAIT: if (wait_n == 0) st <= S_START;
                        else wait_n <= wait_n - 1'b1;
                default: done <= 1'b1;
            endcase
        end
    end
    assign cam_pwdn = 1'b0;
endmodule
