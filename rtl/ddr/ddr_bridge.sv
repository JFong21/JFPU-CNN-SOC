// The accelerator's clock domain <-> the Xilinx MIG's native user interface (UG586 ch. 1,
// "User Interface"), which runs on the MIG's own ui_clk (81.25 MHz on the Nexys A7: the
// DDR2 runs at 325 MHz, and the MIG's 4:1 PHY hands the fabric four memory clocks' worth
// of data, 128 bits, per ui_clk cycle).
//
// clk side: a simple command port and an in-order read response stream.
//   c_valid/c_ready  one command: c_we, c_addr (a 128-bit word index), c_wdata, c_wbe
//                    (byte enables, 1 = write that byte)
//   r_valid/r_data   one 128-bit read result per cycle at most, in command order. There
//                    is no backpressure: the user keeps at most RSP_DEPTH reads in flight
//                    (wcache counts them), so the response FIFO can never overflow.
//   calib            the MIG finished calibration and the bridge is out of reset on both sides:
//                    commands before it just wait in the FIFO
//   link_rst_n       the clk side of the bridge is out of reset; whoever counts reads in
//                    flight resets with it
// ui_clk side: the MIG's app_* signals. Word w is app_addr = w << 3: a 128-bit word is one
// BL8 burst on the 16-bit DDR2, eight column addresses.
//
// Both FIFOs reset whenever either domain does (the SoC's rst_n or the MIG's ui_clk_sync_rst),
// so the two pointer halves never disagree. The ui side stays in reset at least DRAIN cycles and
// until every read the MIG had already taken has come back, so none of their words can be
// mistaken for the answer to a read issued after the reset.
module ddr_bridge #(
    parameter int AW        = 23,     // word address bits: 2^23 x 16 B = 128 MB
    parameter int APP_AW    = 27,     // MIG app_addr width (rank + bank + row + column)
    parameter int CMD_DEPTH = 16,
    parameter int RSP_DEPTH = 32,
    parameter int DRAIN     = 16      // ui cycles in reset at least
)(
    // accelerator side
    input  logic          clk,
    input  logic          rst_n,
    input  logic          c_valid,
    output logic          c_ready,
    input  logic          c_we,
    input  logic [AW-1:0] c_addr,
    input  logic [127:0]  c_wdata,
    input  logic [15:0]   c_wbe,
    output logic          r_valid,
    output logic [127:0]  r_data,
    output logic          calib,
    output logic          link_rst_n,
    // MIG user interface
    input  logic              ui_clk,
    input  logic              ui_rst,              // ui_clk_sync_rst, active high
    input  logic              init_calib_complete,
    output logic [APP_AW-1:0] app_addr,
    output logic [2:0]        app_cmd,
    output logic              app_en,
    input  logic              app_rdy,
    output logic [127:0]      app_wdf_data,
    output logic [15:0]       app_wdf_mask,         // 1 = don't write that byte
    output logic              app_wdf_wren,
    output logic              app_wdf_end,
    input  logic              app_wdf_rdy,
    input  logic [127:0]      app_rd_data,
    input  logic              app_rd_data_valid
);
    localparam int CW = 1 + AW + 128 + 16;

    // ---- resets: a handshake between the two clocks ------------------------------------------
    // Neither side's reset may cut a MIG handshake in the middle of a ui_clk cycle, and neither
    // FIFO half may reset while the other half still uses it. So:
    //   c_st RUN -> REQ  any reset (SoC rst_n, or the MIG's ui_rst) lands within a clock on the clk
    //                    side: link_rst_n falls (the cache stops), the FIFOs' clk halves keep going
    //   ui side          sees REQ through a synchronizer and goes into reset on a ui_clk edge:
    //                    app_en drops cleanly, its FIFO halves reset, and it stays there DRAIN
    //                    cycles and until every read the MIG had already taken has come back
    //   c_st REQ -> ACK  the clk side sees the ui side in reset and resets its FIFO halves
    //   c_st ACK -> RUN  the ui side is out of reset again: the clk side leaves too
    // A one-cycle rst_n pulse can't be missed: REQ holds until the ui side answers.
    // Each reset is the asynchronous clear of its own two-flop chain, driven straight by one flop
    // (rst_n from the board top's synchronizer, ui_rst from the MIG): no gate in front of an
    // asynchronous clear, which could glitch (Vivado's clock-crossing report flagged the AND
    // of the two that was here). c_rst_n, the clear of the handshake below, is a flop too:
    // it falls one clk edge after either reset arrives, and a one-cycle rst_n pulse still lands.
    (* ASYNC_REG = "TRUE" *) logic [1:0] s_rst_sr;     // async assert, sync release
    (* ASYNC_REG = "TRUE" *) logic [1:0] m_rst_sr;     // (the release crosses clocks)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) s_rst_sr <= '0;
        else        s_rst_sr <= {s_rst_sr[0], 1'b1};
    end
    always_ff @(posedge clk or posedge ui_rst) begin
        if (ui_rst) m_rst_sr <= '0;
        else        m_rst_sr <= {m_rst_sr[0], 1'b1};
    end
    logic c_rst_n = 1'b0;                                 // the one flop that clears the handshake
    always_ff @(posedge clk) c_rst_n <= s_rst_sr[1] && m_rst_sr[1];

    logic       u_rst_n;                                  // ui side out of reset (ui_clk flop)
    (* ASYNC_REG = "TRUE" *) logic [1:0] ack_sr;          // !u_rst_n into clk
    typedef enum logic [1:0] {C_RUN, C_REQ, C_ACK} c_st_t;
    c_st_t c_st;
    logic  f_rst_n;                                       // the FIFOs' clk halves
    always_ff @(posedge clk or negedge c_rst_n) begin
        if (!c_rst_n) begin
            ack_sr     <= '0;
            c_st       <= C_REQ;
            f_rst_n    <= 1'b1;
            link_rst_n <= 1'b0;
        end else begin
            ack_sr <= {ack_sr[0], !u_rst_n};
            case (c_st)
                C_REQ: if (ack_sr[1])  c_st <= C_ACK;
                C_ACK: if (!ack_sr[1]) c_st <= C_RUN;
                default: ;
            endcase
            f_rst_n    <= c_st != C_ACK;
            link_rst_n <= c_st == C_RUN && f_rst_n;
        end
    end

    // reads the MIG has taken and not yet answered. Only the MIG's own reset clears it: a SoC
    // reset doesn't stop reads already inside the controller, and their words must not reach
    // the reset response FIFO as answers to new reads
    logic [7:0] u_out;
    logic       rd_taken;
    always_ff @(posedge ui_clk) begin
        if (ui_rst)                                u_out <= '0;
        else if (rd_taken && !app_rd_data_valid)   u_out <= (u_out == '1) ? u_out : u_out + 8'd1;
        else if (!rd_taken && app_rd_data_valid)   u_out <= (u_out == '0) ? u_out : u_out - 8'd1;
    end

    (* ASYNC_REG = "TRUE" *) logic [1:0] req_sr;          // c_st == C_REQ into ui_clk
    logic [$clog2(DRAIN+1)-1:0] u_drain;
    always_ff @(posedge ui_clk) begin
        req_sr <= {req_sr[0], c_st == C_REQ};
        if (ui_rst || req_sr[1]) begin
            u_drain <= '0;
            u_rst_n <= 1'b0;
        end else if (!u_rst_n) begin
            if (u_drain != ($clog2(DRAIN+1))'(DRAIN)) u_drain <= u_drain + 1'b1;
            // every read the MIG took before the reset has come back (and been dropped)
            else if (u_out == '0) u_rst_n <= 1'b1;
        end
    end

    // ---- calibration flag into clk ----------------------------------------------------
    // ready = calibrated and this side's ui half out of reset too (DRAIN cycles after a SoC
    // reset): until then nothing leaves the command FIFO, and writes would back up into OVF
    logic u_ready;
    always_ff @(posedge ui_clk or negedge u_rst_n) begin
        if (!u_rst_n) u_ready <= 1'b0;
        else          u_ready <= init_calib_complete;
    end
    (* ASYNC_REG = "TRUE" *) logic [1:0] cal_sr;
    always_ff @(posedge clk or negedge link_rst_n) begin
        if (!link_rst_n) cal_sr <= '0;
        else             cal_sr <= {cal_sr[0], u_ready};
    end
    assign calib = cal_sr[1];

    // ---- command FIFO: clk -> ui_clk ---------------------------------------------------
    logic          q_valid, q_pop, q_full;
    logic [CW-1:0] q_data;
    async_fifo #(.WIDTH(CW), .DEPTH(CMD_DEPTH)) u_cmd (
        .w_clk (clk),    .w_rst_n (f_rst_n), .w_push (c_valid && c_ready),
        .w_data ({c_we, c_addr, c_wdata, c_wbe}), .w_full (q_full),
        .r_clk (ui_clk), .r_rst_n (u_rst_n), .r_pop (q_pop), .r_data (q_data), .r_valid (q_valid)
    );
    assign c_ready = !q_full && link_rst_n;

    logic          q_we;
    logic [AW-1:0] q_addr;
    logic [127:0]  q_wdata;
    logic [15:0]   q_wbe;
    assign {q_we, q_addr, q_wdata, q_wbe} = q_data;

    // ---- the MIG side -------------------------------------------------------------------
    // A read: app_en held until app_rdy (UG586). A write: command and data go in the same
    // cycle, offered only when both app_rdy and app_wdf_rdy are high, so the MIG never holds
    // half a write (a command without its data, or data that would join the next command),
    // even if this side is reset in between.
    logic go, wr_ok;
    assign go           = q_valid && u_rst_n && init_calib_complete;
    assign wr_ok        = app_rdy && app_wdf_rdy;
    assign app_en       = go && (!q_we || wr_ok);
    assign app_cmd      = q_we ? 3'b000 : 3'b001;
    assign app_addr     = APP_AW'({q_addr, 3'b000});
    assign app_wdf_wren = go && q_we && wr_ok;
    assign app_wdf_end  = app_wdf_wren;
    assign app_wdf_data = q_wdata;
    assign app_wdf_mask = ~q_wbe;
    assign q_pop        = app_en && app_rdy;
    assign rd_taken     = q_pop && !q_we;

    // ---- read data FIFO: ui_clk -> clk -------------------------------------------------
    logic rsp_full;
    async_fifo #(.WIDTH(128), .DEPTH(RSP_DEPTH)) u_rsp (
        .w_clk (ui_clk), .w_rst_n (u_rst_n), .w_push (app_rd_data_valid && u_rst_n),
        .w_data (app_rd_data), .w_full (rsp_full),
        .r_clk (clk), .r_rst_n (f_rst_n), .r_pop (r_valid), .r_data (r_data), .r_valid (r_valid)
    );

`ifndef SYNTHESIS
    // UG586: a read once presented stays until app_rdy, except that a reset of this side may
    // drop it before the MIG took it; a write goes in whole or not at all
    logic en_wait = 1'b0;                 // (starts clear: random start values made a false alarm)
    always @(posedge ui_clk) begin
        en_wait <= app_en && !app_rdy;
        if (u_rst_n && en_wait && !app_en)
            $error("ddr_bridge: read withdrawn before app_rdy");
        if (app_en && app_cmd == 3'b000 && !(app_rdy && app_wdf_wren && app_wdf_rdy))
            $error("ddr_bridge: half a write offered");
        if (!ui_rst && app_rd_data_valid && u_out == '0)
            $error("ddr_bridge: read data with no read outstanding");
    end
    always @(posedge ui_clk) if (u_rst_n && app_rd_data_valid && rsp_full)
        $error("ddr_bridge: read data with the response FIFO full (more than RSP_DEPTH reads in flight)");
`endif
endmodule
