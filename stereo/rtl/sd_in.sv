// The input: one datagram a row (left row then right row, 2 x 320 bytes, from vs_udp) into a ring
// of the last 16 rows, in 8 banks by row mod 8 (so the engine reads the 7 rows of its census
// window in one clock), each bank holding 2 rows (row bit 3). The engine follows the writer a few
// rows behind, so a frame needs no frame buffer.
//
// What the engine sees (sd_engine checks it at each row's start):
//   cur_seq     counts frames: +1 when a datagram starts a new frame (vs_udp's vin_newf)
//   cur_any     a row of frame cur_seq has been written in full
//   cur_last    the last such row (rows only move forward: a datagram for a row at or below it is
//               dropped as late; rows skipped over are lost and the ring keeps what it had there)
//   prev_done   the frame before cur_seq got its last row (H - 1)
//   stale       the frame is unfinished and no row came for TIMEOUT clocks (the sender stopped)
module sd_in import sd_pkg::*; #(
    parameter int TIMEOUT = 12_500_000      // 0.25 s at 50 MHz
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          vin_valid,
    input  logic [7:0]    vin_data,
    input  logic          vin_sop,
    input  logic [7:0]    vin_pair,         // the row
    input  logic          vin_newf,
    // to the engine
    output logic [7:0]    cur_seq,
    output logic          cur_any,
    output logic [YB-1:0] cur_last,
    output logic          prev_done,
    output logic          stale,
    input  logic [7:0]    rb_en,            // bank read ports (left and right together)
    input  logic [9:0]    rb_addr [8],      // {row bit 3, column}
    output logic [7:0]    rl_q [8],
    output logic [7:0]    rr_q [8],
    // counters
    output logic [31:0]   n_frames,         // frames started
    output logic [31:0]   n_rlost,          // rows that never came
    output logic [31:0]   n_rlate           // rows dropped (at or below the last row)
);
    logic          acc;                     // writing the current datagram
    logic [YB-1:0] row;
    logic [9:0]    bx;
    logic [3:0]    slot;
    localparam int TW = $clog2(TIMEOUT + 1);
    logic [TW-1:0] idle;

    logic acc_start;                        // does this datagram get written? (on its first byte)
    // byte routing: bytes 0..W-1 the left row, W..2W-1 the right row
    logic       wr_now, wr_r;
    logic [9:0] wcol;
    logic [9:0] bxn;                        // this byte's index
    assign bxn    = vin_sop ? 10'd0 : bx;
    assign wr_now = vin_valid && (vin_sop ? acc_start : acc) && bxn < 10'(2 * W);
    assign wr_r   = bxn >= 10'(W);
    assign wcol   = wr_r ? bxn - 10'(W) : bxn;

    always_comb begin
        if (vin_newf) acc_start = vin_pair < 8'(H);
        else          acc_start = vin_pair < 8'(H) && (!cur_any || vin_pair > 8'(cur_last));
    end
    logic [3:0] wslot;
    assign wslot = vin_sop ? vin_pair[3:0] : slot;

    for (genvar b = 0; b < 8; b++) begin : g_bank
        sd_ram #(.W (8), .D (1024)) u_l (
            .clk, .a_we (wr_now && !wr_r && wslot[2:0] == 3'(b)), .a_addr ({wslot[3], wcol[8:0]}), .a_wd (vin_data),
            .b_en (rb_en[b]), .b_addr (rb_addr[b]), .b_rd (rl_q[b])
        );
        sd_ram #(.W (8), .D (1024)) u_r (
            .clk, .a_we (wr_now && wr_r && wslot[2:0] == 3'(b)), .a_addr ({wslot[3], wcol[8:0]}), .a_wd (vin_data),
            .b_en (rb_en[b]), .b_addr (rb_addr[b]), .b_rd (rr_q[b])
        );
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            acc <= 1'b0; row <= '0; bx <= '0; slot <= '0; idle <= '0;
            cur_seq <= '0; cur_any <= 1'b0; cur_last <= '0; prev_done <= 1'b0; stale <= 1'b0;
            n_frames <= '0; n_rlost <= '0; n_rlate <= '0;
        end else begin
            // the sender went quiet in the middle of a frame
            if (idle != TW'(TIMEOUT)) idle <= idle + 1'b1;
            else if (!(cur_any && cur_last == YB'(H - 1))) stale <= 1'b1;
            if (vin_valid) begin
                if (vin_sop) begin
                    bx <= 10'd1; row <= vin_pair; slot <= vin_pair[3:0];
                    acc <= acc_start;
                    if (vin_newf && vin_pair < 8'(H)) begin
                        cur_seq   <= cur_seq + 1'b1;
                        prev_done <= cur_any && cur_last == YB'(H - 1);
                        cur_any   <= 1'b0;
                        stale     <= 1'b0;
                        idle      <= '0;
                        n_frames  <= n_frames + 1'b1;
                        // the old frame's missing last rows, the new frame's missing first ones
                        n_rlost   <= n_rlost + 32'(vin_pair) +
                                     ((n_frames == 0) ? 32'd0 : cur_any ? 32'(H - 1) - 32'(cur_last) : 32'(H));
                    end else if (acc_start) begin
                        idle    <= '0;
                        n_rlost <= n_rlost + 32'(vin_pair) - (cur_any ? 32'(cur_last) + 32'd1 : 32'd0);
                    end else n_rlate <= n_rlate + 1'b1;
                end else begin
                    bx <= bx + 1'b1;
                    if (acc && bx == 10'(2 * W - 1)) begin   // the row's last byte: it's there
                        cur_any <= 1'b1; cur_last <= row; acc <= 1'b0;
                    end
                end
            end
        end
    end
endmodule
