// Frame RAM and 100 Mbit Ethernet MAC for the detector build (BIG). Replaces image_rom in
// slot 0x1500_0000. Registers on the bus clock; the RMII side runs on eth_clk, a 50 MHz clock
// from the same MMCM, so crossings are timed by the tools and need no synchronizers.
//
// Byte offsets inside the slot:
//   0x00000  FRAME RAM, FRAME_BYTES, planar RGB int8 (pixel >> 1), R plane first. Written by
//            received video packets (or the bus; fw/detect.c's UART path doesn't). A camera would write this
//            RAM's port B the same way eth_rx does, so the rest of the system doesn't change.
//   0x80000  STATUS R [0] FRAME_READY, [1] RX_VALID, [2] TX_BUSY; W 1 clears bits 0 and 1
//   0x80004  FRAME_ID R  id of the last complete frame
//   0x80008  RX_LEN   R  bytes in the last non-video frame, FCS included
//   0x8000C  TX_LEN   W  send TX_LEN bytes of TX RAM: FCS and padding are added here
//   0x80010  PHY      RW [0] MDC, [1] MDIO out, [2] MDIO drive, [3] R: MDIO in, [4] PHY reset released
//   0x80014  COUNT    R  [15:0] frames with a good FCS, [31:16] with a bad one
//   0x80018  SRC      R  12 bytes, wire order: the sender's MAC (6), UDP port (2), IP (4), taken
//                        from the packet that completed the frame. Reply here, not to the RX RAM's
//                        headers: any other frame (mDNS, IPv6, ARP) can be sitting in the RX RAM
//   0xA0000  RX RAM (2 KB). Every received frame's first bytes land here, so after a video
//            frame it holds that packet's headers (the sender's MAC and IP). A frame that
//            isn't video is held until RX_VALID is cleared; while it is set, this RAM is left alone
//   0xC0000  TX RAM (2 KB), a whole frame starting at the destination MAC
// Reads of the three RAMs are acked on the second cycle (registered read data, like the act
// buffers in act_buf.sv); the core waits for them. Register reads and all writes: the next cycle.
//
// Video packet: IPv4 (20 byte header, not a fragment)/UDP to port 5005, UDP payload = "VF",
// frame id (u16 LE), byte offset (u32 LE), pixels. Only the pixels are written: not the
// Ethernet padding of a short packet, not the FCS, not bytes at or past FRAME_BYTES. A packet
// with a bad FCS writes the RAM but isn't counted, so its frame never completes: FRAME_READY
// means FRAME_BYTES pixels of that id arrived, in packets with good FCS. Packets of one frame
// must not overlap: a resent packet counts twice, and that frame then never completes (the
// next id starts over).
module video_eth #(
    parameter        INIT        = "",
    parameter int    FRAME_BYTES = 57600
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
    // RMII, all on eth_clk
    input  logic        eth_clk,
    input  logic        rmii_crs_dv,
    input  logic [1:0]  rmii_rxd,
    output logic        rmii_tx_en,
    output logic [1:0]  rmii_txd,
    // PHY management, bit-banged by firmware
    output logic        phy_rst_n,
    output logic        mdc,
    output logic        mdio_o,
    output logic        mdio_oe,
    input  logic        mdio_i,
    // a camera (cam_dvp) on the frame RAM's port B, eth_clk. With cam_own (bus clock) its writes
    // and frames replace video packets': those still go to the RX RAM's headers, not the frame RAM
    input  logic        cam_own,
    input  logic [3:0]  cam_we,
    input  logic [$clog2(FRAME_BYTES / 4)-1:0] cam_addr,
    input  logic [7:0]  cam_px,
    input  logic        cam_frame_tgl,
    input  logic [15:0] cam_id,
    // the display (vga_overlay) reads port B, eth_clk: granted when nothing writes this cycle,
    // the word comes the cycle after the grant
    input  logic        disp_req,
    input  logic [$clog2(FRAME_BYTES / 4)-1:0] disp_addr,
    output logic        disp_gnt,
    output logic [31:0] disp_data
);
    localparam int FW = $clog2(FRAME_BYTES / 4);

    // ---- bus decode ---------------------------------------------------------------
    logic sel_frame, sel_regs, sel_rx, sel_tx;
    assign sel_frame = stb && adr[19:18] == 2'b00;
    assign sel_regs  = stb && adr[19:17] == 3'b100;
    assign sel_rx    = stb && adr[19:17] == 3'b101;
    assign sel_tx    = stb && adr[19:17] == 3'b110;

    logic [31:0] frame_q, rx_q, tx_q, reg_q;
    logic        sel_frame_q, sel_rx_q, sel_tx_q;
    logic        ram_rd, ram_rd_q, ram_ack;     // a RAM read: data out of the RAM, then ram_r
    assign ram_rd = (sel_frame || sel_rx || sel_tx) && !we;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin ack <= 1'b0; ram_rd_q <= 1'b0; ram_ack <= 1'b0; end
        else begin
            ack      <= (stb && !ram_rd) || ram_rd_q;
            ram_rd_q <= ram_rd;
            ram_ack  <= ram_rd_q;
        end
    end
    always_ff @(posedge clk) begin
        sel_frame_q <= sel_frame;
        sel_rx_q    <= sel_rx;
        sel_tx_q    <= sel_tx;
    end
    logic [31:0] ram_q, ram_r;
    assign ram_q = sel_frame_q ? frame_q : sel_rx_q ? rx_q : tx_q;
    always_ff @(posedge clk) begin
        ram_r      <= (sel_frame_q || sel_rx_q || sel_tx_q) ? ram_q : ram_r;
    end
    assign dat_r = ram_ack ? ram_r : reg_q;

    // ---- memories: port A on the bus clock, port B on eth_clk ---------------------------
    logic [3:0]  fr_we, rx_we;
    logic [FW-1:0] fr_addr;
    logic [8:0]  rx_addr, tx_addr;
    logic [7:0]  rx_byte, px_byte;
    logic [31:0] tx_word;
    // port B's writer: the camera when it owns the frame RAM, else received video packets
    logic          own_v;                  // cam_own, registered on eth_clk
    logic [3:0]    w_we;
    logic [FW-1:0] w_addr;
    logic [7:0]    w_px;
    always_ff @(posedge eth_clk or negedge rst_n)
        if (!rst_n) own_v <= 1'b0;
        else        own_v <= cam_own;
    assign w_we   = own_v ? cam_we   : fr_we;
    assign w_addr = own_v ? cam_addr : fr_addr;
    assign w_px   = own_v ? cam_px   : px_byte;

    tdp_ram2 #(.DEPTH(FRAME_BYTES / 4), .INIT(INIT)) u_frame (
        .a_clk (clk), .a_en (sel_frame), .a_we (we ? sel : 4'd0), .a_addr (adr[FW+1:2]),
        .a_wdata (dat_w), .a_rdata (frame_q),
        .b_clk (eth_clk), .b_en (|w_we || disp_req), .b_we (w_we), .b_addr (|w_we ? w_addr : disp_addr),
        .b_wdata ({4{w_px}}), .b_rdata (disp_data)
    );
    assign disp_gnt = disp_req && !(|w_we);
    tdp_ram2 #(.DEPTH(512)) u_rx (
        .a_clk (clk), .a_en (sel_rx), .a_we (4'd0), .a_addr (adr[10:2]),
        .a_wdata (32'd0), .a_rdata (rx_q),
        .b_clk (eth_clk), .b_en (|rx_we), .b_we (rx_we), .b_addr (rx_addr),
        .b_wdata ({4{rx_byte}}), .b_rdata ()
    );
    tdp_ram2 #(.DEPTH(512)) u_tx (
        .a_clk (clk), .a_en (sel_tx), .a_we (we ? sel : 4'd0), .a_addr (adr[10:2]),
        .a_wdata (dat_w), .a_rdata (tx_q),
        .b_clk (eth_clk), .b_en (1'b1), .b_we (4'd0), .b_addr (tx_addr),
        .b_wdata (32'd0), .b_rdata (tx_word)
    );

    // ---- receiver --------------------------------------------------------------------
    logic        rx_valid_st;           // bus side, held while firmware owns the RX RAM
    logic        frame_tgl, other_tgl, good_tgl, bad_tgl;
    logic [15:0] id_e;
    logic [11:0] len_e;
    logic [95:0] src_e;
    eth_rx #(.FW(FW), .FRAME_BYTES(FRAME_BYTES)) u_rx_mac (
        .clk (eth_clk), .rst_n (rst_n),
        .crs_dv (rmii_crs_dv), .rxd (rmii_rxd),
        .hold (rx_valid_st),
        .fr_we (fr_we), .fr_addr (fr_addr), .rx_we (rx_we), .rx_addr (rx_addr), .data (rx_byte),
        .px (px_byte),
        .frame_tgl (frame_tgl), .other_tgl (other_tgl), .good_tgl (good_tgl), .bad_tgl (bad_tgl),
        .id (id_e), .len (len_e), .src (src_e)
    );

    // ---- transmitter ---------------------------------------------------------------
    logic        tx_tgl, tx_done_tgl;
    logic [10:0] tx_len;
    eth_tx u_tx_mac (
        .clk (eth_clk), .rst_n (rst_n),
        .start_tgl (tx_tgl), .len (tx_len), .done_tgl (tx_done_tgl),
        .addr (tx_addr), .word (tx_word),
        .tx_en (rmii_tx_en), .txd (rmii_txd)
    );

    // ---- registers ----------------------------------------------------------------------
    logic        cam_tgl_q;
    logic        frame_st, frame_tgl_q, other_tgl_q, good_tgl_q, bad_tgl_q, tx_busy, tx_done_q;
    logic [15:0] id_st, good_cnt, bad_cnt;
    logic [11:0] len_st;
    logic [95:0] src_st;
    logic [4:0]  phy;
    assign mdc       = phy[0];
    assign mdio_o    = phy[1];
    assign mdio_oe   = phy[2];
    assign phy_rst_n = phy[4];
    logic wr_regs;
    assign wr_regs = sel_regs && we;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            frame_st <= 1'b0; rx_valid_st <= 1'b0; tx_busy <= 1'b0;
            frame_tgl_q <= 1'b0; cam_tgl_q <= 1'b0; other_tgl_q <= 1'b0; good_tgl_q <= 1'b0; bad_tgl_q <= 1'b0;
            tx_tgl <= 1'b0; tx_done_q <= 1'b0; tx_len <= '0;
            id_st <= '0; len_st <= '0; src_st <= '0; good_cnt <= '0; bad_cnt <= '0; phy <= '0;
        end else begin
            frame_tgl_q <= frame_tgl;
            cam_tgl_q   <= cam_frame_tgl;
            other_tgl_q <= other_tgl;
            good_tgl_q  <= good_tgl;
            bad_tgl_q   <= bad_tgl;
            tx_done_q   <= tx_done_tgl;
            if (wr_regs && adr[7:2] == 6'h00) begin
                if (dat_w[0]) frame_st    <= 1'b0;
                if (dat_w[1]) rx_valid_st <= 1'b0;
            end
            // set wins over a clear in the same cycle: a frame that just arrived isn't lost
            if (frame_tgl != frame_tgl_q && !cam_own) begin frame_st <= 1'b1; id_st <= id_e; src_st <= src_e; end
            if (cam_frame_tgl != cam_tgl_q && cam_own) begin frame_st <= 1'b1; id_st <= cam_id; end
            if (other_tgl != other_tgl_q) begin rx_valid_st <= 1'b1; len_st <= len_e; end
            if (good_tgl != good_tgl_q) good_cnt <= good_cnt + 16'd1;
            if (bad_tgl != bad_tgl_q)   bad_cnt  <= bad_cnt + 16'd1;
            if (wr_regs && adr[7:2] == 6'h03 && !tx_busy) begin
                tx_len  <= dat_w[10:0];
                tx_tgl  <= !tx_tgl;
                tx_busy <= 1'b1;
            end
            if (tx_done_tgl != tx_done_q) tx_busy <= 1'b0;
            if (wr_regs && adr[7:2] == 6'h04) phy <= dat_w[4:0];
        end
    end
    always_ff @(posedge clk) begin
        if (stb && !we) begin
            if (!sel_regs) reg_q <= 32'd0;            // the holes between the windows read 0
            else case (adr[7:2])
                6'h00:   reg_q <= {29'd0, tx_busy, rx_valid_st, frame_st};
                6'h01:   reg_q <= {16'd0, id_st};
                6'h02:   reg_q <= {20'd0, len_st};
                6'h03:   reg_q <= {21'd0, tx_len};
                6'h04:   reg_q <= {27'd0, phy[4], mdio_i, phy[2:0]};
                6'h05:   reg_q <= {bad_cnt, good_cnt};
                6'h06:   reg_q <= src_st[31:0];
                6'h07:   reg_q <= src_st[63:32];
                6'h08:   reg_q <= src_st[95:64];
                default: reg_q <= 32'd0;
            endcase
        end
    end
endmodule


// RMII receive: frame the dibits, check the FCS, route the bytes.
module eth_rx #(
    parameter int FW = 14,
    parameter int FRAME_BYTES = 57600
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          crs_dv,
    input  logic [1:0]    rxd,
    input  logic          hold,            // RX RAM is taken
    output logic [3:0]    fr_we,
    output logic [FW-1:0] fr_addr,
    output logic [3:0]    rx_we,
    output logic [8:0]    rx_addr,
    output logic [7:0]    data,            // RX RAM byte
    output logic [7:0]    px,              // frame RAM byte (fr_we)
    output logic          frame_tgl,       // a frame completed
    output logic          other_tgl,       // a good non-video frame is in the RX RAM
    output logic          good_tgl,
    output logic          bad_tgl,
    output logic [15:0]   id,
    output logic [11:0]   len,
    output logic [95:0]   src              // sender MAC, port, IP of the packet that completed it
);
    localparam int HDR = 50;               // 14 Ethernet + 20 IP + 8 UDP + 8 ours

    // the pads' flops: these samples are the only timing the PHY cares about
    (* IOB = "TRUE" *) logic dv_i;
    (* IOB = "TRUE" *) logic [1:0] rxd_i;
    always_ff @(posedge clk) begin
        dv_i  <= crs_dv;
        rxd_i <= rxd;
    end

    typedef enum logic [1:0] {IDLE, PRE, DATA, DRAIN} st_t;
    st_t         st;
    logic        dv_q;                     // RMII toggles CRS_DV near the end: only two lows end it
    logic [1:0]  dibit;
    logic [7:0]  sh;
    logic [11:0] n;                        // bytes so far
    logic        byte_v;                   // sh holds a new byte this cycle
    logic [31:0] crc;
    logic        video, hold_q;
    logic [15:0] cur_id, pkt_id;
    localparam int CW = $clog2(FRAME_BYTES + 2);
    logic [31:0] off;                      // frame offset of dly[3]; saturates, never wraps to 0
    logic [7:0]  dly [4];                  // the last 4 bytes: one isn't payload until 4 more follow
    logic [15:0] ulen;                     // UDP length: header (8) + ours (8) + pixels
    logic [15:0] pidx;                     // payload bytes so far
    logic        pay, pix;                 // dly[3] is a payload byte / a pixel to write
    logic [CW-1:0] cnt;                    // pixels of cur_id so far, FRAME_BYTES + 1 once it overshot
    logic [CW-1:0] pcnt;                   // pixels written by this packet
    logic [CW:0]   sum;
    logic        have_id;                  // cur_id/cnt hold a frame in progress
    logic [95:0] hdr;                      // this packet's sender MAC, UDP port, IP

    function automatic logic [31:0] crc8(logic [31:0] c, logic [7:0] d);
        for (int i = 0; i < 8; i++) c = (c[0] ^ d[i]) ? (c >> 1) ^ 32'hEDB88320 : c >> 1;
        return c;
    endfunction

    assign data = sh;
    assign px   = dly[3];

    // routing: a non-video frame's bytes (and a video packet's headers) go to the RX RAM as they
    // arrive. Pixels go to the frame RAM 4 bytes late, through dly, so the FCS never does: byte
    // n - 4 is payload once byte n is here.
    assign pay = byte_v && video && n >= 12'(HDR + 4);
    assign pix = pay && {1'b0, pidx} + 17'd16 < {1'b0, ulen} && off < 32'(FRAME_BYTES);
    always_comb begin
        rx_we = 4'd0;
        rx_addr = n[10:2];
        fr_addr = off[FW+1:2];
        fr_we = pix ? 4'd1 << off[1:0] : 4'd0;
        if (byte_v && !(video && n >= 12'(HDR)) && !hold_q && n < 12'd2048) rx_we = 4'd1 << n[1:0];
    end
    assign sum = (have_id && pkt_id == cur_id ? {1'b0, cnt} : '0) + {1'b0, pcnt};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; byte_v <= 1'b0; frame_tgl <= 1'b0; other_tgl <= 1'b0;
            good_tgl <= 1'b0; bad_tgl <= 1'b0; dv_q <= 1'b0; cnt <= '0; cur_id <= '0;
            id <= '0; len <= '0; n <= '0; video <= 1'b0; hold_q <= 1'b0; have_id <= 1'b0;
            src <= '0;
        end else begin
            dv_q   <= dv_i;
            byte_v <= 1'b0;
            if (byte_v) begin                  // consume the byte, whatever state we're in now
                if (n != 12'hFFF) n <= n + 12'd1;   // saturate: a runaway frame can't wrap into the RX RAM
                if (n >= 12'd6  && n < 12'd12) hdr[8*(n - 12'd6)  +: 8] <= sh;   // source MAC
                if (n >= 12'd34 && n < 12'd36) hdr[8*(n - 12'd28) +: 8] <= sh;   // source port
                if (n >= 12'd26 && n < 12'd30) hdr[8*(n - 12'd18) +: 8] <= sh;   // source IP
                dly[0] <= sh; dly[1] <= dly[0]; dly[2] <= dly[1]; dly[3] <= dly[2];
                if (n == 12'd12) video <= sh == 8'h08;
                if (n == 12'd13 && sh != 8'h00) video <= 1'b0;
                if (n == 12'd14 && sh != 8'h45) video <= 1'b0;     // IPv4, no options
                if (n == 12'd20 && sh[5:0] != 6'd0) video <= 1'b0; // MF or a fragment offset
                if (n == 12'd21 && sh != 8'h00) video <= 1'b0;
                if (n == 12'd23 && sh != 8'd17) video <= 1'b0;
                if (n == 12'd36 && sh != 8'h13) video <= 1'b0;     // port 5005 = 0x138D
                if (n == 12'd37 && sh != 8'h8D) video <= 1'b0;
                if (n == 12'd38) ulen[15:8] <= sh;
                if (n == 12'd39) ulen[7:0]  <= sh;
                if (n == 12'd42 && sh != "V")  video <= 1'b0;
                if (n == 12'd43 && sh != "F")  video <= 1'b0;
                if (n == 12'd44) pkt_id[7:0]  <= sh;
                if (n == 12'd45) pkt_id[15:8] <= sh;
                if (n >= 12'd46 && n < 12'd50) off <= {sh, off[31:8]};
                if (pay) begin
                    if (off != 32'hFFFFFFFF) off <= off + 32'd1;
                    if (pidx != 16'hFFFF) pidx <= pidx + 16'd1;
                end
                if (pix) pcnt <= pcnt + 1'b1;
                crc <= crc8(crc, sh);
            end
            case (st)
                IDLE: if (dv_i) begin
                    st <= PRE;
                    hold_q <= hold;
                end
                PRE: begin
                    if (!dv_i) st <= IDLE;
                    else if (rxd_i == 2'b11) begin     // SFD's last dibit
                        st <= DATA;
                        dibit <= 2'd0;
                        n <= '0;
                        video <= 1'b0;
                        crc <= 32'hFFFFFFFF;
                        pidx <= '0;
                        pcnt <= '0;
                    end
                end
                DATA: begin
                    if (!dv_i && !dv_q) begin
                        st <= DRAIN;
                    end else begin
                        sh <= {rxd_i, sh[7:2]};
                        dibit <= dibit + 2'd1;
                        byte_v <= dibit == 2'd3;
                    end
                end
                DRAIN: begin                           // the last byte has been consumed
                    st <= IDLE;
                    if (crc == 32'hDEBB20E3) begin
                        good_tgl <= !good_tgl;
                        if (video && n >= 12'(HDR + 4) && ulen >= 16'd16 &&
                            {1'b0, pidx} + 17'd16 >= {1'b0, ulen}) begin
                            // the whole datagram arrived (a short or truncated one counts nothing,
                            // like a bad FCS). Another id starts a new frame. A completed frame closes its id, so
                            // the same id again is a new frame too. Past FRAME_BYTES (overlapping
                            // packets) cnt sticks at FRAME_BYTES + 1 until the next id.
                            cur_id  <= pkt_id;
                            have_id <= sum != (CW+1)'(FRAME_BYTES);
                            cnt     <= sum > (CW+1)'(FRAME_BYTES) ? CW'(FRAME_BYTES + 1) : CW'(sum);
                            if (sum == (CW+1)'(FRAME_BYTES)) begin
                                frame_tgl <= !frame_tgl;
                                id <= pkt_id;
                                src <= hdr;
                            end
                        end else if (!video && !hold_q) begin
                            other_tgl <= !other_tgl;
                            len <= n;
                        end
                    end else begin
                        bad_tgl <= !bad_tgl;
                    end
                end
            endcase
        end
    end
endmodule


// RMII transmit: preamble, frame from TX RAM, padding to 60 bytes, FCS, 12 bytes of gap.
module eth_tx (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start_tgl,
    input  logic [10:0] len,
    output logic        done_tgl,
    output logic [8:0]  addr,
    input  logic [31:0] word,
    output logic        tx_en,
    output logic [1:0]  txd
);
    typedef enum logic [2:0] {IDLE, FETCH, PRE, BODY, FCS, GAP} st_t;
    st_t         st;
    logic        start_q;
    logic [10:0] n;                        // byte index in the current section
    logic [1:0]  d;                        // dibit index
    logic [31:0] crc;

    function automatic logic [31:0] crc8(logic [31:0] c, logic [7:0] b);
        for (int i = 0; i < 8; i++) c = (c[0] ^ b[i]) ? (c >> 1) ^ 32'hEDB88320 : c >> 1;
        return c;
    endfunction

    logic [10:0] total;
    assign total = (len < 11'd60) ? 11'd60 : len;
    logic [7:0]  ram_b;
    assign ram_b = word[8*n[1:0] +: 8];
    assign addr  = (st != BODY) ? 9'd0 : (d == 2'd3) ? 9'((n + 11'd1) >> 2) : 9'(n >> 2);

    (* IOB = "TRUE" *) logic en_o;
    (* IOB = "TRUE" *) logic [1:0] txd_o;
    assign tx_en = en_o;
    assign txd   = txd_o;

    logic [7:0] body_b;
    assign body_b = (n < len) ? ram_b : 8'd0;   // past len: padding

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; start_q <= 1'b0; done_tgl <= 1'b0; en_o <= 1'b0; txd_o <= 2'd0;
            n <= '0; d <= '0;
        end else begin
            case (st)
                IDLE: begin
                    en_o <= 1'b0; txd_o <= 2'd0;
                    if (start_tgl != start_q) begin
                        start_q <= start_tgl;
                        n <= '0; d <= '0;
                        crc <= 32'hFFFFFFFF;
                        st <= FETCH;
                    end
                end
                FETCH: st <= PRE;              // one read of word 0 so BODY starts with it
                PRE: begin
                    en_o <= 1'b1;
                    txd_o <= (n == 11'd7 && d == 2'd3) ? 2'b11 : 2'b01;
                    d <= d + 2'd1;
                    if (d == 2'd3) begin
                        if (n == 11'd7) begin n <= '0; st <= BODY; end
                        else n <= n + 11'd1;
                    end
                end
                BODY: begin
                    txd_o <= body_b[2*d +: 2];
                    d <= d + 2'd1;
                    if (d == 2'd3) begin
                        crc <= crc8(crc, body_b);
                        if (n == total - 11'd1) begin n <= '0; st <= FCS; end
                        else n <= n + 11'd1;
                    end
                end
                FCS: begin
                    txd_o <= ~crc[2*(4*n[1:0] + d) +: 2];
                    d <= d + 2'd1;
                    if (d == 2'd3) begin
                        if (n == 11'd3) begin n <= '0; st <= GAP; end
                        else n <= n + 11'd1;
                    end
                end
                GAP: begin
                    en_o <= 1'b0; txd_o <= 2'd0;
                    d <= d + 2'd1;
                    if (d == 2'd3) begin
                        if (n == 11'd11) begin
                            done_tgl <= !done_tgl;
                            st <= IDLE;
                        end else n <= n + 11'd1;
                    end
                end
                default: st <= IDLE;
            endcase
        end
    end
endmodule


// Two clocks version of tdp_ram, 32 bits with byte enables.
module tdp_ram2 #(
    parameter int DEPTH = 512,
    parameter     INIT  = "",
    localparam int AW   = $clog2(DEPTH)
)(
    input  logic          a_clk,
    input  logic          a_en,
    input  logic [3:0]    a_we,
    input  logic [AW-1:0] a_addr,
    input  logic [31:0]   a_wdata,
    output logic [31:0]   a_rdata,
    input  logic          b_clk,
    input  logic          b_en,
    input  logic [3:0]    b_we,
    input  logic [AW-1:0] b_addr,
    input  logic [31:0]   b_wdata,
    output logic [31:0]   b_rdata
);
    (* ram_style = "block" *) logic [31:0] mem [DEPTH];
    initial if (INIT != "") $readmemh(INIT, mem);
    // verilator lint_off MULTIDRIVEN
    always @(posedge a_clk) begin
        if (a_en) begin
            for (int i = 0; i < 4; i++)
                if (a_we[i]) mem[a_addr][8*i +: 8] <= a_wdata[8*i +: 8];
            a_rdata <= mem[a_addr];
        end
    end
    always @(posedge b_clk) begin
        if (b_en) begin
            for (int i = 0; i < 4; i++)
                if (b_we[i]) mem[b_addr][8*i +: 8] <= b_wdata[8*i +: 8];
            b_rdata <= mem[b_addr];
        end
    end
    // verilator lint_on MULTIDRIVEN
endmodule
