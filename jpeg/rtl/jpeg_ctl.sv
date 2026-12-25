// The JPEG streamer's control port: who gets the video, and the settings, from small UDP
// datagrams to the board's port CTL_PORT (5004). Takes every datagram the stack delivers
// (m_tready is always high); only those to CTL_PORT that begin with 'J' do anything:
//   'J' 'S' port_hi port_lo q src   subscribe: stream to the sender's IP, to UDP port `port`
//                                  (0: the sender's own port); q 1..99 sets the quality, src
//                                  1 = test picture 640x480, 2 = test picture 320x240,
//                                  3 = camera 320x240 (any other value of either: no change)
//   'J' 'X'                        stop
// A subscription lasts TIMEOUT clocks (10 s) unless renewed (jpeg/host/jpeg_view.py renews it
// every 2 s), so a viewer that goes away stops the stream. With bcast high (SW15) the video
// goes to 255.255.255.255:5004 whether anyone subscribed or not.
module jpeg_ctl #(
    parameter logic [15:0] CTL_PORT = 16'd5004,
    parameter int          TIMEOUT  = 500_000_000
)(
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    m_tvalid,
    output logic                    m_tready,
    input  logic [7:0]              m_tdata,
    input  logic                    m_tlast,
    /* verilator lint_off UNUSEDSIGNAL */
    input  net_pkg::udp_rx_meta_t   m_tuser,     // (not its length)
    /* verilator lint_on UNUSEDSIGNAL */
    input  logic                    bcast,
    output logic                    en,
    output logic [31:0]             dip,
    output logic [15:0]             dport,
    output logic [6:0]              q,           // quality, 50 after reset
    output logic [1:0]              src,         // 0 none yet (the switches decide), 1..3 as above
    output logic [15:0]             n_cmds       // commands taken
);
    localparam int TB = $clog2(TIMEOUT + 1);
    logic [2:0]  pos;                            // byte of the datagram (saturates at 7)
    logic        ok;                             // to CTL_PORT and 'J' so far
    logic [7:0]  cmd, p_hi, p_lo, q_b, s_b;
    logic        sub;
    logic [TB-1:0] tmr;
    logic [31:0] sub_ip;
    logic [15:0] sub_port;
    assign m_tready = 1'b1;

    logic        endd;                           // the datagram's last byte, with its fields
    logic [7:0]  b0, b1, b2, b3, b4, b5;
    always_comb begin
        // the fields as they stand with this byte included
        b0 = '0; b1 = cmd; b2 = p_hi; b3 = p_lo; b4 = q_b; b5 = s_b;
        case (pos)
            3'd1: b1 = m_tdata;
            3'd2: b2 = m_tdata;
            3'd3: b3 = m_tdata;
            3'd4: b4 = m_tdata;
            3'd5: b5 = m_tdata;
            default: ;
        endcase
        endd = m_tvalid && m_tlast && pos != 0 && ok;
    end
    /* verilator lint_off UNUSEDSIGNAL */
    logic unused_b0;
    assign unused_b0 = ^b0;
    /* verilator lint_on UNUSEDSIGNAL */

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pos <= '0; ok <= 1'b0; cmd <= '0; p_hi <= '0; p_lo <= '0; q_b <= '0; s_b <= '0;
            sub <= 1'b0; tmr <= '0; sub_ip <= '0; sub_port <= '0; q <= 7'd50; src <= '0; n_cmds <= '0;
        end else begin
            if (sub) begin
                if (tmr == 0) sub <= 1'b0;
                else tmr <= tmr - 1'b1;
            end
            if (m_tvalid) begin
                pos <= m_tlast ? 3'd0 : (pos == 3'd7 ? pos : pos + 1'b1);
                if (pos == 0) ok <= m_tdata == "J" && m_tuser.dport == CTL_PORT;
                case (pos)
                    3'd1: cmd  <= m_tdata;
                    3'd2: p_hi <= m_tdata;
                    3'd3: p_lo <= m_tdata;
                    3'd4: q_b  <= m_tdata;
                    3'd5: s_b  <= m_tdata;
                    default: ;
                endcase
                if (endd) begin
                    if (b1 == "S" && pos >= 3'd5) begin
                        sub <= 1'b1; tmr <= TB'(TIMEOUT); sub_ip <= m_tuser.sip;
                        sub_port <= {b2, b3} == 16'd0 ? m_tuser.sport : {b2, b3};
                        if (b4 >= 8'd1 && b4 <= 8'd99) q <= b4[6:0];
                        if (b5 >= 8'd1 && b5 <= 8'd3)  src <= b5[1:0];
                        n_cmds <= n_cmds + 1'b1;
                    end else if (b1 == "X") begin
                        sub <= 1'b0;
                        n_cmds <= n_cmds + 1'b1;
                    end
                end
            end
        end
    end
    assign en    = bcast || sub;
    assign dip   = bcast ? 32'hFFFF_FFFF : sub_ip;
    assign dport = bcast ? CTL_PORT : sub_port;
endmodule
