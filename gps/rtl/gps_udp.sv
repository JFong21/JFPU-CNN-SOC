// UDP sample input: datagrams to port PORT carry the recording to the receiver.
//
//   payload = sequence number (32 bits, big-endian) + sample bytes (two samples each,
//             low nibble first, gps/README.md "Sample format"); host/gps_stream.py sends
//             1024 sample bytes (1 ms) per datagram
//
// The bytes go through a dual-clock FIFO from the PHY's 50 MHz clock to the receiver's. A
// datagram lost on the way (the sequence number jumps by 2..65) is replaced by as many bytes of
// filler (0x00: every sample +1+j, which no satellite's code correlates with), so the samples
// after it are still on time and the tracking loops ride through it; a jump of more than 64 or one
// backwards is counted as an error and the stream just carries on. Runs on eth_clk.
module gps_udp #(
    parameter logic [15:0] PORT = 16'd1575
)(
    input  logic                  clk,          // eth_clk
    input  logic                  rst_n,
    input  logic                  m_tvalid,
    output logic                  m_tready,
    input  logic [7:0]            m_tdata,
    input  logic                  m_tlast,
    input  net_pkg::udp_rx_meta_t m_tuser,
    // to the FIFO
    output logic                  w_push,
    output logic [7:0]            w_data,
    input  logic                  w_full,
    // statistics (binary, in this clock domain)
    output logic [15:0]           pkts,
    output logic [15:0]           lost,
    output logic [15:0]           errs
);
    logic [2:0]  hdr;            // header bytes still to come in this datagram (4 at its start)
    logic [31:0] seq, expect_seq;
    logic        have;           // expect_seq is valid
    logic [6:0]  fill_n;         // filler datagrams still to push (the current one included)
    logic [10:0] fill_b;         // bytes left in the current filler datagram
    logic [10:0] fill_len;       // bytes in each filler datagram (the size of the one after the gap)
    logic        fill;
    logic        mine;

    assign mine = (m_tuser.dport == PORT);
    assign fill = (fill_n != 0);

    // the datagram's 4th header byte completes the sequence number: decide on gaps there
    logic        hdr_last;
    logic [31:0] seq_n, gap;
    assign hdr_last = m_tvalid && mine && hdr == 3'd1 && !fill;
    assign seq_n    = {seq[23:0], m_tdata};
    assign gap      = seq_n - expect_seq;

    always_comb begin
        m_tready = 1'b0;
        w_push   = 1'b0;
        w_data   = 8'h00;
        if (fill) begin
            w_push = !w_full;
        end else if (m_tvalid) begin
            if (!mine || hdr != 3'd0) m_tready = 1'b1;            // header, or not ours: drop
            else begin
                m_tready = !w_full;
                w_push   = !w_full;
                w_data   = m_tdata;
            end
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hdr <= 3'd4; seq <= '0; expect_seq <= '0; have <= 1'b0;
            fill_n <= '0; fill_b <= '0; fill_len <= '0;
            pkts <= '0; lost <= '0; errs <= '0;
        end else begin
            // a filler datagram counts as lost when its last byte goes in: +1 at a time, so
            // gps_unit can carry the count across clocks in Gray code
            if (fill && !w_full) begin
                if (fill_b == 11'd1) begin
                    lost   <= lost + 16'd1;
                    fill_n <= fill_n - 7'd1;
                    fill_b <= fill_len;
                end else
                    fill_b <= fill_b - 11'd1;
            end
            if (!fill && m_tvalid && m_tready) begin
                if (mine && hdr != 3'd0) begin
                    seq <= seq_n;
                    hdr <= hdr - 3'd1;
                    if (hdr_last) begin
                        pkts <= pkts + 16'd1;
                        if (have && gap != 0) begin
                            if (gap <= 32'd64 && m_tuser.len > 11'd4) begin
                                // gap datagrams lost: fill for them (their size = this one's)
                                fill_n   <= 7'(gap);
                                fill_len <= m_tuser.len - 11'd4;
                                fill_b   <= m_tuser.len - 11'd4;
                            end else
                                errs <= errs + 16'd1;
                        end
                        expect_seq <= seq_n + 32'd1;
                        have <= 1'b1;
                    end
                end
                if (m_tlast) hdr <= 3'd4;
            end
        end
    end
endmodule
