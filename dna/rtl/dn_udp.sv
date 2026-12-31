// The engine's network side, on the Ethernet's 50 MHz clock (eclk), and the two clock crossings
// to the engine's 100 MHz (aclk): datagrams to PORT go into a FIFO for dn_cmd, prefixed with the
// sender's IP and port; dn_tx's answers come back through another FIFO, prefixed with their
// destination, and go to the stack once a whole datagram is in (done_t toggles after each).
// Both FIFOs are rtl/ddr/async_fifo.sv (Gray pointers, two-flop synchronizers).
//
// Receive: while the FIFO is full m_tready is low and the stack holds the datagram (n_wait counts
// those clocks); with both of its buffers full it drops what comes next. Datagrams to other ports
// are taken and dropped. The counters the engine reports cross as Gray codes (they count by one).
module dn_udp #(
    parameter logic [15:0] PORT = 16'd28700
)(
    input  logic                  eclk,
    input  logic                  e_rst_n,
    input  logic                  aclk,
    input  logic                  a_rst_n,
    // the stack (eclk)
    input  logic                  m_tvalid,
    output logic                  m_tready,
    input  logic [7:0]            m_tdata,
    input  logic                  m_tlast,
    input  net_pkg::udp_rx_meta_t m_tuser,
    output logic                  s_tvalid,
    input  logic                  s_tready,
    output logic [7:0]            s_tdata,
    output logic                  s_tlast,
    output net_pkg::udp_tx_meta_t s_tuser,
    input  logic [15:0]           st_drop,       // the stack's rx_drop, rx_bad
    input  logic [15:0]           st_bad,
    // the engine (aclk)
    output logic                  r_valid,
    output logic [9:0]            r_data,
    input  logic                  r_pop,
    input  logic                  w_push,
    input  logic [8:0]            w_data,
    output logic                  w_full,
    input  logic                  done_t,
    output logic [31:0]           a_wait,        // receive wait clocks (eclk), in aclk
    output logic [31:0]           a_stack        // {drop, bad}, in aclk
);
    // ---- receive ----------------------------------------------------------------------------------
    typedef enum logic [1:0] {R_IDLE, R_PRE, R_PAY, R_SKIP} rst_t;
    rst_t        rs;
    logic [2:0]  pi;
    logic [47:0] pre;
    logic        rf_push, rf_full;
    logic [9:0]  rf_d;
    logic [31:0] n_wait;
    assign m_tready = (rs == R_PAY && !rf_full) || rs == R_SKIP || (rs == R_IDLE && m_tvalid && m_tuser.dport != PORT);
    always_comb begin
        rf_push = 1'b0; rf_d = '0;
        if (rs == R_PRE && !rf_full) begin
            rf_push = 1'b1; rf_d = {pi == 3'd0, 1'b0, pre[47:40]};
        end else if (rs == R_PAY && m_tvalid && !rf_full) begin
            rf_push = 1'b1; rf_d = {1'b0, m_tlast, m_tdata};
        end
    end
    always_ff @(posedge eclk or negedge e_rst_n) begin
        if (!e_rst_n) begin rs <= R_IDLE; pi <= '0; pre <= '0; n_wait <= '0; end
        else begin
            if (m_tvalid && !m_tready && rs == R_PAY) n_wait <= n_wait + 1'b1;
            case (rs)
                R_IDLE: if (m_tvalid) begin
                    if (m_tuser.dport == PORT) begin
                        rs <= R_PRE; pi <= '0; pre <= {m_tuser.sip, m_tuser.sport};
                    end else if (!m_tlast) rs <= R_SKIP;
                end
                R_PRE: if (!rf_full) begin
                    pre <= {pre[39:0], 8'd0}; pi <= pi + 1'b1;
                    if (pi == 3'd5) rs <= R_PAY;
                end
                R_PAY: if (m_tvalid && !rf_full && m_tlast) rs <= R_IDLE;
                default: if (m_tvalid && m_tlast) rs <= R_IDLE;     // R_SKIP
            endcase
        end
    end
    async_fifo #(.WIDTH (10), .DEPTH (64)) u_rxf (
        .w_clk (eclk), .w_rst_n (e_rst_n), .w_push (rf_push), .w_data (rf_d), .w_full (rf_full),
        .r_clk (aclk), .r_rst_n (a_rst_n), .r_pop, .r_data, .r_valid
    );

    // ---- transmit -------------------------------------------------------------------------------------
    logic       tf_valid, tf_pop;
    logic [8:0] tf_d;
    async_fifo #(.WIDTH (9), .DEPTH (2048)) u_txf (
        .w_clk (aclk), .w_rst_n (a_rst_n), .w_push, .w_data, .w_full,
        .r_clk (eclk), .r_rst_n (e_rst_n), .r_pop (tf_pop), .r_data (tf_d), .r_valid (tf_valid)
    );
    (* ASYNC_REG = "TRUE" *) logic dt1, dt2;
    logic       dt3;
    logic [3:0] ready;                     // whole datagrams in the FIFO, not yet started
    typedef enum logic [1:0] {T_IDLE, T_PRE, T_SEND} tst_t;
    tst_t       ts;
    logic [2:0] ti;
    logic [47:0] tpre;
    assign s_tvalid = ts == T_SEND && tf_valid;
    assign s_tdata  = tf_d[7:0];
    assign s_tlast  = tf_d[8];
    assign s_tuser  = '{tpre[47:16], tpre[15:0], PORT};
    assign tf_pop   = (ts == T_PRE && tf_valid) || (s_tvalid && s_tready);
    always_ff @(posedge eclk or negedge e_rst_n) begin
        if (!e_rst_n) begin dt1 <= 1'b0; dt2 <= 1'b0; dt3 <= 1'b0; ready <= '0; ts <= T_IDLE; ti <= '0; tpre <= '0; end
        else begin
            dt1 <= done_t; dt2 <= dt1; dt3 <= dt2;
            ready <= ready + 4'(dt2 != dt3) - 4'(ts == T_IDLE && ready != '0);
            case (ts)
                T_IDLE: if (ready != '0) begin ts <= T_PRE; ti <= '0; end
                T_PRE: if (tf_valid) begin
                    tpre <= {tpre[39:0], tf_d[7:0]}; ti <= ti + 1'b1;
                    if (ti == 3'd5) ts <= T_SEND;
                end
                default: if (s_tvalid && s_tready && s_tlast) ts <= T_IDLE;
            endcase
        end
    end

    // ---- counters to aclk -------------------------------------------------------------------------------
    dn_gsync #(.W (32)) u_gw (.wclk (eclk), .w_rst_n (e_rst_n), .wv (n_wait), .rclk (aclk), .r_rst_n (a_rst_n), .rv (a_wait));
    dn_gsync #(.W (16)) u_gd (.wclk (eclk), .w_rst_n (e_rst_n), .wv (st_drop), .rclk (aclk), .r_rst_n (a_rst_n), .rv (a_stack[31:16]));
    dn_gsync #(.W (16)) u_gb (.wclk (eclk), .w_rst_n (e_rst_n), .wv (st_bad), .rclk (aclk), .r_rst_n (a_rst_n), .rv (a_stack[15:0]));
endmodule

// A counter that moves by one at a time, into another clock: Gray-coded in its own clock, two
// flops in the other, back to binary.
module dn_gsync #(
    parameter int W = 32
)(
    input  logic         wclk,
    input  logic         w_rst_n,
    input  logic [W-1:0] wv,
    input  logic         rclk,
    input  logic         r_rst_n,
    output logic [W-1:0] rv
);
    logic [W-1:0] g;
    (* ASYNC_REG = "TRUE" *) logic [W-1:0] g1, g2;
    always_ff @(posedge wclk or negedge w_rst_n)
        if (!w_rst_n) g <= '0;
        else          g <= wv ^ (wv >> 1);
    always_ff @(posedge rclk or negedge r_rst_n) begin
        if (!r_rst_n) begin g1 <= '0; g2 <= '0; rv <= '0; end
        else begin
            g1 <= g; g2 <= g1;
            for (int i = W - 1; i >= 0; i--) rv[i] <= (i == W - 1) ? g2[i] : (rv_n(g2, i));
        end
    end
    function automatic logic rv_n(input logic [W-1:0] gg, input int i);
        logic x;
        x = 1'b0;
        for (int k = W - 1; k >= i; k--) x ^= gg[k];
        return x;
    endfunction
endmodule
