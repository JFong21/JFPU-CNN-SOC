// Two apps on one stack: received datagrams go to app A when their destination port is one of
// A's (A_PORT0..2), else to app B; datagrams to send are taken from one app at a time.
//
// Receive: a datagram's tuser is steady from its first beat to its last, so the choice is
// made from m_tuser.dport on every beat and never changes inside a datagram.
// Send: the stack wants s_* steady once s_tvalid is up (net_engine.sv, "The app contract").
// So the mux picks an app the first clock one of them is valid (A first), keeps it until that
// datagram's last beat is taken, and shows the stack only that app's signals. The other app
// waits with its own s_tvalid up, which is allowed: its s_tready just stays low.
// The stack never delivers while s_tvalid is up; with a waiting app behind the mux that still
// holds, because the mux shows the stack s_tvalid as soon as either app has one.
module net_app_mux #(
    parameter logic [15:0] A_PORT0 = 16'd319,
    parameter logic [15:0] A_PORT1 = 16'd320,
    parameter logic [15:0] A_PORT2 = 16'd1588
)(
    input  logic                    clk,
    input  logic                    rst_n,
    // the stack
    input  logic                    m_tvalid,
    output logic                    m_tready,
    input  logic [7:0]              m_tdata,
    input  logic                    m_tlast,
    /* verilator lint_off UNUSEDSIGNAL */
    input  net_pkg::udp_rx_meta_t   m_tuser,     // only dport matters here
    /* verilator lint_on UNUSEDSIGNAL */
    output logic                    s_tvalid,
    input  logic                    s_tready,
    output logic [7:0]              s_tdata,
    output logic                    s_tlast,
    output net_pkg::udp_tx_meta_t   s_tuser,
    output logic                    s_tsreq,
    // app A (the stamps go to it alone)
    output logic                    a_m_tvalid,
    input  logic                    a_m_tready,
    input  logic                    a_s_tvalid,
    output logic                    a_s_tready,
    input  logic [7:0]              a_s_tdata,
    input  logic                    a_s_tlast,
    input  net_pkg::udp_tx_meta_t   a_s_tuser,
    input  logic                    a_s_tsreq,
    // app B
    output logic                    b_m_tvalid,
    input  logic                    b_m_tready,
    input  logic                    b_s_tvalid,
    output logic                    b_s_tready,
    input  logic [7:0]              b_s_tdata,
    input  logic                    b_s_tlast,
    input  net_pkg::udp_tx_meta_t   b_s_tuser
);
    // ---- receive ----------------------------------------------------------------------------
    logic to_a;
    assign to_a       = m_tuser.dport == A_PORT0 || m_tuser.dport == A_PORT1 ||
                        m_tuser.dport == A_PORT2;
    assign a_m_tvalid = m_tvalid && to_a;
    assign b_m_tvalid = m_tvalid && !to_a;
    assign m_tready   = to_a ? a_m_tready : b_m_tready;
    // m_tdata, m_tlast, m_tuser go to both apps unchanged (wired outside)
    /* verilator lint_off UNUSEDSIGNAL */
    logic unused;
    assign unused = ^{m_tdata, m_tlast};
    /* verilator lint_on UNUSEDSIGNAL */

    // ---- send -----------------------------------------------------------------------------------
    logic own, own_b;                    // a datagram is being passed on / from app B
    logic sel_b;                         // the app shown to the stack now
    assign sel_b = own ? own_b : !a_s_tvalid;
    assign s_tvalid   = sel_b ? b_s_tvalid : a_s_tvalid;
    assign s_tdata    = sel_b ? b_s_tdata  : a_s_tdata;
    assign s_tlast    = sel_b ? b_s_tlast  : a_s_tlast;
    assign s_tuser    = sel_b ? b_s_tuser  : a_s_tuser;
    assign s_tsreq    = !sel_b && a_s_tsreq;
    assign a_s_tready = !sel_b && s_tready;
    assign b_s_tready = sel_b && s_tready;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            own <= 1'b0; own_b <= 1'b0;
        end else if (s_tvalid && s_tready && s_tlast) begin
            own <= 1'b0;
        end else if (s_tvalid) begin
            own   <= 1'b1;
            own_b <= sel_b;
        end
    end
endmodule
