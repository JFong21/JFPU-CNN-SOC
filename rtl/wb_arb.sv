// Wishbone arbiter: several masters (the harts' MMIO ports, HARTS > 1, guide 42) onto one
// slave side. One access at a time: a master's strobe is taken when nothing is in flight (or the
// access in flight is acked this very cycle), round-robin among the masters strobing; the others
// see wb_stall and hold their request (rv32i_dbus holds its pipeline). The ack goes to the
// master whose access it is; read data goes to all of them (each only looks at it with its ack).
module wb_arb #(
    parameter int N = 2
)(
    input  logic                 clk,
    input  logic                 rst_n,
    // masters
    input  logic [N-1:0]         m_cyc,
    input  logic [N-1:0]         m_stb,
    input  logic [N-1:0]         m_we,
    input  logic [N-1:0][31:0]   m_adr,
    input  logic [N-1:0][31:0]   m_dat_w,
    input  logic [N-1:0][3:0]    m_sel,
    output logic [N-1:0]         m_ack,
    output logic [N-1:0]         m_stall,
    // the slave side
    output logic                 s_cyc,
    output logic                 s_stb,
    output logic                 s_we,
    output logic [31:0]          s_adr,
    output logic [31:0]          s_dat_w,
    output logic [3:0]           s_sel,
    input  logic                 s_ack
);
    localparam int W = N > 1 ? $clog2(N) : 1;

    logic         busy, free;
    logic [W-1:0] own, rr, pick;
    logic [N-1:0] req;

    assign req  = m_cyc & m_stb;
    assign free = !busy || s_ack;

    always_comb begin
        pick = rr;
        for (int i = N; i >= 1; i--) begin
            int h;
            h = (int'(rr) + i) % N;
            if (req[h]) pick = W'(h);
        end
    end

    assign s_stb   = free && |req;
    assign s_cyc   = s_stb || busy;
    assign s_we    = m_we[pick];
    assign s_adr   = m_adr[pick];
    assign s_dat_w = m_dat_w[pick];
    assign s_sel   = m_sel[pick];

    always_comb
        for (int h = 0; h < N; h++) begin
            m_stall[h] = req[h] && !(s_stb && pick == W'(h));
            m_ack[h]   = s_ack && busy && own == W'(h);
        end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy <= 1'b0;
            own  <= '0;
            rr   <= '0;
        end else if (s_stb) begin
            busy <= 1'b1;
            own  <= pick;
            rr   <= pick;
        end else if (s_ack) begin
            busy <= 1'b0;
        end
    end
endmodule
