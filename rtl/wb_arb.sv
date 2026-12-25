// Wishbone arbiter: several masters (the harts' MMIO ports, HARTS > 1, guide 42) onto one
// slave side. One access at a time; the others see wb_stall and hold their request (rv32i_dbus
// holds its pipeline). The ack goes to the master whose access it is; read data goes to all of
// them (each only looks at it with its ack).
//
// Who may go is a token (tok), a flop: the master holding it has its strobe taken as soon as
// nothing is in flight (or the access in flight is acked this very cycle); every other master is
// stalled. So a master's wb_stall never depends on what another master asks for this cycle. In
// rv32i_dbus wb_stall feeds the stall of the whole pipeline (mem_stall), and a picker that looked
// at every master's strobe would put one hart's request decode, behind its own cache and bus
// waits, in front of the other hart's every pipeline enable. The slave side's address mux is
// steered by the token too. The token moves on after each access it was used for (round-robin),
// and also when its holder isn't asking and another master is, which costs the waiting master
// one cycle when the bus was idle; MMIO is rare enough for that.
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
    logic [W-1:0] own, tok, nxt;
    logic [N-1:0] req;

    assign req  = m_cyc & m_stb;
    assign free = !busy || s_ack;

    assign s_stb   = free && req[tok];
    assign s_cyc   = s_stb || busy;
    assign s_we    = m_we[tok];
    assign s_adr   = m_adr[tok];
    assign s_dat_w = m_dat_w[tok];
    assign s_sel   = m_sel[tok];

    always_comb
        for (int h = 0; h < N; h++) begin
            m_stall[h] = req[h] && !(free && tok == W'(h));
            m_ack[h]   = s_ack && busy && own == W'(h);
        end

    // where the token goes next: the first master after its holder that is asking (only feeds
    // the token flop)
    always_comb begin
        nxt = tok;
        for (int i = N - 1; i >= 1; i--) begin
            int h;
            h = (int'(tok) + i) % N;
            if (req[h]) nxt = W'(h);
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy <= 1'b0;
            own  <= '0;
            tok  <= '0;
        end else begin
            if (s_stb) begin
                busy <= 1'b1;
                own  <= tok;
            end else if (s_ack) begin
                busy <= 1'b0;
            end
            // moves on after an access, or when its holder isn't asking
            if (s_stb || !req[tok]) tok <= nxt;
        end
    end
endmodule
