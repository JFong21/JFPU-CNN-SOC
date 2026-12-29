// Synchronous first-word-fall-through FIFO on a RAM with a registered read (block RAM when
// deep). The RAM reads the address the head will have after this clock on every clock, so the
// head word is on dout one clock later; a word written on clock t shows from t + 2. clear empties
// it at once.
module dfl_fifo #(
    parameter int W     = 9,
    parameter int DEPTH = 4096                // a power of 2
)(
    input  logic                       clk,
    input  logic                       rst_n,
    input  logic                       clear,
    input  logic                       wr,
    input  logic [W-1:0]               din,
    output logic                       full,
    input  logic                       rd,      // pop the head (only with valid)
    output logic                       valid,
    output logic [W-1:0]               dout,
    output logic [$clog2(DEPTH):0]     count
);
    localparam int AW = $clog2(DEPTH);
    (* ram_style = "block" *) logic [W-1:0] mem [DEPTH];
    logic [AW:0] wr_ptr, rd_ptr, wr_ptr_d, rd_next;

    assign count   = wr_ptr - rd_ptr;
    assign full    = count == (AW+1)'(DEPTH);
    assign valid   = rd_ptr != wr_ptr_d;
    assign rd_next = rd_ptr + (AW+1)'(rd && valid);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr <= '0; rd_ptr <= '0; wr_ptr_d <= '0;
        end else if (clear) begin
            wr_ptr <= '0; rd_ptr <= '0; wr_ptr_d <= '0;
        end else begin
            if (wr && !full) wr_ptr <= wr_ptr + 1'b1;
            rd_ptr   <= rd_next;
            wr_ptr_d <= wr_ptr;
        end
    end

    always_ff @(posedge clk) begin
        if (wr && !full) mem[wr_ptr[AW-1:0]] <= din;
        dout <= mem[rd_next[AW-1:0]];
    end
endmodule
