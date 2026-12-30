// The sniffer's capture side: every frame the RMII receiver (netstack's rmii_rx, tapped in
// net_stack) passes up is written into a byte ring; at its end, a frame with a good FCS that
// isn't for the board's own MAC gets a descriptor (start, length without the FCS, frame number)
// for the parser. A bad frame, or one for the board (the control traffic), leaves no trace: the
// next frame is written over it. A frame that doesn't fit (less than a giant frame's 1522 bytes
// free, or no free descriptor, when it starts) is counted in ring_drop and skipped; its frame
// number is used up all the same, so frame numbers count every sniffed frame.
// The parser reads the ring at 1 byte per clock, the wire brings 1 per 4: the ring only fills
// when the matcher stalls for many alerts at once (ids_match).
module ids_cap #(
    parameter int RL = 14,               // ring: 2^RL bytes
    parameter int DL = 5                 // descriptors: 2^DL
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic [47:0]   my_mac,
    input  logic          sof,
    input  logic          bv,
    input  logic [7:0]    bd,
    input  logic [10:0]   bn,
    input  logic          eof,
    input  logic          fcs_ok,
    input  logic [10:0]   len,
    // the ring's read port (the parser)
    input  logic          ren,
    input  logic [RL-1:0] raddr,
    output logic [7:0]    rdata,
    // the oldest frame not yet done
    output logic          d_v,
    output logic [RL-1:0] d_start,
    output logic [10:0]   d_len,
    output logic [31:0]   d_fno,
    input  logic          d_pop,         // done with it: its bytes are free again
    output logic [31:0]   n_frames,
    output logic [31:0]   n_drop,
    output logic [31:0]   n_bad
);
    localparam int GIANT = 1522;
    logic [RL-1:0] fs, rp;               // the frame being written starts at fs; rp: oldest kept byte
    logic          acc, to_us;
    logic [31:0]   fno;
    logic [DL:0]   cnt;
    logic [DL-1:0] wi, ri;
    logic [RL-1:0] used;
    assign used = fs - rp;

    ids_ram #(.W (8), .DEPTH (1 << RL)) u_ring (
        .clk, .we (bv && acc && bn < 11'(GIANT)), .waddr (fs + RL'(bn)), .wdata (bd),
        .ren, .raddr, .rdata
    );

    // descriptors: a small FIFO
    logic [RL+11+32-1:0] dq [1 << DL];
    assign d_v = cnt != '0;
    assign {d_start, d_len, d_fno} = dq[ri];
    logic push;
    assign push = eof && fcs_ok && !to_us && acc;
    always_ff @(posedge clk) if (push) dq[wi] <= {fs, len - 11'd4, fno};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fs <= '0; rp <= '0; acc <= 1'b0; to_us <= 1'b0; fno <= '0; cnt <= '0; wi <= '0; ri <= '0;
            n_frames <= '0; n_drop <= '0; n_bad <= '0;
        end else begin
            if (sof) begin
                // room for a giant frame and a descriptor, as things stand now
                acc   <= (RL+1)'(used) + (RL+1)'(GIANT) <= (RL+1)'(1 << RL) && cnt != (DL+1)'(1 << DL);
                to_us <= 1'b1;
            end
            if (bv && bn < 11'd6 && bd != my_mac[8 * (3'd5 - bn[2:0]) +: 8]) to_us <= 1'b0;
            if (eof) begin
                if (!fcs_ok) n_bad <= n_bad + 1'b1;
                else if (!to_us) begin
                    fno <= fno + 1'b1;
                    if (acc) begin
                        fs       <= fs + RL'(len) - RL'(4);
                        wi       <= wi + 1'b1;
                        n_frames <= n_frames + 1'b1;
                    end else n_drop <= n_drop + 1'b1;
                end
                acc <= 1'b0;
            end
            if (d_pop) begin
                ri <= ri + 1'b1;
                rp <= d_start + RL'(d_len);
            end
            cnt <= cnt + (DL+1)'(push) - (DL+1)'(d_pop);
        end
    end
endmodule
