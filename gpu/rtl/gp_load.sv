// Commands from the PC over the UART (gpu/host/gp_load.py), little-endian:
//   'I' addr16 n16 word32 x n   halt the GPU, write instruction memory from addr   -> 'K'
//   'C' addr16 n16 word32 x n   write constant memory from addr (live, no halt)      -> 'K'
//   'G'                         start drawing from frame 0 (clears the error bits)   -> 'K'
//   'H'                         halt                                                 -> 'K'
//   'Q'                         status: 'S' then NSTAT words (gp_gpu's stat inputs)
// Other bytes between commands are ignored. A command cut short (no byte for TO clocks)
// is dropped.
module gp_load #(
    parameter int TO    = 1_000_000,          // 10 ms at 100 MHz
    parameter int NSTAT = 8
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        rx_v,
    input  logic [7:0]  rx_d,
    output logic        tx_v,
    output logic [7:0]  tx_d,
    input  logic        tx_busy,
    output logic        iw,
    output logic [10:0] iwa,
    output logic        cw,
    output logic [9:0]  cwa,
    output logic [31:0] wd,                   // iw / cw data
    output logic        halt,                 // one clock
    output logic        start,                // one clock
    input  logic [31:0] stat [NSTAT]
);
    typedef enum logic [2:0] { L_CMD, L_HDR, L_DATA, L_ACK, L_STAT } ls_t;
    ls_t         st;
    logic [7:0]  cmd;
    logic [2:0]  hn;                          // header bytes seen
    logic [15:0] addr, cnt;
    logic [1:0]  bn;
    logic [31:0] sh;
    logic [$clog2(TO+1)-1:0] idle;
    logic [5:0]  si;                          // status byte index

    // status byte si (1..4 NSTAT): word (si - 1) / 4, byte (si - 1) % 4, low byte first
    logic [5:0]  sk;
    logic [31:0] sword;
    logic [7:0]  sbyte;
    assign sk    = si - 6'd1;
    assign sword = stat[3'(sk[5:2])];
    assign sbyte = sword[8 * sk[1:0] +: 8];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= L_CMD; cmd <= '0; hn <= '0; addr <= '0; cnt <= '0; bn <= '0; sh <= '0; idle <= '0;
            iw <= 1'b0; cw <= 1'b0; iwa <= '0; cwa <= '0; wd <= '0; halt <= 1'b0; start <= 1'b0;
            tx_v <= 1'b0; tx_d <= '0; si <= '0;
        end else begin
            iw <= 1'b0; cw <= 1'b0; halt <= 1'b0; start <= 1'b0; tx_v <= 1'b0;
            if (rx_v) idle <= '0;
            else if (idle != $bits(idle)'(TO)) idle <= idle + 1'b1;
            case (st)
                L_CMD: if (rx_v) begin
                    cmd <= rx_d; hn <= '0;
                    case (rx_d)
                        "I":     begin st <= L_HDR; halt <= 1'b1; end
                        "C":     st <= L_HDR;
                        "G":     begin start <= 1'b1; st <= L_ACK; end
                        "H":     begin halt <= 1'b1; st <= L_ACK; end
                        "Q":     begin st <= L_STAT; si <= '0; end
                        default: ;
                    endcase
                end
                L_HDR: begin
                    if (rx_v) begin
                        hn <= hn + 1'b1;
                        case (hn)
                            3'd0: addr[7:0]  <= rx_d;
                            3'd1: addr[15:8] <= rx_d;
                            3'd2: cnt[7:0]   <= rx_d;
                            default: begin
                                cnt[15:8] <= rx_d;
                                bn <= '0;
                                st <= ({rx_d, cnt[7:0]} == 16'd0) ? L_ACK : L_DATA;
                            end
                        endcase
                    end else if (idle == $bits(idle)'(TO)) st <= L_CMD;
                end
                L_DATA: begin
                    if (rx_v) begin
                        sh <= {rx_d, sh[31:8]};
                        bn <= bn + 1'b1;
                        if (bn == 2'd3) begin
                            wd <= {rx_d, sh[31:8]};
                            if (cmd == "I") begin iw <= 1'b1; iwa <= addr[10:0]; end
                            else            begin cw <= 1'b1; cwa <= addr[9:0]; end
                            addr <= addr + 1'b1;
                            cnt  <= cnt - 1'b1;
                            if (cnt == 16'd1) st <= L_ACK;
                        end
                    end else if (idle == $bits(idle)'(TO)) st <= L_CMD;
                end
                L_ACK: if (!tx_busy && !tx_v) begin tx_v <= 1'b1; tx_d <= "K"; st <= L_CMD; end
                L_STAT: if (!tx_busy && !tx_v) begin
                    tx_v <= 1'b1;
                    if (si == '0) tx_d <= "S";
                    else tx_d <= sbyte;
                    si <= si + 1'b1;
                    if (si == 6'(4 * NSTAT)) st <= L_CMD;
                end
                default: st <= L_CMD;
            endcase
        end
    end
endmodule
