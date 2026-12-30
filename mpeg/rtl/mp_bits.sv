// The bit reader in front of the parser (mp_vld): a 32-bit window over the byte FIFO, and the
// start-code search.
//
// The FIFO carries bytes and gap marks ({1, x}: datagrams were lost or dropped there). The window
// stops filling at a mark, so `gap` (a mark is next in the FIFO) means "the bits held are all
// there is before the gap": the parser then treats a code that needs more bits than it holds as an
// error instead of waiting (mp_model.Bits does the same).
//
// Normal mode: the parser looks at win/nb and says how many bits it used (take <= nb). find:
// drop the bits left in the current byte, then search byte by byte for 00 00 01 xx (one byte a
// clock); a gap mark met on the way is dropped and restarts the pattern. The code byte xx is
// offered on sc_code until sc_take, and the window then holds the bits after it.
module mp_bits (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        f_valid,
    input  logic [8:0]  f_data,        // {mark, byte}, first-word-fall-through
    output logic        f_pop,
    output logic [31:0] win,           // next bits, MSB first, zero past nb
    output logic [5:0]  nb,            // bits held, 0..32
    output logic        gap,           // a gap mark comes right after the bits held
    input  logic [4:0]  take,          // bits used this clock (normal mode; <= nb)
    input  logic        find,          // align, then search for the next start code
    output logic        sc_valid,
    output logic [7:0]  sc_code,
    input  logic        sc_take,
    output logic        searching,
    output logic [31:0] n_bytes        // data bytes taken from the FIFO (the PC's flow control)
);
    typedef enum logic [1:0] {M_NORM, M_SRCH, M_HAVE} mode_t;
    mode_t      mode;
    logic [1:0] zst;                   // zeros seen: 0, 1, 2 (or more); 3 = 00 00 01 seen

    assign gap       = f_valid && f_data[8];
    assign sc_valid  = mode == M_HAVE;
    assign searching = mode != M_NORM;

    // how many bits leave the window this clock
    logic [4:0] used;
    logic       srch_byte, srch_mark;
    assign srch_byte = mode == M_SRCH && nb >= 6'd8;
    assign srch_mark = mode == M_SRCH && nb == 6'd0 && gap;
    always_comb begin
        used = 5'd0;
        if (mode == M_NORM) used = find ? 5'(nb[2:0]) : take;
        else if (mode == M_HAVE) used = take;      // (the parser may start the clock it takes the code)
        else if (srch_byte) used = 5'd8;
    end
    // a byte comes in whenever the window has room for it (decided from the registered nb, so the
    // parser's `take` only drives the final shift, not the refill: that was the long path)
    logic load;
    assign load  = f_valid && !f_data[8] && nb <= 6'd24;
    assign f_pop = load || srch_mark;
    logic [31:0] win_in;
    assign win_in = load ? (win | ({f_data[7:0], 24'd0} >> nb)) : win;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            win <= '0; nb <= '0; mode <= M_NORM; zst <= '0; sc_code <= '0; n_bytes <= '0;
        end else begin
            win <= win_in << used;
            nb  <= nb + (load ? 6'd8 : 6'd0) - 6'(used);
            if (load) n_bytes <= n_bytes + 1'b1;
            case (mode)
                M_NORM: if (find) begin mode <= M_SRCH; zst <= '0; end
                M_SRCH: begin
                    if (srch_mark) zst <= '0;
                    else if (srch_byte) begin
                        if (zst == 2'd3) begin mode <= M_HAVE; sc_code <= win[31:24]; end
                        else if (win[31:24] == 8'h00) zst <= (zst == 2'd2) ? 2'd2 : zst + 1'b1;
                        else if (win[31:24] == 8'h01 && zst == 2'd2) zst <= 2'd3;
                        else zst <= '0;
                    end
                end
                default: if (sc_take) mode <= M_NORM;
            endcase
        end
    end
endmodule
