// The line editor: keys (keyboard or UART, through a 16-key FIFO) -> bytes for the front end (a 256-byte
// FIFO) and operations for the screen. Bit exact with ui.Editor.
//   a letter, digit or '   echoes; joins the pending word (40 at most: then it goes as it is)
//                          (spell mode: a letter or digit is committed at once as 0x80 | key: its name)
//   any other printable    echoes; commits the pending word and the key (word mode: then CR, so each
//                          word is spoken when it ends)
//   Backspace              takes back the last pending key (committed text can't be unsaid)
//   Enter                  commits the pending word and CR; a new line on screen
//   Esc                    drops the pending word; abort to the front end and frame engine
// A full output FIFO drops bytes (counted in lost).
module tt_edit (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       key_v,
    input  logic [7:0] key,
    input  logic       word,
    input  logic       spell,
    output logic       abort,
    // to the front end
    output logic       o_v,
    output logic [7:0] o_d,
    input  logic       o_take,
    // to the screen
    output logic       c_v,
    output logic [1:0] c_op,            // 0 char, 1 backspace, 2 new line
    output logic [7:0] c_ch,
    input  logic       c_rdy,
    output logic [7:0] lost
);
    // key FIFO
    logic [7:0] kq [16];
    logic [3:0] kh, kt;
    logic [4:0] kn;
    // output FIFO
    logic [7:0] oq [256];
    logic [7:0] oh, ot;
    logic [8:0] on;
    assign o_v = on != 9'd0;
    assign o_d = oq[oh];
    // the output FIFO's write lands a clock after the push (a separate process without reset, so it
    // maps to LUT RAM rather than 2k flip-flops); the entry is counted in `on` when it has landed
    logic       oq_we;
    logic [7:0] oq_wa, oq_wd;
    always_ff @(posedge clk) if (oq_we) oq[oq_wa] <= oq_wd;
    // pending word
    logic [7:0] p [40];
    logic [5:0] pn, pi;

    typedef enum logic [2:0] {E_IDLE, E_KEY, E_CON, E_COMMIT, E_ONE, E_CR} est_t;
    est_t st;
    logic [7:0] k;
    logic       then_key, then_cr;

    wire k_let  = (k | 8'h20) >= 8'h61 && (k | 8'h20) <= 8'h7A;
    wire k_dig  = k >= 8'h30 && k <= 8'h39;
    wire k_word = k_let || k_dig || k == 8'h27;

    // The key FIFO's and the pending word's writes, in processes of their own without a reset: an array
    // written in a process with an asynchronous reset becomes flip-flops in Vivado, not LUT RAM (guide
    // 31). Same conditions as the state machine below, same clock.
    always_ff @(posedge clk) if (key_v && kn != 5'd16) kq[kt] <= key;
    always_ff @(posedge clk)
        if (st == E_CON && c_rdy && c_op == 2'd0 && !(spell && (k_let || k_dig)) && k_word) p[pn] <= k;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            kh <= '0; kt <= '0; kn <= '0; oh <= '0; ot <= '0; on <= '0; pn <= '0; pi <= '0;
            st <= E_IDLE; k <= '0; then_key <= 1'b0; then_cr <= 1'b0; abort <= 1'b0; c_v <= 1'b0;
            c_op <= '0; c_ch <= '0; lost <= '0; oq_we <= 1'b0; oq_wa <= '0; oq_wd <= '0;
        end else begin
            logic kpush, kpop, opush;
            logic [7:0] od;
            kpush = key_v && kn != 5'd16;
            kpop  = 1'b0;
            opush = 1'b0;
            od    = '0;
            abort <= 1'b0;
            case (st)
                E_IDLE: if (kn != 5'd0) begin
                    k    <= kq[kh];
                    kpop = 1'b1;
                    st   <= E_KEY;
                end
                E_KEY: begin
                    if (k == 8'h1B) begin
                        pn    <= '0;
                        abort <= 1'b1;
                        st    <= E_IDLE;
                    end else if (k == 8'h08) begin
                        if (pn != 6'd0) begin
                            pn   <= pn - 6'd1;
                            c_v  <= 1'b1; c_op <= 2'd1;
                            st   <= E_CON;
                            then_key <= 1'b0; then_cr <= 1'b0;
                        end else st <= E_IDLE;
                    end else if (k == 8'h0D) begin
                        c_v <= 1'b1; c_op <= 2'd2;
                        then_key <= 1'b0; then_cr <= 1'b1;
                        pi  <= '0;
                        st  <= E_CON;
                    end else if (k >= 8'h20 && k <= 8'h7E) begin
                        c_v <= 1'b1; c_op <= 2'd0; c_ch <= k;
                        pi  <= '0;
                        st  <= E_CON;
                        if (spell && (k_let || k_dig)) begin
                            then_key <= 1'b1; then_cr <= 1'b0;        // (the 0x80 form, in E_ONE)
                        end else if (k_word) begin
                            then_key <= 1'b0; then_cr <= 1'b0;
                        end else begin
                            then_key <= 1'b1; then_cr <= word;
                        end
                    end else st <= E_IDLE;
                end
                E_CON: if (c_rdy) begin             // the screen took the operation
                    c_v <= 1'b0;
                    if (c_op == 2'd1) st <= E_IDLE;
                    else if (c_op == 2'd0 && spell && (k_let || k_dig)) st <= E_ONE;
                    else if (c_op == 2'd0 && k_word) begin
                        if (pn == 6'd39) begin pn <= 6'd40; st <= E_COMMIT; then_key <= 1'b0; then_cr <= 1'b0; end
                        else begin pn <= pn + 6'd1; st <= E_IDLE; end
                    end else st <= E_COMMIT;
                end
                E_COMMIT: begin                     // the pending word, then the key / CR
                    if (pi == pn) begin
                        pn <= '0;
                        st <= then_key ? E_ONE : then_cr ? E_CR : E_IDLE;
                    end else begin
                        opush = 1'b1; od = p[pi];
                        pi <= pi + 6'd1;
                    end
                end
                E_ONE: begin
                    opush = 1'b1;
                    od    = (spell && (k_let || k_dig)) ? (8'h80 | k) : (k == 8'h0D ? 8'h0D : k);
                    st    <= then_cr ? E_CR : E_IDLE;
                end
                default: begin                      // E_CR
                    opush = 1'b1; od = 8'h0D;
                    st    <= E_IDLE;
                end
            endcase
            if (opush) begin
                if (on + (oq_we ? 9'd1 : 9'd0) == 9'd256) begin
                    if (lost != 8'hFF) lost <= lost + 1'b1;
                    opush = 1'b0;
                end
            end
            oq_we <= opush; oq_wa <= ot; oq_wd <= od;
            if (kpush) kt <= kt + 4'd1;
            if (kpop)  kh <= kh + 4'd1;
            kn <= kn + (kpush ? 5'd1 : 5'd0) - (kpop ? 5'd1 : 5'd0);
            if (opush) ot <= ot + 8'd1;
            if (o_take) oh <= oh + 8'd1;
            on <= on + (oq_we ? 9'd1 : 9'd0) - (o_take ? 9'd1 : 9'd0);     // counted once written
        end
    end
endmodule
