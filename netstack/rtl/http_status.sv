// The HTTP side of the web server: reads the start of a request, picks a page, and streams
// the page with live numbers filled in. No CPU: the pages are a ROM made from templates
// (netstack/http/*.http, turned into http_rom_pkg.sv by http/gen_rom.py).
//
//   request bytes ─► match "GET / " / "GET /json " ─► page 0 / 1, else 2 (404)
//   go ─► snapshot + binary-to-decimal of all 16 values (double dabble, 33 clocks each)
//      ─► stream the page's ROM entries; a digit entry becomes that digit of its value
//
// Only the start of the request matters: the request line's method and path. The rest
// (headers, body) is read past. tcp_server.sv hands over the payload of a segment on req_*
// and pulses go when it wants a response; the response comes out on rsp_* (valid/ready,
// AXI-Stream rules: data holds while valid waits for ready).
//
// Numbers: every value is converted once per response, before its first byte, so a number
// can't change while its digits go out. A field is right-aligned in its width with leading
// zeros as spaces and a '-' just before the first digit of a negative number (SIGNED in
// http_rom_pkg says which fields are two's complement). Each page has a fixed length.
module http_status (
    input  logic                clk,
    input  logic                rst_n,
    // the request, a segment's payload at a time
    input  logic                req_v,       // a payload byte
    input  logic                req_first,   // with req_v: the segment's first byte
    input  logic [7:0]          req_d,
    input  logic                go,          // pulse: send the response to the last request
    output logic                busy,        // between go and the last byte being taken
    // the response
    output logic                rsp_valid,
    input  logic                rsp_ready,
    output logic [7:0]          rsp_data,
    output logic                rsp_last,
    // the live values (http/gen_rom.py FIELDS says which is which)
    input  logic [15:0][31:0]   val,
    output logic [15:0]         n_ok,        // 200 responses sent (pages 0 and 1)
    output logic [15:0]         n_404
);
    import http_rom_pkg::*;

    // ---- request matching --------------------------------------------------------------
    localparam logic [8*6-1:0]  P0 = "GET / ";
    localparam logic [8*10-1:0] P1 = "GET /json ";
    logic [3:0] k;                       // bytes of the request seen (saturates at 15)
    logic       m0, m1;                  // the request so far starts like P0 / P1
    logic [3:0] kn;
    always_comb kn = req_first ? 4'd0 : k;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            k <= '0; m0 <= 1'b0; m1 <= 1'b0;
        end else if (req_v) begin
            m0 <= (req_first || m0) && (kn >= 4'd6  || req_d == P0[8 * (5 - kn) +: 8]);
            m1 <= (req_first || m1) && (kn >= 4'd10 || req_d == P1[8 * (9 - kn) +: 8]);
            k  <= (kn == 4'd15) ? kn : kn + 4'd1;
        end
    end
    logic [1:0] page;
    assign page = (m0 && k >= 4'd6) ? 2'd0 : (m1 && k >= 4'd10) ? 2'd1 : 2'd2;

    // ---- binary to decimal, one field after another ---------------------------------------
    typedef enum logic [1:0] {S_IDLE, S_CONV, S_LOAD, S_STREAM} st_t;
    st_t         st;
    logic [1:0]  pg;                     // the page being sent
    logic [3:0]  f;                      // field being converted
    logic [5:0]  n;                      // its shifts done (32 = finished)
    logic [31:0] sh;                     // its magnitude, shifted out MSB first
    logic [39:0] acc;                    // its BCD so far: 10 digits
    logic [15:0][39:0] bcd;
    logic [15:0] neg;
    logic [31:0] mag;
    assign mag = (SIGNED[f] && val[f][31]) ? 32'(-val[f]) : val[f];
    /* verilator lint_off UNUSEDSIGNAL */
    logic [39:0] adj;                    // [39] shifts out (it is 0: 32 bits fit 10 digits)
    /* verilator lint_on UNUSEDSIGNAL */
    always_comb
        for (int d = 0; d < 10; d++)
            adj[4*d +: 4] = (acc[4*d +: 4] >= 4'd5) ? acc[4*d +: 4] + 4'd3 : acc[4*d +: 4];

    // ---- the ROM: q is always the entry at a (one clock latency, a block or LUT RAM) -------
    logic [ROM_AW-1:0] a, rd;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [10:0]       q;                // [9] is the entry type's spare bit
    /* verilator lint_on UNUSEDSIGNAL */
    logic              fire;
    assign fire = st == S_STREAM && rsp_ready;
    always_comb begin
        rd = a;
        if (st == S_CONV)        rd = PAGE_AT[pg];
        else if (fire && !q[10]) rd = a + 1'b1;
    end
    always_ff @(posedge clk) q <= ROM[rd];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; pg <= '0; f <= '0; n <= '0; sh <= '0; acc <= '0; neg <= '0; a <= '0;
            n_ok <= '0; n_404 <= '0;
        end else begin
            a <= rd;
            case (st)
                S_IDLE: if (go) begin
                    pg <= page;
                    f  <= '0;
                    n  <= '0;
                    st <= S_CONV;
                end
                S_CONV: begin
                    if (n == 6'd0) begin            // load the field
                        sh     <= mag;
                        acc    <= '0;
                        neg[f] <= SIGNED[f] && val[f][31];
                        n      <= 6'd1;
                    end else begin
                        acc <= {adj[38:0], sh[31]};
                        sh  <= {sh[30:0], 1'b0};
                        if (n == 6'd32) begin
                            n <= 6'd0;
                            f <= f + 4'd1;
                            if (f == 4'd15) st <= S_LOAD;
                        end else begin
                            n <= n + 6'd1;
                        end
                    end
                end
                S_LOAD: st <= S_STREAM;          // q = the page's first entry now
                S_STREAM: if (rsp_ready && q[10]) begin
                    st <= S_IDLE;
                    if (pg == 2'd2) n_404 <= n_404 + 16'd1;
                    else            n_ok  <= n_ok + 16'd1;
                end
                default: st <= S_IDLE;
            endcase
        end
    end
    // the 32nd shift's result goes into bcd[f] with the shift itself
    always_ff @(posedge clk)
        if (st == S_CONV && n == 6'd32) bcd[f] <= {adj[38:0], sh[31]};

    // ---- one byte from a ROM entry ----------------------------------------------------------
    logic [39:0] fb;                     // the entry's field
    logic [3:0]  dg;                     // its digit number
    logic [43:0] hi;                     // the field's digits from dg up: zero = leading zero
    logic [3:0]  dv;
    assign fb = bcd[q[7:4]];
    assign dg = q[3:0];
    assign hi = {4'd0, fb} >> {dg, 2'b00};
    assign dv = hi[3:0];
    always_comb begin
        if (!q[8])                     rsp_data = q[7:0];
        else if (hi != '0 || dg == '0) rsp_data = 8'h30 + {4'd0, dv};
        else if (neg[q[7:4]] && (({4'd0, fb} >> {dg - 4'd1, 2'b00}) != '0))
                                       rsp_data = 8'h2D;           // '-'
        else                           rsp_data = 8'h20;           // ' '
    end
    assign rsp_valid = st == S_STREAM;
    assign rsp_last  = q[10];
    assign busy      = st != S_IDLE;
endmodule
