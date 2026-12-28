// The WireGuard data plane, in hardware: transport messages in and out, no CPU.
//
//   UDP payloads from netstack ─► RX: parse the header, find the keypair by receiver index,
//   (rx_*, via a dual-clock FIFO)     pre-check the counter against its replay window
//         │  handshake messages (types 1-3) ─────────────────────────► MB_RX ─► CPU (fw/wg.c)
//         ▼  transport data (type 4)
//   PB (2 KB) ◄─► wg_aead: decrypt in place, check the tag; only then accept the counter,
//         │               learn the peer's address (roaming), confirm a new keypair
//         ▼
//   inner IPv4 packet: source must be in the peer's allowed IPs, destination my tunnel IP;
//     ping (ICMP echo) and UDP to ECHO port: answered right here, in PB ──┐
//     anything else ─► MB_RX ─► CPU                                       │
//   CPU's packets ◄─ MB_TX (TX_DATA: copy into PB) ───────────────────────┤
//                                                                         ▼
//   TX ◄─ wg_aead: pad to 16, encrypt in place with the current keypair, counter++ ◄┘
//   (tx_*, to netstack: header, ciphertext, tag, to the peer's last address)
//   CPU's handshake messages: MB_TX ─► TX as they are (TX_RAW)
//
// One message at a time (store and forward); received messages and CPU commands take turns.
// Keys: four keypair slots (current, previous, next, and one to fill), each a receive key and a
// send key in a key RAM the CPU can write but not read back, receiver/sender indices, the send
// counter and the replay window. The CPU does the handshake and the timers (fw/wg.c) and only
// installs keys; the engine moves the "next" slot to current by itself on the first packet that
// authenticates under it (key confirmation, WireGuard paper 5.4.6). Register map: wg/README.md.
//
// The CPU bus: every access acks the next clock (soc_bus's fixed latency), register reads from a
// flop, mailbox reads from block RAM.
module wg_engine #(
    parameter int WIN   = 64,             // replay window (counters)
    parameter int MAXP  = 1440            // largest inner packet sent: 1440 + 32 + 28 = 1500 (MTU)
)(
    input  logic        clk,
    input  logic        rst_n,
    // received UDP payloads: 10 bytes of metadata (sip, sport, dport, len; big-endian), then the
    // payload; last on its final byte. Show-ahead: rx_data is valid with rx_valid, rx_pop takes it
    input  logic        rx_valid,
    input  logic [7:0]  rx_data,
    input  logic        rx_last,
    output logic        rx_pop,
    // UDP payloads to send: 8 bytes of metadata (dip, dport, sport), then the payload
    output logic        tx_push,
    output logic [7:0]  tx_data,
    output logic        tx_last,
    input  logic        tx_full,
    // CPU bus (adr: byte offset in the engine's 8 KB; the unit decodes the rest)
    input  logic        stb,
    input  logic        we,
    input  logic [12:0] adr,
    input  logic [3:0]  sel,
    input  logic [31:0] dat_w,
    output logic        ack,
    output logic [31:0] dat_r,
    output logic        irq                // an event is pending (EVENTS & IRQ_EN)
);
    localparam int NS = 4;                // keypair slots
    localparam logic [63:0] REJECT = 64'hFFFF_FFFF_FFFF_DFFF;
    localparam logic [31:0] ID = 32'h3130_4757;              // "WG01"

    function automatic logic [31:0] bswap(input logic [31:0] v);
        return {v[7:0], v[15:8], v[23:16], v[31:24]};
    endfunction
    function automatic logic [15:0] bswap16(input logic [15:0] v);
        return {v[7:0], v[15:8]};
    endfunction

    // =================================================================== memories
    // PB: the packet being worked on. One port, byte enables (the engine and wg_aead share it)
    logic [8:0]  pb_addr;
    logic [3:0]  pb_we;
    logic [31:0] pb_wdata, pb_rdata;
    logic [31:0] pb [512];
    always_ff @(posedge clk) begin
        for (int i = 0; i < 4; i++) if (pb_we[i]) pb[pb_addr][8*i +: 8] <= pb_wdata[8*i +: 8];
        pb_rdata <= pb[pb_addr];
    end
    // MB_RX: to the CPU (engine writes, CPU reads)
    logic [8:0]  mr_waddr, mr_raddr;
    logic [3:0]  mr_we;
    logic [31:0] mr_wdata, mr_rdata;
    logic [31:0] mbr [512];
    always_ff @(posedge clk) begin
        for (int i = 0; i < 4; i++) if (mr_we[i]) mbr[mr_waddr][8*i +: 8] <= mr_wdata[8*i +: 8];
        mr_rdata <= mbr[mr_raddr];
    end
    // MB_TX: from the CPU (CPU writes and reads, engine reads)
    logic [8:0]  mt_raddr;
    logic [31:0] mt_rdata, mt_cdata;
    logic [31:0] mbt [512];
    logic        cpu_mt_we;
    always_ff @(posedge clk) begin
        if (cpu_mt_we)
            for (int i = 0; i < 4; i++) if (sel[i]) mbt[adr[10:2]][8*i +: 8] <= dat_w[8*i +: 8];
        mt_rdata <= mbt[mt_raddr];
        mt_cdata <= mbt[adr[10:2]];
    end
    // key RAM: slot s: send key words 16s..16s+7, receive key 16s+8..16s+15. Write-only for the CPU
    logic [5:0]  kr_addr;
    logic [31:0] kr_rdata;
    logic [31:0] keys [64];
    logic        cpu_key_we;
    always_ff @(posedge clk) begin
        if (cpu_key_we) keys[adr[7:2]] <= dat_w;
        kr_rdata <= keys[kr_addr];
    end

    // =================================================================== configuration + state
    logic        en;                      // CTRL[0]: data plane on
    logic [31:0] my_ip, al_net, al_mask, ep_ip, tx_dip;
    logic [15:0] listen, echo_port, ep_port, tx_dport;
    logic [1:0]  send_slot, next_slot;
    logic        send_v, next_v;
    logic [7:0]  events, irq_en;
    // per slot
    logic [NS-1:0]       s_valid, s_conf, s_any;
    logic [31:0]         s_local [NS], s_remote [NS], s_rxn [NS];
    logic [63:0]         s_ctr [NS], s_top [NS];
    logic [WIN-1:0]      s_bits [NS];
    // statistics (16-bit, wrap)
    typedef enum int {ST_RX, ST_DATA_OK, ST_AUTH, ST_REPLAY, ST_BAD, ST_HS, ST_HS_DROP, ST_TX,
                      ST_NOKEY, ST_IN_DROP, ST_IN_CPU, ST_ECHO, ST_KEEPALIVE, ST_CPU_DROP, ST_TOOBIG, NST} st_idx_t;
    logic [15:0] stat [NST];
    logic [NST-1:0] bump;
    // MB_RX state
    logic        mr_full;
    logic [10:0] mr_len;
    logic        mr_kind;                 // 0: a datagram for the CPU (handshake), 1: an inner packet
    logic [1:0]  mr_slot;
    logic [31:0] mr_sip;
    logic [15:0] mr_sport;
    // CPU command
    logic        cmd_pend;
    logic [1:0]  cmd;                     // 1: TX_RAW, 2: TX_DATA
    logic [10:0] cmd_len;
    localparam logic [1:0] CMD_RAW = 2'd1, CMD_DATA = 2'd2;
    // events: [0] data authenticated, [1] data sent, [2] new keypair confirmed (next -> current),
    // [3] nothing to send with (no confirmed current keypair, or its counter is spent),
    // [4] MB_RX holds a datagram/packet, [5] CPU command finished
    logic [7:0]  ev_set;

    // =================================================================== the engine
    typedef enum logic [4:0] {
        IDLE, RX_META, RX_PAY, RX_END, KEY_RD, DEC, DEC_CHK, IN_RD, IN_CHK, IN_SUM, IN_WR,
        CP_MR, ENC_CHK, ENC_PAD, ENC, TXM, TXH, TXW_RD, TXW_LD, TXW_B, TXT, CP_MT, DONE_CMD
    } st_t;
    st_t st, key_ret;

    logic        prio_rx;                 // received messages and CPU commands take turns
    logic [3:0]  mi;                      // metadata byte
    logic [79:0] meta;
    logic [10:0] n;                       // payload byte
    typedef enum logic [1:0] {M_DROP, M_HS, M_DATA} mode_t;
    mode_t       mode;
    st_idx_t     drop_why;
    logic [127:0] hdr;                    // the data message's first 16 bytes (byte 0 in [7:0])
    logic [127:0] rtag;                   // its last 16
    logic [1:0]  slot;                    // the keypair of the message in hand
    logic [10:0] clen;                    // ciphertext bytes
    logic [255:0] key;
    logic        key_send;
    logic [3:0]  ki;
    logic [63:0] nonce_ctr;

    wire [31:0]  sip   = meta[79:48];
    wire [15:0]  sport = meta[47:32];
    wire [15:0]  dport = meta[31:16];
    wire [10:0]  ulen  = meta[10:0];
    wire [31:0]  ridx  = hdr[63:32];
    wire [63:0]  rctr  = hdr[127:64];

    // slot lookup by receiver index
    logic        hit;
    logic [1:0]  hit_slot;
    always_comb begin
        hit = 1'b0; hit_slot = '0;
        for (int i = NS - 1; i >= 0; i--)
            if (s_valid[i] && s_local[i] == ridx) begin hit = 1'b1; hit_slot = 2'(i); end
    end

    // replay window of the message's slot (one shared checker). Registered on both sides, so
    // the slot mux, the 64-bit compare and the window shift each get a clock (guide 62.9): the
    // slot is known from byte 8 and the counter from byte 16, and the answer is used at byte 17
    // (pre-check) and after the tag (update), when its inputs have long been still
    logic           rp_ok, rp_ok_q;
    logic [63:0]    rp_top, rp_top_q;
    logic [WIN-1:0] rp_bits, rp_bits_q;
    logic           sel_any;
    logic [63:0]    sel_top;
    logic [WIN-1:0] sel_bits;
    always_ff @(posedge clk) begin
        sel_any <= s_any[slot]; sel_top <= s_top[slot]; sel_bits <= s_bits[slot];
        rp_ok_q <= rp_ok; rp_top_q <= rp_top; rp_bits_q <= rp_bits;
    end
    wg_replay #(.WIN (WIN)) u_replay (
        .ctr (rctr), .any (sel_any), .top (sel_top), .bits (sel_bits),
        .ok (rp_ok), .n_top (rp_top), .n_bits (rp_bits)
    );

    // AEAD
    logic         ae_start, ae_enc, ae_busy, ae_done;
    logic [127:0] ae_tag;
    logic [8:0]   ae_addr;
    logic         ae_we;
    logic [31:0]  ae_wdata;
    wg_aead #(.AW (9)) u_aead (
        .clk, .rst_n, .start (ae_start), .enc (ae_enc), .key,
        .nonce ({nonce_ctr, 32'd0}), .aad_base (9'd0), .aad_len (11'd0), .dat_base (9'd0),
        .dat_len (clen), .busy (ae_busy), .done (ae_done), .tag (ae_tag),
        .b_addr (ae_addr), .b_we (ae_we), .b_wdata (ae_wdata), .b_rdata (pb_rdata)
    );

    // inner packet: the first six words (IP header + the ICMP/UDP header's first word)
    logic [31:0] iw [6];
    logic [2:0]  wi;
    logic [3:0]  wj;
    wire [7:0]   ip_vihl  = iw[0][7:0];
    wire [15:0]  ip_tot   = {iw[0][23:16], iw[0][31:24]};
    wire [15:0]  ip_frag  = {iw[1][23:16], iw[1][31:24]};
    wire [7:0]   ip_proto = iw[2][15:8];
    wire [31:0]  ip_src   = bswap(iw[3]);
    wire [31:0]  ip_dst   = bswap(iw[4]);
    wire [7:0]   icmp_type = iw[5][7:0];
    wire [7:0]   icmp_code = iw[5][15:8];
    wire [15:0]  icmp_csum = {iw[5][23:16], iw[5][31:24]};
    wire [15:0]  udp_dport = {iw[5][23:16], iw[5][31:24]};
    logic [19:0] hsum;                    // the header's halfword sum
    logic [15:0] hsum_f;
    // ones'-complement sum of the IP header's ten halfwords, with the checksum field (word 2,
    // bytes 10-11) taken as is (check) or as zero with TTL 64 and the addresses swapped (reply:
    // the sum is the same with them swapped)
    function automatic logic [19:0] hdr_sum(input logic [31:0] w [6], input logic reply);
        logic [19:0] a;
        a = '0;
        for (int i = 0; i < 5; i++) begin
            logic [31:0] v;
            v = w[i];
            if (reply && i == 2) v = {16'd0, v[15:8], 8'd64};
            a = a + {4'd0, v[7:0], v[15:8]} + {4'd0, v[23:16], v[31:24]};
        end
        return a;
    endfunction
    function automatic logic [15:0] fold(input logic [19:0] a);
        logic [16:0] t;
        t = {1'b0, a[15:0]} + {13'd0, a[19:16]};
        return t[15:0] + {15'd0, t[16]};
    endfunction

    typedef enum logic [1:0] {R_DROP, R_CPU, R_ICMP, R_UDP} inner_t;
    inner_t      ires;
    logic [10:0] plen;                    // inner packet bytes to seal
    logic [10:0] tn;                      // TX: byte counter within the part
    logic [1:0]  tl;                      // TX: lane
    logic [31:0] tw;                      // TX: word in hand
    logic        t_raw;                   // TX: a raw datagram from MB_TX (else a data message)
    logic [10:0] t_len;                   // TX: bytes of the part from memory
    logic [63:0] meta_tx;
    logic [127:0] hdr_tx;
    logic [8:0]  cw;                      // copy: word
    logic        job_cmd;                 // the job in hand is the CPU's command
    // The CPU rewrote the slot of the message in hand (its CTRL or a key word) after the engine
    // picked that slot: the job's key, counters and window may mix the old keypair and the new
    // one, so the message is dropped (counted as nokey) instead of decrypted into, or sent from,
    // a slot that now holds another keypair. Without this, a packet still being decrypted under
    // a keypair the firmware just replaced would write the old keypair's replay window (and its
    // confirmation) into the new one.
    logic        job_stale;
    logic        cpu_slot_wr;             // this clock's CPU write changes slot cpu_wr_slot
    logic [1:0]  cpu_wr_slot;
    assign cpu_slot_wr = stb && we && ((adr[12:7] == 6'h08 && adr[4:2] == 3'd0) || adr[12:8] == 5'h01);
    assign cpu_wr_slot = (adr[12:8] == 5'h01) ? adr[7:6] : adr[6:5];

    // the counter check for sending
    wire send_ok = send_v && s_valid[send_slot] && s_conf[send_slot] && s_ctr[send_slot] < REJECT;

    // PB port: wg_aead while it runs, else the engine
    logic [8:0]  e_addr;
    logic [3:0]  e_we;
    logic [31:0] e_wdata;
    assign pb_addr  = ae_busy ? ae_addr : e_addr;
    assign pb_we    = ae_busy ? {4{ae_we}} : e_we;
    assign pb_wdata = ae_busy ? ae_wdata : e_wdata;

    assign rx_pop = (st == RX_META || st == RX_PAY) && rx_valid;

    // ---- engine-side memory addressing (combinational)
    always_comb begin
        e_addr = '0; e_we = '0; e_wdata = '0;
        mr_waddr = '0; mr_we = '0; mr_wdata = '0;
        mt_raddr = '0;
        kr_addr  = {slot, ~key_send, ki[2:0]};
        case (st)
            RX_PAY: if (rx_valid) begin
                if (mode == M_DATA && n >= 11'd16 && n < 11'd16 + clen) begin
                    e_addr  = 9'((n - 11'd16) >> 2);
                    e_we    = 4'b0001 << (n[1:0]);           // n - 16 has the same low bits
                    e_wdata = {4{rx_data}};
                end
                if (mode == M_HS || (n == 11'd0 && !mr_full)) begin   // (byte 0 before the mode is known)
                    mr_waddr = 9'(n >> 2);
                    mr_we    = 4'b0001 << n[1:0];
                    mr_wdata = {4{rx_data}};
                end
            end
            IN_RD:  e_addr = 9'(wi);
            IN_WR: begin
                // word 2: TTL, protocol, checksum; 3, 4: swapped addresses; 5: ICMP type/csum or ports
                e_we = (ires == R_ICMP || ires == R_UDP) ? 4'hF : 4'h0;
                case (wj)
                    4'd0: begin e_addr = 9'd2; e_wdata = {bswap16(~hsum_f), iw[2][15:8], 8'd64}; end
                    4'd1: begin e_addr = 9'd3; e_wdata = iw[4]; end
                    4'd2: begin e_addr = 9'd4; e_wdata = iw[3]; end
                    default: begin
                        e_addr = 9'd5;
                        if (ires == R_ICMP) begin
                            logic [16:0] c;
                            c = {1'b0, icmp_csum} + 17'h0800;      // RFC 1624: type 8 -> 0
                            e_wdata = {bswap16(c[15:0] + {15'd0, c[16]}), icmp_code, 8'd0};
                        end else begin
                            e_wdata = {iw[5][15:0], iw[5][31:16]};  // swap the ports
                        end
                    end
                endcase
            end
            CP_MR: begin                    // PB -> MB_RX, a word a clock (read, then write)
                e_addr   = cw;
                mr_waddr = cw - 9'd1;
                mr_we    = (cw != 0) ? 4'hF : 4'h0;
                mr_wdata = pb_rdata;
            end
            CP_MT: begin                    // MB_TX -> PB
                mt_raddr = cw;
                e_addr   = cw - 9'd1;
                e_we     = (cw != 0) ? 4'hF : 4'h0;
                e_wdata  = mt_rdata;
            end
            ENC_PAD: begin                  // zero the bytes from plen to the next 16
                e_addr  = cw;
                e_we    = (cw == 9'(plen >> 2)) ? (4'hF << plen[1:0]) : 4'hF;
                e_wdata = '0;
            end
            TXW_RD: begin
                e_addr   = 9'(tn >> 2);
                mt_raddr = 9'(tn >> 2);
            end
            KEY_RD: ;
            default: ;
        endcase
    end

    // ---- TX bytes
    always_comb begin
        tx_push = 1'b0; tx_data = '0; tx_last = 1'b0;
        case (st)
            TXM:   begin tx_push = !tx_full; tx_data = meta_tx[63 - 8*tn[2:0] -: 8]; end
            TXH:   begin tx_push = !tx_full; tx_data = hdr_tx[8*tn[3:0] +: 8]; end
            TXW_B: begin
                tx_push = !tx_full;
                tx_data = tw[8*tl +: 8];
                tx_last = t_raw && (tn == t_len - 11'd1);
            end
            TXT:   begin tx_push = !tx_full; tx_data = ae_tag[8*tn[3:0] +: 8]; tx_last = tn[3:0] == 4'd15; end
            default: ;
        endcase
    end

    assign ae_start = (st == DEC || st == ENC) && !ae_busy && !ae_done;
    assign ae_enc   = (st == ENC);

    always_ff @(posedge clk or negedge rst_n) begin : engine
        logic       js;
        logic [1:0] jslot;
        js = 1'b0; jslot = '0;
        if (!rst_n) begin
            st <= IDLE; job_stale <= 1'b0; key_ret <= IDLE; prio_rx <= 1'b0; mi <= '0; n <= '0; mode <= M_DROP;
            slot <= '0; ki <= '0; key_send <= 1'b0; wi <= '0; wj <= '0; tn <= '0; tl <= '0;
            t_raw <= 1'b0; cw <= '0; plen <= '0; job_cmd <= 1'b0; clen <= '0; ires <= R_DROP; drop_why <= ST_BAD;
            bump <= '0; ev_set <= '0;
            s_valid <= '0; s_conf <= '0; s_any <= '0;
            for (int i = 0; i < NS; i++) begin
                s_local[i] <= '0; s_remote[i] <= '0; s_ctr[i] <= '0; s_top[i] <= '0;
                s_bits[i] <= '0; s_rxn[i] <= '0;
            end
            send_slot <= '0; next_slot <= '0; send_v <= 1'b0; next_v <= 1'b0;
            ep_ip <= '0; ep_port <= '0;
            mr_full <= 1'b0; mr_len <= '0; mr_kind <= 1'b0; mr_slot <= '0; mr_sip <= '0; mr_sport <= '0;
            cmd_pend <= 1'b0; cmd <= '0; cmd_len <= '0;
            en <= 1'b0; my_ip <= '0; al_net <= '0; al_mask <= '0; listen <= 16'd51820; echo_port <= 16'd7;
            tx_dip <= '0; tx_dport <= '0; events <= '0; irq_en <= '0;
            meta <= '0; hdr <= '0; rtag <= '0; key <= '0; nonce_ctr <= '0; hsum <= '0; hsum_f <= '0;
            tw <= '0; t_len <= '0; meta_tx <= '0; hdr_tx <= '0;
            for (int i = 0; i < 6; i++) iw[i] <= '0;
        end else begin
            bump   <= '0;
            ev_set <= '0;
            js     = 1'b0;                // a job takes a slot this clock (jslot)
            jslot  = slot;
            case (st)
                // ---------------------------------------------------------------- pick a job
                IDLE: begin
                    if (rx_valid && (prio_rx || !cmd_pend)) begin
                        st <= RX_META; mi <= '0; prio_rx <= 1'b0; job_cmd <= 1'b0;
                    end else if (cmd_pend) begin
                        prio_rx <= 1'b1;
                        job_cmd <= 1'b1;
                        cw <= '0;
                        if (cmd == CMD_RAW && cmd_len == 11'd0) begin
                            st <= DONE_CMD;                          // nothing to send
                        end else if (cmd == CMD_RAW) begin
                            st <= TXM; tn <= '0; t_raw <= 1'b1; t_len <= cmd_len;
                            meta_tx <= {tx_dip, tx_dport, listen};
                        end else begin
                            st <= CP_MT; plen <= cmd_len;
                        end
                    end
                end
                // ---------------------------------------------------------------- receive
                RX_META: if (rx_valid) begin
                    mi <= mi + 4'd1;
                    meta[79 - 8*mi -: 8] <= rx_data;
                    if (mi == 4'd9) begin st <= RX_PAY; n <= '0; end
                    if (rx_last) st <= IDLE;                     // never: a datagram has metadata
                end
                RX_PAY: if (rx_valid) begin
                    n <= n + 11'd1;
                    if (n < 11'd16) hdr[8*n[3:0] +: 8] <= rx_data;
                    if (mode == M_DATA && n >= 11'd16 + clen) rtag[8*(n - 11'd16 - clen) +: 8] <= rx_data;
                    if (n == 11'd0) begin
                        // what is it? the type byte, the length, a free mailbox
                        if (!en || dport != listen) begin
                            mode <= M_DROP; drop_why <= ST_BAD;
                        end else if (rx_data >= 8'd1 && rx_data <= 8'd3) begin
                            if (mr_full) begin mode <= M_DROP; drop_why <= ST_HS_DROP; end
                            else mode <= M_HS;
                        end else if (rx_data == 8'd4 && ulen >= 11'd32) begin
                            mode <= M_DATA; clen <= ulen - 11'd32;
                        end else begin
                            mode <= M_DROP; drop_why <= ST_BAD;
                        end
                    end
                    if (mode == M_DATA && n == 11'd8) begin            // receiver index is in
                        if (hdr[31:8] != 24'd0 || !hit) begin mode <= M_DROP; drop_why <= ST_BAD; end
                        else begin slot <= hit_slot; js = 1'b1; jslot = hit_slot; end
                    end
                    if (mode == M_DATA && n == 11'd17 && !rp_ok_q) begin  // counter is in: replay?
                        mode <= M_DROP; drop_why <= ST_REPLAY;
                    end
                    if (rx_last) st <= RX_END;
                end
                RX_END: begin
                    st <= IDLE;
                    bump[ST_RX] <= 1'b1;
                    if (n != ulen && mode != M_DROP) begin             // truncated or overlong
                        bump[ST_BAD] <= 1'b1;
                    end else case (mode)
                        M_HS: begin
                            mr_full <= 1'b1; mr_len <= n; mr_kind <= 1'b0; mr_sip <= sip;
                            mr_sport <= sport; bump[ST_HS] <= 1'b1; ev_set[4] <= 1'b1;
                        end
                        M_DATA: begin
                            st <= KEY_RD; key_send <= 1'b0; ki <= '0; key_ret <= DEC;
                            nonce_ctr <= rctr;
                        end
                        default: bump[drop_why] <= 1'b1;
                    endcase
                end
                // ---------------------------------------------------------------- key fetch
                KEY_RD: begin                   // 8 words, one clock of read latency
                    ki <= ki + 4'd1;
                    if (ki != 4'd0) key[32 * 32'(ki - 4'd1) +: 32] <= kr_rdata;
                    if (ki == 4'd8) st <= key_ret;
                end
                // ---------------------------------------------------------------- decrypt
                DEC: if (ae_done) st <= DEC_CHK;
                DEC_CHK: begin
                    if (ae_tag != rtag) begin
                        bump[ST_AUTH] <= 1'b1;
                        st <= IDLE;
                    end else if (job_stale) begin           // the slot changed under the packet
                        bump[ST_NOKEY] <= 1'b1;
                        st <= IDLE;
                    end else begin
                        // authentic: accept the counter, learn the address, confirm the keypair
                        bump[ST_DATA_OK] <= 1'b1;
                        ev_set[0] <= 1'b1;
                        s_any[slot]  <= 1'b1;
                        s_top[slot]  <= rp_top_q;
                        s_bits[slot] <= rp_bits_q;
                        s_rxn[slot]  <= s_rxn[slot] + 32'd1;
                        s_conf[slot] <= 1'b1;
                        ep_ip   <= sip;
                        ep_port <= sport;
                        if (next_v && next_slot == slot) begin
                            send_slot <= slot; send_v <= 1'b1; next_v <= 1'b0;
                            ev_set[2] <= 1'b1;
                        end
                        if (clen == 11'd0) begin
                            bump[ST_KEEPALIVE] <= 1'b1;
                            st <= IDLE;
                        end else begin
                            st <= IN_RD; wi <= '0;
                        end
                    end
                end
                // ---------------------------------------------------------------- inner packet
                IN_RD: begin                    // words 0..5, one clock of read latency
                    wi <= wi + 3'd1;
                    if (wi != 3'd0) iw[wi - 3'd1] <= pb_rdata;
                    if (wi == 3'd6) st <= IN_CHK;
                end
                IN_CHK: begin
                    hsum <= hdr_sum(iw, 1'b0);
                    st <= IN_SUM;
                end
                IN_SUM: begin
                    // the same order of checks as wgpeer.board_reply
                    // (the addresses first: they are at bytes 12-19 whatever the header length,
                    // so a packet with IP options can't reach the CPU from outside the allowed IPs)
                    if (clen < 11'd20 || ip_vihl[7:4] != 4'd4)
                        ires <= R_DROP;
                    else if (ip_dst != my_ip || (ip_src & al_mask) != al_net)
                        ires <= R_DROP;
                    else if (ip_vihl != 8'h45)
                        ires <= R_CPU;
                    else if (ip_tot < 16'd20 || ip_tot > 16'(clen) || fold(hsum) != 16'hFFFF)
                        ires <= R_DROP;
                    else if (ip_frag[13:0] != 14'd0)
                        ires <= R_CPU;
                    else if (ip_proto == 8'd1 && ip_tot >= 16'd28 && icmp_type == 8'd8 && icmp_code == 8'd0)
                        ires <= R_ICMP;
                    else if (ip_proto == 8'd17 && ip_tot >= 16'd28 && udp_dport == echo_port)
                        ires <= R_UDP;
                    else
                        ires <= R_CPU;
                    hsum_f <= fold(hdr_sum(iw, 1'b1));
                    st <= IN_WR; wj <= '0;
                end
                IN_WR: begin
                    case (ires)
                        R_DROP: begin bump[ST_IN_DROP] <= 1'b1; st <= IDLE; end
                        R_CPU: begin
                            if (mr_full) begin bump[ST_CPU_DROP] <= 1'b1; st <= IDLE; end
                            else begin st <= CP_MR; cw <= '0; end
                        end
                        default: begin
                            wj <= wj + 4'd1;
                            if (wj == 4'd3) begin
                                bump[ST_ECHO] <= 1'b1;
                                plen <= 11'(ip_tot);
                                st <= ENC_CHK;
                            end
                        end
                    endcase
                end
                CP_MR: begin
                    cw <= cw + 9'd1;
                    if (cw == 9'((clen + 11'd3) >> 2)) begin
                        st <= IDLE;
                        mr_full <= 1'b1; mr_len <= clen; mr_kind <= 1'b1; mr_slot <= slot;
                        mr_sip <= sip; mr_sport <= sport;
                        bump[ST_IN_CPU] <= 1'b1; ev_set[4] <= 1'b1;
                    end
                end
                CP_MT: begin
                    cw <= cw + 9'd1;
                    if (cw == 9'((plen + 11'd3) >> 2)) st <= ENC_CHK;
                end
                // ---------------------------------------------------------------- encrypt + send
                ENC_CHK: begin
                    clen <= (plen + 11'd15) & ~11'd15;
                    cw   <= 9'(plen >> 2);
                    if (plen > 11'(MAXP)) begin
                        bump[ST_TOOBIG] <= 1'b1;
                        st <= job_cmd ? DONE_CMD : IDLE;
                    end else if (!send_ok) begin
                        bump[ST_NOKEY] <= 1'b1; ev_set[3] <= 1'b1;
                        st <= job_cmd ? DONE_CMD : IDLE;
                    end else begin
                        slot <= send_slot; js = 1'b1; jslot = send_slot;
                        nonce_ctr <= s_ctr[send_slot];
                        s_ctr[send_slot] <= s_ctr[send_slot] + 64'd1;
                        st <= ((plen & 11'd15) == 11'd0) ? KEY_RD : ENC_PAD;
                        key_send <= 1'b1; ki <= '0; key_ret <= ENC;
                    end
                end
                ENC_PAD: begin
                    cw <= cw + 9'd1;
                    if (cw == 9'(clen >> 2) - 9'd1) st <= KEY_RD;
                end
                ENC: if (ae_done && job_stale) begin       // the slot changed: never send it
                    bump[ST_NOKEY] <= 1'b1; ev_set[3] <= 1'b1;
                    st <= job_cmd ? DONE_CMD : IDLE;
                end else if (ae_done) begin
                    st <= TXM; tn <= '0; t_raw <= 1'b0; t_len <= clen;
                    meta_tx <= {ep_ip, ep_port, listen};
                    hdr_tx  <= {nonce_ctr, s_remote[slot], 32'd4};
                end
                TXM: if (!tx_full) begin
                    tn <= tn + 11'd1;
                    if (tn == 11'd7) begin
                        tn <= '0;
                        st <= t_raw ? (t_len == 0 ? DONE_CMD : TXW_RD) : TXH;
                    end
                end
                TXH: if (!tx_full) begin
                    tn <= tn + 11'd1;
                    if (tn == 11'd15) begin tn <= '0; st <= (t_len == 0) ? TXT : TXW_RD; end
                end
                TXW_RD: st <= TXW_LD;
                TXW_LD: begin tw <= t_raw ? mt_rdata : pb_rdata; tl <= tn[1:0]; st <= TXW_B; end
                TXW_B: if (!tx_full) begin
                    tn <= tn + 11'd1;
                    tl <= tl + 2'd1;
                    if (tn == t_len - 11'd1) begin
                        tn <= '0;
                        st <= t_raw ? DONE_CMD : TXT;
                    end else if (tl == 2'd3) begin
                        st <= TXW_RD;
                    end
                end
                TXT: if (!tx_full) begin
                    tn <= tn + 11'd1;
                    if (tn == 11'd15) begin
                        bump[ST_TX] <= 1'b1; ev_set[1] <= 1'b1;
                        st <= job_cmd ? DONE_CMD : IDLE;
                    end
                end
                DONE_CMD: begin
                    cmd_pend <= 1'b0; ev_set[5] <= 1'b1; st <= IDLE;
                end
                default: st <= IDLE;
            endcase

            // ---------------------------------------------------------------- CPU writes
            if (stb && we && adr[12:8] == 5'h00) begin
                case (adr[7:2])
                    6'h01: en <= dat_w[0];
                    6'h04: my_ip <= dat_w;
                    6'h05: al_net <= dat_w;
                    6'h06: al_mask <= dat_w;
                    6'h07: begin listen <= dat_w[15:0]; echo_port <= dat_w[31:16]; end
                    6'h08: ep_ip <= dat_w;
                    6'h09: ep_port <= dat_w[15:0];
                    6'h0A: begin send_slot <= dat_w[1:0]; send_v <= dat_w[8]; end
                    6'h0B: begin next_slot <= dat_w[1:0]; next_v <= dat_w[8]; end
                    6'h0C: if (!cmd_pend) begin
                               cmd_pend <= dat_w[1:0] != 2'd0; cmd <= dat_w[1:0]; cmd_len <= dat_w[26:16];
                           end
                    6'h0D: tx_dip <= dat_w;
                    6'h0E: tx_dport <= dat_w[15:0];
                    6'h12: mr_full <= 1'b0;                                // RX_DONE
                    6'h13: irq_en <= dat_w[7:0];
                    default: ;
                endcase
            end
            // slots: 0x400 + 0x20 s: +0 CTRL, +4 LOCAL, +8 REMOTE
            if (stb && we && adr[12:7] == 6'h08) begin
                case (adr[4:2])
                    3'd0: begin
                        s_valid[adr[6:5]] <= dat_w[0];
                        s_conf[adr[6:5]]  <= dat_w[2];
                        if (dat_w[1]) begin                                // fresh keypair
                            s_ctr[adr[6:5]] <= '0; s_any[adr[6:5]] <= 1'b0; s_top[adr[6:5]] <= '0;
                            s_bits[adr[6:5]] <= '0; s_rxn[adr[6:5]] <= '0;
                        end
                    end
                    3'd1: s_local[adr[6:5]]  <= dat_w;
                    3'd2: s_remote[adr[6:5]] <= dat_w;
                    default: ;
                endcase
            end
            // a key word written: the slot is off and its counters fresh, so a new key can never
            // be used with an old keypair's send counter (nonce) or replay window
            if (cpu_key_we) begin
                s_valid[adr[7:6]] <= 1'b0; s_conf[adr[7:6]] <= 1'b0;
                s_ctr[adr[7:6]] <= '0; s_any[adr[7:6]] <= 1'b0; s_top[adr[7:6]] <= '0;
                s_bits[adr[7:6]] <= '0; s_rxn[adr[7:6]] <= '0;
            end
            if (js)               job_stale <= cpu_slot_wr && cpu_wr_slot == jslot;
            else if (cpu_slot_wr && cpu_wr_slot == slot) job_stale <= 1'b1;
            events <= (events & ~((stb && we && adr[12:2] == 11'h03) ? dat_w[7:0] : 8'h00)) | ev_set;
        end
    end

    // statistics
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) for (int i = 0; i < NST; i++) stat[i] <= '0;
        else        for (int i = 0; i < NST; i++) if (bump[i]) stat[i] <= stat[i] + 16'd1;

    // =================================================================== CPU reads
    assign cpu_mt_we  = stb && we && adr[12:11] == 2'b10;                   // 0x1000-0x17FF
    assign cpu_key_we = stb && we && adr[12:8] == 5'h01;                    // 0x0100-0x01FF
    assign mr_raddr   = adr[10:2];

    logic [31:0] reg_q, rd_v;
    logic [1:0]  rsel_q;                  // 0: register, 1: MB_RX, 2: MB_TX
    always_comb begin
        logic [31:0] v;
        v = '0;
        if (adr[12:8] == 5'h00) begin
            case (adr[7:2])
                6'h00: v = ID;
                6'h01: v = {31'd0, en};
                6'h02: v = {29'd0, send_ok, cmd_pend, mr_full};
                6'h03: v = {24'd0, events};
                6'h04: v = my_ip;
                6'h05: v = al_net;
                6'h06: v = al_mask;
                6'h07: v = {echo_port, listen};
                6'h08: v = ep_ip;
                6'h09: v = {16'd0, ep_port};
                6'h0A: v = {23'd0, send_v, 6'd0, send_slot};
                6'h0B: v = {23'd0, next_v, 6'd0, next_slot};
                6'h0C: v = {5'd0, cmd_len, 14'd0, cmd};
                6'h0D: v = tx_dip;
                6'h0E: v = {16'd0, tx_dport};
                6'h0F: v = {13'd0, mr_slot, mr_kind, 5'd0, mr_len};
                6'h10: v = mr_sip;
                6'h11: v = {16'd0, mr_sport};
                6'h13: v = {24'd0, irq_en};
                default: if (adr[7:2] >= 6'h20 && adr[7:2] < 6'h20 + 6'(NST)) v = {16'd0, stat[4'(adr[7:2] - 6'h20)]};
            endcase
        end else if (adr[12:7] == 6'h08) begin
            case (adr[4:2])
                3'd0: v = {29'd0, s_conf[adr[6:5]], 1'b0, s_valid[adr[6:5]]};
                3'd1: v = s_local[adr[6:5]];
                3'd2: v = s_remote[adr[6:5]];
                3'd3: v = s_ctr[adr[6:5]][31:0];
                3'd4: v = s_ctr[adr[6:5]][63:32];
                3'd5: v = s_rxn[adr[6:5]];
                default: ;
            endcase
        end
        // 0x0100-0x01FF (keys) read as 0
        rd_v = v;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack <= 1'b0; reg_q <= '0; rsel_q <= '0;
        end else begin
            ack    <= stb;
            reg_q  <= stb ? rd_v : reg_q;
            rsel_q <= adr[12:11] == 2'b01 ? 2'd1 : adr[12:11] == 2'b10 ? 2'd2 : 2'd0;
        end
    end
    assign dat_r = (rsel_q == 2'd1) ? mr_rdata : (rsel_q == 2'd2) ? mt_cdata : reg_q;
    assign irq   = |(events & irq_en);
endmodule
