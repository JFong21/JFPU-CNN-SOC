// Block testbench of kv_engine: kv_engine + ddr_bridge + the MIG model (its own 81.25 MHz
// ui_clk). Datagrams from a file go in on the stack's app port (m_*); the datagrams the engine
// sends (s_*) go to a file; at the end the modelled DDR2 is written out word by word so the test
// can compare it with the reference model's memory. The testbench plays the stack's side of the
// contract (netstack/rtl/net_engine.sv): it never starts handing a datagram over while s_tvalid
// is up, and checks every clock that s_* hold still until taken.
//   +in=<file>     lines "<now> <dport> <sip hex> <sport> <len>" then len hex bytes
//   +out=<file>    lines "<dip hex> <dport> <sport> <len> <hex bytes...>", and "DROP <n>" when
//                  the engine dropped the n-th input datagram (counted from 0)
//   +mem=<file>    the DDR2 words at the end, "<word index hex> <128-bit hex>", non-zero ones
//   +gap=<pct>     clocks without m_tvalid inside a datagram
//   +stall=<pct>   clocks without s_tready
//   +quiet=<0|1>   wait for the engine to finish each request before the next (default 1)
//   +seed=<n>
`timescale 1ns/1ps
module kv_tb #(
    parameter int HB     = 6,
    parameter int PW     = 8,
    parameter int NPAGES = 8,
    parameter int SWEEP  = 16,
    parameter int MEM_AW = 12,
    parameter int DDR_STALL = 0
);
    import net_pkg::*;
    logic clk = 1'b0, ui_clk = 1'b0, rst_n = 1'b0;
    always #10 clk = !clk;                   // 50 MHz (the RMII clock)
    always #6.154 ui_clk = !ui_clk;          // 81.25 MHz

    logic         m_tvalid = 1'b0, m_tready, m_tlast = 1'b0;
    logic [7:0]   m_tdata = '0;
    udp_rx_meta_t m_tuser = '0;
    logic         s_tvalid, s_tready = 1'b0, s_tlast;
    logic [7:0]   s_tdata;
    udp_tx_meta_t s_tuser;
    logic [31:0]  now_s = 32'd2;
    bit           delivering = 1'b0;
    logic         ready;
    logic [15:0]  n_req, n_sent;

    logic         c_valid, c_ready, c_we, r_valid, calib, link_rst_n;
    logic [22:0]  c_addr;
    logic [127:0] c_wdata, r_data;
    logic [15:0]  c_wbe;

    kv_engine #(.HB (HB), .PW (PW), .NPAGES (NPAGES), .SWEEP (SWEEP)) dut (
        .clk, .rst_n (rst_n && link_rst_n), .now_s,
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .rx_pend (delivering), .tx_wire (1'b0),
        .calib, .c_valid, .c_ready, .c_we, .c_addr, .c_wdata, .c_wbe, .r_valid, .r_data,
        .ready, .busy, .n_req, .n_sent, .stats ()
    );

    logic [26:0]  app_addr;
    logic [2:0]   app_cmd;
    logic         app_en, app_rdy, app_wdf_wren, app_wdf_end, app_wdf_rdy, app_rd_data_valid;
    logic [127:0] app_wdf_data, app_rd_data;
    logic [15:0]  app_wdf_mask;
    logic         ui_rst, ui_calib;
    logic [3:0]   por = '0;
    logic         por_init = 1'b1;               // a falling edge on the MIG model's reset at 1 ns,
    initial #1 por_init = 1'b0;                  // so its reset (and the bridge's) is clean from the start
    ddr_bridge u_bridge (
        .clk, .rst_n, .c_valid, .c_ready, .c_we, .c_addr, .c_wdata, .c_wbe, .r_valid, .r_data,
        .calib, .link_rst_n,
        .ui_clk, .ui_rst, .init_calib_complete (ui_calib),
        .app_addr, .app_cmd, .app_en, .app_rdy, .app_wdf_data, .app_wdf_mask, .app_wdf_wren,
        .app_wdf_end, .app_wdf_rdy, .app_rd_data, .app_rd_data_valid
    );
    always_ff @(posedge ui_clk) if (!(&por)) por <= por + 4'd1;
    mig_ui_model #(.MEM_AW (MEM_AW), .STALL_PCT (DDR_STALL)) u_mig (
        .ui_clk, .sys_rst_n (por_init || &por), .ui_clk_sync_rst (ui_rst), .init_calib_complete (ui_calib),
        .app_addr, .app_cmd, .app_en, .app_rdy, .app_wdf_data, .app_wdf_mask, .app_wdf_wren,
        .app_wdf_end, .app_wdf_rdy, .app_rd_data, .app_rd_data_valid,
        .n_reads (), .n_writes (), .n_row_miss (), .n_refresh ()
    );

    int gap_pct = 0, stall_pct = 0, seed = 1, quiet = 1, fo, n_in = 0;
    longint cyc = 0, maxcyc = 50_000_000;
    always @(posedge clk) begin
        cyc <= cyc + 1;
        if (cyc == maxcyc) begin
            $display("TIMEOUT cycle %0d: ready %0d store st %0d cmd st %0d rx full %b tx full %b sending %0d calib %0d link %0d",
                     cyc, ready, dut.u_store.st, dut.u_cmd.st, dut.u_rx.full, dut.u_tx.full, dut.u_tx.sending,
                     calib, link_rst_n);
            $finish;
        end
    end

    // ---- the engine's datagrams ------------------------------------------------------------------
    byte unsigned ob [2048];
    int  on = 0;
    always @(negedge clk) begin
        s_tready = !delivering && ($urandom_range(99) >= stall_pct);
        if (s_tvalid && s_tready) begin
            ob[on] = s_tdata;
            on = on + 1;
            if (s_tlast) begin
                $fwrite(fo, "%08x %0d %0d %0d", s_tuser.dip, s_tuser.dport, s_tuser.sport, on);
                for (int i = 0; i < on; i++) $fwrite(fo, " %02x", ob[i]);
                $fwrite(fo, "\n");
                on = 0;
            end
        end
    end

    // ---- the stack's rules, every clock ----------------------------------------------------------------
    logic         s_wait = 1'b0, s_tlast_q;
    logic [7:0]   s_tdata_q;
    udp_tx_meta_t s_tuser_q;
    int           n_rule = 0;
    always @(negedge clk) if (rst_n) begin
        if (s_wait && !(s_tvalid && s_tdata == s_tdata_q && s_tlast == s_tlast_q && s_tuser == s_tuser_q)) begin
            $display("RULE %0d: s_* changed before it was taken", cyc); n_rule++;
        end
        if (m_tvalid && !m_tready) begin $display("RULE %0d: m_tready low", cyc); n_rule++; end
        if (s_tvalid && on == 0 && delivering) begin $display("RULE %0d: s_tvalid while delivering", cyc); n_rule++; end
    end
    always @(posedge clk) begin
        s_wait <= s_tvalid && !s_tready;
        s_tdata_q <= s_tdata; s_tlast_q <= s_tlast; s_tuser_q <= s_tuser;
    end
    int trace = 0;
    initial void'($value$plusargs("trace=%d", trace));
    always @(posedge clk) if (trace != 0) begin
        if (dut.u_cmd.rq_done) $display("%0d cmd done, wp %0d", cyc, dut.u_cmd.wp);
        if (dut.u_cmd.op_v) $display("%0d op %0d", cyc, dut.u_cmd.op);
        if (dut.u_store.done) $display("%0d store done hit %0d oom %0d", cyc, dut.u_store.hit, dut.u_store.oom);
        if (m_tvalid && m_tlast) $display("%0d in last, cnt %0d wslot %0d", cyc, dut.u_rx.cnt, dut.u_rx.wslot);
        if (trace > 1 && !dut.u_cmd.idle) $display("%0d cmd st %s ra_q %0d", cyc, dut.u_cmd.st.name(), dut.u_cmd.ra_q);
    end
    // a dropped datagram (counted at its first byte)
    always @(posedge clk) if (rst_n && ready && dut.u_rx.ev_drop) $fwrite(fo, "DROP %0d\n", n_in - 1);

    logic idle, busy;
    assign idle = !busy && dut.u_rx.full == '0;

    // ---- datagrams in --------------------------------------------------------------------------------
    initial begin
        string fin, fout, fmem;
        int fd, dport, sport, len, r, fm;
        int unsigned sip, t;
        byte unsigned b [2048];
        if (!$value$plusargs("in=%s", fin)) $fatal(1, "+in=");
        if (!$value$plusargs("out=%s", fout)) $fatal(1, "+out=");
        void'($value$plusargs("gap=%d", gap_pct));
        void'($value$plusargs("stall=%d", stall_pct));
        void'($value$plusargs("seed=%d", seed));
        void'($value$plusargs("quiet=%d", quiet));
        void'($value$plusargs("maxcyc=%d", maxcyc));
        void'($urandom(seed));
        fd = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        while (!ready) @(posedge clk);
        forever begin
            r = $fscanf(fd, "%d %d %h %d %d", t, dport, sip, sport, len);
            if (r != 5) break;
            for (int i = 0; i < len; i++) r = $fscanf(fd, "%h", b[i]);
            @(negedge clk);
            while (s_tvalid) @(negedge clk);
            now_s = t;
            delivering = 1'b1;
            n_in++;
            m_tuser = '{sip: sip, sport: 16'(sport), dport: 16'(dport), len: 11'(len)};
            for (int i = 0; i < len; i++) begin
                while ($urandom_range(99) < gap_pct) begin m_tvalid = 1'b0; @(negedge clk); end
                m_tvalid = 1'b1; m_tdata = b[i]; m_tlast = i == len - 1;
                @(negedge clk);
            end
            m_tvalid = 1'b0; m_tlast = 1'b0;
            delivering = 1'b0;
            repeat ($urandom_range(3)) @(negedge clk);
            if (quiet) while (!idle) @(negedge clk);
            if (trace != 0) $display("%0d input %0d done", cyc, n_in);
        end
        while (!idle) @(negedge clk);
        repeat (200) @(negedge clk);
        if (n_rule != 0) $display("RULES BROKEN %0d", n_rule);
        if ($value$plusargs("mem=%s", fmem)) begin
            fm = $fopen(fmem, "w");
            for (int w = 0; w < (1 << MEM_AW); w++)
                if (u_mig.mem[w] != '0) $fwrite(fm, "%x %032x\n", w, u_mig.mem[w]);
            $fclose(fm);
        end
        $fclose(fo);
        $display("DONE cycles %0d requests %0d sent %0d", cyc, n_req, n_sent);
        $finish;
    end
endmodule
