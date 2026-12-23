// am_tx alone: write a message, send it, log every sample and every modulator bit.
//   +MSG=<hex file of bytes> +LEN=<n> +MODE=<m> +VOL=<v> +OUT=<log> +GO_AT=<clock>
// Log lines: "S <x>" per sample period, "B <bits of the period as 32 chars>".
module am_tx_tb #(parameter MEM = ".")();
    logic clk = 0, rst_n = 0;
    always #5 clk = !clk;
    logic mw_en = 0; logic [6:0] mw_addr = 0; logic [7:0] mw_data = 0;
    logic go = 0; logic [7:0] len; logic [1:0] mode, vol;
    logic busy, smp_v, ds_v, aud;
    logic signed [15:0] smp;
    am_tx #(.COS_INIT ({MEM, "/am_cos.hex"}), .PRE_INIT ({MEM, "/am_pre.hex"}),
            .REF_INIT ({MEM, "/am_ref.hex"}), .ILV_INIT ({MEM, "/am_ilv.hex"})) dut (.*);

    logic [7:0] msg [128];
    int l, md, vl, go_at, fd, periods;
    string mfile, ofile;
    string bits;

    task automatic tick(); @(posedge clk); #1; endtask

    initial begin
        if (!$value$plusargs("MSG=%s", mfile)) $fatal(1, "MSG");
        if (!$value$plusargs("OUT=%s", ofile)) $fatal(1, "OUT");
        void'($value$plusargs("LEN=%d", l));
        void'($value$plusargs("MODE=%d", md));
        void'($value$plusargs("VOL=%d", vl));
        if (!$value$plusargs("GO_AT=%d", go_at)) go_at = 5000;
        $readmemh(mfile, msg);
        len = 8'(l); mode = 2'(md); vol = 2'(vl);
        fd = $fopen(ofile, "w");
        repeat (3) tick();
        rst_n = 1;
        for (int i = 0; i < l; i++) begin
            mw_en = 1; mw_addr = 7'(i); mw_data = msg[i]; tick();
        end
        mw_en = 0;
        while ($time < go_at * 10) tick();
        go = 1; tick(); go = 0;
        wait (busy);
        wait (!busy);
        repeat (2 * 2048) tick();
        $fclose(fd);
        $finish;
    end

    always @(posedge clk) begin
        #2;
        if (smp_v) begin
            if (bits.len() > 0) $fwrite(fd, "B %s\n", bits);
            bits = "";
            $fwrite(fd, "S %0d\n", smp);
        end
        if (ds_v) bits = {bits, aud ? "1" : "0"};
    end
endmodule
