// Fabric-level bench: shift a bitstream's payload into ef_fabric's chain, then run one fabric
// clock per input vector and record the output pads. dv/test_ef.py writes the files and compares
// the outputs with the design's own Verilog (Icarus) and with the fabric model.
//   +bits=<file>   payload bytes, hex, one per line (chain bit b = byte b>>3, bit b&7)
//   +vec=<file>    first line: count; then one pad_in vector per line, hex
//   +out=<file>    pad_out per cycle, hex, sampled before the fabric clock edge
//   +readback      also rotate the chain once after loading and check it came back unchanged
module ef_fabric_tb;
    localparam int NPAD = 2 * (8 + 8) * 6;
    logic clk = 0, ce = 0, gsr = 1, ghigh = 1, cfg_shift = 0, cfg_din = 0, cfg_dout;
    logic [NPAD-1:0] pad_in = '0, pad_out, pad_oe;
    ef_fabric dut (.*);
    localparam int NB = 8 * 8 * (4 * 18 + 4 * 4 * 5 + 4 * 6 * 5) + NPAD;   // ef_fabric NB, default parameters
    always #5 clk = ~clk;

    logic [7:0] bytes_ [NB/8];
    string fb, fv, fo;
    int fi, fout, n, r;
    logic [NPAD-1:0] v;
    logic [NB-1:0] snap;
    initial begin
        if (!$value$plusargs("bits=%s", fb) || !$value$plusargs("vec=%s", fv) || !$value$plusargs("out=%s", fo))
            $fatal(1, "need +bits= +vec= +out=");
        $readmemh(fb, bytes_);
        @(negedge clk);
        cfg_shift = 1;
        for (int b = 0; b < NB; b++) begin
            cfg_din = bytes_[b >> 3][b & 7];
            @(negedge clk);
        end
        cfg_shift = 0;
        if ($test$plusargs("readback")) begin
            snap = dut.cfg;
            cfg_shift = 1;
            for (int b = 0; b < NB; b++) begin
                if (cfg_dout !== bytes_[b >> 3][b & 7]) $fatal(1, "readback bit %0d wrong", b);
                cfg_din = cfg_dout;
                @(negedge clk);
            end
            cfg_shift = 0;
            if (dut.cfg !== snap) $fatal(1, "readback changed the configuration");
        end
        ghigh = 0;
        @(negedge clk); gsr = 0;
        fi = $fopen(fv, "r"); fout = $fopen(fo, "w");
        r = $fscanf(fi, "%d\n", n);
        for (int i = 0; i < n; i++) begin
            r = $fscanf(fi, "%h\n", v);
            pad_in = v;
            @(negedge clk);
            $fwrite(fout, "%h\n", pad_out);
            ce = 1;
            @(negedge clk);
            ce = 0;
        end
        $fclose(fout);
        $finish;
    end
endmodule
