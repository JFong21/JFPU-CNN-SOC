// Board-level bench: nexys_a7_ef_top driven only through its pins. A script from dv/test_ef.py
// says what to do, one command per line:
//   tx <hex bytes>        send bytes to the board's UART (1 Mbaud, 8N1)
//   rx <hex bytes>        expect exactly these bytes back (fails on anything else or a timeout)
//   rxn <n>               receive n bytes, write them to the output file as one hex line
//   in <hex>              {BTND, BTNR, BTNL, BTNU, BTNC, SW[15:0]}
//   wait <clocks>
//   expect <hex>          {LED16_R, LED16_G, DP..CA, AN, LED} must equal this (16+8+8+2 bits)
//   run <n>               n fabric cycles from the vector file (+vec, one 21-bit hex 'in' value
//                         per line): apply after a fabric clock edge, write the outputs seen
//                         just before the next one. The first line written is 'pre <k>': the
//                         fabric clock edges since the design started (the reference runs k
//                         cycles with the inputs as they were before the vectors start; the
//                         board top's input register delays every vector one fabric clock)
//   break                 hold the UART line low for 20 bit times (garbage the PC might send)
//   quiet <clocks>        no byte may arrive during this time
module ef_board_tb;
    localparam int BIT = 100;
    logic CLK100MHZ = 0, CPU_RESETN = 0, UART_TXD_IN = 1, UART_RXD_OUT;
    logic [15:0] SW = 0;
    logic BTNC = 0, BTNU = 0, BTNL = 0, BTNR = 0, BTND = 0;
    logic [15:0] LED;
    logic [7:0] AN;
    logic CA, CB, CC, CD, CE, CF, CG, DP, LED16_G, LED16_R;
    nexys_a7_ef_top #(.BIT_CLKS(BIT), .TIMEOUT_BITS(3000)) dut (.*);
    always #5 CLK100MHZ = ~CLK100MHZ;

    wire [33:0] outs = {LED16_R, LED16_G, DP, CG, CF, CE, CD, CC, CB, CA, AN, LED};

    // receiver: queue of bytes from the board
    byte unsigned rxq[$];
    byte unsigned rb;
    initial forever begin
        @(negedge UART_RXD_OUT);
        repeat (BIT / 2) @(posedge CLK100MHZ);
        if (UART_RXD_OUT == 0) begin
            for (int i = 0; i < 8; i++) begin
                repeat (BIT) @(posedge CLK100MHZ);
                rb[i] = UART_RXD_OUT;
            end
            repeat (BIT) @(posedge CLK100MHZ);
            if (UART_RXD_OUT != 1) $fatal(1, "framing error from the board");
            rxq.push_back(rb);
        end
    end

    task automatic send(byte unsigned b);
        UART_TXD_IN = 0; repeat (BIT) @(posedge CLK100MHZ);
        for (int i = 0; i < 8; i++) begin UART_TXD_IN = b[i]; repeat (BIT) @(posedge CLK100MHZ); end
        UART_TXD_IN = 1; repeat (BIT) @(posedge CLK100MHZ);
    endtask

    task automatic get(output byte unsigned b);
        int t = 0;
        while (rxq.size() == 0) begin
            @(posedge CLK100MHZ);
            t++;
            if (t > 400000) $fatal(1, "timeout waiting for a byte from the board");
        end
        b = rxq.pop_front();
    endtask

    function automatic string drop(string s);
        int p = 0;
        while (p < s.len() && s[p] == " ") p++;
        while (p < s.len() && s[p] != " " && s[p] != "\n") p++;
        return s.substr(p, s.len() - 1);
    endfunction

    // fabric clock edges since the last global set/reset (the design's cycle number)
    int fcyc;
    always @(posedge CLK100MHZ)
        if (dut.u_loader.gsr) fcyc <= 0; else if (dut.u_loader.ce) fcyc <= fcyc + 1;

    // What the fabric's timing assumes (flow/sta.py's div; scripts/fabric_sta.tcl times fabric
    // paths as div-clock multicycles; the board XDC leaves their setup untimed), checked every
    // clock of every test: a fabric flip-flop loads (ce without gsr) only when ghigh has been low
    // and no restart (gsr) has come for at least SETTLE + div clocks (scripts/fabric_sta.tcl's
    // budget for paths from ghigh), and the last load, a restart included, was at least div
    // clocks ago (div >= 4, the loaded bitstream's). And readback pauses the design: every
    // fabric flip-flop is the same after it as before, and the pins hold still during it.
    logic [255:0] fq, fq_rb;
    logic [33:0]  outs_rb;
    for (genvar t = 0; t < 64; t++) begin : g_fq
        for (genvar k = 0; k < 4; k++) begin : g_k
            assign fq[t * 4 + k] = dut.u_fab.g_y[t / 8].g_x[t % 8].u_tile.g_ble[k].q;
        end
    end
    int gl = 0, cl = 100;
    logic hold_q = 0;
    always @(posedge CLK100MHZ) begin
        gl = (dut.u_loader.ghigh || dut.u_loader.gsr) ? 0 : gl + 1;
        cl = dut.u_loader.gsr ? 0 : cl + 1;      // a restart (gsr) loads every flip-flop too
        if (dut.u_loader.ce && !dut.u_loader.gsr) begin
            if (gl < dut.u_loader.SETTLE + dut.u_loader.div)
                $fatal(1, "fabric flip-flops load only %0d clocks after ghigh fell or a restart (settle %0d + div %0d)",
                       gl, dut.u_loader.SETTLE, dut.u_loader.div);
            if (cl < 4 || cl < dut.u_loader.div)
                $fatal(1, "fabric flip-flops load %0d clocks after the last load (div %0d)", cl, dut.u_loader.div);
            cl = 0;
        end
        if (dut.u_loader.st == 0 /* S_IDLE */ && dut.u_loader.rx_v && dut.u_loader.rx_d == "R")
            $display("readback at fabric clock phase %0d of %0d", dut.u_loader.dcnt, dut.u_loader.div);
        hold_q <= dut.u_loader.hold;
        if (dut.u_loader.hold && !hold_q) begin fq_rb <= fq; outs_rb <= outs; end
        if (dut.u_loader.hold && hold_q && dut.u_loader.done && outs !== outs_rb)
            $fatal(1, "the pins changed during readback: %09h, were %09h", outs, outs_rb);
        if (!dut.u_loader.hold && hold_q && dut.u_loader.done && fq !== fq_rb)
            $fatal(1, "readback changed the design's flip-flops");
    end

    string fs, fv, fo, cmd, line;
    byte unsigned b;
    int fi, fvi, fout, r, n, ln;
    logic [63:0] x;
    initial begin
        if (!$value$plusargs("script=%s", fs) || !$value$plusargs("out=%s", fo)) $fatal(1, "need +script= +out=");
        void'($value$plusargs("vec=%s", fv));
        fi = $fopen(fs, "r"); fout = $fopen(fo, "w");
        repeat (20) @(posedge CLK100MHZ);
        CPU_RESETN = 1;
        repeat (20) @(posedge CLK100MHZ);
        ln = 0;
        while ($fgets(line, fi)) begin
            ln++;
            r = $sscanf(line, "%s", cmd);
            if (r != 1) continue;
            line = line.substr(cmd.len(), line.len() - 1);
            if (cmd == "tx") begin
                while ($sscanf(line, "%h", x) == 1) begin
                    send(x[7:0]);
                    line = drop(line);
                end
            end else if (cmd == "rx") begin
                while ($sscanf(line, "%h", x) == 1) begin
                    get(b);
                    if (b != x[7:0]) $fatal(1, "line %0d: got byte %02x, want %02x", ln, b, x[7:0]);
                    line = drop(line);
                end
            end else if (cmd == "rxn") begin
                void'($sscanf(line, "%d", n));
                for (int i = 0; i < n; i++) begin
                    get(b);
                    $fwrite(fout, "%02x", b);
                end
                $fwrite(fout, "\n");
            end else if (cmd == "in") begin
                void'($sscanf(line, "%h", x));
                {BTND, BTNR, BTNL, BTNU, BTNC, SW} = x[20:0];
            end else if (cmd == "wait") begin
                void'($sscanf(line, "%d", n));
                repeat (n) @(posedge CLK100MHZ);
            end else if (cmd == "expect") begin
                void'($sscanf(line, "%h", x));
                if (outs !== x[33:0]) $fatal(1, "line %0d: outputs %09h, want %09h", ln, outs, x[33:0]);
            end else if (cmd == "quiet") begin
                void'($sscanf(line, "%d", n));
                repeat (n) @(posedge CLK100MHZ);
                if (rxq.size() != 0) $fatal(1, "line %0d: unexpected byte %02x", ln, rxq[0]);
            end else if (cmd == "break") begin
                UART_TXD_IN = 0; repeat (20 * BIT) @(posedge CLK100MHZ); UART_TXD_IN = 1;
                repeat (2 * BIT) @(posedge CLK100MHZ);
            end else if (cmd == "run") begin
                void'($sscanf(line, "%d", n));
                fvi = $fopen(fv, "r");
                for (int i = 0; i < n; i++) begin
                    // apply right after a fabric clock enable; the synchronizer adds 2 clocks
                    if (i == 0) begin
                        @(posedge CLK100MHZ iff dut.u_loader.ce);
                        #1 $fwrite(fout, "pre %0d\n", fcyc);
                    end
                    void'($fscanf(fvi, "%h\n", x));
                    {BTND, BTNR, BTNL, BTNU, BTNC, SW} = x[20:0];
                    // sample the pins in the clock before the next fabric edge (the synchronizer's 2
                    // clocks fit in div >= 4; the outputs are registered once)
                    do begin @(posedge CLK100MHZ); #1; end while (!dut.u_loader.ce);
                    $fwrite(fout, "%09h\n", outs);
                end
                $fclose(fvi);
            end else $fatal(1, "line %0d: unknown command %s", ln, cmd);
        end
        $fclose(fout);
        $finish;
    end
endmodule
