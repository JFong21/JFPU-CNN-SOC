// vga_overlay with a frame RAM model, for dv/tests/test_vga_overlay.py.
//
// A whole frame is 840k vclk cycles, too many for a cocotb await each, so the testbench does the
// bulk work: mem_load reads the frame RAM image from +FRAME=<file> ($readmemh), and dump_go
// writes the next whole frame, from pixel (0, 0) (sof) for 800 x 525 pixel clocks, one hex
// line each, {vs, hs, r, g, b}, to +DUMP=<file>, then toggles dump_done. The Python model
// renders the same frame and compares every clock.
//
// The frame RAM's port B is shared with the camera and Ethernet writers, which win: steal is the
// chance in 256 that a cycle is taken by a writer, from an LFSR. It also counts the reads granted
// and the most cycles any one row's fetch took (rows_max).
`timescale 1ns/1ps
module vga_overlay_tb #(
    parameter int CLK_NS = 10
)(
    input  logic        rst_n,
    input  logic        stb,
    input  logic        we,
    input  logic [31:0] adr,
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    output logic        ack,
    output logic [31:0] dat_r,
    input  logic        mem_load,          // toggle
    input  logic [7:0]  steal,
    input  logic        dump_go,           // toggle
    output logic        dump_done,         // toggles when the dump file is closed
    output logic [31:0] reads,
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs, sof
);
    logic clk = 1'b0, vclk = 1'b0;
    initial forever #(CLK_NS / 2.0) clk = !clk;
    initial begin #3; forever #10 vclk = !vclk; end

    logic [31:0] mem [14400];
    logic        load_q = 1'b0;
    string       frame_file, dump_file;
    initial begin
        if (!$value$plusargs("FRAME=%s", frame_file)) frame_file = "frame.hex";
        if (!$value$plusargs("DUMP=%s", dump_file))   dump_file  = "dump.hex";
    end
    always @(posedge vclk) begin
        load_q <= mem_load;
        if (mem_load != load_q) $readmemh(frame_file, mem);
    end

    logic        rd_req, rd_gnt;
    logic [13:0] rd_addr;
    logic [31:0] rd_data;
    logic [15:0] lfsr = 16'hACE1;
    always @(posedge vclk) lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
    assign rd_gnt = rd_req && !(lfsr[7:0] < steal);
    always @(posedge vclk) begin
        if (rd_gnt) rd_data <= mem[rd_addr];
        else        rd_data <= 32'hDEADBEEF;   // only the granted cycle's word may be used
    end
    always @(posedge vclk or negedge rst_n)
        if (!rst_n) reads <= '0;
        else if (rd_gnt) reads <= reads + 32'd1;

    vga_overlay #(.FW(14)) u_dut (
        .clk, .rst_n, .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r,
        .vclk, .rd_req, .rd_addr, .rd_gnt, .rd_data,
        .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs, .sof
    );

    // ---- dump ---------------------------------------------------------------------------------
    int   fd, n;
    logic go_q = 1'b0, armed = 1'b0, active = 1'b0;
    initial dump_done = 1'b0;
    always @(posedge vclk) begin
        go_q <= dump_go;
        if (dump_go != go_q) armed <= 1'b1;
        // outputs change on the vclk edge where u_dut.ce was high; sample on the next one
        if (u_dut.ce == 1'b0) begin
            if (armed && sof) begin
                armed <= 1'b0; active <= 1'b1; n = 0;
                fd = $fopen(dump_file, "w");
            end
            if ((armed && sof) || active) begin
                $fwrite(fd, "%04x\n", {vga_vs, vga_hs, vga_r, vga_g, vga_b});
                n = n + 1;
                if (n == 800 * 525) begin
                    $fclose(fd);
                    active <= 1'b0;
                    dump_done <= !dump_done;
                end
            end
        end
    end
endmodule
