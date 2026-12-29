// One tile of the many-core chip (docs/learn/66): an RV32IM core with its own instruction
// and data memories (block RAM: 8 KiB and 16 KiB), and its network interface. The core's
// IO window (0x1xxx_xxxx) holds the network interface at 0x1000_0000; with EXT, every other
// IO address goes out the ext_* port (tile 0: the UART at 0x1700_0000), else it reads 0.
// The tile's number, y*W + x, is the core's mhartid.
module mc_tile import noc_pkg::*; #(
    parameter int    W         = 4,
    parameter int    H         = 4,
    parameter int    X         = 0,
    parameter int    Y         = 0,
    parameter        HEX       = "",
    parameter int    IMEM_WORDS = 2048,  // 8 KiB of instructions
    parameter int    DMEM_WORDS = 4096,  // 16 KiB of data (fw/link.ld)
    parameter bit    M_EXT     = 1'b1,
    parameter bit    EXT       = 1'b0,
    parameter int    TXW       = 64,
    parameter int    RXW       = 512
)(
    input  logic        clk,
    input  logic        rst_n,
    output logic        inj_valid,
    input  logic        inj_ready,
    output flit_t       inj_flit,
    input  logic        ej_valid,
    output logic        ej_ready,
    input  flit_t       ej_flit,
    output logic        led,
    // EXT: the rest of the IO window
    output logic        ext_stb,
    output logic        ext_we,
    output logic [31:0] ext_adr,
    output logic [31:0] ext_dat_w,
    output logic [3:0]  ext_sel,
    input  logic        ext_ack,
    input  logic [31:0] ext_dat_r
);
    logic        cyc, stb, we, ack, stall;
    logic [31:0] adr, dat_w, dat_r;
    logic [3:0]  sel;

    rv32i_core #(
        .IMEM_HEXFILE (HEX),
        .DMEM_HEXFILE (HEX),
        .IMEM_WORDS   (IMEM_WORDS),
        .DMEM_WORDS   (DMEM_WORDS),
        .IMEM_SYNC    (1),
        .DMEM_SYNC    (1),
        .IO_BASE      (32'h1000_0000),
        .IO_MASK      (32'hF000_0000),
        .TIMER_EN     (1'b0),
        .M_EXT        (M_EXT),
        .NN_EXT       (1'b0),
        .BTB_ENTRIES  (0),
        .DEBUG        (1'b0),
        .HART_ID      (Y*W + X),
        .RF_RESET     (1'b0)             // registers in LUT RAM: ~1,100 LUTs less per tile (guide 66.9)
    ) u_cpu (
        .clk, .rst_n,
        .irq_ext_i   (1'b0),
        .wb_cyc_o    (cyc),
        .wb_stb_o    (stb),
        .wb_we_o     (we),
        .wb_adr_o    (adr),
        .wb_dat_o    (dat_w),
        .wb_sel_o    (sel),
        .wb_ack_i    (ack),
        .wb_dat_i    (dat_r),
        .wb_stall_i  (stall),
        .dbg_rst_n   (rst_n),
        .jtag_tck    (1'b0),
        .jtag_tms    (1'b0),
        .jtag_tdi    (1'b0),
        .jtag_tdo    (),
        .ndmreset_o  (),
        .m_valid     (),
        .m_ready     (1'b0),
        .m_we        (),
        .m_addr      (),
        .m_wdata     (),
        .m_wbe       (),
        .m_rvalid    (1'b0),
        .m_rdata     ('0),
        .cache_ev    (),
        .irq_timer_i (1'b0),
        .irq_soft_i  (1'b0),
        .mtime_i     ('0),
        .lk_req_o    (),
        .lk_gnt_i    (1'b0),
        .snp_valid_i (1'b0),
        .snp_line_i  ('0)
    );

    // ---- IO decode: 0x10xx_xxxx the network interface, the rest ext ------------------------
    logic        is_ni;
    logic        ni_ack, ni_stall;
    logic [31:0] ni_dat;
    logic        nul_ack;                // !EXT: the rest acks with 0
    logic        last_ni;                // which slave the access in flight went to
    assign is_ni = adr[27:24] == 4'h0;

    noc_ni #(.W(W), .H(H), .X(X), .Y(Y), .TXW(TXW), .RXW(RXW)) u_ni (
        .clk, .rst_n,
        .stb   (stb && is_ni),
        .we, .adr(adr[4:0]), .dat_w,
        .ack   (ni_ack),
        .dat_r (ni_dat),
        .stall (ni_stall),
        .inj_valid, .inj_ready, .inj_flit,
        .ej_valid, .ej_ready, .ej_flit,
        .led);

    assign ext_stb   = EXT && stb && !is_ni;
    assign ext_we    = we;
    assign ext_adr   = adr;
    assign ext_dat_w = dat_w;
    assign ext_sel   = sel;

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            nul_ack <= 1'b0; last_ni <= 1'b0;
        end else begin
            nul_ack <= !EXT && stb && !is_ni;
            if (stb && !stall) last_ni <= is_ni;
        end

    assign stall = is_ni && ni_stall;
    assign ack   = ni_ack || (EXT ? ext_ack : nul_ack);
    assign dat_r = last_ni ? ni_dat : (EXT ? ext_dat_r : 32'd0);

    wire unused = &{1'b0, cyc, sel};
endmodule
