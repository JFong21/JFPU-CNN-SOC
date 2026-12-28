// Cartridge mappers (Pan Docs "MBCs"): none, MBC1, MBC3 (no clock: its registers read 00),
// MBC5. Turns a CPU address in 0000-7FFF / A000-BFFF into a ROM or cartridge RAM address.
// Bank registers are written at mce by CPU writes to 0000-7FFF.
//
//   type 0: 32 KiB ROM, optional 8 KiB RAM (always enabled)
//   type 1: MBC1  2000-3FFF ROM bank (5 bits, 0 -> 1), 4000-5FFF 2 more bits (RAM bank or ROM
//           bits 5-6), 6000-7FFF mode (1: the 2 bits also bank 0000-3FFF and the RAM)
//   type 2: MBC3  7-bit ROM bank (0 -> 1), RAM bank 0-3 (08-0C select the clock: reads 00)
//   type 3: MBC5  9-bit ROM bank (0 allowed), RAM bank 0-15
//   0000-1FFF: RAM enable (low nibble 0A) for types 1-3.
// rom_mask / ram_mask: size - 1 (bytes), so a bank number past the end wraps like a real cart.
module gb_mbc (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [1:0]  mtype,
    input  logic [22:0] rom_mask,
    input  logic [16:0] ram_mask,       // 0: no RAM
    input  logic        we,             // CPU write to 0000-7FFF, valid at mce
    input  logic [15:0] wa,
    input  logic [7:0]  wd,
    input  logic [15:0] a,              // address on the cartridge bus
    output logic [22:0] rom_a,
    output logic [16:0] ram_a,
    output logic        ram_ok,         // RAM enabled and present
    output logic        rtc_sel         // MBC3 clock register selected (reads 00)
);
    logic       ram_en, mode;
    logic [8:0] rbank;                  // ROM bank (MBC1: low 5 bits)
    logic [3:0] abank;                  // MBC1: 2-bit upper/RAM bank; MBC3/5: RAM bank

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ram_en <= 1'b0; mode <= 1'b0; rbank <= 9'd1; abank <= 4'd0;
        end else if (we) begin
            case (wa[14:13])
                2'd0: ram_en <= (wd[3:0] == 4'hA);
                2'd1: case (mtype)
                    2'd1: rbank <= {4'd0, wd[4:0] == 5'd0 ? 5'd1 : wd[4:0]};
                    2'd2: rbank <= {2'd0, wd[6:0] == 7'd0 ? 7'd1 : wd[6:0]};
                    2'd3: if (!wa[12]) rbank[7:0] <= wd; else rbank[8] <= wd[0];
                    default: ;
                endcase
                2'd2: abank <= (mtype == 2'd1) ? {2'd0, wd[1:0]} : wd[3:0];
                default: if (mtype == 2'd1) mode <= wd[0];
            endcase
        end
    end

    always_comb begin
        logic [8:0] bank;
        logic [3:0] rb;
        case (mtype)
            2'd1: begin
                if (!a[14]) bank = mode ? {2'd0, abank[1:0], 5'd0} : 9'd0;
                else        bank = {2'd0, abank[1:0], rbank[4:0]};
                rb = mode ? {2'd0, abank[1:0]} : 4'd0;
            end
            2'd2, 2'd3: begin
                bank = a[14] ? rbank : 9'd0;
                rb   = abank;
            end
            default: begin
                bank = {8'd0, a[14]};
                rb   = 4'd0;
            end
        endcase
        rom_a   = {bank, a[13:0]} & rom_mask;
        ram_a   = {rb, a[12:0]} & ram_mask;
        rtc_sel = (mtype == 2'd2) && abank[3];
        ram_ok  = (ram_mask != 17'd0) && (mtype == 2'd0 || ram_en) && !rtc_sel;
    end
endmodule
