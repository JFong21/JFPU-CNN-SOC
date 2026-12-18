// Builds one UDP payload per BF_AUDIO_N audio samples in a two-half TX RAM, then asks udp_tx
// (on eth_clk) to send it. While one half is on the wire, the other fills.
//
// Payload (little-endian), 676 bytes:
//    0  'B' 'F'            magic
//    2  u8   version (1)
//    3  u8   number of beams (37)
//    4  u32  packet sequence number
//    8  u32  completed blocks (0 = no direction estimate yet)
//   12  u8   direction: beam index of the last block's loudest beam
//   13  i8   that beam's angle in degrees
//   14  u8   flags: [0] quiet (loudest beam below the threshold), [1] manual steering,
//            [2] raw microphone audio (wiring check)
//   15  u8   beam the audio below was taken from, or 0x80 + mic number for raw audio
//   16  u32 x 37  mean power of every beam over the last block
//  164  i16 x 256 audio of the selected beam, 48.828 kHz
//
// Audio samples are written as they arrive (2 bytes each). The header and powers are copied
// in after the pass that produced the 256th sample, when the powers are final for that pass.
module bf_pkt import bf_pkg::*; #(
    parameter int AW = 10
)(
    input  logic                clk,
    input  logic                rst_n,
    input  logic                audio_v,
    input  logic signed [15:0]  audio_y,
    input  logic [7:0]          audio_src,
    input  logic                pass_done,
    input  logic                block_done,
    input  logic [5:0]          doa,
    input  logic                quiet,
    input  logic                manual,
    input  logic                raw,
    output logic [5:0]          pow_idx,
    input  logic [31:0]         pow_q,
    // to udp_tx
    output logic                start_tgl,
    output logic                tx_half,
    input  logic                eth_clk,
    input  logic [AW:0]         rd_addr,
    output logic [7:0]          rd_data
);
    localparam int A0  = 16 + 4 * BF_NBEAM;            // first audio byte, 164
    localparam int HDR = A0;                          // bytes copied at packet end

    logic [7:0] ram [2 ** (AW + 1)];
    logic          we;
    logic [AW:0]   wa;
    logic [7:0]    wd;
    always_ff @(posedge clk) if (we) ram[wa] <= wd;
    always_ff @(posedge eth_clk) rd_data <= ram[rd_addr];

    logic [7:0]  aidx;
    logic        half, full;
    logic        apend;            // high byte of an audio sample still to write
    logic [AW:0] apend_a;
    logic [7:0]  apend_d;
    logic [31:0] seq, blocks;
    logic        copy;
    logic [7:0]  cidx;             // byte being looked up
    logic        cv;               // byte cidx-1 ready to write (its power word is in pow_q)
    logic [7:0]  cidx_d;
    logic        chalf;
    logic [7:0]  h_doa, h_ang, h_flags, h_beam;
    logic [31:0] h_seq, h_blocks;
    logic        copy_go;

    assign pow_idx = 6'((cidx - 8'd16) >> 2);

    function automatic logic [7:0] hdr_byte(input logic [7:0] i);
        case (i)
            8'd0:  return 8'h42;
            8'd1:  return 8'h46;
            8'd2:  return 8'd1;
            8'd3:  return 8'(BF_NBEAM);
            8'd4, 8'd5, 8'd6, 8'd7:     return h_seq[8 * (i - 4) +: 8];
            8'd8, 8'd9, 8'd10, 8'd11:   return h_blocks[8 * (i - 8) +: 8];
            8'd12: return h_doa;
            8'd13: return h_ang;
            8'd14: return h_flags;
            8'd15: return h_beam;
            default: return pow_q[8 * i[1:0] +: 8];     // byte 16 + 4b + j: j = i[1:0]
        endcase
    endfunction

    // synthesis translate_off
    always_ff @(posedge clk) if (audio_v && (cv || copy))
        $error("bf_pkt: audio sample arrived during a header copy");
    // synthesis translate_on

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aidx <= '0; half <= 1'b0; full <= 1'b0; apend <= 1'b0; apend_a <= '0; apend_d <= '0;
            seq <= '0; blocks <= '0; copy <= 1'b0; cidx <= '0; cv <= 1'b0; cidx_d <= '0;
            chalf <= 1'b0; h_doa <= '0; h_ang <= '0; h_flags <= '0; h_beam <= '0;
            h_seq <= '0; h_blocks <= '0; start_tgl <= 1'b0; tx_half <= 1'b0; copy_go <= 1'b0;
            we <= 1'b0; wa <= '0; wd <= '0;
        end else begin
            we <= 1'b0;
            if (block_done) blocks <= blocks + 1'b1;
            copy_go <= pass_done && full;
            // audio samples, two bytes each; they never collide with a copy (see header)
            if (audio_v) begin
                we      <= 1'b1;
                wa      <= {half, AW'(A0 + 2 * aidx)};
                wd      <= audio_y[7:0];
                apend   <= 1'b1;
                apend_a <= {half, AW'(A0 + 2 * aidx + 1)};
                apend_d <= audio_y[15:8];
                aidx    <= aidx + 1'b1;
                h_beam  <= audio_src;
                if (&aidx) full <= 1'b1;
            end else if (apend) begin
                we    <= 1'b1;
                wa    <= apend_a;
                wd    <= apend_d;
                apend <= 1'b0;
            end else if (cv) begin
                we <= 1'b1;
                wa <= {chalf, AW'(cidx_d)};
                wd <= hdr_byte(cidx_d);
            end
            // header/power copy: cidx walks 0..HDR-1, the write follows one clock later
            cv <= 1'b0;
            if (copy_go) begin
                copy     <= 1'b1;
                cidx     <= '0;
                chalf    <= half;
                half     <= !half;
                full     <= 1'b0;
                h_seq    <= seq;
                h_blocks <= blocks;
                h_doa    <= {2'b0, doa};
                h_ang    <= 8'(BF_ANG0 + BF_ANG_STEP * int'(doa));
                h_flags  <= {5'b0, raw, manual, quiet};
            end else if (copy && !audio_v && !apend) begin
                cv     <= 1'b1;
                cidx_d <= cidx;
                cidx   <= cidx + 1'b1;
                if (cidx == 8'(HDR - 1)) copy <= 1'b0;
            end else if (!copy && cv == 1'b0 && cidx == 8'(HDR)) begin
                // last byte written last clock: send
                cidx      <= '0;
                seq       <= seq + 1'b1;
                tx_half   <= chalf;
                start_tgl <= !start_tgl;
            end
        end
    end
endmodule
