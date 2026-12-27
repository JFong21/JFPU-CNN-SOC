// Constants shared by the GPS receiver's blocks. Every number here is also in the Python
// model (gps/model/gpshw.py), which the RTL matches bit for bit.
package gps_pkg;
    localparam int NCH     = 12;          // tracking channels
    localparam int LANES   = 128;         // acquisition correlators (code delays per pass)
    localparam int SNAP_MS = 16;          // acquisition snapshot length, ms (2048 samples each)
    localparam int CORDIC_N = 16;

    // 8-phase carrier table (cos, sin of (k + 1/2) * 45 degrees, scaled to +-2): the top 3
    // bits of the carrier NCO pick a pair
    function automatic logic signed [2:0] car_cos(input logic [2:0] k);
        case (k)
            3'd0, 3'd7: return 3'sd2;
            3'd1, 3'd6: return 3'sd1;
            3'd2, 3'd5: return -3'sd1;
            default:    return -3'sd2;
        endcase
    endfunction
    function automatic logic signed [2:0] car_sin(input logic [2:0] k);
        case (k)
            3'd0, 3'd3: return 3'sd1;
            3'd1, 3'd2: return 3'sd2;
            3'd4, 3'd7: return -3'sd1;
            default:    return -3'sd2;
        endcase
    endfunction

    // carrier wipe-off of one input sample (I, Q in {-3, -1, 1, 3}) by e^(-j phase)
    function automatic logic signed [4:0] wipe_i(input logic signed [2:0] i, input logic signed [2:0] q,
                                                 input logic [2:0] k);
        return 5'(i * car_cos(k)) + 5'(q * car_sin(k));
    endfunction
    function automatic logic signed [4:0] wipe_q(input logic signed [2:0] i, input logic signed [2:0] q,
                                                 input logic [2:0] k);
        return 5'(q * car_cos(k)) - 5'(i * car_sin(k));
    endfunction

    // input nibble {I sign, I mag, Q sign, Q mag} -> +-1 / +-3
    function automatic logic signed [2:0] smag(input logic s, input logic m);
        return s ? (m ? -3'sd3 : -3'sd1) : (m ? 3'sd3 : 3'sd1);
    endfunction

    // atan(2^-i) in 1/65536 of a cycle
    function automatic logic [15:0] cordic_atan(input logic [3:0] i);
        case (i)
            4'd0:  return 16'd8192;  4'd1:  return 16'd4836; 4'd2:  return 16'd2555; 4'd3:  return 16'd1297;
            4'd4:  return 16'd651;   4'd5:  return 16'd326;  4'd6:  return 16'd163;  4'd7:  return 16'd81;
            4'd8:  return 16'd41;    4'd9:  return 16'd20;   4'd10: return 16'd10;   4'd11: return 16'd5;
            4'd12: return 16'd3;     4'd13: return 16'd1;    4'd14: return 16'd1;    default: return 16'd0;
        endcase
    endfunction

    // C/A code G2 phase selector (IS-GPS-200 table 3-Ia) as a mask of the two G2 stages
    // XOR-ed into the output: bit s-1 is stage s
    function automatic logic [9:0] g2_mask(input logic [5:0] prn);
        case (prn)
            6'd1:  return 10'b0000100010; 6'd2:  return 10'b0001000100; 6'd3:  return 10'b0010001000;
            6'd4:  return 10'b0100010000; 6'd5:  return 10'b0100000001; 6'd6:  return 10'b1000000010;
            6'd7:  return 10'b0010000001; 6'd8:  return 10'b0100000010; 6'd9:  return 10'b1000000100;
            6'd10: return 10'b0000000110; 6'd11: return 10'b0000001100; 6'd12: return 10'b0000110000;
            6'd13: return 10'b0001100000; 6'd14: return 10'b0011000000; 6'd15: return 10'b0110000000;
            6'd16: return 10'b1100000000; 6'd17: return 10'b0000001001; 6'd18: return 10'b0000010010;
            6'd19: return 10'b0000100100; 6'd20: return 10'b0001001000; 6'd21: return 10'b0010010000;
            6'd22: return 10'b0100100000; 6'd23: return 10'b0000000101; 6'd24: return 10'b0000101000;
            6'd25: return 10'b0001010000; 6'd26: return 10'b0010100000; 6'd27: return 10'b0101000000;
            6'd28: return 10'b1010000000; 6'd29: return 10'b0000100001; 6'd30: return 10'b0001000010;
            6'd31: return 10'b0010000100; 6'd32: return 10'b0100001000;
            default: return 10'b0000000000;
        endcase
    endfunction
endpackage
