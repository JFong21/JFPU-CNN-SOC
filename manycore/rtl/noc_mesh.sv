// A W x H mesh of noc_router (docs/learn/66). Node n = y*W + x. Each node's local port comes
// out here; the links between neighbours are wired inside. Ports at the edge of the mesh are
// tied off: nothing comes in, and nothing can leave (ready low). Packets never try to leave,
// because every header's destination is inside the mesh (the network interfaces refuse any
// other, and formal/router.sby proves a router only sends a packet towards its destination).
module noc_mesh import noc_pkg::*; #(
    parameter int W     = 4,
    parameter int H     = 4,
    parameter int DEPTH = 2
)(
    input  logic             clk,
    input  logic             rst_n,
    // local ports, into the network (inject) and out of it (eject)
    input  logic [W*H-1:0]   inj_valid,
    output logic [W*H-1:0]   inj_ready,
    input  flit_t [W*H-1:0]  inj_flit,
    output logic [W*H-1:0]   ej_valid,
    input  logic [W*H-1:0]   ej_ready,
    output flit_t [W*H-1:0]  ej_flit
);
    // every router's five ports
    logic  [4:0] iv [W*H], ir [W*H], ov [W*H], orr [W*H];
    flit_t [4:0] ifl [W*H], ofl [W*H];

    for (genvar y = 0; y < H; y++) begin : g_row
        for (genvar x = 0; x < W; x++) begin : g_col
            localparam int N = y*W + x;
            noc_router #(.X(x), .Y(y), .W(W), .H(H), .DEPTH(DEPTH)) u_r (
                .clk, .rst_n,
                .in_valid (iv[N]),  .in_ready (ir[N]),  .in_flit (ifl[N]),
                .out_valid(ov[N]),  .out_ready(orr[N]), .out_flit(ofl[N]));

            // local
            assign iv[N][P_L]  = inj_valid[N];
            assign ifl[N][P_L] = inj_flit[N];
            assign inj_ready[N] = ir[N][P_L];
            assign ej_valid[N] = ov[N][P_L];
            assign ej_flit[N]  = ofl[N][P_L];
            assign orr[N][P_L] = ej_ready[N];

            // north: from/to (x, y-1)'s south port
            if (y > 0) begin : g_n
                assign iv[N][P_N]  = ov[N-W][P_S];
                assign ifl[N][P_N] = ofl[N-W][P_S];
                assign orr[N][P_N] = ir[N-W][P_S];
            end else begin : g_n0
                assign iv[N][P_N] = 1'b0; assign ifl[N][P_N] = '0; assign orr[N][P_N] = 1'b0;
            end
            // south: (x, y+1)'s north port
            if (y < H-1) begin : g_s
                assign iv[N][P_S]  = ov[N+W][P_N];
                assign ifl[N][P_S] = ofl[N+W][P_N];
                assign orr[N][P_S] = ir[N+W][P_N];
            end else begin : g_s0
                assign iv[N][P_S] = 1'b0; assign ifl[N][P_S] = '0; assign orr[N][P_S] = 1'b0;
            end
            // east: (x+1, y)'s west port
            if (x < W-1) begin : g_e
                assign iv[N][P_E]  = ov[N+1][P_W];
                assign ifl[N][P_E] = ofl[N+1][P_W];
                assign orr[N][P_E] = ir[N+1][P_W];
            end else begin : g_e0
                assign iv[N][P_E] = 1'b0; assign ifl[N][P_E] = '0; assign orr[N][P_E] = 1'b0;
            end
            // west: (x-1, y)'s east port
            if (x > 0) begin : g_w
                assign iv[N][P_W]  = ov[N-1][P_E];
                assign ifl[N][P_W] = ofl[N-1][P_E];
                assign orr[N][P_W] = ir[N-1][P_E];
            end else begin : g_w0
                assign iv[N][P_W] = 1'b0; assign ifl[N][P_W] = '0; assign orr[N][P_W] = 1'b0;
            end
        end
    end
endmodule
