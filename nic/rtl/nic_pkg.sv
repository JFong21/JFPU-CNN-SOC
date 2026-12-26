// CPU-driven Ethernet controller (nic.sv, guide 45): register offsets and bit fields.
// The driver in os/xv6/kernel/nic.c and the tests in nic/dv/ use the same numbers.
package nic_pkg;
    // the slot's 64 KB window: registers, the TX buffers, the RX buffers
    localparam logic [7:0] R_ID       = 8'h00;   // R  0x4E49_4331 "NIC1"
    localparam logic [7:0] R_CTRL     = 8'h04;   // RW CTRL_* bits
    localparam logic [7:0] R_STATUS   = 8'h08;   // R  ST_* bits; W 1 clears TXDONE / TXERR
    localparam logic [7:0] R_MAC0     = 8'h0C;   // RW MAC bytes 0-3 (byte 0, first on the wire, in [7:0])
    localparam logic [7:0] R_MAC1     = 8'h10;   // RW MAC bytes 4-5 in [15:0]
    localparam logic [7:0] R_RXPTR    = 8'h14;   // R  [3:0] read pointer, [11:8] write pointer, [19:16] frames waiting
    localparam logic [7:0] R_RXLEN    = 8'h18;   // R  the oldest waiting frame: [10:0] bytes (no FCS), [16] broadcast, [17] multicast
    localparam logic [7:0] R_RXPOP    = 8'h1C;   // W  give the oldest waiting frame's buffer back
    localparam logic [7:0] R_TXPTR    = 8'h20;   // R  [2:0] write pointer, [10:8] read pointer, [18:16] buffers free
    localparam logic [7:0] R_TXSEND   = 8'h24;   // W  [10:0] bytes: send the buffer at the write pointer
    localparam logic [7:0] R_MDIO     = 8'h28;   // RW [0] MDC, [1] MDIO out, [2] MDIO drive; R [3] MDIO in
    localparam logic [7:0] R_RXOK     = 8'h30;   // counters, R; any write clears that one
    localparam logic [7:0] R_RXNOBUF  = 8'h34;
    localparam logic [7:0] R_RXBAD    = 8'h38;
    localparam logic [7:0] R_RXFILT   = 8'h3C;
    localparam logic [7:0] R_TXOK     = 8'h40;

    localparam logic [31:0] NIC_ID = 32'h4E49_4331;

    localparam int CTRL_RXEN     = 0;   // receive (taken at each frame's start)
    localparam int CTRL_PROMISC  = 1;   // every good frame, whatever its destination
    localparam int CTRL_ALLMULTI = 2;   // every multicast frame (broadcast is always taken)
    localparam int CTRL_RXIE     = 3;   // interrupt while a frame waits
    localparam int CTRL_TXIE     = 4;   // interrupt while STATUS.TXDONE
    localparam int CTRL_PHYRUN   = 5;   // the PHY's reset pin released

    localparam int ST_RXRDY  = 0;       // a frame waits
    localparam int ST_TXFULL = 1;       // every TX buffer is queued
    localparam int ST_TXIDLE = 2;       // every queued frame has gone out
    localparam int ST_TXDONE = 3;       // sticky: a frame went out
    localparam int ST_TXERR  = 4;       // sticky: a TXSEND was refused (full, or a bad length)
    localparam int ST_IRQ    = 5;       // the interrupt line

    // window layout: adr[15:14] = 00 registers, 01 TX buffers, 1x RX buffers. Each buffer is
    // 2 KB: buffer k at TX_BASE / RX_BASE + k * 0x800.
    localparam logic [15:0] TX_BASE  = 16'h4000;
    localparam logic [15:0] RX_BASE  = 16'h8000;
    localparam int          BUF_BYTES = 2048;

    localparam int MAX_TX = 1518;       // bytes a TXSEND may ask for, FCS not counted (a VLAN-tagged frame)
endpackage
