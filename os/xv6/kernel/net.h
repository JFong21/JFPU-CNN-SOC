//
// xv6's network stack on JFPU-CNN-SOC (guide 45): Ethernet, ARP, IPv4,
// ICMP echo and UDP, with sockets for user programs. nic.c drives the
// SoC's Ethernet controller (nic/rtl/nic.sv); net.c is the stack; sysnet.c
// the system calls. Everything a frame says is untrusted: net.c checks
// every length and checksum before it believes a field.
//

// this machine's address: a locally administered MAC, a static IPv4 address
// on the simulation's TAP network (scripts/xv6_net_sim.py gives Linux .1)
#define NET_MAC   { 0x02, 0x4a, 0x46, 0x50, 0x00, 0x02 }
#define NET_IP    0xC0A80702u     // 192.168.7.2
#define NET_MASK  0xFFFFFF00u     // a /24: no router, only this subnet is reachable

#define ETH_HLEN   14
#define ETH_MTU    1500            // IP bytes in one frame
#define ETH_FRAME  (ETH_HLEN + ETH_MTU)
#define IP_HLEN    20              // what we send: no options
#define UDP_HLEN   8
#define ICMP_HLEN  8
#define UDP_MAX    (ETH_MTU - IP_HLEN - UDP_HLEN)    // 1472: no fragments, either way

#define SOCK_UDP   1
#define SOCK_ICMP  2               // echo requests out, echo replies in (like Linux's ping socket)

#define SOCK_QMAX  16              // datagrams a socket holds before new ones are dropped

// a received datagram waiting in a socket, in a page of its own
struct pkt {
  struct pkt *next;
  uint32 sip;                      // sender's IP address
  uint16 sport;                    // sender's UDP port (ICMP: 0)
  uint16 len;                      // bytes in data
  uchar data[];
};

// counters, for the netstat program and the tests (struct netstat in user.h matches)
struct netstat {
  uint rx_frames, rx_arp, rx_ip, rx_icmp, rx_udp;
  uint drop_short, drop_eth_type, drop_arp_bad, drop_ip_bad, drop_ip_frag, drop_not_me;
  uint drop_icmp_bad, drop_udp_bad, drop_no_port, drop_queue_full;
  uint tx_frames, tx_drop, arp_requests, echo_replies, port_unreach;
  uint nic_rxok, nic_rxnobuf, nic_rxbad, nic_rxfilt, nic_txok, nic_polls;
};

static inline uint16 htons(uint16 x) { return (x << 8) | (x >> 8); }
static inline uint16 ntohs(uint16 x) { return htons(x); }
static inline uint32 htonl(uint32 x) {
  return (x << 24) | ((x << 8) & 0xFF0000) | ((x >> 8) & 0xFF00) | (x >> 24);
}
static inline uint32 ntohl(uint32 x) { return htonl(x); }
