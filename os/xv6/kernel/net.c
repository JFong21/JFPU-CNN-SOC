//
// net: a small IPv4 stack for xv6 (JFPU-CNN-SOC guide 45): Ethernet, ARP,
// IPv4 without fragments or options sent, ICMP echo, UDP, and sockets.
//
// Receive: nicintr() (nic.c) hands each frame to net_rx() in interrupt
// context. The frame is untrusted input from the wire, so every layer checks
// that the bytes it is about to read are inside the frame, and every header
// field before it believes it: lengths against what actually arrived,
// checksums, versions, addresses. A frame that fails any check is counted
// (struct netstat) and dropped; nothing is ever read past its end.
// Answers that need no process (ARP replies, echo replies, "port
// unreachable") are sent from there; UDP datagrams and echo replies for a
// socket are copied into a page and queued on it, up to SOCK_QMAX.
//
// Send: a process's sendto() builds the frame in a page and hands it to
// nic_transmit(). The destination's MAC comes from the ARP table; on a miss
// the process sends ARP requests and sleeps until the answer (1 s, three
// tries), then gives up with -1.
//
// ARP table: learned only from ARP packets that are for us (RFC 826's
// "merge" rule: an entry we already have is refreshed by any ARP packet),
// never from a group, zero or our own address.
//
#include "types.h"
#include "param.h"
#include "memlayout.h"
#include "riscv.h"
#include "spinlock.h"
#include "proc.h"
#include "defs.h"
#include "net.h"

static const uchar my_mac[6] = NET_MAC;
static const uchar bcast_mac[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };

struct netstat netstat;           // counters: bumped without a lock, read by netstat()

// ---- bytes on the wire are big-endian ------------------------------------
static uint16 get16(const uchar *p) { return p[0] << 8 | p[1]; }
static uint32 get32(const uchar *p) { return (uint32)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }
static void put16(uchar *p, uint16 v) { p[0] = v >> 8; p[1] = v; }
static void put32(uchar *p, uint32 v) { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v; }

// the Internet checksum (RFC 1071): the ones' complement sum of 16-bit words
static uint32
csum_add(uint32 sum, const uchar *p, int n)
{
  while(n > 1){
    sum += get16(p);
    p += 2;
    n -= 2;
  }
  if(n)
    sum += p[0] << 8;
  return sum;
}

static uint16
csum_fold(uint32 sum)
{
  while(sum >> 16)
    sum = (sum & 0xFFFF) + (sum >> 16);
  return ~sum & 0xFFFF;
}

static int
is_my_ip(uint32 ip)
{
  return ip == NET_IP;
}

// a destination we take: ours, the limited broadcast or this subnet's
static int
is_for_me(uint32 ip)
{
  return ip == NET_IP || ip == 0xFFFFFFFFu || ip == (NET_IP | ~NET_MASK);
}

// a source we'd answer or learn: one host on this subnet, not us
static int
is_unicast_neighbour(uint32 ip)
{
  return (ip & NET_MASK) == (NET_IP & NET_MASK) && ip != NET_IP &&
         (ip & ~NET_MASK) != 0 && (ip & ~NET_MASK) != ~NET_MASK;
}

static int
is_unicast_mac(const uchar *m)
{
  return !(m[0] & 1) && (m[0] | m[1] | m[2] | m[3] | m[4] | m[5]) != 0;
}

// ---- ARP --------------------------------------------------------------------
#define NARP 16
static struct spinlock arplock;
static struct arpent {
  uint32 ip;                       // 0: free
  uchar mac[6];
  uint used;                       // ticks when last refreshed, for replacement
} arptab[NARP];

static int
arp_lookup(uint32 ip, uchar *mac)
{
  int ok = 0;
  acquire(&arplock);
  for(int i = 0; i < NARP; i++){
    if(arptab[i].ip == ip){
      memmove(mac, arptab[i].mac, 6);
      ok = 1;
      break;
    }
  }
  release(&arplock);
  return ok;
}

// insert = 0: only refresh an entry we already have (the merge rule)
static void
arp_update(uint32 ip, const uchar *mac, int insert)
{
  if(!is_unicast_neighbour(ip) || !is_unicast_mac(mac) || memcmp(mac, my_mac, 6) == 0)
    return;
  acquire(&arplock);
  int slot = -1, victim = -1;      // victim: a free entry, else the least recently refreshed
  for(int i = 0; i < NARP; i++){
    if(arptab[i].ip == ip){
      slot = i;
      break;
    }
    if(victim < 0 || (arptab[victim].ip != 0 &&
                      (arptab[i].ip == 0 || arptab[i].used < arptab[victim].used)))
      victim = i;
  }
  if(slot < 0 && insert)
    slot = victim;
  if(slot >= 0){
    arptab[slot].ip = ip;
    memmove(arptab[slot].mac, mac, 6);
    arptab[slot].used = ticks;
  }
  release(&arplock);
  if(slot >= 0)
    wakeup(arptab);
}

static void eth_send(uchar *frame, const uchar *dmac, uint16 type, int len);

static void
arp_send(int op, const uchar *dmac, const uchar *tha, uint32 tip)
{
  uchar *f = kalloc();
  if(f == 0){
    netstat.tx_drop++;
    return;
  }
  uchar *a = f + ETH_HLEN;
  put16(a + 0, 1);                 // Ethernet
  put16(a + 2, 0x0800);            // IPv4
  a[4] = 6;
  a[5] = 4;
  put16(a + 6, op);
  memmove(a + 8, my_mac, 6);
  put32(a + 14, NET_IP);
  memmove(a + 18, tha, 6);
  put32(a + 24, tip);
  eth_send(f, dmac, 0x0806, ETH_HLEN + 28);
  kfree(f);
}

static void
arp_rx(const uchar *f, int len)
{
  const uchar *a = f + ETH_HLEN;
  if(len < ETH_HLEN + 28 || get16(a) != 1 || get16(a + 2) != 0x0800 || a[4] != 6 || a[5] != 4){
    netstat.drop_arp_bad++;
    return;
  }
  int op = get16(a + 6);
  uint32 spa = get32(a + 14), tpa = get32(a + 24);
  if(op != 1 && op != 2){
    netstat.drop_arp_bad++;
    return;
  }
  netstat.rx_arp++;
  arp_update(spa, a + 8, is_my_ip(tpa));
  if(op == 1 && is_my_ip(tpa) && is_unicast_neighbour(spa) && is_unicast_mac(a + 8))
    arp_send(2, a + 8, a + 8, spa);
}

// the MAC for ip: the broadcast MAC for a broadcast address; else from the
// table, asking with ARP requests (sleeping) if it isn't there. 0 = found.
static int
arp_resolve(uint32 ip, uchar *mac)
{
  if(ip == 0xFFFFFFFFu || ip == (NET_IP | ~NET_MASK)){
    memmove(mac, bcast_mac, 6);
    return 0;
  }
  if(!is_unicast_neighbour(ip))
    return -1;                     // no router: other subnets are unreachable
  for(int tries = 0; tries < 3; tries++){
    if(arp_lookup(ip, mac))
      return 0;
    static const uchar zero[6];
    netstat.arp_requests++;
    arp_send(1, bcast_mac, zero, ip);
    uint t0 = ticks;
    while(ticks - t0 < 1000000 / TICK_US){       // 1 s
      if(arp_lookup(ip, mac))
        return 0;
      if(killed(myproc()))
        return -1;
      acquire(&tickslock);
      sleep(&ticks, &tickslock);
      release(&tickslock);
    }
  }
  return -1;
}

// ---- sending ------------------------------------------------------------
// frame: a page with the payload already at its place; fills in the
// Ethernet header and sends len bytes
static void
eth_send(uchar *frame, const uchar *dmac, uint16 type, int len)
{
  memmove(frame, dmac, 6);
  memmove(frame + 6, my_mac, 6);
  put16(frame + 12, type);
  if(nic_transmit(frame, len) < 0)
    netstat.tx_drop++;
  else
    netstat.tx_frames++;
}

static uint32 ip_id;

// the IP header in front of plen bytes of payload at frame + 34
static void
ip_send(uchar *frame, const uchar *dmac, uint32 dip, int proto, int plen)
{
  uchar *ip = frame + ETH_HLEN;
  ip[0] = 0x45;
  ip[1] = 0;
  put16(ip + 2, IP_HLEN + plen);
  put16(ip + 4, __atomic_fetch_add(&ip_id, 1, __ATOMIC_RELAXED));
  put16(ip + 6, 0x4000);           // don't fragment
  ip[8] = 64;
  ip[9] = proto;
  put16(ip + 10, 0);
  put32(ip + 12, NET_IP);
  put32(ip + 16, dip);
  put16(ip + 10, csum_fold(csum_add(0, ip, IP_HLEN)));
  eth_send(frame, dmac, 0x0800, ETH_HLEN + IP_HLEN + plen);
}

static uint16
udp_csum(uint32 sip, uint32 dip, const uchar *u, int ulen)
{
  uchar ph[12];
  put32(ph, sip);
  put32(ph + 4, dip);
  ph[8] = 0;
  ph[9] = 17;
  put16(ph + 10, ulen);
  return csum_fold(csum_add(csum_add(0, ph, 12), u, ulen));
}

// ---- receiving ----------------------------------------------------------
static void deliver(int type, uint16 port, uint32 sip, uint16 sport, const uchar *p, int n);
static int port_bound(int type, uint16 port);

static void
icmp_rx(const uchar *f, const uchar *ip, int ihl, uint32 sip, uint32 dip, const uchar *icmp, int n)
{
  if(n < ICMP_HLEN || csum_fold(csum_add(0, icmp, n)) != 0){
    netstat.drop_icmp_bad++;
    return;
  }
  netstat.rx_icmp++;
  if(icmp[0] == 8 && icmp[1] == 0){
    // echo request: answer one sent to us, not to a broadcast address, and
    // only to a neighbour (we send straight back to its MAC: no ARP needed)
    if(!is_my_ip(dip) || !is_unicast_neighbour(sip) || !is_unicast_mac(f + 6))
      return;
    uchar *r = kalloc();
    if(r == 0){
      netstat.tx_drop++;
      return;
    }
    uchar *ri = r + ETH_HLEN + IP_HLEN;
    memmove(ri, icmp, n);
    ri[0] = 0;
    put16(ri + 2, 0);
    put16(ri + 2, csum_fold(csum_add(0, ri, n)));
    netstat.echo_replies++;
    ip_send(r, f + 6, sip, 1, n);
    kfree(r);
  } else if(icmp[0] == 0 && icmp[1] == 0){
    // echo reply: to the ICMP socket whose id it carries
    deliver(SOCK_ICMP, get16(icmp + 4), sip, 0, icmp, n);
  }
}

// ICMP destination unreachable / port unreachable for a datagram we got:
// its IP header and the first 8 bytes after it (RFC 792)
static void
port_unreachable(const uchar *f, const uchar *ip, int ihl, int plen, uint32 sip)
{
  int n = ihl + (plen < 8 ? plen : 8);
  uchar *r = kalloc();
  if(r == 0){
    netstat.tx_drop++;
    return;
  }
  uchar *c = r + ETH_HLEN + IP_HLEN;
  c[0] = 3;
  c[1] = 3;
  put16(c + 2, 0);
  put32(c + 4, 0);
  memmove(c + 8, ip, n);
  put16(c + 2, csum_fold(csum_add(0, c, 8 + n)));
  netstat.port_unreach++;
  ip_send(r, f + 6, sip, 1, 8 + n);
  kfree(r);
}

static void
udp_rx(const uchar *f, const uchar *ip, int ihl, uint32 sip, uint32 dip, const uchar *u, int n)
{
  if(n < UDP_HLEN){
    netstat.drop_udp_bad++;
    return;
  }
  int ulen = get16(u + 4);
  if(ulen < UDP_HLEN || ulen > n || (get16(u + 6) != 0 && udp_csum(sip, dip, u, ulen) != 0)){
    netstat.drop_udp_bad++;
    return;
  }
  netstat.rx_udp++;
  uint16 dport = get16(u + 2);
  if(dport == 0 || !port_bound(SOCK_UDP, dport)){
    netstat.drop_no_port++;
    if(is_my_ip(dip) && is_unicast_neighbour(sip) && is_unicast_mac(f + 6))
      port_unreachable(f, ip, ihl, n, sip);
    return;
  }
  deliver(SOCK_UDP, dport, sip, get16(u), u + UDP_HLEN, ulen - UDP_HLEN);
}

static void
ip_rx(const uchar *f, int len)
{
  const uchar *ip = f + ETH_HLEN;
  int avail = len - ETH_HLEN;
  if(avail < IP_HLEN){
    netstat.drop_short++;
    return;
  }
  int ihl = (ip[0] & 0xF) * 4;
  int tot = get16(ip + 2);
  // version 4; header at least 20 bytes and inside the frame; total length
  // covers the header and is no more than arrived (the rest is Ethernet
  // padding); the header checksum adds up
  if((ip[0] >> 4) != 4 || ihl < IP_HLEN || ihl > avail || tot < ihl || tot > avail ||
     csum_fold(csum_add(0, ip, ihl)) != 0){
    netstat.drop_ip_bad++;
    return;
  }
  if(get16(ip + 6) & 0x3FFF){      // more fragments, or not the first: no reassembly here
    netstat.drop_ip_frag++;
    return;
  }
  uint32 sip = get32(ip + 12), dip = get32(ip + 16);
  if(!is_for_me(dip)){
    netstat.drop_not_me++;
    return;
  }
  netstat.rx_ip++;
  if(ip[9] == 1)
    icmp_rx(f, ip, ihl, sip, dip, ip + ihl, tot - ihl);
  else if(ip[9] == 17)
    udp_rx(f, ip, ihl, sip, dip, ip + ihl, tot - ihl);
  else
    netstat.drop_eth_type++;
}

// one frame from the controller (60..1514 bytes, its FCS already checked)
void
net_rx(uchar *f, int len)
{
  netstat.rx_frames++;
  if(len < ETH_HLEN){
    netstat.drop_short++;
    return;
  }
  uint16 type = get16(f + 12);
  if(type == 0x0806)
    arp_rx(f, len);
  else if(type == 0x0800)
    ip_rx(f, len);
  else
    netstat.drop_eth_type++;
}

// ---- sockets ----------------------------------------------------------------
#define NSOCK 16
#define EPHEMERAL 49152

struct sock {
  struct spinlock lock;
  int type;                        // 0: free
  uint16 port;                     // UDP: local port; ICMP: echo identifier
  int timeout;                     // receive timeout, ticks; 0 = wait forever
  int waiting;                     // a process sleeps in sock_recv with a timeout
  struct pkt *head, *tail;
  int qlen;
};

static struct spinlock socktab_lock;
static struct sock socktab[NSOCK];
static uint16 next_port = EPHEMERAL;

void
netinit(void)
{
  initlock(&arplock, "arp");
  initlock(&socktab_lock, "socktab");
  for(int i = 0; i < NSOCK; i++)
    initlock(&socktab[i].lock, "sock");
  ip_id = 1;
}

struct sock *
sock_alloc(int type)
{
  if(type != SOCK_UDP && type != SOCK_ICMP)
    return 0;
  acquire(&socktab_lock);
  for(int i = 0; i < NSOCK; i++){
    struct sock *s = &socktab[i];
    if(s->type == 0){
      acquire(&s->lock);
      s->type = type;
      s->port = 0;
      s->timeout = 0;
      s->waiting = 0;
      s->head = s->tail = 0;
      s->qlen = 0;
      release(&s->lock);
      release(&socktab_lock);
      return s;
    }
  }
  release(&socktab_lock);
  return 0;
}

void
sock_close(struct sock *s)
{
  acquire(&socktab_lock);
  acquire(&s->lock);
  struct pkt *p = s->head;
  s->head = s->tail = 0;
  s->qlen = 0;
  s->type = 0;
  s->port = 0;
  wakeup(s);
  release(&s->lock);
  release(&socktab_lock);
  while(p){
    struct pkt *n = p->next;
    kfree(p);
    p = n;
  }
}

// caller holds socktab_lock
static int
port_used(int type, uint16 port)
{
  for(int i = 0; i < NSOCK; i++)
    if(socktab[i].type == type && socktab[i].port == port)
      return 1;
  return 0;
}

static int
port_bound(int type, uint16 port)
{
  acquire(&socktab_lock);
  int r = port_used(type, port);
  release(&socktab_lock);
  return r;
}

// port 0: any free ephemeral port. 0 = bound, -1 = taken or already bound
int
sock_bind(struct sock *s, int port)
{
  if(port < 0 || port > 0xFFFF)
    return -1;
  acquire(&socktab_lock);
  if(s->port != 0){
    release(&socktab_lock);
    return -1;
  }
  if(port == 0){
    for(int i = 0; i < 0x4000; i++){
      uint16 p = next_port;
      next_port = next_port == 0xFFFF ? EPHEMERAL : next_port + 1;
      if(!port_used(s->type, p)){
        port = p;
        break;
      }
    }
  }
  if(port == 0 || port_used(s->type, port)){
    release(&socktab_lock);
    return -1;
  }
  s->port = port;
  release(&socktab_lock);
  return 0;
}

int
sock_settimeout(struct sock *s, int ms)
{
  if(ms < 0 || ms > 0x7FFFFFFF / 1000)   // ms * 1000 must not overflow (about 35 minutes)
    return -1;
  s->timeout = ms == 0 ? 0 : (ms * 1000 + TICK_US - 1) / TICK_US;
  return 0;
}

// a datagram for (type, port): copied into a page and queued. Interrupt context.
static void
deliver(int type, uint16 port, uint32 sip, uint16 sport, const uchar *p, int n)
{
  if(n > PGSIZE - sizeof(struct pkt)){
    netstat.drop_udp_bad++;
    return;
  }
  acquire(&socktab_lock);
  struct sock *s = 0;
  for(int i = 0; i < NSOCK; i++)
    if(socktab[i].type == type && socktab[i].port == port && port != 0)
      s = &socktab[i];
  if(s == 0){
    release(&socktab_lock);
    netstat.drop_no_port++;
    return;
  }
  acquire(&s->lock);
  release(&socktab_lock);
  struct pkt *k;
  if(s->qlen >= SOCK_QMAX || (k = kalloc()) == 0){
    release(&s->lock);
    netstat.drop_queue_full++;
    return;
  }
  k->next = 0;
  k->sip = sip;
  k->sport = sport;
  k->len = n;
  memmove(k->data, p, n);
  if(s->tail)
    s->tail->next = k;
  else
    s->head = k;
  s->tail = k;
  s->qlen++;
  wakeup(s);
  release(&s->lock);
}

// every clock tick, hart 0: wake receivers with a timeout so they can check it
void
net_tick(void)
{
  for(int i = 0; i < NSOCK; i++)
    if(socktab[i].waiting)
      wakeup(&socktab[i]);
}

// the oldest datagram, up to n bytes of it into user memory at dst (the
// rest of a longer one is lost, as with UDP sockets elsewhere). from, if
// not 0: user address of uint32 ip, uint32 port. Returns bytes or -1.
int
sock_recv(struct sock *s, uint64 dst, int n, uint64 from)
{
  struct proc *pr = myproc();
  acquire(&s->lock);
  uint t0 = ticks;
  while(s->head == 0){
    if(killed(pr) || s->type == 0 || (s->timeout && ticks - t0 >= s->timeout)){
      release(&s->lock);
      return -1;
    }
    s->waiting = s->timeout != 0;
    sleep(s, &s->lock);
    s->waiting = 0;
  }
  struct pkt *k = s->head;
  s->head = k->next;
  if(s->head == 0)
    s->tail = 0;
  s->qlen--;
  release(&s->lock);
  int m = k->len < n ? k->len : n;
  int r = m;
  if(m < 0 || copyout(pr->pagetable, dst, (char *)k->data, m) < 0)
    r = -1;
  uint32 addr[2] = { k->sip, k->sport };
  if(r >= 0 && from && copyout(pr->pagetable, from, (char *)addr, sizeof addr) < 0)
    r = -1;
  kfree(k);
  return r;
}

// one datagram of n bytes from user memory at src to ip:port. UDP: the
// payload. ICMP: an echo request (type, code, checksum, id, seq, data): the
// id becomes the socket's, the checksum is computed here. Returns n or -1.
int
sock_send(struct sock *s, uint64 src, int n, uint32 ip, int port)
{
  struct proc *pr = myproc();
  int hl = s->type == SOCK_UDP ? UDP_HLEN : 0;
  if(n < 0 || n > UDP_MAX || (s->type == SOCK_ICMP && n < ICMP_HLEN))
    return -1;
  if(s->type == SOCK_UDP && (port <= 0 || port > 0xFFFF))
    return -1;
  if(s->port == 0 && sock_bind(s, 0) < 0)
    return -1;
  uchar mac[6];
  if(arp_resolve(ip, mac) < 0)
    return -1;
  uchar *f = kalloc();
  if(f == 0)
    return -1;
  uchar *p = f + ETH_HLEN + IP_HLEN;
  if(copyin(pr->pagetable, (char *)p + hl, src, n) < 0){
    kfree(f);
    return -1;
  }
  if(s->type == SOCK_UDP){
    put16(p, s->port);
    put16(p + 2, port);
    put16(p + 4, UDP_HLEN + n);
    put16(p + 6, 0);
    uint16 c = udp_csum(NET_IP, ip, p, UDP_HLEN + n);
    put16(p + 6, c == 0 ? 0xFFFF : c);
    ip_send(f, mac, ip, 17, UDP_HLEN + n);
  } else {
    p[0] = 8;
    p[1] = 0;
    put16(p + 2, 0);
    put16(p + 4, s->port);
    put16(p + 2, csum_fold(csum_add(0, p, n)));
    ip_send(f, mac, ip, 1, n);
  }
  kfree(f);
  return n;
}

void
net_stats(struct netstat *st)
{
  *st = netstat;
  nic_stats(st);
}
