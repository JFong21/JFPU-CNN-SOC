// netstat: the network stack's and the Ethernet controller's counters (guide 45).
#include "kernel/types.h"
#include "user/user.h"

static const char *names[] = {
  "rx_frames", "rx_arp", "rx_ip", "rx_icmp", "rx_udp",
  "drop_short", "drop_eth_type", "drop_arp_bad", "drop_ip_bad", "drop_ip_frag", "drop_not_me",
  "drop_icmp_bad", "drop_udp_bad", "drop_no_port", "drop_queue_full",
  "tx_frames", "tx_drop", "arp_requests", "echo_replies", "port_unreach",
  "nic_rxok", "nic_rxnobuf", "nic_rxbad", "nic_rxfilt", "nic_txok", "nic_polls",
};

int
main(void)
{
  struct netstat st;
  if(netstat(&st) < 0){
    fprintf(2, "netstat: failed\n");
    exit(1);
  }
  uint *v = (uint *)&st;
  for(int i = 0; i < sizeof names / sizeof names[0]; i++)
    printf("%s %d\n", names[i], v[i]);
  exit(0);
}
