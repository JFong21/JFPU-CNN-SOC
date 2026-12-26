// udpsend: send one UDP datagram and print the answer (guide 45).
//   udpsend a.b.c.d port message
// Waits up to 2 s for one datagram back on the same socket.
#include "kernel/types.h"
#include "user/user.h"

int
main(int argc, char *argv[])
{
  if(argc < 4){
    fprintf(2, "usage: udpsend a.b.c.d port message\n");
    exit(1);
  }
  uint ip = parseip(argv[1]);
  int port = atoi(argv[2]);
  int fd = socket(SOCK_UDP);
  if(ip == 0 || port <= 0 || fd < 0){
    fprintf(2, "udpsend: bad arguments or no network\n");
    exit(1);
  }
  settimeout(fd, 2000);
  if(sendto(fd, argv[3], strlen(argv[3]), ip, port) < 0){
    printf("udpsend: send failed\n");
    exit(1);
  }
  static char buf[1473];
  uint from[2];
  int n = recvfrom(fd, buf, sizeof buf - 1, from);
  if(n < 0){
    printf("udpsend: no answer\n");
    exit(1);
  }
  buf[n] = 0;
  printf("udpsend: answer from port %d: %s\n", from[1], buf);
  close(fd);
  exit(0);
}
