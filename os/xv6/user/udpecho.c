// udpecho: a UDP echo server (guide 45).
//   udpecho [port] [count]
// Sends every datagram that arrives on port (default 7) back to its sender
// and prints a line for it: size, sender, and the first bytes if they are
// printable. Stops after count datagrams (default 0: never).
#include "kernel/types.h"
#include "user/user.h"

static void
printip(uint ip)
{
  printf("%d.%d.%d.%d", ip >> 24, (ip >> 16) & 0xFF, (ip >> 8) & 0xFF, ip & 0xFF);
}

int
main(int argc, char *argv[])
{
  int port = argc > 1 ? atoi(argv[1]) : 7;
  int count = argc > 2 ? atoi(argv[2]) : 0;
  int fd = socket(SOCK_UDP);
  if(fd < 0 || bind(fd, port) < 0){
    fprintf(2, "udpecho: can't bind port %d\n", port);
    exit(1);
  }
  printf("udpecho: listening on port %d\n", port);
  static char buf[1500];
  for(int k = 0; count == 0 || k < count; k++){
    uint from[2];
    int n = recvfrom(fd, buf, sizeof buf, from);
    if(n < 0)
      break;
    printf("udpecho: %d bytes from ", n);
    printip(from[0]);
    printf(":%d", from[1]);
    int show = n < 32 ? n : 32, ok = 1;
    for(int i = 0; i < show; i++)
      if(buf[i] < ' ' || buf[i] > '~')
        ok = 0;
    if(ok && show){
      char s[33];
      memmove(s, buf, show);
      s[show] = 0;
      printf(" \"%s\"", s);
    }
    printf("\n");
    if(sendto(fd, buf, n, from[0], from[1]) < 0)
      printf("udpecho: reply failed\n");
  }
  close(fd);
  exit(0);
}
