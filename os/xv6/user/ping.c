// ping: ICMP echo to another machine (guide 45).
//   ping a.b.c.d [count] [bytes]
// Sends count (default 4) echo requests with bytes (default 56) of data,
// 20 ms apart, and prints each reply with its round trip in clock ticks
// converted to ms. Exit status 0 if every request was answered.
#include "kernel/types.h"
#include "user/user.h"

#define TICK_MS 2

int
main(int argc, char *argv[])
{
  if(argc < 2){
    fprintf(2, "usage: ping a.b.c.d [count] [bytes]\n");
    exit(1);
  }
  uint ip = parseip(argv[1]);
  int count = argc > 2 ? atoi(argv[2]) : 4;
  int bytes = argc > 3 ? atoi(argv[3]) : 56;
  if(ip == 0 || count < 1 || bytes < 0 || bytes > 1464){
    fprintf(2, "ping: bad arguments\n");
    exit(1);
  }
  int fd = socket(SOCK_ICMP);
  if(fd < 0){
    fprintf(2, "ping: no network\n");
    exit(1);
  }
  settimeout(fd, 1000);
  static uchar req[1472], rep[1472];
  int got = 0;
  for(int seq = 1; seq <= count; seq++){
    memset(req, 0, 8);
    req[0] = 8;                          // echo request; the kernel sets id and checksum
    req[6] = seq >> 8;
    req[7] = seq;
    for(int i = 0; i < bytes; i++)
      req[8 + i] = i + seq;
    int t0 = uptime();
    if(sendto(fd, req, 8 + bytes, ip, 0) < 0){
      printf("ping: %s unreachable\n", argv[1]);
      continue;
    }
    for(;;){
      uint from[2];
      int n = recvfrom(fd, rep, sizeof rep, from);
      if(n < 0){
        printf("ping: seq=%d timed out\n", seq);
        break;
      }
      if(from[0] != ip || n != 8 + bytes || (rep[6] << 8 | rep[7]) != seq)
        continue;                        // a late reply to an earlier one
      if(memcmp(rep + 8, req + 8, bytes) != 0){
        printf("ping: seq=%d data differs\n", seq);
        break;
      }
      printf("%d bytes from %s: seq=%d time=%d ms\n", n, argv[1], seq, (uptime() - t0) * TICK_MS);
      got++;
      break;
    }
    sleep(10);
  }
  printf("ping: %d sent, %d received\n", count, got);
  close(fd);
  exit(got == count ? 0 : 1);
}
