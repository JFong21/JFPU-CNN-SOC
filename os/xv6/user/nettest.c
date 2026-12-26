// nettest: the socket system calls against bad arguments (guide 45). Every
// call here must fail cleanly or work; none may crash or leak. Prints
// "nettest: OK" at the end, or the first check that failed.
#include "kernel/types.h"
#include "kernel/fcntl.h"
#include "user/user.h"

static int fails;

static void
check(int ok, const char *what)
{
  if(!ok){
    printf("nettest: FAIL %s\n", what);
    fails++;
  }
}

int
main(void)
{
  struct netstat st;
  check(netstat(&st) == 0, "netstat");
  check(netstat((struct netstat *)0xFFFFF000) < 0, "netstat to a kernel address");

  check(socket(0) < 0 && socket(3) < 0 && socket(-1) < 0, "socket of a bad type");
  int fd = socket(SOCK_UDP);
  check(fd >= 0, "socket");
  check(bind(0, 5000) < 0, "bind on the console");
  check(bind(99, 5000) < 0 && bind(-1, 5000) < 0, "bind on a bad fd");
  check(bind(fd, -1) < 0 && bind(fd, 65536) < 0, "bind to a bad port");
  check(bind(fd, 5000) == 0, "bind");
  check(bind(fd, 5001) < 0, "bind twice");
  int fd2 = socket(SOCK_UDP);
  check(bind(fd2, 5000) < 0, "bind to a taken port");
  check(bind(fd2, 0) == 0, "bind to any port");
  int icmp = socket(SOCK_ICMP);
  check(bind(icmp, 5000) == 0, "the same number as an ICMP id");

  static char big[2000];
  uint pc = IP4(192, 168, 7, 1);
  check(sendto(fd, big, 1473, pc, 9) < 0, "send 1473 bytes");
  check(sendto(fd, big, -1, pc, 9) < 0, "send -1 bytes");
  check(sendto(fd, (void *)0xFFFFF000, 10, pc, 9) < 0, "send from a kernel address");
  check(sendto(fd, big, 10, pc, 0) < 0 && sendto(fd, big, 10, pc, 70000) < 0, "send to a bad port");
  check(sendto(fd, big, 10, IP4(10, 0, 0, 1), 9) < 0, "send to another subnet");
  check(sendto(fd, big, 10, IP4(192, 168, 7, 2), 9) < 0, "send to ourselves");
  check(sendto(fd, big, 10, IP4(192, 168, 7, 0), 9) < 0, "send to the network address");
  check(sendto(icmp, big, 7, pc, 0) < 0, "ICMP shorter than its header");
  check(sendto(1, big, 10, pc, 9) < 0, "sendto on the console");

  check(settimeout(fd, -5) < 0, "negative timeout");
  check(settimeout(fd, 0x7FFFFFFF) < 0, "a timeout too long to count in ticks");
  check(settimeout(fd, 30) == 0, "timeout");
  uint from[2];
  int t0 = uptime();
  check(recvfrom(fd, big, 100, from) < 0, "recvfrom times out");
  check(uptime() - t0 >= 15, "the timeout waited 30 ms");
  settimeout(fd, 10);
  check(read(fd, big, 100) < 0, "read times out");
  check(write(fd, big, 10) < 0, "write is refused");
  check(recvfrom(0, big, 10, from) < 0, "recvfrom on the console");

  // a socket survives fork; both copies close
  int pid = fork();
  if(pid == 0){
    close(fd);
    exit(0);
  }
  wait(0);
  check(bind(fd2, 5002) < 0, "fd2 still bound after fork");
  close(fd);
  close(fd2);
  close(icmp);

  // every socket, then none: no leak
  int fds[20], n = 0;
  while(n < 20 && (fds[n] = socket(SOCK_UDP)) >= 0)
    n++;
  check(n >= 8 && n < 20, "a limited number of sockets");
  for(int i = 0; i < n; i++)
    close(fds[i]);
  int again = 0;
  while(again < 20 && (fds[again] = socket(SOCK_UDP)) >= 0)
    again++;
  check(again == n, "every socket back after close");
  for(int i = 0; i < again; i++)
    close(fds[i]);
  fd = socket(SOCK_UDP);
  check(bind(fd, 5000) == 0, "port 5000 free again");
  close(fd);

  printf(fails ? "nettest: FAILED\n" : "nettest: OK\n");
  exit(fails != 0);
}
