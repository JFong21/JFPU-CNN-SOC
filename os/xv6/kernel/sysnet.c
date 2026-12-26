//
// Socket system calls (JFPU-CNN-SOC guide 45). A socket is a file
// descriptor (FD_SOCK), so close(), dup() and fork() work on it as on any
// file; read() takes the next datagram, write() is refused (no connect).
//
//   int socket(int type)                          SOCK_UDP or SOCK_ICMP
//   int bind(int fd, int port)                    0: any free port; ICMP: the echo id
//   int sendto(int fd, void *buf, int n, uint ip, int port)
//   int recvfrom(int fd, void *buf, int n, uint *from)   from[0] = ip, from[1] = port
//   int settimeout(int fd, int ms)                recvfrom gives -1 after ms; 0 = never
//   int netstat(struct netstat *st)
//
#include "types.h"
#include "riscv.h"
#include "defs.h"
#include "param.h"
#include "spinlock.h"
#include "proc.h"
#include "fs.h"
#include "sleeplock.h"
#include "file.h"
#include "net.h"

static int
argsock(int n, int *pfd, struct file **pf)
{
  int fd;
  struct file *f;

  argint(n, &fd);
  if(fd < 0 || fd >= NOFILE || (f = myproc()->ofile[fd]) == 0 || f->type != FD_SOCK)
    return -1;
  if(pfd)
    *pfd = fd;
  if(pf)
    *pf = f;
  return 0;
}

uint64
sys_socket(void)
{
  int type, fd;
  struct file *f;
  struct sock *s;
  struct proc *p = myproc();

  argint(0, &type);
  if(!nic_present || (s = sock_alloc(type)) == 0)
    return -1;
  if((f = filealloc()) == 0){
    sock_close(s);
    return -1;
  }
  f->type = FD_SOCK;
  f->readable = 1;
  f->writable = 0;
  f->sock = s;
  for(fd = 0; fd < NOFILE; fd++){
    if(p->ofile[fd] == 0){
      p->ofile[fd] = f;
      return fd;
    }
  }
  fileclose(f);
  return -1;
}

uint64
sys_bind(void)
{
  struct file *f;
  int port;

  if(argsock(0, 0, &f) < 0)
    return -1;
  argint(1, &port);
  return sock_bind(f->sock, port);
}

uint64
sys_sendto(void)
{
  struct file *f;
  uint64 buf;
  int n, ip, port;

  if(argsock(0, 0, &f) < 0)
    return -1;
  argaddr(1, &buf);
  argint(2, &n);
  argint(3, &ip);
  argint(4, &port);
  return sock_send(f->sock, buf, n, (uint32)ip, port);
}

uint64
sys_recvfrom(void)
{
  struct file *f;
  uint64 buf, from;
  int n;

  if(argsock(0, 0, &f) < 0)
    return -1;
  argaddr(1, &buf);
  argint(2, &n);
  argaddr(3, &from);
  return sock_recv(f->sock, buf, n, from);
}

uint64
sys_settimeout(void)
{
  struct file *f;
  int ms;

  if(argsock(0, 0, &f) < 0)
    return -1;
  argint(1, &ms);
  return sock_settimeout(f->sock, ms);
}

uint64
sys_netstat(void)
{
  uint64 dst;
  struct netstat st;

  argaddr(0, &dst);
  net_stats(&st);
  if(copyout(myproc()->pagetable, dst, (char *)&st, sizeof st) < 0)
    return -1;
  return 0;
}
