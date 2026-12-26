struct stat;

// system calls
int fork(void);
int exit(int) __attribute__((noreturn));
int wait(int*);
int pipe(int*);
int write(int, const void*, int);
int read(int, void*, int);
int close(int);
int kill(int);
int exec(const char*, char**);
int open(const char*, int);
int mknod(const char*, short, short);
int unlink(const char*);
int fstat(int fd, struct stat*);
int link(const char*, const char*);
int mkdir(const char*);
int chdir(const char*);
int dup(int);
int getpid(void);
char* sbrk(int);
int sleep(int);
int uptime(void);
int socket(int);
int bind(int, int);
int sendto(int, const void*, int, uint, int);
int recvfrom(int, void*, int, uint*);
int settimeout(int, int);
struct netstat;
int netstat(struct netstat*);

// network (kernel/net.h, guide 45)
#define SOCK_UDP  1
#define SOCK_ICMP 2
#define IP4(a, b, c, d) ((uint)(a) << 24 | (uint)(b) << 16 | (uint)(c) << 8 | (uint)(d))
struct netstat {
  uint rx_frames, rx_arp, rx_ip, rx_icmp, rx_udp;
  uint drop_short, drop_eth_type, drop_arp_bad, drop_ip_bad, drop_ip_frag, drop_not_me;
  uint drop_icmp_bad, drop_udp_bad, drop_no_port, drop_queue_full;
  uint tx_frames, tx_drop, arp_requests, echo_replies, port_unreach;
  uint nic_rxok, nic_rxnobuf, nic_rxbad, nic_rxfilt, nic_txok, nic_polls;
};
uint parseip(const char*);

// ulib.c
int stat(const char*, struct stat*);
char* strcpy(char*, const char*);
void *memmove(void*, const void*, int);
char* strchr(const char*, char c);
int strcmp(const char*, const char*);
void fprintf(int, const char*, ...) __attribute__ ((format (printf, 2, 3)));
void printf(const char*, ...) __attribute__ ((format (printf, 1, 2)));
char* gets(char*, int max);
uint strlen(const char*);
void* memset(void*, int, uint);
void* malloc(uint);
void free(void*);
int atoi(const char*);
int memcmp(const void *, const void *, uint);
void *memcpy(void *, const void *, uint);
