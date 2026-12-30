

/* uart_rx_test.c —— 接收/找帧/CRC校验/序号丢包统计/自测CPU
 * 用法: ./uart_rx_test /dev/ttyS3 1500000 300
 * 编译: gcc -O2 -o uart_rx_test uart_rx_test.c   */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <unistd.h>
#include <poll.h>
#include <termios.h>
#include <time.h>

#define MAX_FRAME 4096
enum { ST_SYNC0, ST_SYNC1, ST_HEAD, ST_BODY };

static volatile int g_run = 1;
static void on_sig(int s){ (void)s; g_run = 0; }

static uint32_t g_tab[256];
static void crc32_init(void){
    for (uint32_t i = 0; i < 256; i++){
        uint32_t c = i;
        for (int k = 0; k < 8; k++) c = (c&1) ? 0xEDB88320u ^ (c>>1) : c>>1;
        g_tab[i] = c;
    }
}
static uint32_t crc32_buf(const uint8_t *p, size_t n){
    uint32_t c = 0xFFFFFFFF;
    while (n--) c = g_tab[(c ^ *p++) & 0xFF] ^ (c >> 8);
    return ~c;
}
static double now_s(void){
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec/1e9;
}
static double cpu_time_s(void){          /* 本进程累计CPU时间 */
    char buf[1024]; FILE *f = fopen("/proc/self/stat","r");
    if (!f) return -1;
    size_t n = fread(buf,1,sizeof(buf)-1,f); buf[n]=0; fclose(f);
    char *p = strrchr(buf, ')'); if (!p) return -1;
    long u=0,s=0; int field = 2;
    for (char *t = strtok(p+2," "); t; t = strtok(NULL," ")){
        if (++field == 14) u = atol(t);
        else if (field == 15){ s = atol(t); break; }
    }
    return (u+s) / (double)sysconf(_SC_CLK_TCK);
}

int main(int argc, char **argv){
    const char *dev = argc>1 ? argv[1] : "/dev/ttyS3";
    speed_t baud = argc>2 ? (speed_t)atoi(argv[2]) : 1500000;
    double  dur  = argc>3 ? atof(argv[3]) : 60;

    int fd = open(dev, O_RDONLY | O_NOCTTY | O_NONBLOCK);
    if (fd < 0){ perror(dev); return 1; }
    struct termios tio; tcgetattr(fd, &tio);
    cfmakeraw(&tio);                      /* 关键: 原始模式 */
    cfsetspeed(&tio, baud);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cc[VMIN]=0; tio.c_cc[VTIME]=0;
    tcsetattr(fd, TCSANOW, &tio);
    tcflush(fd, TCIFLUSH);
    signal(SIGINT, on_sig);
    crc32_init();

    uint64_t bytes=0, ok=0, lost=0, dup=0, crc_err=0, len_err=0, sync_lost=0;
    uint32_t last_seq=0; int has_seq=0;
    uint8_t rbuf[64*1024], fbuf[MAX_FRAME];
    size_t have=0, total=0; int state = ST_SYNC0;

    double t0 = now_s(), t_rep = t0, c0 = cpu_time_s();
    uint64_t rep_bytes = 0; double rep_cpu = 0;

    while (g_run && now_s() - t0 < dur){
        struct pollfd pf = { .fd=fd, .events=POLLIN };
        if (poll(&pf, 1, 100) <= 0) continue;
        int n = read(fd, rbuf, sizeof(rbuf));
        if (n <= 0){ if (n < 0 && errno != EAGAIN) perror("read"); continue; }
        bytes += n;
        for (int i = 0; i < n; i++){
            uint8_t b = rbuf[i];
            switch (state){
            case ST_SYNC0:
                if (b==0xAA){ fbuf[0]=b; state=ST_SYNC1; } else sync_lost++;
                break;
            case ST_SYNC1:
                if (b==0x55){ fbuf[1]=b; have=2; state=ST_HEAD; }
                else { state = (b==0xAA)?ST_SYNC1:ST_SYNC0; if(b!=0xAA) sync_lost++; }
                break;
            case ST_HEAD:
                fbuf[have++] = b;
                if (have == 8){
                    uint16_t len = fbuf[6] | (fbuf[7]<<8);
                    if (len > MAX_FRAME-12){ len_err++; have=0; state=ST_SYNC0; }
                    else { total = 12u+len; state = ST_BODY; }
                }
                break;
            case ST_BODY:
                fbuf[have++] = b;
                if (have == total){
                    state = ST_SYNC0; have = 0;
                    uint32_t crc_rx = fbuf[total-4] | (fbuf[total-3]<<8)
                                    | (fbuf[total-2]<<16) | ((uint32_t)fbuf[total-1]<<24);
                    if (crc32_buf(fbuf, total-4) != crc_rx){ crc_err++; break; }
                    uint32_t seq = fbuf[2] | (fbuf[3]<<8) | (fbuf[4]<<16) | ((uint32_t)fbuf[5]<<24);
                    if (has_seq){
                        uint32_t d = seq - last_seq;   /* u32回绕天然安全 */
                        if (d > 1)
						{
							lost += d-1;
							printf("丢帧last_seq=%llu seq=%llu \n",last_seq,seq);
						}
						else if (d==0)
						{
							dup++;
							printf("相同帧last_seq=%llu seq=%llu \n",last_seq,seq);
						}
                    }
                    last_seq = seq; has_seq = 1; ok++;
                }
                break;
            }
        }
        double t = now_s();
        if (t - t_rep >= 5){
            double c = cpu_time_s();
            printf("[t=%6.1fs] 吞吐%7.1f KB/s | ok=%llu lost=%llu dup=%llu crcErr=%llu | 进程CPU %.2f%%\n",
                   t-t0, (bytes-rep_bytes)/1024.0/(t-t_rep),
                   (unsigned long long)ok,(unsigned long long)lost,(unsigned long long)dup,
                   (unsigned long long)crc_err, 100.0*(c-rep_cpu)/(t-t_rep));
            rep_bytes = bytes; rep_cpu = c; t_rep = t;
        }
    }
    double el = now_s() - t0;
    printf("\n== 汇总 == %.1fs | 字节%llu(%.1fKB/s) | 好帧%llu 序号丢帧%llu CRC错%llu "
           "长度错%llu 失步字节%llu | 帧丢包率≈%.4f%% | 平均CPU %.2f%%\n",
           el,(unsigned long long)bytes,bytes/1024.0/el,
           (unsigned long long)ok,(unsigned long long)lost,(unsigned long long)crc_err,
           (unsigned long long)len_err,(unsigned long long)sync_lost,
           lost*100.0/(ok+lost+1e-9), 100.0*(cpu_time_s()-c0)/el);
    close(fd);
    return 0;
}



