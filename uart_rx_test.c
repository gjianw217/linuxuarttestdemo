
/* uart_rx_test.c v3 —— RK3568 串口接收 / 找帧 / CRC校验 / 丢包与read统计
 *
 * v3 修改(相对 v2):
 *   1. 参数解析改用 getopt: -d 设备, -b 波特率, -t 时长, -v 打印控制
 *   2. -v 打印等级: 无=静默, -v=采样, -vv=全量
 *   3. 增加 -h 帮助信息
 *
 * 用法: ./uart_rx_test -d <设备> [-b 波特率] [-t 时长秒] [-v|-vv] [-h]
 * 示例: ./uart_rx_test -d /dev/ttyS9 -b 1500000 -t 30 -vv
 * 编译: gcc -O2 -Wall -o uart_rx_test uart_rx_test.c
 */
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
#include <getopt.h>
#include <sys/ioctl.h>

#define MAX_FRAME    4096
#define SAMPLE_EVERY 500

static volatile sig_atomic_t g_run = 1;
static void on_sig(int s){ (void)s; g_run = 0; }

/* ---------------- CRC32(与 mcu_sim.c 一致) ---------------- */
static uint32_t g_tab[256];
static void crc32_init(void)
{
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++)
            c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        g_tab[i] = c;
    }
}
static uint32_t crc32_buf(const uint8_t *p, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    while (n--) c = g_tab[(c ^ *p++) & 0xFF] ^ (c >> 8);
    return ~c;
}

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}
static double cpu_time_s(void)
{
    char buf[1024];
    FILE *f = fopen("/proc/self/stat", "r");
    if (!f) return -1;
    size_t n = fread(buf, 1, sizeof(buf) - 1, f);
    buf[n] = 0;  fclose(f);
    char *p = strrchr(buf, ')');
    if (!p) return -1;
    long u = 0, s = 0;  int field = 2;
    for (char *t = strtok(p + 2, " "); t; t = strtok(NULL, " ")) {
        if (++field == 14) u = atol(t);
        else if (field == 15) { s = atol(t); break; }
    }
    return (u + s) / (double)sysconf(_SC_CLK_TCK);
}

/* -------------- 波特率: 与 mcu_sim.c 相同的两级方案 -------------- */
static speed_t std_speed(int baud, int *found)
{
    static const struct { int v; speed_t c; } tab[] = {
        {1200,B1200},{2400,B2400},{4800,B4800},{9600,B9600},
        {19200,B19200},{38400,B38400},{57600,B57600},{115200,B115200},
        {230400,B230400},{460800,B460800},{500000,B500000},{576000,B576000},
        {921600,B921600},{1000000,B1000000},{1152000,B1152000},
        {1500000,B1500000},{2000000,B2000000},{2500000,B2500000},
        {3000000,B3000000},{3500000,B3500000},{4000000,B4000000},
    };
    *found = 0;
    for (size_t i = 0; i < sizeof(tab)/sizeof(tab[0]); i++)
        if (tab[i].v == baud) { *found = 1; return tab[i].c; }
    return 0;
}
#ifndef BOTHER
#define BOTHER 0010000
#endif
#ifndef TCSETS2
#define TCSETS2 _IOW('T', 0x2C, struct termios2)
#endif
struct termios2 {
    tcflag_t c_iflag, c_oflag, c_cflag, c_lflag;
    cc_t     c_line;
    cc_t     c_cc[NCCS];
    speed_t  c_ispeed, c_ospeed;
};
static int set_baud(int fd, int baud)
{
    struct termios tio;
    if (tcgetattr(fd, &tio) != 0) return -1;
    cfmakeraw(&tio);
    tio.c_cflag &= ~CSTOPB;
    tio.c_cflag &= ~PARENB;
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;
    int found;
    speed_t s = std_speed(baud, &found);
    if (found) {
        cfsetispeed(&tio, s);
        cfsetospeed(&tio, s);
        return tcsetattr(fd, TCSANOW, &tio);
    }
    struct termios2 t2;
    memset(&t2, 0, sizeof(t2));
    t2.c_iflag = IGNBRK | IGNPAR;
    t2.c_cflag = CS8 | CREAD | CLOCAL | BOTHER;
    t2.c_cc[VMIN]  = 0;
    t2.c_cc[VTIME] = 0;
    t2.c_ispeed = (speed_t)baud;
    t2.c_ospeed = (speed_t)baud;
    return ioctl(fd, TCSETS2, &t2);
}

enum { ST_SYNC0, ST_SYNC1, ST_HEAD, ST_BODY };

static void usage(const char *prog)
{
    fprintf(stderr,
        "用法: %s -d <设备> [选项]\n"
        "\n"
        "选项:\n"
        "  -d <设备>     串口设备路径 (必需, 如 /dev/ttyS9)\n"
        "  -b <波特率>   波特率, 默认 1500000\n"
        "  -t <时长秒>   接收时长(秒), 默认 60\n"
        "  -v            采样打印(前20次+每500次read)\n"
        "  -vv           全量打印每次read\n"
        "  -h            显示帮助\n"
        "\n"
        "示例:\n"
        "  %s -d /dev/ttyS9 -t 30 -v\n"
        "  %s -d /dev/ttyS3 -b 921600 -t 10 -vv\n",
        prog, prog, prog);
}

int main(int argc, char **argv)
{
    const char *dev  = NULL;
    int   baud       = 1500000;
    double dur       = 60;
    int   verbosity  = 0;  /* 0=静默, 1=采样, 2=全量 */
    int opt;

    while ((opt = getopt(argc, argv, "d:b:t:vvh")) != -1) {
        switch (opt) {
        case 'd': dev  = optarg;        break;
        case 'b': baud = atoi(optarg);  break;
        case 't': dur  = atof(optarg);  break;
        case 'v': verbosity++;          break;
        case 'h': usage(argv[0]); return 0;
        default:  usage(argv[0]); return 1;
        }
    }
    if (!dev) {
        fprintf(stderr, "错误: 必须通过 -d 指定串口设备\n\n");
        usage(argv[0]);
        return 1;
    }

    int fd = open(dev, O_RDONLY | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) { perror(dev); return 1; }
    if (set_baud(fd, baud) != 0) { perror("set_baud"); close(fd); return 1; }
    tcflush(fd, TCIFLUSH);
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    crc32_init();
    setvbuf(stdout, NULL, _IOLBF, 0);

    uint64_t bytes = 0, ok = 0, lost = 0, dup = 0, crc_err = 0, len_err = 0, sync_lost = 0;
    uint64_t r_cnt = 0, r_err = 0;              /* [修改4/5] read统计 */
    int64_t  r_sum = 0, r_min = INT64_MAX, r_max = 0;
    uint32_t last_seq = 0;
    int has_seq = 0;
    uint8_t  rbuf[64 * 1024], fbuf[MAX_FRAME];
    size_t have = 0, total = 0;
    int state = ST_SYNC0;

    double t0 = now_s(), t_rep = t0, c0 = cpu_time_s();
    uint64_t rep_bytes = 0;
    double rep_cpu = 0;

    while (g_run && now_s() - t0 < dur) {
        struct pollfd pf = { .fd = fd, .events = POLLIN };
        int pr = poll(&pf, 1, 100);
        if (pr < 0) { if (errno == EINTR) continue; perror("poll"); break; }
        if (pr == 0) continue;

        /* ---- 排空循环: read到EAGAIN为止 [修改4: 统计+打印] ---- */
        for (;;) {
            ssize_t n = read(fd, rbuf, sizeof(rbuf));
            if (n > 0) {
                r_cnt++;  r_sum += n;
                if (n < r_min) r_min = n;
                if (n > r_max) r_max = n;
                if (verbosity >= 2 || (verbosity == 1 && (r_cnt <= 20 || r_cnt % SAMPLE_EVERY == 0)))
                    printf("[r#%llu] read返回 %zd 字节 (累计 %llu B)\n",
                           (unsigned long long)r_cnt, n, (unsigned long long)r_sum);
                bytes += (uint64_t)n;

                for (ssize_t i = 0; i < n; i++) {
                    uint8_t b = rbuf[i];
                    switch (state) {
                    case ST_SYNC0:
                        if (b == 0xAA) { fbuf[0] = b; state = ST_SYNC1; }
                        else sync_lost++;
                        break;
                    case ST_SYNC1:
                        if (b == 0x55) { fbuf[1] = b; have = 2; state = ST_HEAD; }
                        else {
                            state = (b == 0xAA) ? ST_SYNC1 : ST_SYNC0;
                            if (b != 0xAA) sync_lost++;
                        }
                        break;
                    case ST_HEAD:
                        fbuf[have++] = b;
                        if (have == 8) {
                            uint16_t len = fbuf[6] | (fbuf[7] << 8);
                            if (len > MAX_FRAME - 12) {
                                len_err++;  have = 0;  state = ST_SYNC0;
                            } else {
                                total = 12u + (size_t)len;
                                state = ST_BODY;
                            }
                        }
                        break;
                    case ST_BODY:
                        fbuf[have++] = b;
                        if (have == total) {
                            state = ST_SYNC0;  have = 0;
                            uint32_t crc_rx = fbuf[total-4] | (fbuf[total-3] << 8)
                                            | (fbuf[total-2] << 16)
                                            | ((uint32_t)fbuf[total-1] << 24);
                            if (crc32_buf(fbuf, total - 4) != crc_rx) { crc_err++; break; }
                            uint32_t seq = fbuf[2] | (fbuf[3] << 8)
                                         | (fbuf[4] << 16) | ((uint32_t)fbuf[5] << 24);
                            if (has_seq) {
                                uint32_t d = seq - last_seq;   /* u32回绕天然安全 */
                                 if (d > 1)
				{
				    lost += d-1;
				    if (verbosity >= 1) printf("丢帧last_seq=%u seq=%u \n",last_seq,seq);
				}
				else if (d==0)
				{
				    dup++;
				    if (verbosity >= 1) printf("相同帧last_seq=%u seq=%u \n",last_seq,seq);
				}
                            }
                            last_seq = seq;  has_seq = 1;  ok++;
                        }
                        break;
                    }
                }
            } else if (n == 0) {
                break;
            } else {
                if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) break;
                r_err++;  perror("read");  break;
            }
        }

        /* ---- 5秒报告 ---- */
        double t = now_s();
        if (t - t_rep >= 5 && verbosity >= 1) {
            double c = cpu_time_s();
            printf("[t=%6.1fs] 吞吐%7.1f KB/s | ok=%llu lost=%llu dup=%llu crcErr=%llu | 进程CPU %.2f%%\n",
                   t - t0, (bytes - rep_bytes) / 1024.0 / (t - t_rep),
                   (unsigned long long)ok, (unsigned long long)lost,
                   (unsigned long long)dup, (unsigned long long)crc_err,
                   100.0 * (c - rep_cpu) / (t - t_rep));
            rep_bytes = bytes;  rep_cpu = c;  t_rep = t;
        } else if (t - t_rep >= 5) {
            rep_bytes = bytes;  rep_cpu = cpu_time_s();  t_rep = t;
        }
    }

    /* ---- 结束汇总 [修改5: read统计] ---- */
    double el = now_s() - t0;
    printf("\n== 汇总 ==\n");
    printf("运行时长   : %.1f s\n", el);
    printf("read调用   : %llu 次(错误 %llu 次) | 接收 %llu 字节 (%.1f KB/s)\n",
           (unsigned long long)r_cnt, (unsigned long long)r_err,
           (unsigned long long)bytes, el > 0 ? bytes / 1024.0 / el : 0.0);
    if (r_cnt)
        printf("单次read   : min=%lld avg=%.1f max=%lld 字节\n",
               (long long)r_min, (double)r_sum / (double)r_cnt, (long long)r_max);
    else
        printf("单次read   : 无数据\n");
    printf("好帧 %llu | 序号丢帧 %llu | 重复 %llu | CRC错 %llu | 长度错 %llu | 失步字节 %llu\n",
           (unsigned long long)ok, (unsigned long long)lost, (unsigned long long)dup,
           (unsigned long long)crc_err, (unsigned long long)len_err,
           (unsigned long long)sync_lost);
    printf("帧丢包率   : %.4f%%\n", lost * 100.0 / (ok + lost + 1e-9));
    printf("进程CPU    : 平均 %.2f%%\n",
           el > 0 ? 100.0 * (cpu_time_s() - c0) / el : 0.0);
    close(fd);
    return 0;
}


