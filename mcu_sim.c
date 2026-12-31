
/* mcu_sim.c v3 —— 模拟 MCU 发送端(非阻塞 + write返回值打印 + 发送总量统计)
 *
 * v3 修改(相对 v2):
 *   1. [bug修复] g_run/on_sig 移到文件最前(wait_until 引用之前)。
 *      v2 中 wait_until 在前、g_run 定义在后, C 要求先定义后使用
 *   2. 每次 write 后打印返回值: 默认采样(前20次 + 每500次 + 所有短写/错误),
 *      加 -v 全量打印; 控制台若是低速调试串口, 全量打印会影响节拍
 *   3. 退出前限时收尾发完在途帧, 最后汇总:
 *      完整发送帧数/字节、write返回值累计(真正交给内核的字节)、
 *      write调用次数与单次min/avg/max、帧发起间隔min/avg/max、落后节拍次数
 *
 * 帧格式(与 uart_rx_test.c 严格一致):
 *   AA 55 | seq(u32 LE) | len(u16 LE) | payload(len B) | crc32(u32 LE)
 *
 * 用法:
 *   ./mcu_sim -d /dev/ttyUSB0 -b 1500000                # 2500B帧 40ms周期 60s (500kbps)
 *   ./mcu_sim -d /dev/ttyUSB0 -b 1500000 -p 0.5 -v      # 0.5ms周期, 全量打印
 *   ./mcu_sim -d /dev/ttyUSB0 -b 1500000 -p 0           # 连续压测(无节拍)
 *   ./mcu_sim -d /dev/ttyUSB0 -b 1500000 -n 100         # 发满100帧即停
 * 编译: gcc -O2 -Wall -o mcu_sim mcu_sim.c
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <unistd.h>
#include <termios.h>
#include <time.h>
#include <poll.h>
#include <getopt.h>
#include <sys/ioctl.h>

#define SYNC0        0xAA
#define SYNC1        0x55
#define OVERHEAD     12          /* 同步2 + seq4 + len2 + crc4 */
#define MAX_FRAME    4096
#define POLL_CAP_MS  100         /* 单次poll上限 */
#define SAMPLE_EVERY 500         /* 打印采样间隔 */
#define DRAIN_MS     200         /* 退出前收尾在途帧限时(ms) */

/* ========== [修改1] 运行标志: 必须位于 wait_until() 之前 ========== */
static volatile sig_atomic_t g_run = 1;
static void on_sig(int s) { (void)s; g_run = 0; }

/* ---------------- CRC32 ---------------- */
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

/* ---------------- 时间 ---------------- */
static int64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}
/* 睡到指定时刻: >200us 用 nanosleep, 最后一段自旋保证精度 */
static void wait_until(int64_t target)
{
    while (g_run) {
        int64_t d = target - now_ns();
        if (d <= 0) return;
        if (d > 200000) {
            int64_t s = d - 100000;
            struct timespec ts = { s / 1000000000LL, s % 1000000000LL };
            nanosleep(&ts, NULL);
        }
    }
}

/* ---------------- 抖动 ---------------- */
static uint64_t rng = 0x9E3779B97F4A7C15ULL;
static uint64_t xorshift64(void)
{
    rng ^= rng << 13;  rng ^= rng >> 7;  rng ^= rng << 17;
    return rng;
}
static int64_t next_interval_ns(int64_t period, int64_t jit)
{
    if (jit <= 0) return period;
    int64_t r = (int64_t)(xorshift64() % (uint64_t)(2 * jit + 1)) - jit;
    int64_t p = period + r;
    return p > 0 ? p : 0;
}

/* -------------- 波特率: 标准常数优先, 非标准走 termios2/BOTHER -------------- */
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

/* ---------------- 组帧 ---------------- */
static void build_frame(uint8_t *f, uint32_t seq, int payload, size_t total)
{
    f[0] = SYNC0;  f[1] = SYNC1;
    f[2] = seq & 0xFF;          f[3] = (seq >> 8)  & 0xFF;
    f[4] = (seq >> 16) & 0xFF;  f[5] = (seq >> 24) & 0xFF;
    f[6] = payload & 0xFF;      f[7] = (payload >> 8) & 0xFF;
    memset(f + 8, (int)(seq & 0xFF), (size_t)payload);
    uint32_t crc = crc32_buf(f, total - 4);
    f[total-4] = crc & 0xFF;         f[total-3] = (crc >> 8)  & 0xFF;
    f[total-2] = (crc >> 16) & 0xFF; f[total-1] = (crc >> 24) & 0xFF;
}

int main(int argc, char **argv)
{
    const char *dev = NULL;
    int  baud = 0;
    double dur_s = 60.0, period_ms = 40.0, jitter_ms = 0.0;
    int  payload = 2488, verbose = 0;
    uint64_t max_frames = 0;
    long xseq = -1;             /* >=0: 该序号帧的CRC故意置错, 用于制造错误帧 */

    int opt;
    while ((opt = getopt(argc, argv, "d:b:t:p:j:s:n:x:hv")) != -1) {
        switch (opt) {
        case 'd': dev = optarg; break;
        case 'b': baud = atoi(optarg); break;
        case 't': dur_s = atof(optarg); break;
        case 'p': period_ms = atof(optarg); break;
        case 'j': jitter_ms = atof(optarg); break;
        case 's': payload = atoi(optarg); break;
        case 'n': max_frames = strtoull(optarg, NULL, 0); break;
        case 'v': verbose = 1; break;
        case 'x': xseq = atol(optarg); break;
        default:
            fprintf(stderr,
                "用法: %s -d <设备> -b <波特率> [选项]\n"
                "  -d <dev>    串口设备(必选)\n"
                "  -b <baud>   波特率(必选)\n"
                "  -t <sec>    发送时长, 0=无限, 默认60 (Ctrl+C 停止)\n"
                "  -p <ms>     帧间隔周期, 支持小数, 默认40; 0=连续压测\n"
                "  -j <ms>     周期抖动±ms(均匀分布), 默认0\n"
                "  -s <bytes>  payload字节数, 默认2488(帧总长2500)\n"
                "  -n <frames> 发指定帧数后退出, 0=不限\n"
                "  -x <seq>    把该序号帧的CRC故意置错, 制造1个错误帧 (默认-1=关闭)\n"
                "  -v          全量打印每次write返回值(默认采样: 前20+每500+短写/错误)\n"
                "例: %s -d /dev/ttyUSB0 -b 1500000            # 500kbps 60s\n"
                "    %s -d /dev/ttyUSB0 -b 1500000 -p 0.5     # 0.5ms 周期\n"
                "    %s -d /dev/ttyUSB0 -b 1500000 -p 0       # 连续压满线路\n",
                argv[0], argv[0], argv[0]);
            return 1;
        }
    }
    if (!dev || baud <= 0 || payload <= 0 || payload > MAX_FRAME - OVERHEAD) {
        fprintf(stderr, "参数非法: 需要 -d 设备 -b 波特率, 且 0 < payload <= %d\n",
                MAX_FRAME - OVERHEAD);
        return 1;
    }

    const size_t  total     = (size_t)OVERHEAD + payload;
    const int64_t period_ns = period_ms > 0 ? (int64_t)(period_ms * 1e6) : 0;
    const int64_t jitter_ns = (jitter_ms > 0 && period_ns > 0)
                            ? (int64_t)(jitter_ms * 1e6) : 0;
    const int64_t dur_ns    = dur_s > 0 ? (int64_t)(dur_s * 1e9) : 0;

    if (period_ns > 0) {
        int64_t min_p = (int64_t)total * 10LL * 1000000000LL / baud;
        if (period_ns < min_p)
            fprintf(stderr, "警告: 目标速率超线路容量(%d kbps), 实际将按线路速率连发\n",
                    baud / 10);
    }

    crc32_init();
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    setvbuf(stdout, NULL, _IOLBF, 0);

    int fd = open(dev, O_WRONLY | O_NOCTTY | O_NONBLOCK);   /* 非阻塞: write不卡 */
    if (fd < 0) { perror(dev); return 1; }
    if (set_baud(fd, baud) != 0) { perror("set_baud"); close(fd); return 1; }
    tcflush(fd, TCOFLUSH);

    printf("发送: %s @ %d bps | 帧长=%zu B(payload=%d) | 线路容量=%d kbps\n",
           dev, baud, total, payload, baud / 10);
    if (period_ns > 0)
        printf("节拍: 周期=%.3f ms(抖动±%.3f) | 目标=%.1f kbps | 时长=%s\n",
               period_ms, jitter_ms, total * 8.0 / (period_ms / 1000.0) / 1000.0,
               dur_ns > 0 ? "限时" : "无限");
    else
        printf("节拍: 连续压测 | 时长=%s\n", dur_ns > 0 ? "限时" : "无限");

    if (xseq >= 0)
        printf("注入: seq=%ld 那一帧的CRC将故意置错\n", xseq);

    uint8_t  f[MAX_FRAME];
    uint32_t seq = 0;
    uint64_t sent = 0, dropped = 0, werr = 0, late = 0, bytes = 0;
    size_t   f_len = 0, f_off = 0;
    int      have_frame = 0, cons_err = 0;

    /* write返回值统计 [修改2/3] */
    uint64_t w_cnt = 0;
    int64_t  w_sum = 0, w_min = INT64_MAX, w_max = 0;

    /* 帧发起间隔统计 */
    int64_t iv_min = INT64_MAX, iv_max = 0, iv_sum = 0, iv_cnt = 0;
    int64_t last_start = 0;

    int64_t t0 = now_ns(), tnext = t0, t_rep = t0;
    uint64_t rep_sent = 0, rep_bytes = 0;
    const int64_t tol_ns = period_ns > 0
        ? (period_ns / 4 < 100000 ? 100000 :
          (period_ns / 4 > 2000000 ? 2000000 : period_ns / 4)) : 0;

    while (g_run) {
        int64_t t = now_ns();
        if (dur_ns > 0 && t - t0 >= dur_ns) break;
        if (max_frames && sent + dropped >= max_frames) break;

        /* ---- 每秒统计 ---- */
        if (t - t_rep >= 1000000000LL) {
            double el = (t - t_rep) / 1e9;
            printf("[%6.1fs] sent=%llu (%.1f帧/s) 速率=%.1f kbps | 落后=%llu 错误=%llu\n",
                   (double)(t - t0) / 1e9,
                   (unsigned long long)(sent - rep_sent),
                   (double)(sent - rep_sent) / el,
                   (double)(bytes - rep_bytes) * 8.0 / el / 1000.0,
                   (unsigned long long)late, (unsigned long long)werr);
            rep_sent = sent;  rep_bytes = bytes;  t_rep = t;
        }

        /* ---- 1) 无在途帧: 等节拍, 装帧 ---- */
        if (!have_frame) {
            if (period_ns > 0) {
                int64_t now = now_ns();
                if (now < tnext) {
                    wait_until(tnext);
                    if (!g_run) break;
                    now = now_ns();
                } else if (now - tnext > tol_ns) {
                    late++;
                }
                int64_t s = now_ns();
                if (last_start) {
                    int64_t iv = s - last_start;
                    if (iv < iv_min) iv_min = iv;
                    if (iv > iv_max) iv_max = iv;
                    iv_sum += iv;  iv_cnt++;
                }
                last_start = s;
                tnext += next_interval_ns(period_ns, jitter_ns);
                if (tnext < now_ns()) tnext = now_ns();
            }
            build_frame(f, seq, payload, total);
            if ((long)seq == xseq) f[total-4] ^= 0xFF;   /* 破坏CRC低位, 造一个错误帧 */
            f_len = total;  f_off = 0;  have_frame = 1;
        }

        /* ---- 2) 非阻塞写在途帧 [修改2: 打印每次write返回值] ---- */
        while (have_frame && f_off < f_len) {
            size_t remain = f_len - f_off;
            ssize_t n = write(fd, f + f_off, remain);
            if (n > 0) {
                int is_short = (size_t)n < remain;
                w_cnt++;  w_sum += n;
                if (n < w_min) w_min = n;
                if (n > w_max) w_max = n;
                if (verbose || is_short || w_cnt <= 20 || w_cnt % SAMPLE_EVERY == 0)
                    printf("[w#%llu] write返回 %zd / 请求 %zu 字节 (帧内 %zu/%zu)\n",
                           (unsigned long long)w_cnt, n, remain, f_off, f_len);
                f_off += (size_t)n;
                cons_err = 0;
                continue;
            }
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
                break;                          /* 缓冲满/被打断 -> 走 poll */
            /* 硬错误: 放弃本帧, seq同样前推(接收端表现为丢1帧, 如实对账) */
            werr++;  dropped++;  seq++;  cons_err++;
            fprintf(stderr, "[w#%llu] write错误: %s (帧内偏移 %zu/%zu)\n",
                    (unsigned long long)(w_cnt + 1), strerror(errno), f_off, f_len);
            if (cons_err > 100) { fprintf(stderr, "连续错误过多, 退出\n"); g_run = 0; }
            have_frame = 0;
            break;
        }
        if (have_frame && f_off >= f_len) {
            sent++;  bytes += f_len;  seq++;  have_frame = 0;
            if (verbose || sent <= 20 || sent % SAMPLE_EVERY == 0)
                printf("[帧#%llu] seq=%u 完整发送 | 累计 %llu B\n",
                       (unsigned long long)sent, seq - 1, (unsigned long long)bytes);
        } else if (have_frame) {
            /* ---- 3) EAGAIN: 限时等POLLOUT(超时=距下一节拍, 缓冲一空立即续写) ---- */
            int tms;
            if (period_ns > 0) {
                int64_t to_slot = tnext - now_ns();
                tms = to_slot > 0 ? (int)(to_slot / 1000000LL) + 1 : 1;
                if (tms > POLL_CAP_MS) tms = POLL_CAP_MS;
            } else {
                tms = 20;
            }
            struct pollfd pfd = { .fd = fd, .events = POLLOUT, .revents = 0 };
            poll(&pfd, 1, tms);
        }
    }

    /* ---- 收尾: 退出前把在途帧剩余发完(限时), 保证总量统计准确 [修改3] ---- */
    if (have_frame && f_off < f_len) {
        int64_t dl = now_ns() + (int64_t)DRAIN_MS * 1000000LL;
        while (f_off < f_len && now_ns() < dl) {
            ssize_t n = write(fd, f + f_off, f_len - f_off);
            if (n > 0) {
                w_cnt++;  w_sum += n;
                if (n < w_min) w_min = n;
                if (n > w_max) w_max = n;
                f_off += (size_t)n;
                if (f_off >= f_len) { sent++; bytes += f_len; seq++; }
            } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
                struct pollfd pfd = { .fd = fd, .events = POLLOUT, .revents = 0 };
                poll(&pfd, 1, 10);
            } else {
                werr++;  dropped++;  seq++;
                f_off = f_len;              /* 标记放弃, 防止下面重复计数 */
                break;
            }
        }
        if (f_off < f_len) { dropped++; seq++; }   /* 收尾超时仍未发完 */
        have_frame = 0;
    }
    (void)tcdrain(fd);

    double el = (now_ns() - t0) / 1e9;
    printf("\n== 汇总 ==\n");
    printf("运行时长      : %.1f s\n", el);
    printf("完整发送      : %llu 帧 / %llu 字节\n",
           (unsigned long long)sent, (unsigned long long)bytes);
    printf("已成功发送总量: %lld 字节 (write返回值累计, 无错误时=上行帧字节)\n",
           (long long)w_sum);
    if (w_cnt)
        printf("write调用     : %llu 次 | 单次返回 min=%lld avg=%.1f max=%lld 字节\n",
               (unsigned long long)w_cnt, (long long)w_min,
               (double)w_sum / (double)w_cnt, (long long)w_max);
    else
        printf("write调用     : 0 次\n");
    printf("平均速率      : %.1f kbps\n", el > 0 ? w_sum * 8.0 / el / 1000.0 : 0.0);
    printf("write硬错误 %llu 次(丢帧 %llu) | 落后节拍 %llu 次 | 丢包率分母=%llu帧\n",
           (unsigned long long)werr, (unsigned long long)dropped,
           (unsigned long long)late, (unsigned long long)(sent + dropped));
    if (period_ns > 0 && iv_cnt)
        printf("帧发起间隔    : 目标 %.3f ms | 实际 min=%.3f avg=%.3f max=%.3f ms (n=%lld)\n",
               period_ms, iv_min / 1e6, (double)iv_sum / iv_cnt / 1e6,
               iv_max / 1e6, (long long)iv_cnt);
    close(fd);
    return 0;
}


