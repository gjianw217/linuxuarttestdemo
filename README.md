# Linux UART 串口收发测试工具

一对配套的 Linux 串口协议帧收发测试程序，用于验证高速串口链路（RS232/RS485/TTL）的稳定性、丢包率与吞吐量。

- **发送端** `mcu_sim` —— 模拟 MCU，按节拍/连续发送自定义 AA55 协议帧
- **接收端** `uartrxtest` —— 逐字节状态机找帧、CRC32 校验、序列号丢包统计

---

## 1. 包结构与构建

### 目录结构

```
linuxuarttestdemo/
├── Makefile            # 构建脚本
├── mcu_sim.c           # 发送端源码
├── uart_rx_test.c      # 接收端源码
├── mcusim              # 本机编译产物(x86)
├── mcusim.arm64        # 交叉编译产物(ARM64)
├── uartrxtest          # 本机编译产物(x86)
└── uartrxtest.arm64    # 交叉编译产物(ARM64)
```

### 编译打包

```bash
# 本机编译(x86_64)
make

# 交叉编译 ARM64（RK3568 等板子）
make PLATFORM=arm64

# 自定义工具链
make CROSS_COMPILE=/path/to/aarch64-none-linux-gnu- SUFFIX=.arm64

# 剥离符号减小体积
make strip PLATFORM=arm64

# 清理
make clean
```

### 部署到目标板

```bash
# 打包
tar czf uart-test.tar.gz mcusim.arm64 uartrxtest.arm64

# 拷贝到板子
scp uart-test.tar.gz root@<板子IP>:/tmp/

# 板子上解包
cd /tmp && tar xzf uart-test.tar.gz
```

---

## 2. 接收端 uart_rx_test.c

### 命令行用法

```
./uartrxtest -d <设备> [-b 波特率] [-t 时长秒] [-v|-vv] [-h]
```

| 选项 | 说明 | 默认值 |
|------|------|--------|
| `-d <设备>` | 串口设备路径（必需） | — |
| `-b <波特率>` | 波特率 | 1500000 |
| `-t <时长秒>` | 接收时长 | 60 |
| `-v` | 采样打印（前20次+每500次read、丢帧事件、5秒报告） | 静默 |
| `-vv` | 全量打印每次 read | — |
| `-h` | 显示帮助 | — |

### 代码结构

```
main()
 ├── getopt 参数解析 (-d/-b/-t/-v/-h)
 ├── open() + set_baud() 打开串口，cfmakeraw 原始模式
 ├── CRC32 查表初始化
 └── 主循环 (poll → read → 状态机逐字节解析)
      ├── ST_SYNC0: 等待 0xAA
      ├── ST_SYNC1: 等待 0x55
      ├── ST_HEAD:  收取 seq(4B) + len(2B)
      └── ST_BODY:  收取 payload + CRC32 → 校验 → 序列号对账
 └── 退出时打印汇总统计
```

### 支持功能

- **帧同步**：状态机找 `0xAA 0x55` 帧头，兼容连续 `0xAA`
- **CRC32 校验**：标准多项式 `0xEDB88320`，查表法计算
- **序列号对账**：uint32 无符号差值天然支持回绕，统计丢帧/重复帧
- **非阻塞 poll+read**：排空缓冲区策略，低延迟不阻塞
- **实时统计**：每 5 秒打印吞吐 KB/s、帧计数、进程 CPU%
- **汇总报告**：运行时长、总字节/吞吐、read 统计(min/avg/max)、丢包率
- **信号处理**：SIGINT/SIGTERM 优雅退出
- **打印分级**：静默(无-v) / 采样(-v) / 全量(-vv)

---

## 3. 发送端 mcu_sim.c

### 命令行用法

```
./mcu_sim -d <设备> -b <波特率> [-t 秒] [-p 周期ms] [-j 抖动ms] [-s 字节] [-n 帧数] [-x seq] [-v]
```

| 选项 | 说明 | 默认值 |
|------|------|--------|
| `-d <设备>` | 串口设备路径（必需） | — |
| `-b <波特率>` | 波特率（必需） | — |
| `-t <秒>` | 发送时长，0=无限 | 60 |
| `-p <ms>` | 帧发送周期，支持小数，0=连续压测 | 40 |
| `-j <ms>` | 周期抖动（均匀分布） | 0 |
| `-s <bytes>` | payload 字节数 | 2488 |
| `-n <帧数>` | 发满指定帧数退出，0=不限 | 0 |
| `-x <seq>` | 将指定序号帧的 CRC 故意置错 | -1(关闭) |
| `-v` | 全量打印每次 write 返回值 | 采样 |

### 代码结构

```
main()
 ├── getopt 参数解析
 ├── open() + set_baud() 打开串口(O_WRONLY, O_NONBLOCK)
 ├── CRC32 初始化
 └── 主循环
      ├── 节拍等待 (wait_until: nanosleep+自旋混合，精度<200us)
      ├── build_frame() 组装帧 (AA55 + seq + len + payload + CRC32)
      ├── 非阻塞 write + 短写处理
      ├── EAGAIN → poll(POLLOUT) 等发送缓冲有空位
      └── 每秒打印实时统计
 ├── 收尾: 限时发完在途帧 (DRAIN_MS=200ms)
 ├── tcdrain() 等待内核发出
 └── 汇总报告
```

### 支持功能

- **节拍发送**：精确到纳秒级 `CLOCK_MONOTONIC` 定时，nanosleep+自旋混合
- **周期抖动**：`-j` 模拟真实 MCU 定时器抖动
- **连续压测**：`-p 0` 无节拍，压满线路带宽
- **非阻塞 write**：不阻塞主循环，poll 等待 POLLOUT
- **CRC 注入**：`-x <seq>` 故意制造一个 CRC 错误帧，验证接收端校验
- **统计完整**：write 调用次数/返回值(min/avg/max)、帧发起间隔、落后节拍次数
- **信号处理**：SIGINT/SIGTERM 退出前发完最后一帧 + tcdrain
- **帧格式一致**：与接收端完全相同的 AA55 + seq + len + payload + CRC32 协议

---

## 4. 配套使用方法

### 帧协议格式

```
┌────────┬──────────┬─────────┬───────────┬──────────┐
│ 0xAA55 │ seq(4B)  │ len(2B) │ payload   │ CRC32(4B)│
│ 同步头  │ 帧序号   │ 载荷长度 │ len 字节  │ 小端     │
└────────┴──────────┴─────────┴───────────┴──────────┘
|<------------- 总长 = 12 + len 字节 ------------->|
```

### 典型测试场景

#### 场景一：基础功能验证

发送端发几帧，接收端验证收帧和 CRC 校验：

```bash
# 终端A - 接收端
./uartrxtest -d /dev/ttyS9 -b 1500000 -t 10 -v

# 终端B - 发送端 (发100帧)
./mcu_sim -d /dev/ttyS3 -b 1500000 -n 100
```

#### 场景二：高速吞吐压力测试

连续压测满带宽，观察丢包率：

```bash
# 接收端（静默模式，只看汇总）
./uartrxtest -d /dev/ttyS9 -b 1500000 -t 30

# 发送端（连续压测30秒）
./mcu_sim -d /dev/ttyS3 -b 1500000 -p 0 -t 30
```

#### 场景三：模拟真实 MCU 节拍 + 抖动

```bash
# 接收端采样打印
./uartrxtest -d /dev/ttyS9 -b 1500000 -t 60 -v

# 发送端: 40ms周期, ±5ms抖动, payload 2488B
./mcu_sim -d /dev/ttyS3 -b 1500000 -p 40 -j 5 -t 60
```

#### 场景四：CRC 错误帧验证

```bash
# 发送端注入第50帧CRC错误
./mcu_sim -d /dev/ttyS3 -b 1500000 -n 100 -x 50

# 接收端应显示 crcErr=1
./uartrxtest -d /dev/ttyS9 -b 1500000 -t 5 -v
```

### 接线示意

```
发送端设备                     接收端设备
/dev/ttyS3  ──── TX→RX ────  /dev/ttyS9
            ──── RX←TX ────
            ──── GND─GND ────
```

> 测试时只需 TX-RX 交叉 + 共地；如无流控可忽略 RX 方向。
