# ============================================================
#  串口收发测试程序 Makefile
#
#  本机编译(x86):            make
#  交叉编译(ARM64 板子):     make PLATFORM=arm64
#  交叉编译(ARM32):          make PLATFORM=arm32
#  自定义工具链:             make CROSS_COMPILE=<前缀>gcc- SUFFIX=<后缀>
#                            例: make CROSS_COMPILE=arm-linux-gnueabihf- SUFFIX=.arm
#  编译后剥离调试符号:       make strip
#  清理:                     make clean
#  查看帮助:                 make help
#
#  输出文件: mcusim(发送端) 与 uartrxtest(接收端)
#  交叉编译时自动追加平台后缀(如 mcusim.arm64), 避免覆盖本机版本
#  追加编译选项: make CFLAGS="-O2 -Wall -Wextra -DDEBUG"
# ============================================================

PLATFORM ?= native

# ---------- 平台预设: 交叉编译器前缀 + 输出文件后缀 ----------
ifeq ($(PLATFORM),native)
  CROSS_COMPILE ?=
  SUFFIX        ?=
else ifeq ($(PLATFORM),arm64)
  CROSS_COMPILE ?= aarch64-linux-gnu-
  SUFFIX        ?= .arm64
else ifeq ($(PLATFORM),arm32)
  CROSS_COMPILE ?= arm-linux-gnueabihf-
  SUFFIX        ?= .arm32
else ifeq ($(PLATFORM),mips)
  CROSS_COMPILE ?= mips-linux-gnu-
  SUFFIX        ?= .mips
else
  $(error 未知平台 '$(PLATFORM)'; 可选: native arm64 arm32 mips, 或直接用 CROSS_COMPILE=... SUFFIX=...)
endif

CC      := $(CROSS_COMPILE)gcc
STRIP   := $(CROSS_COMPILE)strip
CFLAGS  ?= -O2 -Wall -Wextra
LDFLAGS ?=

TX := mcusim$(SUFFIX)
RX := uartrxtest$(SUFFIX)

.PHONY: all strip clean help

all: $(TX) $(RX)

$(TX): mcu_sim.c
	$(CC) $(CFLAGS) -o $@ $< $(LDFLAGS)

$(RX): uart_rx_test.c
	$(CC) $(CFLAGS) -o $@ $< $(LDFLAGS)

# 压缩体积(可选), 剥离失败不影响结果
strip: all
	-$(STRIP) $(TX) $(RX)

clean:
	rm -f mcusim uartrxtest \
	      mcusim.arm64 uartrxtest.arm64 \
	      mcusim.arm32 uartrxtest.arm32 \
	      mcusim.mips  uartrxtest.mips \
	      $(CLEAN_EXTRA)

# 自定义 SUFFIX 的产物需自行指定, 例: make clean CLEAN_EXTRA="mcusim.x64 uartrxtest.x64"
CLEAN_EXTRA ?=

help:
	@echo "目标: all(默认) strip clean help"
	@echo "  make                            本机编译 -> mcusim uartrxtest"
	@echo "  make PLATFORM=arm64             交叉编译 -> mcusim.arm64 uartrxtest.arm64"
	@echo "  make PLATFORM=arm32 / mips      其它平台"
	@echo "  make CROSS_COMPILE=xx- SUFFIX=.board   自定义工具链与后缀"
	@echo "  make clean CLEAN_EXTRA=\"mcusim.x64 uartrxtest.x64\"  一并清除自定义后缀产物"
	@echo "当前配置: CC=$(CC)  SUFFIX=$(SUFFIX)  CFLAGS=$(CFLAGS)"
	@echo "产物: $(TX) $(RX)"

