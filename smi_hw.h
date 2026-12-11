/*
 * MIT License
 *
 * Copyright (c) 2026 ksjo
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#ifndef SMI_HW_H
#define SMI_HW_H

#include <stdint.h>
#include <stdbool.h>
#include <time.h>

/* =========================================================================
 * smi_hw — the registers dshot.c and analog.c share
 * =========================================================================
 * Internal to the library: a program includes esc.h (or dshot.h / analog.h).
 * Layout and bit meanings of the SMI follow the Raspberry Pi kernel's
 * include/linux/broadcom/bcm2835_smi.h; the block has no public datasheet.
 * ========================================================================= */

#define REG(x)              ((x) / 4)
#define SMI_HW_MAP_SIZE     0x1000

#define BASE_BCM2835        0x20000000u
#define BASE_BCM2837        0x3F000000u
#define BASE_BCM2711        0xFE000000u

#define OFS_CLOCK           0x101000u
#define OFS_GPIO            0x200000u
#define OFS_SMI             0x600000u
#define OFS_DMA             0x007000u
#define OFS_ST              0x003000u     /* system timer */
#define ST_CLO              0x04          /* its low word: microseconds */
#define BUS_PERIPH          0x7E000000u   /* peripherals as the DMA engine sees them */
#define BUS_SDRAM_UNCACHED  0xC0000000u   /* SDRAM through the uncached alias */

/* GPIO */
#define GPCLR0              0x28
#define GPLEV0              0x34
#define GPPUD               0x94    /* BCM2835-2837 pull control */
#define GPPUDCLK0           0x98
#define GPIO_PUP_PDN0       0xE4    /* BCM2711: 2 bits per pin, SMI_PULL_* */
#define GPPUD_UP            2u
#define GPPUD_DOWN          1u
/* BCM2835-2837 at power-on: GPIO 0-8 pulled up, 9-27 down. */
#define GPIO_POWER_ON_UP_LAST 8
#define GPIO_FSEL_OUTPUT    1u
#define GPIO_FSEL_ALT1      5u      /* SMI on GPIO 0-25 */
#define GPIO_ALT1_LAST      27
#define SMI_GPIO_MIN        8       /* SD0  */
#define SMI_GPIO_MAX        25      /* SD17 */

/* SMI */
#define SMI_CS      0x00    /* control and status */
#define SMI_L       0x04    /* transfer count of a programmed transfer */
#define SMI_A       0x08    /* address and device select */
#define SMI_D       0x0C    /* data FIFO */
#define SMI_DSR0    0x10    /* device 0 read settings */
#define SMI_DSW0    0x14    /* device 0 write settings */
#define SMI_DMC     0x30    /* DMA control */
#define SMI_DCS     0x34    /* direct-mode control */
#define SMI_FD      0x40    /* FIFO debug: word count in [5:0] */

#define SMI_CS_ENABLE   (1u << 0)
#define SMI_CS_DONE     (1u << 1)
#define SMI_CS_ACTIVE   (1u << 2)
#define SMI_CS_START    (1u << 3)   /* write 1: start; reads back 0 */
#define SMI_CS_CLEAR    (1u << 4)   /* write 1: empty the FIFOs */
#define SMI_CS_WRITE    (1u << 5)   /* direction: 1 = out to the pins */
#define SMI_CS_SETERR   (1u << 13)  /* settings written while enabled; write 1 to clear */
#define SMI_CS_PXLDAT   (1u << 14)  /* pack several transfers into one FIFO word */
#define SMI_CS_AFERR    (1u << 25)  /* FIFO read empty / written full; write 1 to clear */
#define SMI_CS_TXD      (1u << 28)  /* FIFO asks for more */
#define SMI_CS_RXD      (1u << 29)  /* FIFO holds read data */
#define SMI_CS_TXE      (1u << 30)  /* FIFO empty */
#define SMI_CS_ERRORS   (SMI_CS_AFERR | SMI_CS_SETERR)

/* DSR0/DSW0: width [31:30], setup [29:24], hold [21:16], strobe [6:0].
 * Width codes are the register's (2 = 18 bit), not the kernel's enum. */
#define SMI_DS_WIDTH_SHIFT   30
#define SMI_DS_SETUP_SHIFT   24
#define SMI_DS_HOLD_SHIFT    16
#define SMI_WIDTH_CODE_8     0u
#define SMI_WIDTH_CODE_16    1u
#define SMI_WIDTH_CODE_18    2u
#define SMI_CYCLE_MAX        (63 + 127 + 63)
#define SMI_FD_FCNT_MASK     0x3Fu

/* SMI_DMC: DMA requests and their FIFO thresholds. */
#define SMI_DMC_DMAEN         (1u << 28)
#define SMI_DMC_PANICR_SHIFT  18
#define SMI_DMC_PANICW_SHIFT  12
#define SMI_DMC_REQR_SHIFT    6

/* Clock manager, SMI clock: PLLD / 1..15 (4-bit integer divider). */
#define CM_SMICTL       0xB0
#define CM_SMIDIV       0xB4
#define CM_PASSWD       (0x5Au << 24)
#define CM_BUSY         (1u << 7)
#define CM_KILL         (1u << 5)
#define CM_ENAB         (1u << 4)
#define CM_SRC_PLLD     6u
#define SMI_DIVI_MIN    2
#define SMI_DIVI_MAX    15

/* Legacy DMA channel registers (channel n at OFS_DMA + n * 0x100). */
#define DMA_CS          0x00
#define DMA_CONBLK_AD   0x04
#define DMA_DEBUG       0x20
#define DMA_ENABLE      0xFF0       /* from OFS_DMA: one enable bit per channel */
#define DMA_CS_ACTIVE   (1u << 0)
#define DMA_CS_END      (1u << 1)
#define DMA_CS_ERROR    (1u << 8)
#define DMA_CS_PRIO(x)  ((uint32_t)(x) << 16)
#define DMA_CS_PANIC(x) ((uint32_t)(x) << 20)
#define DMA_CS_WAIT_WR  (1u << 28)
#define DMA_CS_ABORT    (1u << 30)
#define DMA_CS_RESET    (1u << 31)
#define DMA_TI_WAIT_RESP  (1u << 3)
#define DMA_TI_DEST_INC   (1u << 4)
#define DMA_TI_DEST_DREQ  (1u << 6)
#define DMA_TI_SRC_INC    (1u << 8)
#define DMA_TI_SRC_WIDTH  (1u << 9)     /* 128-bit source reads */
#define DMA_TI_SRC_DREQ   (1u << 10)
#define DMA_TI_PERMAP(x)  ((uint32_t)(x) << 16)
#define DMA_TI_NO_WIDE    (1u << 26)
#define DMA_DEBUG_LITE    (1u << 28)
#define DMA_DEBUG_ERRORS  7u            /* write 1 to clear */
#define DREQ_SMI          4
#define DMA_CH_MAX        14

/* What bidirectional DShot and the analog protocols need besides root: the
 * dma-buffer kernel module of pi-dma-buffer (/dev/dma_buffer, 1 MB of
 * uncached memory, its default size), of which this library takes the last
 * ESC_DMA_BUF_BYTES while pi-lib keeps to the rest (pibase.h
 * DMA_BUF_RESERVED_TAIL is the same number), and one legacy DMA channel that
 * nothing else drives. */
#define ESC_DMABUF_DEV      "/dev/dma_buffer"
#define ESC_DMABUF_SIZE     0x100000
#define ESC_DMA_BUF_BYTES   0x10000
#define ESC_DMA_CHANNEL     10      /* outside the kernel's picks on Pi 4 and Zero 2 W */

typedef struct {
    uint32_t           periph_base;
    uint32_t           plld_hz;
    volatile uint32_t *gpio, *smi, *cm;
} SmiHw;

typedef struct {
    volatile uint32_t *regs;        /* the 4 KB holding every channel */
    volatile uint32_t *ch;          /* the channel in use */
    int                channel;
    bool               lite;
    uint8_t           *buf;         /* the whole /dev/dma_buffer mapping */
    uint32_t           buf_bus;     /* its bus address */
    uint8_t           *mine;        /* its last ESC_DMA_BUF_BYTES, cleared */
} SmiDma;

static inline int64_t smi_hw_now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000000000LL + t.tv_nsec;
}

static inline void smi_hw_busy_wait_ns(int64_t ns)
{
    int64_t t0 = smi_hw_now_ns();
    while (smi_hw_now_ns() - t0 < ns)
        ;
}

/* A counter cheaper to read than the clock, for dating register reads:
 * the generic timer on arm64, nanoseconds elsewhere. */
static inline uint64_t smi_hw_ticks(void)
{
#if defined(__aarch64__)
    uint64_t v;
    __asm__ volatile("isb; mrs %0, cntvct_el0" : "=r"(v) :: "memory");
    return v;
#else
    return (uint64_t)smi_hw_now_ns();
#endif
}

double smi_hw_tick_ns(void);

/* Check the SoC and that neither the kernel driver, another program nor this
 * one (dshot and analog take turns) has the SMI, map the GPIO, SMI and
 * clock-manager registers through /dev/mem and read PLLD. Another program
 * holds the lock file /run/pi-smi.lock, which open takes until smi_hw_close()
 * or the program's end, or is seen running transfers. A GPIO 0-27 in ALT1
 * outside alt1_ok is refused: it is an SMI line, and the frames would reach
 * it. Returns 0 / -1 with the reason on stderr, prefixed who. */
int  smi_hw_open(SmiHw *hw, uint32_t alt1_ok, const char *who);
void smi_hw_close(SmiHw *hw);

void smi_hw_clock_stop(const SmiHw *hw);
int  smi_hw_clock_start(const SmiHw *hw, int divi, const char *who);

void smi_hw_gpio_fsel(const SmiHw *hw, int gpio, uint32_t fsel);
/* The pins as plain outputs driven low. */
void smi_hw_pins_plain_low(const SmiHw *hw, const int *gpios, int count);

/* Pulls: the BCM2711's codes. */
#define SMI_PULL_NONE  0u
#define SMI_PULL_UP    1u
#define SMI_PULL_DOWN  2u
/* Pull-ups on the pins. The pulls they had go into was[], for
 * smi_hw_pins_pull() to put back: as read on a BCM2711. The older chips
 * cannot read them, and save their power-on pulls. */
void smi_hw_pins_pull_up(const SmiHw *hw, const int *gpios, int count, uint8_t *was);
/* Pin i gets pull[i] (SMI_PULL_*). */
void smi_hw_pins_pull(const SmiHw *hw, const int *gpios, int count, const uint8_t *pull);

/* Map /dev/dma_buffer and claim a DMA channel (0 = ESC_DMA_CHANNEL) that is
 * not running, and reset it. Returns 0 / -1 with the reason on stderr. */
int  smi_hw_dma_open(SmiDma *d, const SmiHw *hw, int channel, const char *who);
void smi_hw_dma_close(SmiDma *d);
/* Abort and reset the channel, and clear its error flags. CS.ERROR stays set
 * until they are cleared in the DEBUG register (BCM2835 manual). */
void smi_hw_dma_reset(const SmiDma *d);

static inline uint32_t smi_hw_bus(const SmiDma *d, const volatile void *p)
{
    return d->buf_bus + (uint32_t)((const uint8_t *)p - d->buf);
}

/* /dev/dma_buffer is Normal non-cacheable memory to the CPU, which keeps no
 * order between it and the DMA registers. With nothing before a start, the
 * channel ran a control block as it was before the CPU's last store to it:
 * in 0.08-0.19 % of starts on a Zero 2 W with just that one store before,
 * and in up to 97 % on a Pi 4 under memory load with 64 stores before. With
 * nothing after the chain was seen to have ended, a Pi 4 under load read a
 * word the DMA had just stored as it was before, in 0.9 % of reads
 * (2026-12-08). These are the barriers of Linux's writel() and readl(). */
static inline void smi_hw_dma_wmb(void)
{
#if defined(__aarch64__)
    __asm__ volatile("dmb oshst" ::: "memory");
#elif defined(__ARM_ARCH) && __ARM_ARCH >= 7
    __asm__ volatile("dsb st" ::: "memory");
#elif defined(__arm__)
    __asm__ volatile("mcr p15, 0, %0, c7, c10, 4" :: "r"(0) : "memory");
#else
    __sync_synchronize();
#endif
}

static inline void smi_hw_dma_rmb(void)
{
#if defined(__aarch64__)
    __asm__ volatile("dmb oshld" ::: "memory");
#elif defined(__ARM_ARCH) && __ARM_ARCH >= 7
    __asm__ volatile("dsb sy" ::: "memory");
#elif defined(__arm__)
    __asm__ volatile("mcr p15, 0, %0, c7, c10, 4" :: "r"(0) : "memory");
#else
    __sync_synchronize();
#endif
}

#endif /* SMI_HW_H */
