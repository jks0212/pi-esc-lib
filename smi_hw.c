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

#define _FILE_OFFSET_BITS 64    /* /dev/mem offsets reach 0xFE000000 on 32-bit */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <dirent.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/ioctl.h>
#include "smi_hw.h"

#define DT_SOC_RANGES       "/proc/device-tree/soc/ranges"
#define KERNEL_SMI_DRIVER   "/sys/bus/platform/drivers/smi-bcm2835"
#define SMI_LOCK_PATH       "/run/pi-smi.lock"
#define PLLD_RATE_PATH      "/sys/kernel/debug/clk/plld_per/clk_rate"
#define DMABUF_IOCTL_PHYS   _IOR(0xF0, 1, uint32_t)
#define IN_USE_WATCH_NS     50000000LL

double smi_hw_tick_ns(void)
{
#if defined(__aarch64__)
    uint64_t f;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(f));
    return f ? 1e9 / (double)f : 1.0;
#else
    return 1.0;
#endif
}

static uint32_t s_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}

/* /soc/ranges maps bus address 0x7E000000 to the CPU physical base. The
 * parent address is one cell on BCM2835/2837 and two on BCM2711. */
static uint32_t s_periph_base(void)
{
    uint8_t b[12] = { 0 };
    FILE *fp = fopen(DT_SOC_RANGES, "rb");
    if (!fp) return 0;
    size_t n = fread(b, 1, sizeof(b), fp);
    fclose(fp);
    if (n < 8) return 0;

    uint32_t base = s_be32(b + 4);
    if (base == 0 && n >= 12) base = s_be32(b + 8);
    if (base != BASE_BCM2835 && base != BASE_BCM2837 && base != BASE_BCM2711)
        return 0;
    return base;
}

static volatile uint32_t *s_map(int fd, uint32_t phys)
{
    void *p = mmap(NULL, SMI_HW_MAP_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd,
                   (off_t)phys);
    return (p == MAP_FAILED) ? NULL : (volatile uint32_t *)p;
}

static void s_unmap(volatile uint32_t **p)
{
    if (*p) munmap((void *)*p, SMI_HW_MAP_SIZE);
    *p = NULL;
}

static bool s_kernel_smi_bound(void)
{
    DIR *d = opendir(KERNEL_SMI_DRIVER);
    if (!d) return false;
    bool bound = false;
    struct dirent *e;
    while ((e = readdir(d)) != NULL) {
        if (strstr(e->d_name, ".smi")) { bound = true; break; }
    }
    closedir(d);
    return bound;
}

static uint32_t s_plld_hz(uint32_t periph_base, const char *who)
{
    int fd = open(PLLD_RATE_PATH, O_RDONLY);
    if (fd >= 0) {
        char b[24] = { 0 };
        ssize_t n = read(fd, b, sizeof(b) - 1);
        close(fd);
        if (n > 0) {
            long hz = atol(b);
            if (hz >= 100000000L && hz <= 2000000000L)
                return (uint32_t)hz;
        }
    }
    uint32_t hz = (periph_base == BASE_BCM2711) ? 750000000u : 500000000u;
    fprintf(stderr, "%s: cannot read %s, assuming PLLD %u MHz\n",
            who, PLLD_RATE_PATH, hz / 1000000u);
    return hz;
}

/* A program that was killed leaves the SMI enabled and its clock running,
 * but still. One that is running starts and ends transfers, or moves words
 * through the FIFO. An SMI found enabled is watched for 50 ms first. */
static bool s_smi_running(const SmiHw *hw)
{
    uint32_t cs0 = hw->smi[REG(SMI_CS)];
    uint32_t fd0 = hw->smi[REG(SMI_FD)] & SMI_FD_FCNT_MASK;
    if (!(cs0 & SMI_CS_ENABLE) && !(hw->cm[REG(CM_SMICTL)] & CM_ENAB))
        return false;

    const uint32_t watch = SMI_CS_ACTIVE | SMI_CS_ENABLE | SMI_CS_WRITE;
    int64_t t0 = smi_hw_now_ns();
    do {
        uint32_t cs = hw->smi[REG(SMI_CS)];
        uint32_t fd = hw->smi[REG(SMI_FD)] & SMI_FD_FCNT_MASK;
        if (((cs ^ cs0) & watch) || fd != fd0) return true;
    } while (smi_hw_now_ns() - t0 < IN_USE_WATCH_NS);
    return false;
}

/* A GPIO in ALT1 carries an SMI line: the address and strobe lines on
 * GPIO 0-7, the data lines SD0-SD17 on GPIO 8-25. */
static int s_alt1_stray(const SmiHw *hw, uint32_t alt1_ok)
{
    for (int g = 0; g <= GPIO_ALT1_LAST; g++) {
        uint32_t f = (hw->gpio[g / 10] >> ((g % 10) * 3)) & 7u;
        if (f == GPIO_FSEL_ALT1 && !(alt1_ok & (1u << g))) return g;
    }
    return -1;
}

static const SmiHw *s_owner   = NULL;
static int          s_lock_fd = -1;

/* The name of process pid, or "". */
static void s_comm(long pid, char *out, size_t size)
{
    out[0] = '\0';
    if (pid <= 0) return;
    char path[32];
    snprintf(path, sizeof(path), "/proc/%ld/comm", pid);
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return;
    ssize_t n = read(fd, out, size - 1);
    close(fd);
    out[n > 0 ? n : 0] = '\0';
    char *nl = strchr(out, '\n');
    if (nl) *nl = '\0';
}

/* One program at a time: an exclusive flock on SMI_LOCK_PATH, which the
 * kernel drops when the program ends, killed or not. Not passed on to a
 * program it runs. The file holds the PID, for the message of the next. */
static int s_lock(const char *who)
{
    int fd = open(SMI_LOCK_PATH, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) {
        fprintf(stderr, "%s: open(%s): %s\n", who, SMI_LOCK_PATH, strerror(errno));
        return -1;
    }
    if (flock(fd, LOCK_EX | LOCK_NB) < 0) {
        int err = errno;
        char text[16] = { 0 };
        ssize_t n = pread(fd, text, sizeof(text) - 1, 0);
        close(fd);
        if (err != EWOULDBLOCK) {
            fprintf(stderr, "%s: flock(%s): %s\n", who, SMI_LOCK_PATH, strerror(err));
            return -1;
        }
        long pid = n > 0 ? atol(text) : 0;
        char comm[32], holder[64] = "another program";
        s_comm(pid, comm, sizeof(comm));
        if (pid > 0 && comm[0])
            snprintf(holder, sizeof(holder), "PID %ld (%s)", pid, comm);
        else if (pid > 0)
            snprintf(holder, sizeof(holder), "PID %ld", pid);
        fprintf(stderr, "%s: %s drives the SMI (it holds %s): stop it first\n",
                who, holder, SMI_LOCK_PATH);
        return -1;
    }
    char text[24];
    int len = snprintf(text, sizeof(text), "%ld\n", (long)getpid());
    if (ftruncate(fd, 0) < 0 || pwrite(fd, text, (size_t)len, 0) != len)
        fprintf(stderr, "%s: writing the PID to %s: %s\n", who, SMI_LOCK_PATH,
                strerror(errno));
    s_lock_fd = fd;
    return 0;
}

void smi_hw_close(SmiHw *hw)
{
    s_unmap(&hw->gpio);
    s_unmap(&hw->smi);
    s_unmap(&hw->cm);
    if (s_owner == hw) {
        s_owner = NULL;
        close(s_lock_fd);
        s_lock_fd = -1;
    }
}

int smi_hw_open(SmiHw *hw, uint32_t alt1_ok, const char *who)
{
    memset(hw, 0, sizeof(*hw));
    if (s_owner) {
        fprintf(stderr, "%s: this program already drives the SMI (dshot and analog "
                "take turns: exit the one first)\n", who);
        return -1;
    }
    hw->periph_base = s_periph_base();
    if (!hw->periph_base) {
        fprintf(stderr, "%s: no BCM2835/2836/2837/2711 peripheral base in %s "
                "(the Raspberry Pi 5 has no SMI)\n", who, DT_SOC_RANGES);
        return -1;
    }
    if (s_kernel_smi_bound()) {
        fprintf(stderr, "%s: the kernel SMI driver owns the block (%s); "
                "remove dtoverlay=smi\n", who, KERNEL_SMI_DRIVER);
        return -1;
    }
    if (s_lock(who) < 0) return -1;
    s_owner = hw;

    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) {
        fprintf(stderr, "%s: open(/dev/mem): %s\n", who, strerror(errno));
        smi_hw_close(hw);
        return -1;
    }
    hw->gpio = s_map(fd, hw->periph_base + OFS_GPIO);
    hw->smi  = s_map(fd, hw->periph_base + OFS_SMI);
    hw->cm   = s_map(fd, hw->periph_base + OFS_CLOCK);
    close(fd);
    if (!hw->gpio || !hw->smi || !hw->cm) {
        fprintf(stderr, "%s: mmap of the peripheral registers failed\n", who);
        smi_hw_close(hw);
        return -1;
    }
    if (s_smi_running(hw)) {
        fprintf(stderr, "%s: the SMI is running transfers: another program is "
                "using it\n", who);
        smi_hw_close(hw);
        return -1;
    }
    int g = s_alt1_stray(hw, alt1_ok);
    if (g >= 0) {
        fprintf(stderr, "%s: GPIO %d is in ALT1, an SMI line, so the frames would "
                "reach it; make it an input or output first\n", who, g);
        smi_hw_close(hw);
        return -1;
    }
    hw->plld_hz = s_plld_hz(hw->periph_base, who);
    return 0;
}

/* Every bounded wait here reads the clock before the status it then judges.
 * The other order lets a preemption between the two reads pair a stale status
 * with a late time and report a timeout that never happened. */
static bool s_cm_wait(const SmiHw *hw, uint32_t want_busy)
{
    int64_t t0 = smi_hw_now_ns();
    for (;;) {
        int64_t t = smi_hw_now_ns();
        if ((hw->cm[REG(CM_SMICTL)] & CM_BUSY) == want_busy) return true;
        if (t - t0 > 1000000LL) return false;
    }
}

void smi_hw_clock_stop(const SmiHw *hw)
{
    uint32_t src = hw->cm[REG(CM_SMICTL)] & 0xFu;
    hw->cm[REG(CM_SMICTL)] = CM_PASSWD | src;          /* ENAB off, source kept */
    if (!s_cm_wait(hw, 0)) {
        hw->cm[REG(CM_SMICTL)] = CM_PASSWD | CM_KILL;
        s_cm_wait(hw, 0);
    }
}

int smi_hw_clock_start(const SmiHw *hw, int divi, const char *who)
{
    smi_hw_clock_stop(hw);
    hw->cm[REG(CM_SMIDIV)] = CM_PASSWD | ((uint32_t)divi << 12);
    smi_hw_busy_wait_ns(10000);
    hw->cm[REG(CM_SMICTL)] = CM_PASSWD | CM_SRC_PLLD;
    smi_hw_busy_wait_ns(10000);
    hw->cm[REG(CM_SMICTL)] = CM_PASSWD | CM_SRC_PLLD | CM_ENAB;
    if (!s_cm_wait(hw, CM_BUSY)) {
        fprintf(stderr, "%s: SMI clock did not start (CM_SMICTL=0x%08X)\n",
                who, (unsigned)hw->cm[REG(CM_SMICTL)]);
        return -1;
    }
    return 0;
}

void smi_hw_gpio_fsel(const SmiHw *hw, int gpio, uint32_t fsel)
{
    int      idx   = gpio / 10;
    int      shift = (gpio % 10) * 3;
    uint32_t v     = hw->gpio[idx];
    hw->gpio[idx] = (v & ~(7u << shift)) | (fsel << shift);
}

static uint32_t s_mask(const int *gpios, int count)
{
    uint32_t m = 0;
    for (int i = 0; i < count; i++) m |= 1u << gpios[i];
    return m;
}

void smi_hw_pins_plain_low(const SmiHw *hw, const int *gpios, int count)
{
    hw->gpio[REG(GPCLR0)] = s_mask(gpios, count);
    for (int i = 0; i < count; i++)
        smi_hw_gpio_fsel(hw, gpios[i], GPIO_FSEL_OUTPUT);
}

/* BCM2711: pin g's pull, read and written. */
static uint32_t s_pup_pdn_get(const SmiHw *hw, int g)
{
    return (hw->gpio[REG(GPIO_PUP_PDN0) + g / 16] >> ((g % 16) * 2)) & 3u;
}

static void s_pup_pdn_set(const SmiHw *hw, int g, uint32_t pull)
{
    int r     = REG(GPIO_PUP_PDN0) + g / 16;
    int shift = (g % 16) * 2;
    hw->gpio[r] = (hw->gpio[r] & ~(3u << shift)) | ((pull & 3u) << shift);
}

/* BCM2835-2837: one GPPUD code to the pins in mask, write-only. */
static void s_gppud(const SmiHw *hw, uint32_t code, uint32_t mask)
{
    hw->gpio[REG(GPPUD)] = code;
    smi_hw_busy_wait_ns(5000);
    hw->gpio[REG(GPPUDCLK0)] = mask;
    smi_hw_busy_wait_ns(5000);
    hw->gpio[REG(GPPUD)] = 0;
    hw->gpio[REG(GPPUDCLK0)] = 0;
}

void smi_hw_pins_pull_up(const SmiHw *hw, const int *gpios, int count, uint8_t *was)
{
    if (hw->periph_base == BASE_BCM2711) {
        for (int i = 0; i < count; i++) {
            was[i] = (uint8_t)s_pup_pdn_get(hw, gpios[i]);
            s_pup_pdn_set(hw, gpios[i], SMI_PULL_UP);
        }
    } else {
        for (int i = 0; i < count; i++)
            was[i] = gpios[i] <= GPIO_POWER_ON_UP_LAST ? SMI_PULL_UP : SMI_PULL_DOWN;
        s_gppud(hw, GPPUD_UP, s_mask(gpios, count));
    }
}

void smi_hw_pins_pull(const SmiHw *hw, const int *gpios, int count, const uint8_t *pull)
{
    if (hw->periph_base == BASE_BCM2711) {
        for (int i = 0; i < count; i++)
            s_pup_pdn_set(hw, gpios[i], pull[i]);
        return;
    }
    static const uint32_t code[] = {
        [SMI_PULL_NONE] = 0, [SMI_PULL_UP] = GPPUD_UP, [SMI_PULL_DOWN] = GPPUD_DOWN,
    };
    for (uint32_t p = SMI_PULL_NONE; p <= SMI_PULL_DOWN; p++) {
        uint32_t mask = 0;
        for (int i = 0; i < count; i++)
            if (pull[i] == p) mask |= 1u << gpios[i];
        if (mask) s_gppud(hw, code[p], mask);
    }
}

void smi_hw_dma_reset(const SmiDma *d)
{
    if (!d->ch) return;
    d->ch[REG(DMA_CS)] = DMA_CS_ABORT;
    smi_hw_busy_wait_ns(2000);
    d->ch[REG(DMA_CS)] = DMA_CS_RESET;
    smi_hw_busy_wait_ns(2000);
    d->ch[REG(DMA_DEBUG)] = DMA_DEBUG_ERRORS;
}

void smi_hw_dma_close(SmiDma *d)
{
    if (d->ch) {
        int64_t t0 = smi_hw_now_ns();
        while ((d->ch[REG(DMA_CS)] & DMA_CS_ACTIVE) && smi_hw_now_ns() - t0 < 2000000LL)
            ;
        smi_hw_dma_reset(d);
        d->ch[REG(DMA_CONBLK_AD)] = 0;
    }
    s_unmap(&d->regs);
    if (d->buf) munmap(d->buf, ESC_DMABUF_SIZE);
    memset(d, 0, sizeof(*d));
}

int smi_hw_dma_open(SmiDma *d, const SmiHw *hw, int channel, const char *who)
{
    memset(d, 0, sizeof(*d));
    int ch = channel ? channel : ESC_DMA_CHANNEL;
    if (ch < 1 || ch > DMA_CH_MAX) {
        fprintf(stderr, "%s: DMA channel must be 1-%d, got %d\n", who, DMA_CH_MAX, ch);
        return -1;
    }
    if (hw->periph_base == BASE_BCM2711 && ch > 10) {
        fprintf(stderr, "%s: DMA channels 11-14 of the BCM2711 are DMA4 engines, "
                "which take another control block: use 1-10\n", who);
        return -1;
    }

    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) {
        fprintf(stderr, "%s: open(/dev/mem): %s\n", who, strerror(errno));
        return -1;
    }
    d->regs = s_map(fd, hw->periph_base + OFS_DMA);
    close(fd);
    if (!d->regs) {
        fprintf(stderr, "%s: mmap of the DMA registers failed\n", who);
        return -1;
    }
    d->channel = ch;
    d->ch      = d->regs + REG(ch * 0x100);

    uint32_t cs = d->ch[REG(DMA_CS)];
    if ((cs & DMA_CS_ACTIVE) || d->ch[REG(DMA_CONBLK_AD)] != 0) {
        fprintf(stderr, "%s: DMA channel %d is in use (CS=0x%08X CONBLK=0x%08X)\n",
                who, ch, (unsigned)cs, (unsigned)d->ch[REG(DMA_CONBLK_AD)]);
        d->ch = NULL;
        smi_hw_dma_close(d);
        return -1;
    }
    d->lite = (d->ch[REG(DMA_DEBUG)] & DMA_DEBUG_LITE) != 0;
    smi_hw_dma_reset(d);        /* error flags left by a program before */

    fd = open(ESC_DMABUF_DEV, O_RDWR | O_SYNC);
    if (fd < 0) {
        fprintf(stderr, "%s: open(" ESC_DMABUF_DEV "): %s (the dma-buffer module "
                "of pi-dma-buffer)\n", who, strerror(errno));
        d->ch = NULL;
        smi_hw_dma_close(d);
        return -1;
    }
    void *p = mmap(NULL, ESC_DMABUF_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    uint64_t phys = 0;
    int rc = (p == MAP_FAILED) ? -1 : ioctl(fd, DMABUF_IOCTL_PHYS, &phys);
    close(fd);
    if (p == MAP_FAILED || rc < 0) {
        fprintf(stderr, "%s: " ESC_DMABUF_DEV ": %s\n", who, strerror(errno));
        if (p != MAP_FAILED) munmap(p, ESC_DMABUF_SIZE);
        d->ch = NULL;
        smi_hw_dma_close(d);
        return -1;
    }
    d->buf = (uint8_t *)p;
    if (phys + ESC_DMABUF_SIZE > 0x40000000ull) {
        fprintf(stderr, "%s: DMA buffer at 0x%llx is above 1 GB\n",
                who, (unsigned long long)phys);
        d->ch = NULL;
        smi_hw_dma_close(d);
        return -1;
    }
    d->buf_bus = BUS_SDRAM_UNCACHED | (uint32_t)phys;
    d->mine    = d->buf + ESC_DMABUF_SIZE - ESC_DMA_BUF_BYTES;
    memset(d->mine, 0, ESC_DMA_BUF_BYTES);

    d->regs[REG(DMA_ENABLE)] |= 1u << ch;
    smi_hw_dma_reset(d);
    return 0;
}
