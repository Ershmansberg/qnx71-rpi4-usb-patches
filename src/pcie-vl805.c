/*
 * BCM2711 PCIe root complex + VL805 xHCI bring-up helper for QNX SDP 7.1.
 *
 * There is no pci-server/pci_hw-bcm2711-rpi4.so in SDP 7.1, so this utility
 * programs the BCM2711 PCIe root complex directly (registers reverse
 * engineered from the SDP 8.0 pci_hw-bcm2711-rpi4.so module and the Linux
 * pcie-brcmstb driver):
 *
 *   - root complex init, link training
 *   - outbound window 0: CPU 0x600000000 -> PCI 0xf8000000, 64 MB
 *   - inbound RAM window (RC BAR2): PCI 0 -> CPU 0, 4 GB
 *     (device DMA address == CPU physical address, bmstr = 0; matches the
 *     Linux pcie-brcmstb layout.  The SDP 8.0 pci_hw module places this
 *     window at PCI 0x400000000 instead, but the 7.1 io-usb-otg parses its
 *     "bmstr=" controller option as a 32-bit value, so 0x400000000 becomes 0
 *     and the xHCI would DMA to PCI 0x015xxxxx where nothing is mapped.)
 *   - MSI inbound window (not used, programmed as in the 8.0 module)
 *   - VL805 bus 1 dev 0 fn 0: BAR0 -> 0xf8000000, memory + bus master
 *   - VL805 firmware: if config 0x50 is 0, notify VideoCore via mailbox tag
 *     0x00030058 (notify xhci reset) value 0x100000, then re-init the device
 *
 * Resulting io-usb-otg arguments (see usb_start.sh):
 *   io-usb-otg -d xhci ioport=0x600000000,irq=175,iosize=0x10000
 * (irq 175 = GIC SPI 143 + 32 = PCIe INTA from the bcm2711 device tree)
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <hw/inout.h>

/* ---- BCM2711 PCIe root complex ---- */
#define RC_PADDR                0xfd500000ULL
#define RC_SIZE                 0xa000U

#define RC_CFG_CMD              0x04U
#define RC_CFG_BUSES            0x18U
#define RC_CFG_MEM_BASE_LIMIT   0x20U
#define RC_CFG_PREF_BASE_LIMIT  0x24U
#define RC_CFG_IO_BASE_LIMIT    0x1cU

#define RC_MISC_CTRL            0x4008U
#define RC_MEM_PCI_LO(w)        (0x400cU + (w) * 8U)
#define RC_MEM_PCI_HI(w)        (0x4010U + (w) * 8U)
#define RC_BAR1_CFG_LO          0x402cU
#define RC_BAR1_CFG_HI          0x4030U
#define RC_BAR2_CFG_LO          0x4034U
#define RC_BAR2_CFG_HI          0x4038U
#define RC_BAR3_CFG_LO          0x403cU
#define RC_BAR3_CFG_HI          0x4040U
#define RC_MSI_BAR_CFG_LO       0x4044U
#define RC_MSI_BAR_CFG_HI       0x4048U
#define RC_MSI_DATA_CFG         0x404cU
#define RC_MISC_PCIE_CTRL       0x4064U
#define RC_PCIE_STATUS          0x4068U
#define  RC_PCIE_STATUS_DL_ACTIVE   0x20U
#define  RC_PCIE_STATUS_PHYLINKUP   0x10U
#define RC_MEM_CPU_LO(w)        (0x4070U + (w) * 4U)
#define RC_MEM_CPU_HI_START(w)  (0x4080U + (w) * 8U)
#define RC_MEM_CPU_HI_END(w)    (0x4084U + (w) * 8U)
#define RC_DEBUG                0x4204U
#define RC_MSI_STATUS           0x4500U
#define RC_MSI_CLEAR            0x4508U
#define RC_MSIMASK_SET          0x4510U
#define RC_CFG_INDEX            0x9000U
#define RC_CFG_DATA             0x8000U
#define RC_INIT                 0x9210U
#define RC_ID                   0x043cU
#define RC_REG_188              0x0188U

/* outbound window 0 (matches the 8.0 pci_hw layout / Linux DT) */
#define OB_CPU_BASE             0x600000000ULL
#define OB_PCI_BASE             0xf8000000ULL
#define OB_SIZE                 0x04000000ULL   /* 64 MB */

/* inbound window (RC BAR2): host RAM at PCI 0 -> CPU 0, 4 GB
 * (device DMA address == CPU physical address, bmstr = 0; matches the Linux
 * pcie-brcmstb layout.  The SDP 8.0 pci_hw module places this window at PCI
 * 0x400000000 instead, but the 7.1 io-usb-otg parses its "bmstr=" controller
 * option as a 32-bit value, so 0x400000000 becomes 0 and the xHCI would DMA
 * to PCI 0x015xxxxx where nothing is mapped.) */
#define IB_PCI_BASE             0x0ULL
#define IB_ENC                  17U             /* 1 << (17+15) = 4 GB */

/* MSI inbound window as programmed by the 8.0 module (unused) */
#define MSI_PCI_ADDR            0xffffffffcULL
#define MSI_DATA                0xffe06540U

#define VL805_BUS               1U
#define VL805_DEV               0U
#define VL805_FN                0U
#define VL805_VID_DID           0x34831106U
#define VL805_BAR0              0xf8000000U

#define PCIE_INTA_GIC_VECTOR    175U            /* GIC SPI 143 + 32 */

#define USB_BAR_CPU_ADDR        (OB_CPU_BASE + (VL805_BAR0 - OB_PCI_BASE))
#define USB_IOSIZE              0x10000U

/* ---- VideoCore mailbox ---- */
#define MBOX_PADDR              0xfe00b880ULL
#define MBOX_TAG_NOTIFY_XHCI_RESET  0x00030058U

static int verbose;
static uintptr_t rc;

#define vprint(lvl, ...) do { if (verbose >= (lvl)) { (void)fprintf(stderr, __VA_ARGS__); } } while (0)

static uintptr_t map_dev(uint64_t paddr, size_t size, const char *what)
{
    void *p = mmap_device_memory(NULL, size, PROT_NOCACHE | PROT_READ | PROT_WRITE, 0, paddr);
    if (p == MAP_FAILED) {
        (void)fprintf(stderr, "pcie-vl805: cannot map %s at 0x%llx: %s\n", what,
                      (unsigned long long)paddr, strerror(errno));
        exit(EXIT_FAILURE);
    }
    return (uintptr_t)p;
}

static uint32_t cfg_rd(uint32_t bus, uint32_t dev, uint32_t fn, uint32_t reg)
{
    if (bus == 0U) {
        return in32(rc + (reg & 0xffcU));
    }
    out32(rc + RC_CFG_INDEX, (bus << 20) | (dev << 15) | (fn << 12) | (reg & 0xffcU));
    return in32(rc + RC_CFG_DATA + (reg & 0xffcU));
}

static void cfg_wr(uint32_t bus, uint32_t dev, uint32_t fn, uint32_t reg, uint32_t val)
{
    if (bus == 0U) {
        out32(rc + (reg & 0xffcU), val);
        return;
    }
    out32(rc + RC_CFG_INDEX, (bus << 20) | (dev << 15) | (fn << 12) | (reg & 0xffcU));
    out32(rc + RC_CFG_DATA + (reg & 0xffcU), val);
}

static uint32_t vl_cfg_rd(uint32_t reg) { return cfg_rd(VL805_BUS, VL805_DEV, VL805_FN, reg); }
static void vl_cfg_wr(uint32_t reg, uint32_t val) { cfg_wr(VL805_BUS, VL805_DEV, VL805_FN, reg, val); }

static void dump_rc(void)
{
    (void)fprintf(stderr, "RC @0x%llx: id 0x%08x cmd/sts 0x%08x class 0x%08x buses 0x%08x\n",
                  (unsigned long long)RC_PADDR, cfg_rd(0, 0, 0, 0x00), cfg_rd(0, 0, 0, 0x04),
                  cfg_rd(0, 0, 0, 0x08), cfg_rd(0, 0, 0, 0x18));
    (void)fprintf(stderr, "  mem bl 0x%08x pref bl 0x%08x io bl 0x%08x\n",
                  cfg_rd(0, 0, 0, 0x20), cfg_rd(0, 0, 0, 0x24), cfg_rd(0, 0, 0, 0x1c));
    (void)fprintf(stderr, "  misc 0x%08x status 0x%08x pcie_ctrl 0x%08x debug 0x%08x idreg 0x%08x reg188 0x%08x\n",
                  in32(rc + RC_MISC_CTRL), in32(rc + RC_PCIE_STATUS), in32(rc + RC_MISC_PCIE_CTRL),
                  in32(rc + RC_DEBUG), in32(rc + RC_ID), in32(rc + RC_REG_188));
    for (unsigned w = 0; w < 4U; w++) {
        (void)fprintf(stderr, "  ob win%u: pci %08x:%08x cpu_lo %08x hi_start %08x hi_end %08x\n", w,
                      in32(rc + RC_MEM_PCI_HI(w)), in32(rc + RC_MEM_PCI_LO(w)),
                      in32(rc + RC_MEM_CPU_LO(w)), in32(rc + RC_MEM_CPU_HI_START(w)),
                      in32(rc + RC_MEM_CPU_HI_END(w)));
    }
    (void)fprintf(stderr, "  bar2 cfg %08x:%08x msi_bar %08x:%08x msi_data %08x\n",
                  in32(rc + RC_BAR2_CFG_HI), in32(rc + RC_BAR2_CFG_LO),
                  in32(rc + RC_MSI_BAR_CFG_HI), in32(rc + RC_MSI_BAR_CFG_LO), in32(rc + RC_MSI_DATA_CFG));
}

static void dump_vl805(void)
{
    (void)fprintf(stderr, "VL805 B%u:D%u:F%u: vid/did 0x%08x cmd/sts 0x%08x class 0x%08x\n",
                  VL805_BUS, VL805_DEV, VL805_FN, vl_cfg_rd(0x00), vl_cfg_rd(0x04), vl_cfg_rd(0x08));
    (void)fprintf(stderr, "  bar0 0x%08x bar1 0x%08x intr_line/pin 0x%08x fw@0x50 0x%08x\n",
                  vl_cfg_rd(0x10), vl_cfg_rd(0x14), vl_cfg_rd(0x3c), vl_cfg_rd(0x50));
}

static int link_up(void)
{
    const uint32_t st = in32(rc + RC_PCIE_STATUS);
    return (st & (RC_PCIE_STATUS_DL_ACTIVE | RC_PCIE_STATUS_PHYLINKUP)) ==
           (RC_PCIE_STATUS_DL_ACTIVE | RC_PCIE_STATUS_PHYLINKUP);
}

static void rc_init(void)
{
    uint32_t v, i;

    v = in32(rc + RC_INIT);
    out32(rc + RC_INIT, v | 0x3U);
    usleep(125);
    v = in32(rc + RC_INIT);
    out32(rc + RC_INIT, v & ~0x2U);
    usleep(125);

    out32(rc + RC_DEBUG, in32(rc + RC_DEBUG) & ~0x08000000U);
    out32(rc + RC_MSI_CLEAR, 0xffffffffU);
    out32(rc + RC_MSIMASK_SET, 0xffffffffU);
    out32(rc + RC_MISC_CTRL, 0x3000U);

    for (i = 0; i < 4U; i++) {
        out32(rc + RC_MEM_PCI_LO(i), 0);
        out32(rc + RC_MEM_PCI_HI(i), 0);
        out32(rc + RC_MEM_CPU_LO(i), 0);
        out32(rc + RC_MEM_CPU_HI_START(i), 0);
        out32(rc + RC_MEM_CPU_HI_END(i), 0);
    }

    out32(rc + RC_ID, (in32(rc + RC_ID) & 0xff000000U) | 0x00060400U);
    out32(rc + RC_INIT, in32(rc + RC_INIT) & ~0x1U);

    for (i = 0; i < 500U && !link_up(); i++) {
        usleep(1000);
    }
    if (!link_up()) {
        (void)fprintf(stderr, "pcie-vl805: PCIe link down, status 0x%08x\n", in32(rc + RC_PCIE_STATUS));
    } else {
        vprint(1, "PCIe link up, status 0x%08x\n", in32(rc + RC_PCIE_STATUS));
    }

    out32(rc + RC_REG_188, in32(rc + RC_REG_188) & ~0xcU);
    out32(rc + RC_DEBUG, in32(rc + RC_DEBUG) | 0x2U);
}

static void setup_windows(void)
{
    const uint64_t base = OB_CPU_BASE;
    const uint64_t limit = OB_CPU_BASE + OB_SIZE - 1U;
    const uint32_t lo = ((uint32_t)(limit & 0xfff00000ULL)) | (((uint32_t)(base >> 20)) << 4);

    out32(rc + RC_MEM_PCI_LO(0), (uint32_t)OB_PCI_BASE);
    out32(rc + RC_MEM_PCI_HI(0), (uint32_t)(OB_PCI_BASE >> 32));
    out32(rc + RC_MEM_CPU_LO(0), lo);
    out32(rc + RC_MEM_CPU_HI_START(0), (uint32_t)(base >> 32));
    out32(rc + RC_MEM_CPU_HI_END(0), (uint32_t)(limit >> 32));

    /* inbound RAM window */
    out32(rc + RC_MISC_CTRL, 0x3000U | (IB_ENC << 27));
    out32(rc + RC_BAR2_CFG_LO, ((uint32_t)IB_PCI_BASE & ~0x1fU) | IB_ENC);
    out32(rc + RC_BAR2_CFG_HI, (uint32_t)(IB_PCI_BASE >> 32));

    /* MSI inbound window, as in the 8.0 module / Linux (target | enable) */
    out32(rc + RC_MSI_BAR_CFG_LO, (uint32_t)MSI_PCI_ADDR | 1U);
    out32(rc + RC_MSI_BAR_CFG_HI, (uint32_t)(MSI_PCI_ADDR >> 32));
    out32(rc + RC_MSI_DATA_CFG, MSI_DATA);

    vprint(1, "outbound win0: cpu 0x%llx -> pci 0x%llx, 0x%llx bytes (lo=0x%08x)\n",
           (unsigned long long)base, (unsigned long long)OB_PCI_BASE,
           (unsigned long long)OB_SIZE, lo);
    vprint(1, "inbound win: pci 0x%llx -> cpu 0 (enc %u), bmstr=0x%llx\n",
           (unsigned long long)IB_PCI_BASE, IB_ENC, (unsigned long long)IB_PCI_BASE);
}

static void setup_bridge(void)
{
    uint32_t buses = cfg_rd(0, 0, 0, RC_CFG_BUSES);
    /* primary 0, secondary 1, subordinate 1 */
    if ((buses & 0x00ffff00U) != 0x00010100U) {
        cfg_wr(0, 0, 0, RC_CFG_BUSES, (buses & 0xff000000U) | 0x00010100U);
        vprint(1, "RC bus numbers set: 0x%08x -> 0x%08x\n", buses, cfg_rd(0, 0, 0, RC_CFG_BUSES));
    }
    cfg_wr(0, 0, 0, RC_CFG_CMD, cfg_rd(0, 0, 0, RC_CFG_CMD) | 0x6U); /* MEM | MASTER */

    /* memory window 0xf8000000 - 0xfbffffff (64 MB) */
    cfg_wr(0, 0, 0, RC_CFG_IO_BASE_LIMIT, 0x00000000U);
    cfg_wr(0, 0, 0, RC_CFG_MEM_BASE_LIMIT, 0xfb00f800U);
    cfg_wr(0, 0, 0, RC_CFG_PREF_BASE_LIMIT, 0xfb00f800U);
}

static uint64_t setup_vl805(void)
{
    uint32_t id = vl_cfg_rd(0x00);
    uint32_t cmd, mask, barmask;
    uint64_t size = 0x2000;
    int is64 = 0;

    if (id != VL805_VID_DID) {
        (void)fprintf(stderr, "pcie-vl805: unexpected device at B1:D0:F0: 0x%08x (expected 0x%08x)\n",
                      id, VL805_VID_DID);
        if (id == 0xffffffffU || id == 0U) {
            return 0;
        }
    }

    cmd = vl_cfg_rd(0x04);
    vl_cfg_wr(0x04, cmd & ~0x7U);
    vl_cfg_wr(0x10, 0xffffffffU);
    mask = vl_cfg_rd(0x10);
    barmask = mask & ~0xfU;
    is64 = ((mask & 0x6U) == 0x4U);
    if (is64) {
        uint32_t mhi;
        vl_cfg_wr(0x14, 0xffffffffU);
        mhi = vl_cfg_rd(0x14);
        size = (~((uint64_t)mhi << 32) | ~(uint64_t)barmask) + 1ULL;
    } else {
        size = (~(uint64_t)barmask) + 1ULL;
    }
    if ((size == 0U) || (size > 0x10000000ULL)) {
        size = 0x2000U;
    }

    vl_cfg_wr(0x10, VL805_BAR0);
    if (is64) {
        vl_cfg_wr(0x14, 0);
    }

    /* memory decode + bus master, legacy INTx enabled (clear INTX_DISABLE) */
    cmd = (cmd & ~0x400U) | 0x6U;
    vl_cfg_wr(0x04, cmd);

    vprint(1, "VL805 BAR0 -> 0x%08x (mask 0x%08x, %s, size 0x%llx), cmd 0x%04x, int pin %u\n",
           vl_cfg_rd(0x10), barmask, is64 ? "64-bit" : "32-bit",
           (unsigned long long)size, vl_cfg_rd(0x04) & 0xffffU,
           (vl_cfg_rd(0x3c) >> 8) & 0xffU);
    return size;
}

static char *mbox_buf_alloc(uint32_t *phys)
{
    static const char * const names[] = {
        "/sysram&below1G", "/memory/below4G/ram/below1G", "/memory/ram/below1G", "/memory/below4G"
    };
    unsigned i;

    for (i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        int fd = posix_typed_mem_open(names[i], O_RDWR, POSIX_TYPED_MEM_ALLOCATE_CONTIG);
        if (fd < 0) {
            continue;
        }
        void *p = mmap(NULL, 0x1000U, PROT_READ | PROT_WRITE | PROT_NOCACHE, MAP_SHARED, fd, 0);
        close(fd);
        if (p == MAP_FAILED) {
            continue;
        }
        off_t off = 0;
        if (mem_offset(p, NOFD, 1, &off, NULL) == EOK && off >= 0 && off < 0x40000000) {
            *phys = (uint32_t)off;
            vprint(2, "mailbox buffer from %s: vaddr %p phys 0x%x\n", names[i], p, *phys);
            return (char *)p;
        }
        (void)munmap(p, 0x1000U);
    }
    return NULL;
}

static int mbox_notify_xhci_reset(void)
{
    uint32_t phys = 0;
    volatile uint32_t *msg = (volatile uint32_t *)mbox_buf_alloc(&phys);
    uintptr_t mb;
    unsigned tries;

    if (msg == NULL) {
        (void)fprintf(stderr, "pcie-vl805: no low-memory typed memory for mailbox\n");
        return -1;
    }
    memset((void *)msg, 0, 64);
    msg[0] = 32;                 /* buffer size */
    msg[1] = 0;                  /* process request */
    msg[2] = MBOX_TAG_NOTIFY_XHCI_RESET;
    msg[3] = 8;                  /* value buffer size */
    msg[4] = 0;                  /* request */
    msg[5] = 0x00100000U;        /* notifyxhcireset=0x100000 */
    msg[6] = 0;
    msg[7] = 0;                  /* end tag */

    mb = map_dev(MBOX_PADDR, 0x80U, "mailbox");
    for (tries = 0; tries < 5000U; tries++) {
        if ((in32(mb + 0x38) & 0x80000000U) == 0U) {  /* MBOX1 STATUS not full */
            break;
        }
        usleep(100);
    }
    out32(mb + 0x20, (phys & ~0xfU) | 8U);            /* MBOX1_WRITE, channel 8 */

    for (tries = 0; tries < 5000U; tries++) {
        if ((in32(mb + 0x18) & 0x40000000U) == 0U) {  /* MBOX0 STATUS not empty */
            break;
        }
        usleep(100);
    }
    if (tries == 5000U) {
        (void)fprintf(stderr, "pcie-vl805: mailbox timeout waiting for VideoCore response\n");
        (void)munmap_device_memory((void *)mb, 0x80U);
        (void)munmap((void *)msg, 0x1000U);
        return -1;
    }
    {
        uint32_t rd = in32(mb + 0x00);
        (void)fprintf(stderr, "pcie-vl805: mailbox notifyxhcireset=0x100000 sent (resp ch %u, tagcode 0x%x)\n",
                      rd & 0xfU, msg[4]);
    }
    (void)munmap_device_memory((void *)mb, 0x80U);
    (void)munmap((void *)msg, 0x1000U);
    return 0;
}

static void usage(void)
{
    (void)fprintf(stderr,
        "pcie-vl805 [-v] [-i]   initialise RC + VL805 (default)\n"
        "pcie-vl805 -d          dump RC/VL805 state, change nothing\n"
        "pcie-vl805 -B          print bus-master offset (bmstr)\n"
        "pcie-vl805 -m          only send mailbox notifyxhcireset=0x100000\n"
        "pcie-vl805 -V          print ioport/irq/iosize/bmstr line\n");
}

int main(int argc, char *argv[])
{
    int opt;
    int do_dump = 0, do_init = 0, do_bmstr = 0, do_mbox = 0, do_vars = 0;
    uint64_t barsize = 0;

    while ((opt = getopt(argc, argv, "BdimVv")) != -1) {
        switch (opt) {
            case 'B': do_bmstr = 1; break;
            case 'd': do_dump = 1; break;
            case 'i': do_init = 1; break;
            case 'm': do_mbox = 1; break;
            case 'V': do_vars = 1; break;
            case 'v': verbose++; break;
            default: usage(); return EXIT_FAILURE;
        }
    }

    if (do_bmstr) {
        (void)printf("0x%llx\n", (unsigned long long)IB_PCI_BASE);
        return EXIT_SUCCESS;
    }
    if (do_mbox) {
        return (mbox_notify_xhci_reset() == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
    }

    rc = map_dev(RC_PADDR, RC_SIZE, "PCIe root complex");

    if (do_dump) {
        dump_rc();
        dump_vl805();
        return EXIT_SUCCESS;
    }

    if (do_vars) {
        (void)printf("PCI_IOPORT=0x%llx PCI_IRQ=%u PCI_IOSIZE=0x%x PCI_BMSTR=0x%llx\n",
                     (unsigned long long)USB_BAR_CPU_ADDR, PCIE_INTA_GIC_VECTOR,
                     USB_IOSIZE, (unsigned long long)IB_PCI_BASE);
        return EXIT_SUCCESS;
    }

    (void)do_init;
    vprint(1, "=== BCM2711 PCIe/VL805 init ===\n");
    rc_init();
    setup_windows();
    setup_bridge();

    if (!link_up()) {
        (void)fprintf(stderr, "pcie-vl805: link is down, cannot configure VL805\n");
        return EXIT_FAILURE;
    }

    barsize = setup_vl805();
    {
        const uint32_t fw = vl_cfg_rd(0x50);
        (void)fprintf(stderr, "pcie-vl805: VL805 fw@0x50 = 0x%08x\n", fw);
        if (fw == 0U) {
            (void)fprintf(stderr, "pcie-vl805: informing VideoCore to load/reset VL805 firmware\n");
            if (mbox_notify_xhci_reset() == 0) {
                sleep(1);
                /* VL805 may have been reset: restore BAR and command */
                setup_bridge();
                barsize = setup_vl805();
                (void)fprintf(stderr, "pcie-vl805: after reset: vid/did 0x%08x fw@0x50 0x%08x bar0 0x%08x\n",
                              vl_cfg_rd(0x00), vl_cfg_rd(0x50), vl_cfg_rd(0x10));
            }
        }
    }

    vprint(1, "VL805 BAR size 0x%llx, ioport=0x%llx irq=%u iosize=0x%x bmstr=0x%llx\n",
           (unsigned long long)barsize, (unsigned long long)USB_BAR_CPU_ADDR,
           PCIE_INTA_GIC_VECTOR, USB_IOSIZE, (unsigned long long)IB_PCI_BASE);
    vprint(1, "CI: ioport=0x%llx,irq=%u,iosize=0x%x,bmstr=0x%llx\n",
           (unsigned long long)USB_BAR_CPU_ADDR, PCIE_INTA_GIC_VECTOR, USB_IOSIZE,
           (unsigned long long)IB_PCI_BASE);

    if (verbose > 0) {
        dump_rc();
        dump_vl805();
    }
    return EXIT_SUCCESS;
}


