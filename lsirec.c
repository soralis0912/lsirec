#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <sys/mman.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <dirent.h>
#include <ctype.h>
#include <time.h>
#include <sys/ioctl.h>

#define MPI2_DOORBELL               0x00

#define MPI2_DOORBELL_STATE_MASK    0xF0000000
#define MPI2_DOORBELL_READY         0x10000000
#define MPI2_DOORBELL_OPERATIONAL   0x20000000
#define MPI2_DOORBELL_FAULT         0x40000000

#define MPI2_WRSEQ                  0x04

#define MPI2_DIAG                   0x08
#define MPI2_DIAG_SBR_RELOAD        0x2000
#define MPI2_DIAG_BOOTDEVICE_MASK   0x1800
#define MPI2_DIAG_BOOTDEVICE_DEF    0x0000
#define MPI2_DIAG_BOOTDEVICE_HCDW   0x0800
#define MPI2_DIAG_CLR_FLASH_BAD_SIG 0x0400
#define MPI2_DIAG_FORCE_HCB         0x0200
#define MPI2_DIAG_HCB_MODE          0x0100
#define MPI2_DIAG_WRITE_ENABLE      0x0080
#define MPI2_DIAG_FLASH_BAD_SIG     0x0040
#define MPI2_DIAG_RESET_HISTORY     0x0020
#define MPI2_DIAG_RW_ENABLE         0x0010
#define MPI2_DIAG_RESET_ADAPTER     0x0004
#define MPI2_DIAG_HOLD_IOC_RESET    0x0002

#define MPI2_DIAG_RW_DATA           0x10
#define MPI2_DIAG_RW_ADDRESS_LOW    0x14
#define MPI2_DIAG_RW_ADDRESS_HIGH   0x18

#define MPI2_DCR_DATA               0x38
#define MPI2_DCR_ADDRESS            0x3c

#define MPI2_HCDW_SIZE              0x74
#define MPI2_HCDW_SIZE_SIZE_MASK    0xFFFFF000
#define MPI2_HCDW_SIZE_HCB_ENABLE   0x00000001

#define MPI2_HCDW_ADDR_LOW          0x78
#define MPI2_HCDW_ADDR_HIGH         0x7C

#define MR_DIAG_RW_DATA             0x24
#define MR_DIAG_RW_ADDRESS_LOW      0x28
#define MR_DIAG_RW_ADDRESS_HIGH     0x2c
#define MR_DIAG                     0xf8
#define MR_WRSEQ                    0xfc

// DCR addresses differ between generations. The SAS3 values come from the
// SAS3 build of MegaRec (megarec.exe), which drives the same I2C block.
#define DCR_I2C_SELECT_SAS2     0x307
#define DCR_SBR_CONFIG_SAS2     0x340
#define DCR_I2C_SELECT_SAS3     0xE007
#define DCR_SBR_CONFIG_SAS3     0xE040

#define DCR_I2C_SELECT_ENABLE   0x800000
#define DCR_SBR_CONFIG_ADDR54   0x02
#define DCR_SBR_CONFIG_16BIT    0x08

// On SAS3 the I2C block sits at 0x60_C2100000 in the chip address space
#define CHIP_ADDR_HIGH_SAS2     0x00
#define CHIP_ADDR_HIGH_SAS3     0x60

#define CHIP_I2C_BASE           0xC2100000
#define CHIP_I2C_PINS           (CHIP_I2C_BASE + 0x20)
#define CHIP_I2C_SCL_RD         0x01
#define CHIP_I2C_SDA_RD         0x02
#define CHIP_I2C_SCL_DRV        0x04
#define CHIP_I2C_SDA_DRV        0x08
#define CHIP_I2C_RESET          (CHIP_I2C_BASE + 0x24)

#define EEPROM_TYPE_16BIT       0x01
#define EEPROM_TYPE_8BIT        0x02

#define HCDW_SIZE 0x200000

#ifndef SYSFS_PCI_DEVICES
#define SYSFS_PCI_DEVICES       "/sys/bus/pci/devices"
#endif

#define SBR_SIZE_DEFAULT        256
#define SBR_SIZE_MAX            512

#define PCI_VENDOR_LSI          0x1000
#define IORESOURCE_MEM          0x00000200

enum lsi_gen {
    LSI_GEN_SAS2 = 2,
    LSI_GEN_SAS3 = 3,
};

typedef struct {
    char pci_id[16];

    void *regs;
    uint32_t regs_size;         // bytes of the register BAR mapped
    int bar_index;

    uint16_t vendor;
    uint16_t device;
    enum lsi_gen gen;
    uint32_t dcr_i2c_select;
    uint32_t dcr_sbr_config;
    uint32_t chip_addr_high;
    int flash_ctl_2208;         // SAS2208/2308/SAS3 flash controller setup

    void *win;                  // flash window BAR
    uint64_t win_size;
    uint32_t win_base;
    int win_valid;

    void *hcdw;

    uint8_t sbr_addr;
    int eep_type;

    uint32_t r_diag;
    uint32_t r_wrseq;
    uint32_t r_rw_data;
    uint32_t r_rw_addr_low;
    uint32_t r_rw_addr_high;
} lsi_dev_t;

#ifdef LSIREC_SIM
// tests/sim.c provides a register-level model of the chip
static uint32_t sim_read32(uint32_t offset);
static void sim_write32(uint32_t offset, uint32_t data);
#endif

static void regs_check(lsi_dev_t *d, uint32_t offset)
{
    if (offset > d->regs_size - 4) {
        fprintf(stderr, "BUG: register offset 0x%x outside the 0x%x bytes "
                "mapped\n", offset, d->regs_size);
        abort();
    }
}

static uint32_t read32(lsi_dev_t *d, uint32_t offset)
{
    regs_check(d, offset);
#ifdef LSIREC_SIM
    return sim_read32(offset);
#endif
    return *(volatile uint32_t *)(d->regs + offset);
}

static void write32(lsi_dev_t *d, uint32_t offset, uint32_t data)
{
    regs_check(d, offset);
#ifdef LSIREC_SIM
    sim_write32(offset, data);
    return;
#endif
    *(volatile uint32_t *)(d->regs + offset) = data;
}

static uint32_t chip_read32(lsi_dev_t *d, uint32_t offset)
{
    write32(d, d->r_rw_addr_high, d->chip_addr_high);
    write32(d, d->r_rw_addr_low, offset);
    return read32(d, d->r_rw_data);
}

static void chip_write32(lsi_dev_t *d, uint32_t offset, uint32_t data)
{
    write32(d, d->r_rw_addr_high, d->chip_addr_high);
    write32(d, d->r_rw_addr_low, offset);
    write32(d, d->r_rw_data, data);
}

static uint32_t dcr_read32(lsi_dev_t *d, uint32_t offset)
{
    write32(d, MPI2_DCR_ADDRESS, offset);
    return read32(d, MPI2_DCR_DATA);
}

static void dcr_write32(lsi_dev_t *d, uint32_t offset, uint32_t data)
{
    write32(d, MPI2_DCR_ADDRESS, offset);
    write32(d, MPI2_DCR_DATA, data);
}

static void lsi_unlock(lsi_dev_t *d)
{
    write32(d, d->r_wrseq, 0x00);
    write32(d, d->r_wrseq, 0x04);
    write32(d, d->r_wrseq, 0x0b);
    write32(d, d->r_wrseq, 0x02);
    write32(d, d->r_wrseq, 0x07);
    write32(d, d->r_wrseq, 0x0d);
}

static int lsi_reopen(lsi_dev_t *d)
{
    uint32_t val;

    d->r_diag = MPI2_DIAG;
    d->r_wrseq = MPI2_WRSEQ;
    d->r_rw_addr_high = MPI2_DIAG_RW_ADDRESS_HIGH;
    d->r_rw_addr_low = MPI2_DIAG_RW_ADDRESS_LOW;
    d->r_rw_data = MPI2_DIAG_RW_DATA;

    val = read32(d, d->r_diag);
    if (val & MPI2_DIAG_WRITE_ENABLE) {
        write32(d, d->r_diag, val | MPI2_DIAG_RW_ENABLE);
        printf("Device in MPT mode\n");
        return 0;
    }

    if (read32(d, MR_DIAG) & MPI2_DIAG_WRITE_ENABLE)
        goto megaraid;

    printf("Trying unlock in MPT mode...\n");
    lsi_unlock(d);

    val = read32(d, d->r_diag);
    if (val & MPI2_DIAG_WRITE_ENABLE) {
        write32(d, d->r_diag, val | MPI2_DIAG_RW_ENABLE);
        printf("Device in MPT mode\n");
        return 0;
    }

megaraid:
    d->r_diag = MR_DIAG;
    d->r_wrseq = MR_WRSEQ;
    d->r_rw_addr_high = MR_DIAG_RW_ADDRESS_HIGH;
    d->r_rw_addr_low = MR_DIAG_RW_ADDRESS_LOW;
    d->r_rw_data = MR_DIAG_RW_DATA;

    val = read32(d, d->r_diag);
    if (val & MPI2_DIAG_WRITE_ENABLE) {
        write32(d, d->r_diag, val | MPI2_DIAG_RW_ENABLE);
        printf("Device in MEGARAID mode\n");
        return 0;
    }

    printf("Trying unlock in MEGARAID mode...\n");
    lsi_unlock(d);

    val = read32(d, d->r_diag);
    if (val & MPI2_DIAG_WRITE_ENABLE) {
        write32(d, d->r_diag, val | MPI2_DIAG_RW_ENABLE);
        printf("Device in MEGARAID mode\n");
        return 0;
    }

    fprintf(stderr, "Failed to unlock device\n");

    return -1;
}

static int read_sysfs_hex(const char *pci_id, const char *name, unsigned long *out)
{
    char path[128], buf[32];

    snprintf(path, sizeof(path), SYSFS_PCI_DEVICES "/%s/%s", pci_id, name);
    FILE *f = fopen(path, "r");
    if (!f) {
        perror(path);
        return -1;
    }
    if (!fgets(buf, sizeof(buf), f)) {
        fclose(f);
        fprintf(stderr, "%s: read failed\n", path);
        return -1;
    }
    fclose(f);
    *out = strtoul(buf, NULL, 16);
    return 0;
}

// Linux drivers (mpt3sas, megaraid_sas) use the first memory BAR. That is
// BAR1 on SAS2008/SAS3008 (BAR0 is I/O), but not on every chip, so look it
// up instead of hardcoding resource1.
static int find_mem_bar(const char *pci_id, uint64_t *size)
{
    char path[128];
    unsigned long long start, end, flags;
    int index = 0, found = -1;

    snprintf(path, sizeof(path), SYSFS_PCI_DEVICES "/%s/resource", pci_id);
    FILE *f = fopen(path, "r");
    if (!f) {
        perror(path);
        return -1;
    }
    while (index < 6 &&
           fscanf(f, "%llx %llx %llx", &start, &end, &flags) == 3) {
        if ((flags & IORESOURCE_MEM) && end > start) {
            found = index;
            *size = end - start + 1;
            break;
        }
        index++;
    }
    fclose(f);

    if (found < 0)
        fprintf(stderr, "No memory BAR found for %s\n", pci_id);
    return found;
}

static int is_sas3_device(uint16_t device)
{
    // Same set as the SAS3 code path of MegaRec: SAS3108/3008/3004 (MPT and
    // MegaRAID personalities) and the SAS3216/3224/3316/3324 family.
    if (device >= 0x0090 && device <= 0x009f)
        return 1;
    if (device >= 0x00c0 && device <= 0x00cf)
        return 1;
    switch (device) {
    case 0x0052:
    case 0x0053:
    case 0x005d:
    case 0x005f:
        return 1;
    }
    return 0;
}

static int is_sas35_device(uint16_t device)
{
    // SAS3.5 and newer: SAS34xx/35xx/36xx/37xx/38xx/39xx in MPT mode
    // (incl. the 0xE0-0xEF secure/tampered IDs) and the Ventura/Aero
    // MegaRAID IDs. MegaRec's SAS3 path does not cover them, the register
    // layout is unknown, and they only run signed firmware anyway.
    if (device >= 0x00a0 && device <= 0x00af)
        return 1;
    if (device >= 0x00d0 && device <= 0x00d2)
        return 1;
    if (device >= 0x00e0 && device <= 0x00ef)
        return 1;
    if (device >= 0x0014 && device <= 0x001c)
        return 1;
    if (device >= 0x10e0 && device <= 0x10e7)
        return 1;
    return 0;
}

static int lsi_select_gen(lsi_dev_t *d)
{
    const char *force = getenv("LSIREC_GEN");

    if (force && *force) {
        if (!strcmp(force, "2") || !strcmp(force, "sas2")) {
            d->gen = LSI_GEN_SAS2;
        } else if (!strcmp(force, "3") || !strcmp(force, "sas3")) {
            d->gen = LSI_GEN_SAS3;
        } else {
            fprintf(stderr, "LSIREC_GEN must be 2 or 3\n");
            return -1;
        }
        printf("Chip generation forced to SAS%d by LSIREC_GEN\n", d->gen);
    } else if (d->vendor != PCI_VENDOR_LSI) {
        fprintf(stderr, "Not an LSI device (vendor %04x). Set LSIREC_GEN=2 "
                "or LSIREC_GEN=3 to override.\n", d->vendor);
        return -1;
    } else if (is_sas3_device(d->device)) {
        d->gen = LSI_GEN_SAS3;
    } else if (is_sas35_device(d->device)) {
        fprintf(stderr, "Device %04x is a SAS3.5 (or newer) chip, which is "
                "not supported.\n", d->device);
        return -1;
    } else {
        d->gen = LSI_GEN_SAS2;
    }

    // MegaRec's SAS2208/2308-class IDs share the SAS3 flash setup
    d->flash_ctl_2208 = d->gen == LSI_GEN_SAS3 ||
        (d->device >= 0x0080 && d->device <= 0x008f) ||
        d->device == 0x005b || d->device == 0x002f;

    if (d->gen == LSI_GEN_SAS3) {
        d->dcr_i2c_select = DCR_I2C_SELECT_SAS3;
        d->dcr_sbr_config = DCR_SBR_CONFIG_SAS3;
        d->chip_addr_high = CHIP_ADDR_HIGH_SAS3;
    } else {
        d->dcr_i2c_select = DCR_I2C_SELECT_SAS2;
        d->dcr_sbr_config = DCR_SBR_CONFIG_SAS2;
        d->chip_addr_high = CHIP_ADDR_HIGH_SAS2;
    }

    return 0;
}

static int lsi_open(const char *pci_id, lsi_dev_t *d)
{
    char path[128];
    unsigned long val;

    memset(d, 0, sizeof(*d));

    if (strlen(pci_id) > 15)
        return -1;

    strcpy(d->pci_id, pci_id);

    if (read_sysfs_hex(pci_id, "vendor", &val) < 0)
        return -1;
    d->vendor = val;
    if (read_sysfs_hex(pci_id, "device", &val) < 0)
        return -1;
    d->device = val;

    if (lsi_select_gen(d) < 0)
        return -1;

    uint64_t bar_size = 0;
    d->bar_index = find_mem_bar(pci_id, &bar_size);
    if (d->bar_index < 0)
        return -1;

    printf("PCI %04x:%04x, SAS%d register layout, BAR%d\n",
           d->vendor, d->device, d->gen, d->bar_index);

    snprintf(path, sizeof(path), SYSFS_PCI_DEVICES "/%s/resource%d",
             pci_id, d->bar_index);

    int fd = open(path, O_RDWR);
    if (fd < 0) {
        perror("open bar");
        return fd;
    }

    // The flash window registers sit at 0x1030..0x1038, past the first
    // page: map the whole register BAR (64 KiB on SAS2/SAS3).
    if (bar_size < 0x1000) {
        fprintf(stderr, "Register BAR%d is too small (0x%llx)\n",
                d->bar_index, (unsigned long long)bar_size);
        close(fd);
        return -1;
    }
    d->regs_size = bar_size > 0x10000 ? 0x10000 : (uint32_t)bar_size;
    d->regs = mmap(NULL, d->regs_size, PROT_READ|PROT_WRITE, MAP_SHARED, fd, 0);

    if (d->regs == MAP_FAILED) {
        perror("mmap bar");
        close(fd);
        return -1;
    }

    close(fd);

    return lsi_reopen(d);
}

static int lsi_setup_hcdw(lsi_dev_t *d)
{
    char path[128];
    int fd;

    printf("Setting up HCB...\n");

    // Enable bus mastering
    sprintf(path, SYSFS_PCI_DEVICES "/%s/config", d->pci_id);

    fd = open(path, O_RDWR);
    if (fd < 0) {
        perror("open config");
        return fd;
    }
    if (lseek(fd, 4, SEEK_SET) < 0) {
        perror("lseek cmd");
        return -1;
    }
    uint16_t cmd;
    if (read(fd, &cmd, 2) != 2) {
        perror("read cmd");
        return -1;
    }
    cmd |= 0x4; // bus master
    if (lseek(fd, 4, SEEK_SET) < 0) {
        perror("lseek cmd");
        return -1;
    }
    if (write(fd, &cmd, 2) != 2) {
        perror("write cmd");
        return -1;
    }
    close(fd);

    d->hcdw = mmap(NULL, HCDW_SIZE, PROT_READ|PROT_WRITE,
                   MAP_PRIVATE|MAP_ANONYMOUS|MAP_HUGETLB|MAP_LOCKED, 0, 0);

    if (d->hcdw == MAP_FAILED) {
        perror("mmap hcdw");
        fprintf(stderr, "Do you have hugepages enabled?\n");
        fprintf(stderr, "Try: echo 16 > /proc/sys/vm/nr_hugepages\n");
        return -1;
    }

    printf("HCDW virtual: %p\n", d->hcdw);

    fd = open("/proc/self/pagemap", O_RDONLY);
    if (fd < 0) {
        perror("open /proc/self/pagemap");
        return fd;
    }
    // sys/user.h only defines PAGE_SHIFT on x86
    int page_shift = __builtin_ctzl(sysconf(_SC_PAGESIZE));
    if (lseek(fd, ((uintptr_t)d->hcdw) >> (page_shift - 3), SEEK_SET) < 0) {
        perror("lseek /proc/self/pagemap");
        return -1;
    }
    uint64_t phys;
    if (read(fd, &phys, 8) != 8) {
        perror("read /proc/self/pagemap");
        return -1;
    }
    close(fd);

    phys = (phys & ((1ULL<<55) - 1)) << page_shift;

    printf("HCDW physical: 0x%lx\n", phys);

    write32(d, MPI2_HCDW_ADDR_LOW, phys & 0xffffffff);
    write32(d, MPI2_HCDW_ADDR_HIGH, phys >> 32);
    write32(d, MPI2_HCDW_SIZE, (0xfffff000 & ~(HCDW_SIZE-1)) | 1);

    return 0;
}

static int lsi_disable_hcdw(lsi_dev_t *d)
{
    write32(d, MPI2_HCDW_SIZE, 0);
    write32(d, MPI2_HCDW_ADDR_LOW, 0);
    write32(d, MPI2_HCDW_ADDR_HIGH, 0);

    int ret = munmap(d->hcdw, HCDW_SIZE);
    if (ret < 0) {
        perror("munmap hcdw");
        return ret;
    }

    return 0;
}

static int lsi_unbind_driver(lsi_dev_t *d)
{
    char path[128];
    int ret;

    sprintf(path, SYSFS_PCI_DEVICES "/%s/driver/unbind", d->pci_id);

    int fd = open(path, O_WRONLY|O_TRUNC);
    if (fd < 0) {
        if (errno == ENOENT)
            return 0;
        perror("open unbind");
        return fd;
    }

    ret = write(fd, d->pci_id, strlen(d->pci_id));
    if (ret != strlen(d->pci_id)) {
        perror("write unbind");
        close(fd);
        return ret;
    }

    printf("Kernel driver unbound from device\n");

    close(fd);
    return 1;
}

static int lsi_rescan(lsi_dev_t *d)
{
    char path[128];
    int ret;

    printf("Removing PCI device...\n");

    sprintf(path, SYSFS_PCI_DEVICES "/%s/remove", d->pci_id);

    int fd = open(path, O_WRONLY|O_TRUNC);
    if (fd < 0) {
        if (errno == ENOENT)
            return 0;
        perror("open remove");
        return fd;
    }

    ret = write(fd, "1", 1);
    if (ret != 1) {
        perror("write remove");
        close(fd);
        return ret;
    }

    close(fd);

    printf("Rescanning PCI bus...\n");

    fd = open("/sys/bus/pci/rescan", O_WRONLY|O_TRUNC);
    if (fd < 0) {
        if (errno == ENOENT)
            return 0;
        perror("open rescan");
        return fd;
    }

    ret = write(fd, "1", 1);
    if (ret != 1) {
        perror("write rescan");
        close(fd);
        return ret;
    }

    close(fd);

    printf("PCI bus rescan complete.\n");

    return 0;
}

static void i2c_delay(lsi_dev_t *d)
{
    usleep(5);
}

static void set_sda(lsi_dev_t *d, int sda)
{
    uint32_t val = chip_read32(d, CHIP_I2C_PINS);
    if (sda)
        val &= ~CHIP_I2C_SDA_DRV;
    else
        val |= CHIP_I2C_SDA_DRV;
    chip_write32(d, CHIP_I2C_PINS, val);
}

static void set_scl(lsi_dev_t *d, int scl)
{
    uint32_t val = chip_read32(d, CHIP_I2C_PINS);
    if (scl)
        val &= ~CHIP_I2C_SCL_DRV;
    else
        val |= CHIP_I2C_SCL_DRV;
    chip_write32(d, CHIP_I2C_PINS, val);
}

static int get_sda(lsi_dev_t *d)
{
    return !!(chip_read32(d, CHIP_I2C_PINS) & CHIP_I2C_SDA_RD);
}

static int wait_scl(lsi_dev_t *d)
{
    for (int i = 0; i < 100; i++)
    {
        if (chip_read32(d, CHIP_I2C_PINS) & CHIP_I2C_SCL_RD)
            return 0;
        i2c_delay(d);
    }
    fprintf(stderr, "I2C: SCL timeout!\n");
    return -1;
}

static void i2c_stop(lsi_dev_t *d)
{
    i2c_delay(d);
    set_sda(d, 0);
    i2c_delay(d);
    set_scl(d, 1);
    i2c_delay(d);
    set_sda(d, 1);
    i2c_delay(d);
}

static void i2c_start(lsi_dev_t *d)
{
    i2c_delay(d);
    set_sda(d, 1);
    i2c_delay(d);
    set_scl(d, 1);
    i2c_delay(d);
    wait_scl(d);
    set_sda(d, 0);
    i2c_delay(d);
    set_scl(d, 0);
    i2c_delay(d);
}

static void i2c_sendbit(lsi_dev_t *d, int bit)
{
    set_sda(d, bit);
    i2c_delay(d);
    set_scl(d, 1);
    wait_scl(d);
    i2c_delay(d);
    set_scl(d, 0);
    i2c_delay(d);
}

static int i2c_getbit(lsi_dev_t *d)
{
    set_sda(d, 1);
    i2c_delay(d);
    set_scl(d, 1);
    wait_scl(d);
    i2c_delay(d);
    int val = get_sda(d);
    set_scl(d, 0);
    i2c_delay(d);
    return val;
}

static void i2c_sendbyte(lsi_dev_t *d, uint8_t byte)
{
    for (int i = 0x80; i ; i >>= 1)
        i2c_sendbit(d, byte & i);
}

static uint8_t i2c_getbyte(lsi_dev_t *d)
{
    uint8_t val = 0;
    for (int i = 0x80; i ; i >>= 1)
        if (i2c_getbit(d))
            val |= i;
    return val;
}

static int lsi_i2c_reset(lsi_dev_t *d)
{
    chip_write32(d, CHIP_I2C_RESET, 1);
    for (int i = 0; i < 10000; i++) {
        if (!(chip_read32(d, CHIP_I2C_RESET) & 1))
            return 0;
        i2c_delay(d);
    }
    // Reading back all-ones usually means the I2C block is not at this
    // address, i.e. the wrong register layout for this chip.
    fprintf(stderr, "I2C controller reset timed out (read 0x%08x)\n",
            chip_read32(d, CHIP_I2C_RESET));
    return -1;
}

static int lsi_i2c_init(lsi_dev_t *d)
{
    uint32_t val;

    val = dcr_read32(d, d->dcr_sbr_config);
    if (val & DCR_SBR_CONFIG_ADDR54) {
        d->sbr_addr = 0x54;
    } else {
        d->sbr_addr = 0x50;
    }
    printf("Using I2C address 0x%02x\n", d->sbr_addr);
    // MegaRec always uses 16-bit addressing on SAS3, without looking at the
    // config bit.
    if (d->gen == LSI_GEN_SAS3 || (val & DCR_SBR_CONFIG_16BIT)) {
        d->eep_type = EEPROM_TYPE_16BIT;
    } else {
        d->eep_type = EEPROM_TYPE_8BIT;
    }
    printf("Using EEPROM type %d\n", d->eep_type);

    if (lsi_i2c_reset(d) < 0)
        return -1;

    val = dcr_read32(d, d->dcr_i2c_select);
    val |= DCR_I2C_SELECT_ENABLE;
    dcr_write32(d, d->dcr_i2c_select, val);

    // Make sure things are reset
    for (int i = 0; i < 9; i++)
        i2c_sendbit(d, 1);
    i2c_stop(d);
    i2c_start(d);
    i2c_stop(d);

    return 0;
}

static int lsi_i2c_close(lsi_dev_t *d)
{
    uint32_t val;

    lsi_i2c_reset(d);

    val = dcr_read32(d, d->dcr_i2c_select);
    val &= ~DCR_I2C_SELECT_ENABLE;
    dcr_write32(d, d->dcr_i2c_select, val);

    return 0;
}

static int lsi_i2c_read_sbr(lsi_dev_t *d, int offset, int len, uint8_t *buf)
{
    i2c_start(d);
    i2c_sendbyte(d, (d->sbr_addr << 1) | 0);
    if (i2c_getbit(d)) {
        fprintf(stderr, "SBR read failed: EEPROM did not ACK address W\n");
        return -1;
    }

    if (d->eep_type == EEPROM_TYPE_16BIT) {
        i2c_sendbyte(d, offset >> 8);
        if (i2c_getbit(d)) {
            fprintf(stderr, "SBR read failed: EEPROM did not ACK offset1\n");
            return -1;
        }
    }

    i2c_sendbyte(d, offset & 0xff);
    if (i2c_getbit(d)) {
        fprintf(stderr, "SBR read failed: EEPROM did not ACK offset0\n");
        return -1;
    }

    i2c_start(d);
    i2c_sendbyte(d, (d->sbr_addr << 1) | 1);
    if (i2c_getbit(d)) {
        fprintf(stderr, "SBR read failed: EEPROM did not ACK address R\n");
        return -1;
    }

    for (int i = 0; i < len; i++)
    {
        buf[i] = i2c_getbyte(d);
        i2c_sendbit(d, i == (len - 1));
    }

    i2c_stop(d);

    return 0;
}

static int lsi_i2c_write_sbr(lsi_dev_t *d, int offset, int len, uint8_t *buf)
{
    for (int i = offset; i < (len + offset); i++)
    {
        i2c_start(d);
        i2c_sendbyte(d, (d->sbr_addr << 1) | 0);
        if (i2c_getbit(d)) {
            fprintf(stderr, "SBR write failed: EEPROM did not ACK address W\n");
            return -1;
        }

        if (d->eep_type == EEPROM_TYPE_16BIT) {
            i2c_sendbyte(d, i >> 8);
            if (i2c_getbit(d)) {
                fprintf(stderr, "SBR write failed: EEPROM did not ACK offset1\n");
                return -1;
            }
        }

        i2c_sendbyte(d, i & 0xff);
        if (i2c_getbit(d)) {
            fprintf(stderr, "SBR write failed: EEPROM did not ACK offset0\n");
            return -1;
        }

        i2c_sendbyte(d, buf[i]);
        if (i2c_getbit(d)) {
            fprintf(stderr, "SBR write failed: EEPROM did not ACK data\n");
            return -1;
        }
        i2c_stop(d);

        usleep(5000);
    }


    return 0;
}

static void print_ioc_state(lsi_dev_t *d)
{
    uint32_t doorbell = read32(d, MPI2_DOORBELL);

    printf("IOC is ");
    if (!(doorbell & MPI2_DOORBELL_STATE_MASK)) {
        printf("RESET ");
    }
    if (doorbell & MPI2_DOORBELL_READY) {
        printf("READY ");
    }
    if (doorbell & MPI2_DOORBELL_OPERATIONAL) {
        printf("OPERATIONAL ");
    }
    if (doorbell & MPI2_DOORBELL_FAULT) {
        printf("FAULT ");
    }
    printf("\n");
}

static int do_info(lsi_dev_t *d)
{
    printf("Registers:\n");
    printf(" DOORBELL:       0x%08x\n", read32(d, MPI2_DOORBELL));
    printf(" DIAG:           0x%08x\n", read32(d, d->r_diag));
    printf(" DCR_I2C_SELECT: 0x%08x (DCR 0x%x)\n",
           dcr_read32(d, d->dcr_i2c_select), d->dcr_i2c_select);
    printf(" DCR_SBR_SELECT: 0x%08x (DCR 0x%x)\n",
           dcr_read32(d, d->dcr_sbr_config), d->dcr_sbr_config);
    printf(" CHIP_I2C_PINS:  0x%08x\n", chip_read32(d, CHIP_I2C_PINS));

    print_ioc_state(d);

    return 0;
}

static int parse_sbr_size(const char *arg, int *size)
{
    if (!arg) {
        *size = SBR_SIZE_DEFAULT;
        return 0;
    }
    char *end;
    long v = strtol(arg, &end, 0);
    if (*end || (v != 256 && v != 512)) {
        fprintf(stderr, "SBR size must be 256 or 512\n");
        return -1;
    }
    *size = v;
    return 0;
}

static int check_sbr_size(lsi_dev_t *d, int size)
{
    if (size > 256 && d->eep_type != EEPROM_TYPE_16BIT) {
        fprintf(stderr, "EEPROM uses 8-bit addressing; only 256 bytes are "
                "reachable\n");
        return -1;
    }
    return 0;
}

static int do_readsbr(lsi_dev_t *d, const char *filename, const char *size_arg)
{
    uint8_t sbr[SBR_SIZE_MAX];
    int size, ret;

    if (parse_sbr_size(size_arg, &size) < 0)
        return -1;

    ret = lsi_i2c_init(d);
    if (ret < 0)
        return ret;

    ret = check_sbr_size(d, size);
    if (ret < 0)
        goto out;

    printf("Reading SBR (%d bytes)...\n", size);
    ret = lsi_i2c_read_sbr(d, 0, size, sbr);
    if (ret < 0)
        goto out;

    int fd = open(filename, O_CREAT|O_WRONLY|O_TRUNC, 0666);
    if (fd < 0) {
        perror("open");
        ret = -1;
        goto out;
    }
    if (write(fd, sbr, size) != size) {
        perror("write");
        close(fd);
        ret = -1;
        goto out;
    }
    close(fd);
    printf("SBR saved to %s\n", filename);
    ret = 0;

out:
    lsi_i2c_close(d);
    return ret;
}

static int do_writesbr(lsi_dev_t *d, const char *filename)
{
    uint8_t sbr[SBR_SIZE_MAX + 1];
    uint8_t verify[SBR_SIZE_MAX];
    int ret;

    int fd = open(filename, O_RDONLY);
    if (fd < 0) {
        perror("open");
        return -1;
    }
    ssize_t size = read(fd, sbr, sizeof(sbr));
    close(fd);
    if (size != 256 && size != 512) {
        fprintf(stderr, "%s: SBR file must be exactly 256 or 512 bytes\n",
                filename);
        return -1;
    }

    ret = lsi_i2c_init(d);
    if (ret < 0)
        return ret;

    ret = check_sbr_size(d, size);
    if (ret < 0)
        goto out;

    printf("Writing SBR (%zd bytes)...\n", size);
    ret = lsi_i2c_write_sbr(d, 0, size, sbr);
    if (ret < 0)
        goto out;

    printf("Verifying...\n");
    ret = lsi_i2c_read_sbr(d, 0, size, verify);
    if (ret < 0)
        goto out;
    if (memcmp(sbr, verify, size)) {
        for (int i = 0; i < size; i++) {
            if (sbr[i] != verify[i]) {
                fprintf(stderr, "Verify failed at offset 0x%x: wrote %02x, "
                        "read %02x\n", i, sbr[i], verify[i]);
                break;
            }
        }
        ret = -1;
        goto out;
    }
    printf("SBR written from %s\n", filename);
    ret = 0;

out:
    lsi_i2c_close(d);
    return ret;
}

static int do_reset(lsi_dev_t *d)
{
    int ret;
    uint32_t val;

    ret = lsi_unbind_driver(d);
    if (ret < 0)
        return ret;

    printf("Resetting adapter...\n");
    val = read32(d, d->r_diag);
    val &= ~MPI2_DIAG_BOOTDEVICE_MASK;
    val &= ~MPI2_DIAG_FORCE_HCB;
    val &= ~MPI2_DIAG_HCB_MODE;
    write32(d, d->r_diag, val);

    usleep(100000);

    val = read32(d, d->r_diag);
    val |= MPI2_DIAG_RESET_ADAPTER;
    write32(d, d->r_diag, val);

    usleep(100000);
    print_ioc_state(d);

    for (int i = 0; i < 200; i++) {
        if (read32(d, MPI2_DOORBELL) & MPI2_DOORBELL_READY)
            break;
        usleep(10000);
    }

    print_ioc_state(d);

    if (!(read32(d, MPI2_DOORBELL) & MPI2_DOORBELL_READY)) {
        printf("IOC failed to become ready\n");
        return -1;
    }

    return 0;
}

static int do_halt(lsi_dev_t *d)
{
    int ret;
    uint32_t val;

    ret = lsi_unbind_driver(d);
    if (ret < 0)
        return ret;

    printf("Resetting adapter in HCB mode...\n");
    val = read32(d, d->r_diag);
    val |= MPI2_DIAG_FORCE_HCB;
    write32(d, d->r_diag, val);
    val |= MPI2_DIAG_RESET_ADAPTER;
    write32(d, d->r_diag, val);

    usleep(1000000);

    lsi_reopen(d);

    val = read32(d, d->r_diag);
    val &= ~MPI2_DIAG_FORCE_HCB;
    write32(d, d->r_diag, val);

    print_ioc_state(d);

    if (read32(d, MPI2_DOORBELL) & MPI2_DOORBELL_STATE_MASK) {
        printf("IOC failed to stay in reset\n");
        return -1;
    }

    return 0;
}

static int do_hostboot(lsi_dev_t *d, const char *filename)
{
    int ret;
    uint32_t val;

    ret = do_halt(d);
    if (ret < 0)
        return ret;

    val = read32(d, d->r_diag);
    val |= MPI2_DIAG_CLR_FLASH_BAD_SIG;
    val &= ~MPI2_DIAG_BOOTDEVICE_MASK;
    val &= ~MPI2_DIAG_FORCE_HCB;
    val &= ~MPI2_DIAG_RESET_HISTORY;
    write32(d, d->r_diag, val);

    ret = lsi_setup_hcdw(d);
    if (ret < 0) {
        return ret;
    }

    printf("Loading firmware...\n");
    memset(d->hcdw, 0x42, HCDW_SIZE);
    int fd = open(filename, O_RDONLY);
    if (fd < 0) {
        perror("open firmware");
        return fd;
    }
    ssize_t length = read(fd, d->hcdw, HCDW_SIZE);
    if (length < 0) {
        perror("read firmware");
        return length;
    }
    memmove(d->hcdw + HCDW_SIZE - length, d->hcdw, length);
    printf("Loaded %ld bytes\n", length);

    val = read32(d, d->r_diag);
    val |= MPI2_DIAG_BOOTDEVICE_HCDW;
    write32(d, d->r_diag, val);

    printf("Booting IOC...\n");

    val &= ~MPI2_DIAG_HOLD_IOC_RESET;
    val &= ~MPI2_DIAG_FORCE_HCB;
    write32(d, d->r_diag, val);

    for (int i = 0; i < 200; i++) {
        if (read32(d, MPI2_DOORBELL) & MPI2_DOORBELL_READY)
            break;
        usleep(10000);
    }

    print_ioc_state(d);

    if (!(read32(d, MPI2_DOORBELL) & MPI2_DOORBELL_READY)) {
        printf("IOC failed to become ready\n");
        return -1;
    }

    usleep(500000);

    printf("IOC Host Boot successful.\n");

    lsi_disable_hcdw(d);

    return 0;
}

/*
 * Flash access, following MegaRec's -cleanflash path for SAS2208/2308/SAS3.
 *
 * The flash part is a parallel CFI NOR chip on a 16-bit bus at chip address
 * FLASH_CHIP_BASE. The host reaches it through a window: the second memory
 * BAR (BAR3 on SAS2008/SAS3008) maps a chunk of chip address space whose
 * base is set in MMIO 0x1030/0x1034 and enabled by MMIO 0x1038 bit 0.
 * MegaRec also writes two flash controller registers before touching it.
 */

#define MMIO_FLASH_WIN_LOW      0x1030
#define MMIO_FLASH_WIN_HIGH     0x1034
#define MMIO_FLASH_WIN_ENABLE   0x1038

#define FLASH_CHIP_BASE         0xFE000000
#define FLASH_MAX_SIZE          (0x100000000ULL - FLASH_CHIP_BASE)

// Flash controller setup MegaRec does before flash access
#define CHIP_FLASH_CFG_2208     0xC20C2200
#define CHIP_FLASH_CTL_2208     0xC20C2060
#define CHIP_FLASH_CFG_2208_VAL 0x3371011F
#define CHIP_FLASH_CFG_2008     0xC20C3010
#define CHIP_FLASH_CTL_2008     0xC20C3060
#define CHIP_FLASH_CFG_2008_SET 0x33710016

#define CFI_CMDSET_INTEL_EXT    0x0001
#define CFI_CMDSET_AMD_STD      0x0002
#define CFI_CMDSET_INTEL_STD    0x0003

typedef struct {
    uint8_t q[0x60];            // CFI query bytes, one per word address
    uint16_t cmdset;
    uint32_t size;
    int nregions;
    struct {
        uint32_t blocks;
        uint32_t block_size;
    } region[8];
} cfi_info_t;

#ifdef LSIREC_SIM
static uint32_t sim_win_read32(uint32_t offset);
static void sim_win_write16(uint32_t offset, uint16_t data);
#endif

static uint32_t win_read32(lsi_dev_t *d, uint32_t offset)
{
#ifdef LSIREC_SIM
    return sim_win_read32(offset);
#endif
    return *(volatile uint32_t *)((uint8_t *)d->win + offset);
}

static void win_write16(lsi_dev_t *d, uint32_t offset, uint16_t data)
{
#ifdef LSIREC_SIM
    sim_win_write16(offset, data);
    return;
#endif
    *(volatile uint16_t *)((uint8_t *)d->win + offset) = data;
}

static int flash_set_page(lsi_dev_t *d, uint32_t addr, uint32_t *offset)
{
    uint32_t base = FLASH_CHIP_BASE + (addr / d->win_size) * d->win_size;

    *offset = addr % d->win_size;
    if (d->win_valid && d->win_base == base)
        return 0;

    for (int i = 0; i < 100; i++) {
        write32(d, MMIO_FLASH_WIN_HIGH, d->chip_addr_high);
        write32(d, MMIO_FLASH_WIN_LOW, base);
        if (read32(d, MMIO_FLASH_WIN_LOW) == base) {
            d->win_base = base;
            d->win_valid = 1;
            return 0;
        }
        usleep(1000);
    }
    fprintf(stderr, "Flash window base did not stick (wanted 0x%08x, "
            "read 0x%08x)\n", base, read32(d, MMIO_FLASH_WIN_LOW));
    d->win_valid = 0;
    return -1;
}

// addr is a byte address within the flash chip; the bus is 16 bits wide
static void flash_w16(lsi_dev_t *d, uint32_t addr, uint16_t data)
{
    uint32_t off;
    if (flash_set_page(d, addr, &off) < 0)
        return;
    win_write16(d, off & ~1, data);
}

static uint16_t flash_r16(lsi_dev_t *d, uint32_t addr)
{
    uint32_t off;
    if (flash_set_page(d, addr, &off) < 0)
        return 0xffff;
    // MegaRec reads through the window with aligned 32-bit accesses
    uint32_t val = win_read32(d, off & ~3);
    return (val >> ((off & 2) * 8)) & 0xffff;
}

static void flash_cmd(lsi_dev_t *d, uint32_t word_addr, uint16_t cmd)
{
    flash_w16(d, word_addr * 2, cmd);
}

static void flash_read_mode(lsi_dev_t *d, const cfi_info_t *cfi)
{
    if (cfi && cfi->cmdset == CFI_CMDSET_AMD_STD)
        flash_cmd(d, 0, 0xF0);
    else
        flash_cmd(d, 0, 0xFF);
}

static int find_mem_bar_after(const char *pci_id, int after, uint64_t *size)
{
    char path[128];
    unsigned long long start, end, flags;
    int index = 0;

    snprintf(path, sizeof(path), SYSFS_PCI_DEVICES "/%s/resource", pci_id);
    FILE *f = fopen(path, "r");
    if (!f) {
        perror(path);
        return -1;
    }
    while (index < 6 &&
           fscanf(f, "%llx %llx %llx", &start, &end, &flags) == 3) {
        if (index > after && (flags & IORESOURCE_MEM) && end > start) {
            fclose(f);
            *size = end - start + 1;
            return index;
        }
        index++;
    }
    fclose(f);
    return -1;
}

static int flash_controller_setup(lsi_dev_t *d)
{
    uint32_t val;

    if (d->flash_ctl_2208) {
        val = chip_read32(d, CHIP_FLASH_CFG_2208);
        if (val == 0xffffffff)
            goto bad;
        chip_write32(d, CHIP_FLASH_CFG_2208, CHIP_FLASH_CFG_2208_VAL);
        usleep(5000);
        chip_read32(d, CHIP_FLASH_CFG_2208);
        usleep(5000);
        chip_read32(d, CHIP_FLASH_CTL_2208);
        chip_write32(d, CHIP_FLASH_CTL_2208, 2);
        usleep(5000);
        chip_read32(d, CHIP_FLASH_CTL_2208);
    } else {
        val = chip_read32(d, CHIP_FLASH_CFG_2008);
        if (val == 0xffffffff)
            goto bad;
        chip_write32(d, CHIP_FLASH_CFG_2008, val | CHIP_FLASH_CFG_2008_SET);
        usleep(5000);
        chip_read32(d, CHIP_FLASH_CFG_2008);
        usleep(5000);
        chip_read32(d, CHIP_FLASH_CTL_2008);
        chip_write32(d, CHIP_FLASH_CTL_2008, 2);
        usleep(5000);
    }
    return 0;

bad:
    fprintf(stderr, "Flash controller registers read all-ones; wrong "
            "register layout, or the chip needs a power cycle\n");
    return -1;
}

static int cfi_query(lsi_dev_t *d, cfi_info_t *cfi)
{
    memset(cfi, 0, sizeof(*cfi));

    for (int attempt = 0; attempt < 2; attempt++) {
        flash_cmd(d, 0, 0xFF);
        flash_cmd(d, 0, 0xFF);
        flash_cmd(d, 0, 0xF0);
        flash_cmd(d, 0, 0xF0);
        flash_cmd(d, 0x55, 0x98);

        for (int i = 0; i < (int)sizeof(cfi->q); i++)
            cfi->q[i] = flash_r16(d, i * 2) & 0xff;

        if (cfi->q[0x10] == 'Q' && cfi->q[0x11] == 'R' && cfi->q[0x12] == 'Y')
            break;
        if (attempt == 1) {
            flash_cmd(d, 0, 0xF0);
            flash_cmd(d, 0, 0xFF);
            fprintf(stderr, "CFI query failed (read %02x %02x %02x), flash "
                    "not accessible\n", cfi->q[0x10], cfi->q[0x11],
                    cfi->q[0x12]);
            return -1;
        }
    }

    cfi->cmdset = cfi->q[0x13] | (cfi->q[0x14] << 8);
    flash_read_mode(d, cfi);

    if (cfi->q[0x27] < 16 || cfi->q[0x27] > 25) {
        fprintf(stderr, "CFI: implausible flash size 2^%d\n", cfi->q[0x27]);
        return -1;
    }
    cfi->size = 1u << cfi->q[0x27];
    cfi->nregions = cfi->q[0x2C];
    if (cfi->nregions < 1 || cfi->nregions > 8) {
        fprintf(stderr, "CFI: bad erase region count %d\n", cfi->nregions);
        return -1;
    }

    uint32_t total = 0;
    for (int i = 0; i < cfi->nregions; i++) {
        uint8_t *r = &cfi->q[0x2D + 4 * i];
        cfi->region[i].blocks = (r[0] | (r[1] << 8)) + 1;
        uint32_t sz = (r[2] | (r[3] << 8)) * 256;
        cfi->region[i].block_size = sz ? sz : 128;
        total += cfi->region[i].blocks * cfi->region[i].block_size;
    }
    if (total != cfi->size) {
        fprintf(stderr, "CFI: erase regions cover 0x%x bytes, device size "
                "is 0x%x\n", total, cfi->size);
        return -1;
    }

    switch (cfi->cmdset) {
    case CFI_CMDSET_INTEL_EXT:
    case CFI_CMDSET_INTEL_STD:
    case CFI_CMDSET_AMD_STD:
        break;
    default:
        fprintf(stderr, "CFI: unsupported command set 0x%04x\n", cfi->cmdset);
        return -1;
    }

    printf("Flash: %u KiB, CFI command set 0x%04x (%s), %d erase region%s\n",
           cfi->size / 1024, cfi->cmdset,
           cfi->cmdset == CFI_CMDSET_AMD_STD ? "AMD" : "Intel",
           cfi->nregions, cfi->nregions == 1 ? "" : "s");
    for (int i = 0; i < cfi->nregions; i++)
        printf("  %u x %u KiB\n", cfi->region[i].blocks,
               cfi->region[i].block_size / 1024);

    return 0;
}

static int flash_open(lsi_dev_t *d, cfi_info_t *cfi)
{
    char path[128];
    uint64_t size;
    int idx;

    idx = find_mem_bar_after(d->pci_id, d->bar_index, &size);
    if (idx < 0) {
        fprintf(stderr, "No second memory BAR for the flash window. "
                "(MegaRec can fall back to the expansion ROM BAR; lsirec "
                "does not.)\n");
        return -1;
    }
    if (size > FLASH_MAX_SIZE)
        size = FLASH_MAX_SIZE;
    if (size < 0x1000) {
        fprintf(stderr, "Flash window BAR%d is too small (0x%llx)\n", idx,
                (unsigned long long)size);
        return -1;
    }

    snprintf(path, sizeof(path), SYSFS_PCI_DEVICES "/%s/resource%d",
             d->pci_id, idx);
    int fd = open(path, O_RDWR);
    if (fd < 0) {
        perror("open flash window bar");
        return -1;
    }
    d->win = mmap(NULL, size, PROT_READ|PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (d->win == MAP_FAILED) {
        perror("mmap flash window bar");
        d->win = NULL;
        return -1;
    }
    d->win_size = size;
    d->win_valid = 0;
    printf("Flash window: BAR%d, %llu KiB\n", idx,
           (unsigned long long)size / 1024);

    write32(d, MMIO_FLASH_WIN_ENABLE,
            read32(d, MMIO_FLASH_WIN_ENABLE) | 1);
    if (!(read32(d, MMIO_FLASH_WIN_ENABLE) & 1)) {
        fprintf(stderr, "Could not enable the flash window\n");
        return -1;
    }

    if (flash_controller_setup(d) < 0)
        return -1;

    return cfi_query(d, cfi);
}

static void flash_close(lsi_dev_t *d)
{
    if (d->win) {
        munmap(d->win, d->win_size);
        d->win = NULL;
    }
}

static int intel_wait(lsi_dev_t *d, uint32_t addr, int timeout_ms,
                      const char *what)
{
    uint16_t st = 0;
    for (int i = 0; i < timeout_ms * 10; i++) {
        st = flash_r16(d, addr);
        if (st & 0x80)
            break;
        usleep(100);
    }
    flash_w16(d, addr, 0x50);
    flash_w16(d, addr, 0xFF);
    if (!(st & 0x80)) {
        fprintf(stderr, "%s at 0x%x: timeout\n", what, addr);
        return -1;
    }
    if (st & 0x3a) {
        fprintf(stderr, "%s at 0x%x: status 0x%02x%s\n", what, addr,
                st & 0xff, (st & 0x02) ? " (block locked)" :
                (st & 0x08) ? " (VPP low)" : "");
        return -1;
    }
    return 0;
}

static int amd_wait(lsi_dev_t *d, uint32_t addr, uint16_t want,
                    int timeout_ms, const char *what)
{
    for (int i = 0; i < timeout_ms * 10; i++) {
        uint16_t v = flash_r16(d, addr);
        if (v == want)
            return 0;
        if ((v & 0x20) && flash_r16(d, addr) != want &&
            flash_r16(d, addr) != want) {
            // DQ5 set and still not done: the operation failed
            break;
        }
        usleep(100);
    }
    flash_cmd(d, 0, 0xF0);
    fprintf(stderr, "%s at 0x%x: failed or timed out\n", what, addr);
    return -1;
}

static void amd_unlock(lsi_dev_t *d)
{
    flash_cmd(d, 0x555, 0xAA);
    flash_cmd(d, 0x2AA, 0x55);
}

static int flash_erase_block(lsi_dev_t *d, const cfi_info_t *cfi,
                             uint32_t addr)
{
    if (cfi->cmdset == CFI_CMDSET_AMD_STD) {
        amd_unlock(d);
        flash_cmd(d, 0x555, 0x80);
        amd_unlock(d);
        flash_w16(d, addr, 0x30);
        return amd_wait(d, addr, 0xFFFF, 10000, "Erase");
    }

    flash_w16(d, addr, 0x50);
    flash_w16(d, addr, 0x60);      // block unlock
    flash_w16(d, addr, 0xD0);
    flash_w16(d, addr, 0x20);      // block erase
    flash_w16(d, addr, 0xD0);
    return intel_wait(d, addr, 10000, "Erase");
}

static int flash_program_word(lsi_dev_t *d, const cfi_info_t *cfi,
                              uint32_t addr, uint16_t data)
{
    if (cfi->cmdset == CFI_CMDSET_AMD_STD) {
        amd_unlock(d);
        flash_cmd(d, 0x555, 0xA0);
        flash_w16(d, addr, data);
        return amd_wait(d, addr, data, 100, "Program");
    }

    flash_w16(d, addr, 0x40);
    flash_w16(d, addr, data);
    return intel_wait(d, addr, 100, "Program");
}

static int flash_erase_all(lsi_dev_t *d, const cfi_info_t *cfi)
{
    uint32_t addr = 0;

    printf("Erasing %u KiB...\n", cfi->size / 1024);
    for (int r = 0; r < cfi->nregions; r++) {
        for (uint32_t b = 0; b < cfi->region[r].blocks; b++) {
            if (flash_erase_block(d, cfi, addr) < 0)
                return -1;
            addr += cfi->region[r].block_size;
            printf("\r  %3u%%", (unsigned)((uint64_t)addr * 100 / cfi->size));
            fflush(stdout);
        }
    }
    printf("\n");
    flash_read_mode(d, cfi);

    printf("Blank check...\n");
    for (addr = 0; addr < cfi->size; addr += 2) {
        uint16_t v = flash_r16(d, addr);
        if (v != 0xffff) {
            fprintf(stderr, "Blank check failed at 0x%x: 0x%04x\n", addr, v);
            return -1;
        }
    }
    return 0;
}

static int flash_read_all(lsi_dev_t *d, const cfi_info_t *cfi, uint8_t *buf)
{
    flash_read_mode(d, cfi);
    for (uint32_t addr = 0; addr < cfi->size; addr += 2) {
        uint16_t v = flash_r16(d, addr);
        buf[addr] = v & 0xff;
        buf[addr + 1] = v >> 8;
    }
    return 0;
}

static int flash_prepare(lsi_dev_t *d, cfi_info_t *cfi)
{
    const char *nohalt = getenv("LSIREC_FLASH_NOHALT");

    if (nohalt && *nohalt && strcmp(nohalt, "0")) {
        printf("LSIREC_FLASH_NOHALT set: not halting the IOC\n");
        if (lsi_unbind_driver(d) < 0)
            return -1;
    } else {
        // Keep the IOC firmware away from the flash while we use it
        if (do_halt(d) < 0)
            return -1;
    }
    return flash_open(d, cfi);
}

static int do_readflash(lsi_dev_t *d, const char *filename)
{
    cfi_info_t cfi;
    int ret = -1;
    uint8_t *buf = NULL;

    if (flash_prepare(d, &cfi) < 0)
        goto out;

    buf = malloc(cfi.size);
    if (!buf) {
        perror("malloc");
        goto out;
    }
    printf("Reading flash...\n");
    flash_read_all(d, &cfi, buf);

    int fd = open(filename, O_CREAT|O_WRONLY|O_TRUNC, 0666);
    if (fd < 0) {
        perror("open");
        goto out;
    }
    if (write(fd, buf, cfi.size) != (ssize_t)cfi.size) {
        perror("write");
        close(fd);
        goto out;
    }
    close(fd);
    printf("Flash saved to %s\n", filename);
    ret = 0;

out:
    free(buf);
    flash_close(d);
    return ret;
}

static int do_cleanflash(lsi_dev_t *d)
{
    cfi_info_t cfi;
    int ret = -1;

    if (flash_prepare(d, &cfi) < 0)
        goto out;
    if (flash_erase_all(d, &cfi) < 0)
        goto out;
    printf("Flash erased. The IOC is halted; use hostboot or reset.\n");
    ret = 0;

out:
    flash_close(d);
    return ret;
}

static int do_writeflash(lsi_dev_t *d, const char *filename)
{
    cfi_info_t cfi;
    int ret = -1;
    uint8_t *img = NULL, *verify = NULL;
    struct stat st;

    int fd = open(filename, O_RDONLY);
    if (fd < 0) {
        perror("open");
        return -1;
    }
    if (fstat(fd, &st) < 0) {
        perror("fstat");
        close(fd);
        return -1;
    }

    if (flash_prepare(d, &cfi) < 0)
        goto out_fd;

    if ((uint64_t)st.st_size != cfi.size) {
        fprintf(stderr, "%s is %lld bytes, the flash is %u bytes. writeflash "
                "takes a full raw image, e.g. from readflash.\n", filename,
                (long long)st.st_size, cfi.size);
        goto out_fd;
    }

    img = malloc(cfi.size);
    verify = malloc(cfi.size);
    if (!img || !verify) {
        perror("malloc");
        goto out_fd;
    }
    if (read(fd, img, cfi.size) != (ssize_t)cfi.size) {
        perror("read");
        goto out_fd;
    }

    // Only touch the erase blocks that differ, so the areas the
    // firmware keeps for itself (logs, configuration) stay as they are
    // whenever the image carries them unchanged.
    printf("Reading the current contents...\n");
    flash_read_all(d, &cfi, verify);

    uint32_t nblocks = 0, ndiff = 0, addr = 0;
    for (int r = 0; r < cfi.nregions; r++) {
        for (uint32_t b = 0; b < cfi.region[r].blocks; b++) {
            uint32_t bs = cfi.region[r].block_size;
            nblocks++;
            if (memcmp(img + addr, verify + addr, bs)) {
                printf("  block 0x%07x-0x%07x differs\n", addr, addr + bs - 1);
                ndiff++;
            }
            addr += bs;
        }
    }
    printf("%u of %u blocks differ\n", ndiff, nblocks);

    const char *dry = getenv("LSIREC_FLASH_DRYRUN");
    if (dry && *dry && strcmp(dry, "0")) {
        printf("LSIREC_FLASH_DRYRUN set: nothing written. The IOC is "
               "halted; use reset.\n");
        ret = 0;
        goto out_fd;
    }

    addr = 0;
    uint32_t done = 0;
    for (int r = 0; r < cfi.nregions; r++) {
        for (uint32_t b = 0; b < cfi.region[r].blocks; b++) {
            uint32_t bs = cfi.region[r].block_size;
            if (memcmp(img + addr, verify + addr, bs)) {
                printf("\r  block 0x%07x: erase", addr);
                fflush(stdout);
                if (flash_erase_block(d, &cfi, addr) < 0)
                    goto out_fd;
                flash_read_mode(d, &cfi);
                for (uint32_t a = addr; a < addr + bs; a += 2) {
                    uint16_t v = flash_r16(d, a);
                    if (v != 0xffff) {
                        fprintf(stderr, "\nBlank check failed at 0x%x: "
                                "0x%04x\n", a, v);
                        goto out_fd;
                    }
                }
                printf(", program");
                fflush(stdout);
                for (uint32_t a = addr; a < addr + bs; a += 2) {
                    uint16_t w = img[a] | (img[a + 1] << 8);
                    if (w != 0xffff && flash_program_word(d, &cfi, a, w) < 0)
                        goto out_fd;
                }
                done++;
                printf(" (%u/%u)", done, ndiff);
                fflush(stdout);
            }
            addr += bs;
        }
    }
    printf("\n");

    printf("Verifying...\n");
    flash_read_all(d, &cfi, verify);
    for (uint32_t i = 0; i < cfi.size; i++) {
        if (img[i] != verify[i]) {
            fprintf(stderr, "Verify failed at 0x%x: wrote %02x, read %02x\n",
                    i, img[i], verify[i]);
            goto out_fd;
        }
    }
    printf("Flash written from %s. The IOC is halted; use reset.\n",
           filename);
    ret = 0;

out_fd:
    close(fd);
    free(img);
    free(verify);
    flash_close(d);
    return ret;
}


/*
 * Manufacturing pages through the running firmware.
 *
 * sas2flash/sas3flash set the SAS address (-sasadd) and the board tracer
 * number (-tracer) by rewriting Manufacturing pages 5 and 0 with MPI CONFIG
 * requests. Linux lets root send the same requests through the mpt3sas
 * control device (/dev/mpt3ctl, /dev/mpt2ctl for SAS2), so these operations
 * leave the IOC running and do not touch the registers or the flash window.
 */

#ifndef MPT_CTL_DIR
#define MPT_CTL_DIR             "/dev"
#endif

struct mpt_ioctl_header {
    uint32_t ioc_number;
    uint32_t port_number;
    uint32_t max_data_size;
};

/* struct mpt3_ioctl_command from drivers/scsi/mpt3sas/mpt3sas_ctl.h */
struct mpt_ioctl_command {
    struct mpt_ioctl_header hdr;
    uint32_t timeout;
    void *reply_frame_buf_ptr;
    void *data_in_buf_ptr;
    void *data_out_buf_ptr;
    void *sense_data_ptr;
    uint32_t max_reply_bytes;
    uint32_t data_in_size;
    uint32_t data_out_size;
    uint32_t max_sense_bytes;
    uint32_t data_sge_offset;
    uint8_t mf[1];
};

#define MPT_IOCTL_COMMAND       _IOWR('L', 20, struct mpt_ioctl_command)

#define MPI2_FUNCTION_CONFIG                0x04
#define MPI2_CONFIG_ACTION_PAGE_HEADER      0x00
#define MPI2_CONFIG_ACTION_PAGE_READ_CURRENT 0x01
#define MPI2_CONFIG_ACTION_PAGE_WRITE_CURRENT 0x02
#define MPI2_CONFIG_ACTION_PAGE_WRITE_NVRAM 0x04
#define MPI2_CONFIG_ACTION_PAGE_READ_NVRAM  0x06
#define MPI2_CONFIG_PAGETYPE_MANUFACTURING  0x09
#define MPI2_CONFIG_PAGETYPE_MASK           0x0F
#define MPI2_CONFIG_PAGEATTR_MASK           0xF0

#define MPI2_CONFIG_REQ_SIZE    0x1C    // up to the page buffer SGE
#define MPI2_REPLY_IOCSTATUS    0x0E
#define MPI2_REPLY_LOGINFO      0x10
#define MPI2_REPLY_HEADER       0x14
#define MPI2_IOCSTATUS_MASK     0x7FFF

#define MFG_PAGE_MAX            1024

typedef struct {
    int fd;
    uint32_t ioc;
    int sas3;           // MPI 2.5 (IEEE SGL, no transaction context element)
} mpt_ctl_t;

#ifdef LSIREC_SIM
static int sim_mpt_ioctl(int fd, unsigned long req, void *arg);
#define mpt_ioctl sim_mpt_ioctl
#else
#define mpt_ioctl ioctl
#endif

// mpt3sas sets the SCSI host's unique_id to its IOC number, which is what
// the control device wants in ioc_number.
static int mpt_find_ioc(const char *pci_id, uint32_t *ioc)
{
    char path[600];
    snprintf(path, sizeof(path), SYSFS_PCI_DEVICES "/%s", pci_id);
    DIR *dir = opendir(path);
    if (!dir) {
        perror(path);
        return -1;
    }
    struct dirent *e;
    int found = -1;
    while ((e = readdir(dir))) {
        if (strncmp(e->d_name, "host", 4) || !isdigit((unsigned char)e->d_name[4]))
            continue;
        snprintf(path, sizeof(path), SYSFS_PCI_DEVICES "/%s/%s/scsi_host/%s/unique_id",
                 pci_id, e->d_name, e->d_name);
        FILE *f = fopen(path, "r");
        if (!f)
            continue;
        unsigned int id;
        if (fscanf(f, "%u", &id) == 1) {
            *ioc = id;
            found = 0;
        }
        fclose(f);
        break;
    }
    closedir(dir);
    if (found < 0)
        fprintf(stderr, "%s has no SCSI host. Is the mpt3sas driver bound to "
                "it and the firmware running?\n", pci_id);
    return found;
}

static int mpt_open(const char *pci_id, mpt_ctl_t *m)
{
    unsigned long val;
    char path[128];

    if (read_sysfs_hex(pci_id, "vendor", &val) < 0)
        return -1;
    if (val != PCI_VENDOR_LSI) {
        fprintf(stderr, "%s is not an LSI/Broadcom device\n", pci_id);
        return -1;
    }
    if (read_sysfs_hex(pci_id, "device", &val) < 0)
        return -1;
    int sas3 = is_sas3_device(val) || is_sas35_device(val);
    m->sas3 = sas3;
    if (mpt_find_ioc(pci_id, &m->ioc) < 0)
        return -1;

    snprintf(path, sizeof(path), MPT_CTL_DIR "/%s", sas3 ? "mpt3ctl" : "mpt2ctl");
    m->fd = open(path, O_RDWR);
    if (m->fd < 0) {
        perror(path);
        return -1;
    }
    printf("PCI %04x:%04lx, mpt3sas IOC %u via %s\n", PCI_VENDOR_LSI, val,
           m->ioc, path);
    return 0;
}

// Send one CONFIG request. hdr is the 4-byte page header (in/out).
// Returns the IOCStatus, or -1 if the request could not be sent.
static int mpt_config(mpt_ctl_t *m, uint8_t action, uint8_t hdr[4],
                      uint32_t page_address, void *buf, uint32_t len)
{
    union {
        struct mpt_ioctl_command cmd;
        uint8_t raw[sizeof(struct mpt_ioctl_command) + 64];
    } u;
    uint8_t reply[64];

    memset(&u, 0, sizeof(u));
    memset(reply, 0xff, sizeof(reply));

    uint8_t *mf = u.cmd.mf;
    mf[0x00] = action;
    mf[0x03] = MPI2_FUNCTION_CONFIG;
    memcpy(mf + 0x14, hdr, 4);
    memcpy(mf + 0x18, &page_address, 4);

    u.cmd.hdr.ioc_number = m->ioc;
    u.cmd.timeout = 10;
    u.cmd.reply_frame_buf_ptr = reply;
    u.cmd.max_reply_bytes = sizeof(reply);
    u.cmd.data_sge_offset = MPI2_CONFIG_REQ_SIZE / 4;
    if (action == MPI2_CONFIG_ACTION_PAGE_WRITE_NVRAM ||
        action == MPI2_CONFIG_ACTION_PAGE_WRITE_CURRENT) {
        u.cmd.data_out_buf_ptr = buf;
        u.cmd.data_out_size = len;
    } else if (len) {
        u.cmd.data_in_buf_ptr = buf;
        u.cmd.data_in_size = len;
    }

    if (mpt_ioctl(m->fd, MPT_IOCTL_COMMAND, &u.cmd) < 0) {
        perror("MPT command ioctl");
        return -1;
    }

    uint16_t status;
    uint32_t loginfo;
    memcpy(&status, reply + MPI2_REPLY_IOCSTATUS, 2);
    memcpy(&loginfo, reply + MPI2_REPLY_LOGINFO, 4);
    if (status == 0xffff) {
        fprintf(stderr, "MPT command: no reply frame\n");
        return -1;
    }
    status &= MPI2_IOCSTATUS_MASK;
    if (status)
        fprintf(stderr, "CONFIG action %d: IOCStatus 0x%04x, LogInfo 0x%08x\n",
                action, status, loginfo);
    memcpy(hdr, reply + MPI2_REPLY_HEADER, 4);
    return status;
}

// Read Manufacturing page n (current or NVRAM copy). Returns its length.
static int mfg_read(mpt_ctl_t *m, int n, int nvram, uint8_t *buf)
{
    uint8_t hdr[4] = { 0, 0, n, MPI2_CONFIG_PAGETYPE_MANUFACTURING };

    if (mpt_config(m, MPI2_CONFIG_ACTION_PAGE_HEADER, hdr, 0, NULL, 0))
        return -1;
    int len = hdr[1] * 4;
    if (len < 4 || len > MFG_PAGE_MAX) {
        fprintf(stderr, "Manufacturing page %d: bad length %d\n", n, len);
        return -1;
    }
    memset(buf, 0, len);
    if (mpt_config(m, nvram ? MPI2_CONFIG_ACTION_PAGE_READ_NVRAM :
                   MPI2_CONFIG_ACTION_PAGE_READ_CURRENT, hdr, 0, buf, len))
        return -1;
    return len;
}

static int mfg_write(mpt_ctl_t *m, int n, uint8_t *buf, int len)
{
    uint8_t hdr[4] = { 0, 0, n, MPI2_CONFIG_PAGETYPE_MANUFACTURING };

    if (mpt_config(m, MPI2_CONFIG_ACTION_PAGE_HEADER, hdr, 0, NULL, 0))
        return -1;
    if (hdr[1] * 4 != len || buf[2] != n ||
        (buf[3] & MPI2_CONFIG_PAGETYPE_MASK) != MPI2_CONFIG_PAGETYPE_MANUFACTURING) {
        fprintf(stderr, "Manufacturing page %d: the data does not match the "
                "page header (%d bytes, firmware says %d)\n", n, len, hdr[1] * 4);
        return -1;
    }
    // The page buffer carries the header as the firmware reported it
    memcpy(buf, hdr, 4);
    if (mpt_config(m, MPI2_CONFIG_ACTION_PAGE_WRITE_NVRAM, hdr, 0, buf, len))
        return -1;
    return 0;
}

static void print_str(const char *name, const uint8_t *p, int len)
{
    printf("  %-18s \"", name);
    for (int i = 0; i < len && p[i]; i++)
        putchar(isprint(p[i]) ? p[i] : '.');
    printf("\"\n");
}

static uint64_t get64(const uint8_t *p)
{
    uint64_t v;
    memcpy(&v, p, 8);
    return v;
}

static void print_mfg0(const uint8_t *p, int len)
{
    printf("Manufacturing page 0 (version %d, %d bytes):\n", p[0], len);
    if (len < 0x4C)
        return;
    print_str("ChipName", p + 0x04, 16);
    print_str("ChipRevision", p + 0x14, 8);
    print_str("BoardName", p + 0x1C, 16);
    print_str("BoardAssembly", p + 0x2C, 16);
    print_str("BoardTracerNumber", p + 0x3C, 16);
}

static void print_mfg5(const uint8_t *p, int len)
{
    printf("Manufacturing page 5 (version %d, %d bytes):\n", p[0], len);
    if (len < 0x10)
        return;
    int nphys = p[4];
    printf("  NumPhys            %d\n", nphys);
    for (int i = 0; i < nphys && 0x10 + 16 * (i + 1) <= len; i++) {
        const uint8_t *e = p + 0x10 + 16 * i;
        printf("  Phy %-2d WWID %016llx DeviceName %016llx\n", i,
               (unsigned long long)get64(e), (unsigned long long)get64(e + 8));
    }
}

static void hexdump(const uint8_t *p, int len)
{
    for (int i = 0; i < len; i += 16) {
        printf("  %04x:", i);
        for (int j = i; j < i + 16 && j < len; j++)
            printf(" %02x", p[j]);
        printf("\n");
    }
}

// Bytes of a page that carry data. Page 5 is followed by stale bytes in the
// firmware's NVRAM reads past the last phy entry, so only compare up to it.
static int mfg_used_len(int n, const uint8_t *p, int len)
{
    if (n == 5 && len >= 0x10) {
        int used = 0x10 + 16 * p[4];
        if (used < len)
            return used;
    }
    return len;
}

static int do_mfginfo(mpt_ctl_t *m)
{
    uint8_t buf[MFG_PAGE_MAX], nv[MFG_PAGE_MAX];
    int len;

    for (int n = 0; n <= 5; n += 5) {
        if ((len = mfg_read(m, n, 0, buf)) < 0)
            return -1;
        if (n == 0)
            print_mfg0(buf, len);
        else
            print_mfg5(buf, len);
        if (getenv("LSIREC_MFG_HEX"))
            hexdump(buf, len);
        int nvlen = mfg_read(m, n, 1, nv);
        int used = mfg_used_len(n, buf, len);
        if (nvlen == len && memcmp(nv + 4, buf + 4, used - 4)) {
            printf("  NVRAM copy differs from the current page:\n");
            if (n == 0)
                print_mfg0(nv, nvlen);
            else
                print_mfg5(nv, nvlen);
            if (getenv("LSIREC_MFG_HEX"))
                hexdump(nv, nvlen);
        }
    }
    return 0;
}

static int save_backup(int n, const uint8_t *buf, int len)
{
    char name[64];
    time_t t = time(NULL);
    struct tm tm;
    localtime_r(&t, &tm);
    snprintf(name, sizeof(name), "mfg%d-%04d%02d%02d-%02d%02d%02d.bin", n,
             tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
             tm.tm_hour, tm.tm_min, tm.tm_sec);
    FILE *f = fopen(name, "wb");
    if (!f || fwrite(buf, 1, len, f) != (size_t)len) {
        perror(name);
        if (f)
            fclose(f);
        return -1;
    }
    fclose(f);
    printf("Saved the current page %d to %s\n", n, name);
    return 0;
}

// Write a modified page to NVRAM after saving the old NVRAM copy, then read
// it back and compare. The set* commands edit the NVRAM copy rather than the
// current page, so changes made earlier without a reset in between are kept.
static int mfg_update(mpt_ctl_t *m, int n, const uint8_t *orig, uint8_t *buf,
                      int len)
{
    uint8_t nv[MFG_PAGE_MAX];

    if (save_backup(n, orig, len) < 0)
        return -1;
    if (mfg_write(m, n, buf, len) < 0) {
        fprintf(stderr, "The firmware refused the write; nothing changed.\n");
        return -1;
    }
    if (mfg_read(m, n, 1, nv) != len ||
        memcmp(nv + 4, buf + 4, mfg_used_len(n, buf, len) - 4)) {
        fprintf(stderr, "Read-back of the NVRAM copy does not match!\n");
        return -1;
    }
    printf("Written and verified. It takes effect after the next reset or "
           "reboot.\n");
    return 0;
}

static int parse_sasaddr(const char *s, uint64_t *out)
{
    char hex[17];
    int n = 0;

    for (; *s; s++) {
        if (*s == ':' || *s == '-')
            continue;
        if (!isxdigit((unsigned char)*s) || n == 16)
            return -1;
        hex[n++] = *s;
    }
    if (n != 16)
        return -1;
    hex[16] = 0;
    *out = strtoull(hex, NULL, 16);
    // NAA 5 (IEEE registered) is what every SAS HBA uses
    if ((*out >> 60) != 5)
        return -1;
    return 0;
}

static int do_setsasaddr(mpt_ctl_t *m, const char *arg)
{
    uint8_t orig[MFG_PAGE_MAX], buf[MFG_PAGE_MAX];
    uint64_t addr;

    if (parse_sasaddr(arg, &addr) < 0) {
        fprintf(stderr, "Bad SAS address '%s': want 16 hex digits starting "
                "with 5 (NAA 5), e.g. 500605b012345678\n", arg);
        return -1;
    }
    int len = mfg_read(m, 5, 1, orig);
    if (len < 0)
        return -1;
    print_mfg5(orig, len);
    int nphys = orig[4];
    if (len < 0x10 + 16 * nphys || nphys == 0) {
        fprintf(stderr, "Unexpected Manufacturing page 5 layout\n");
        return -1;
    }

    // The firmware keeps one WWID per phy, counting up from the base
    // address (phy 0 is the address the host sees). Keep that layout.
    // DeviceName is left as it is.
    memcpy(buf, orig, len);
    for (int i = 0; i < nphys; i++) {
        uint64_t wwid = addr + i;
        memcpy(buf + 0x10 + 16 * i, &wwid, 8);
    }
    printf("New SAS address: %016llx\n", (unsigned long long)addr);
    return mfg_update(m, 5, orig, buf, len);
}

// Set one 16-character string field of Manufacturing page 0
// (BoardAssembly at 0x2C, BoardTracerNumber at 0x3C).
static int set_mfg0_string(mpt_ctl_t *m, int field, const char *name,
                           const char *arg)
{
    uint8_t orig[MFG_PAGE_MAX], buf[MFG_PAGE_MAX];
    size_t slen = strlen(arg);

    if (slen == 0 || slen > 16) {
        fprintf(stderr, "%s is 1 to 16 characters\n", name);
        return -1;
    }
    for (size_t i = 0; i < slen; i++)
        if (!isprint((unsigned char)arg[i])) {
            fprintf(stderr, "%s must be printable ASCII\n", name);
            return -1;
        }
    int len = mfg_read(m, 0, 1, orig);
    if (len < 0)
        return -1;
    if (len < 0x4C) {
        fprintf(stderr, "Unexpected Manufacturing page 0 length %d\n", len);
        return -1;
    }
    print_mfg0(orig, len);
    memcpy(buf, orig, len);
    memset(buf + field, 0, 16);
    memcpy(buf + field, arg, slen);
    printf("New %s: \"%s\"\n", name, arg);
    return mfg_update(m, 0, orig, buf, len);
}

static int do_settracer(mpt_ctl_t *m, const char *arg)
{
    return set_mfg0_string(m, 0x3C, "BoardTracerNumber", arg);
}

static int do_setassembly(mpt_ctl_t *m, const char *arg)
{
    return set_mfg0_string(m, 0x2C, "BoardAssembly", arg);
}

static int do_readmfg(mpt_ctl_t *m, const char *nstr, const char *filename)
{
    uint8_t buf[MFG_PAGE_MAX];
    int n = atoi(nstr);
    int len = mfg_read(m, n, 0, buf);
    if (len < 0)
        return -1;
    FILE *f = fopen(filename, "wb");
    if (!f || fwrite(buf, 1, len, f) != (size_t)len) {
        perror(filename);
        if (f)
            fclose(f);
        return -1;
    }
    fclose(f);
    printf("Manufacturing page %d (%d bytes) saved to %s\n", n, len, filename);
    return 0;
}

static int do_writemfg(mpt_ctl_t *m, const char *nstr, const char *filename)
{
    uint8_t orig[MFG_PAGE_MAX], buf[MFG_PAGE_MAX];
    int n = atoi(nstr);

    FILE *f = fopen(filename, "rb");
    if (!f) {
        perror(filename);
        return -1;
    }
    int flen = fread(buf, 1, sizeof(buf), f);
    fclose(f);
    int len = mfg_read(m, n, 0, orig);
    if (len < 0)
        return -1;
    if (flen != len) {
        fprintf(stderr, "%s is %d bytes, Manufacturing page %d is %d\n",
                filename, flen, n, len);
        return -1;
    }
    return mfg_update(m, n, orig, buf, len);
}


/*
 * FW_UPLOAD: let the running firmware read a flash region back to the host,
 * as sas3flash -ufirm / -ubios do. The firmware walks its own flash layout,
 * so this needs no knowledge of where the regions are.
 */

#define MPI2_FUNCTION_FW_UPLOAD             0x12
#define MPI2_FW_UPLOAD_REPLY_ACTUAL_SIZE    0x14
#define UPLOAD_CHUNK                        (16 * 1024)    // as sas3flash
#define UPLOAD_MAX                          (16 * 1024 * 1024)

static const struct {
    const char *name;
    uint8_t type;
    const char *desc;
} upload_types[] = {
    { "fw",       0x01, "firmware in flash" },
    { "bios",     0x02, "option ROM region (BIOS / UEFI / FCode)" },
    { "fwcur",    0x00, "firmware as running" },
    { "fwbackup", 0x05, "backup firmware" },
    { "mfg",      0x06, "manufacturing region" },
    { "config1",  0x07, "config region 1" },
    { "config2",  0x08, "config region 2" },
    { "megaraid", 0x09, "MegaRAID region" },
    { "complete", 0x0A, "whole flash, as the firmware sees it" },
    { "cbb",      0x0B, "common boot block" },
};

// Upload one chunk. Returns the IOCStatus (0 = OK) or -1, and the image's
// full size in *actual.
static int mpt_upload_chunk(mpt_ctl_t *m, uint8_t type, uint32_t offset,
                            void *buf, uint32_t len, uint32_t *actual)
{
    union {
        struct mpt_ioctl_command cmd;
        uint8_t raw[sizeof(struct mpt_ioctl_command) + 64];
    } u;
    uint8_t reply[64];

    memset(&u, 0, sizeof(u));
    memset(reply, 0xff, sizeof(reply));

    // MPI 2.5 (SAS3): ImageOffset 0x18, ImageSize 0x1C, SGL 0x20 (this is
    // also what sas3flash sends). MPI 2.0 (SAS2) puts a transaction context
    // element at 0x14 instead, which moves everything down by 4.
    uint8_t *mf = u.cmd.mf;
    int base = m->sas3 ? 0x18 : 0x1C;
    mf[0x00] = type;
    mf[0x03] = MPI2_FUNCTION_FW_UPLOAD;
    if (!m->sas3) {
        mf[0x16] = 12;          // TCSGE DetailsLength
        mf[0x17] = 0x00;        // TCSGE Flags: transaction context element
    }
    memcpy(mf + base, &offset, 4);
    memcpy(mf + base + 4, &len, 4);

    u.cmd.hdr.ioc_number = m->ioc;
    u.cmd.timeout = 60;
    u.cmd.reply_frame_buf_ptr = reply;
    u.cmd.max_reply_bytes = sizeof(reply);
    u.cmd.data_sge_offset = (base + 8) / 4;
    u.cmd.data_in_buf_ptr = buf;
    u.cmd.data_in_size = len;

    if (mpt_ioctl(m->fd, MPT_IOCTL_COMMAND, &u.cmd) < 0) {
        perror("FW_UPLOAD ioctl");
        return -1;
    }
    uint16_t status;
    uint32_t loginfo;
    memcpy(&status, reply + MPI2_REPLY_IOCSTATUS, 2);
    memcpy(&loginfo, reply + MPI2_REPLY_LOGINFO, 4);
    if (status == 0xffff) {
        fprintf(stderr, "FW_UPLOAD: no reply frame\n");
        return -1;
    }
    status &= MPI2_IOCSTATUS_MASK;
    memcpy(actual, reply + MPI2_FW_UPLOAD_REPLY_ACTUAL_SIZE, 4);
    if (status)
        fprintf(stderr, "FW_UPLOAD type 0x%02x offset 0x%x: IOCStatus 0x%04x, "
                "LogInfo 0x%08x\n", type, offset, status, loginfo);
    return status;
}

// Upload a whole image. Returns its size, or -1.
static int mpt_upload(mpt_ctl_t *m, uint8_t type, uint8_t **out)
{
    uint8_t *buf = NULL;
    uint32_t size = UPLOAD_CHUNK, offset = 0;

    while (offset < size) {
        uint32_t actual = 0, len = size - offset;
        if (len > UPLOAD_CHUNK)
            len = UPLOAD_CHUNK;
        uint8_t *nb = realloc(buf, size);
        if (!nb) {
            free(buf);
            return -1;
        }
        buf = nb;
        if (mpt_upload_chunk(m, type, offset, buf + offset, len, &actual)) {
            free(buf);
            return -1;
        }
        if (offset == 0) {
            if (actual == 0 || actual > UPLOAD_MAX) {
                fprintf(stderr, "FW_UPLOAD type 0x%02x: firmware reports "
                        "image size %u\n", type, actual);
                free(buf);
                return -1;
            }
            size = actual;
            if ((nb = realloc(buf, size)) == NULL) {
                free(buf);
                return -1;
            }
            buf = nb;
            if (len > size)
                len = size;
        }
        offset += len;
    }
    *out = buf;
    return size;
}

// List the images of a PCI expansion ROM chain (legacy BIOS, UEFI, FCode).
static void print_rom_images(const uint8_t *p, int len)
{
    static const char *code_types[] = { "x86 BIOS", "Open Firmware",
                                        "HP PA-RISC", "UEFI" };
    int off = 0, n = 0;

    while (off + 0x1A <= len && p[off] == 0x55 && p[off + 1] == 0xAA) {
        int pcir = off + (p[off + 0x18] | p[off + 0x19] << 8);
        if (pcir + 0x18 > len || memcmp(p + pcir, "PCIR", 4))
            break;
        int ilen = (p[pcir + 0x10] | p[pcir + 0x11] << 8) * 512;
        int code = p[pcir + 0x14];
        uint16_t vid = p[pcir + 4] | p[pcir + 5] << 8;
        uint16_t did = p[pcir + 6] | p[pcir + 7] << 8;
        printf("  image %d at 0x%05x: %6d bytes, %s, PCI %04x:%04x", n, off,
               ilen, code < 4 ? code_types[code] : "unknown", vid, did);
        // Version strings like "@(#)MPT3BIOS-8.37.00.00"
        for (int i = off; i + 4 < off + ilen && i + 4 < len; i++)
            if (!memcmp(p + i, "@(#)", 4)) {
                printf(", ");
                for (int j = i + 4; j < len && j < i + 40 && isprint(p[j]); j++)
                    putchar(p[j]);
                break;
            }
        printf("\n");
        n++;
        if (ilen == 0 || (p[pcir + 0x15] & 0x80))
            break;
        off += ilen;
    }
    if (n == 0)
        printf("  no PCI option ROM image found (region empty?)\n");
}

static int do_upload(mpt_ctl_t *m, const char *what, const char *filename)
{
    int t = -1;
    for (size_t i = 0; i < sizeof(upload_types) / sizeof(upload_types[0]); i++)
        if (!strcmp(what, upload_types[i].name))
            t = i;
    if (t < 0) {
        fprintf(stderr, "Unknown region '%s'. Choose one of:\n", what);
        for (size_t i = 0; i < sizeof(upload_types) / sizeof(upload_types[0]); i++)
            fprintf(stderr, "  %-9s %s\n", upload_types[i].name,
                    upload_types[i].desc);
        return -1;
    }

    uint8_t *buf;
    int len = mpt_upload(m, upload_types[t].type, &buf);
    if (len < 0)
        return -1;
    FILE *f = fopen(filename, "wb");
    if (!f || fwrite(buf, 1, len, f) != (size_t)len) {
        perror(filename);
        if (f)
            fclose(f);
        free(buf);
        return -1;
    }
    fclose(f);
    printf("Uploaded %s (%s, %d bytes) to %s\n", upload_types[t].name,
           upload_types[t].desc, len, filename);
    if (upload_types[t].type == 0x02)
        print_rom_images(buf, len);
    free(buf);
    return 0;
}

static int mfg_main(int argc, char **argv)
{
    mpt_ctl_t m;
    int ret;

    if (mpt_open(argv[1], &m) < 0)
        return 1;
    if (!strcmp(argv[2], "mfginfo") && argc == 3)
        ret = do_mfginfo(&m);
    else if (!strcmp(argv[2], "setsasaddr") && argc == 4)
        ret = do_setsasaddr(&m, argv[3]);
    else if (!strcmp(argv[2], "settracer") && argc == 4)
        ret = do_settracer(&m, argv[3]);
    else if (!strcmp(argv[2], "setassembly") && argc == 4)
        ret = do_setassembly(&m, argv[3]);
    else if (!strcmp(argv[2], "upload") && argc == 5)
        ret = do_upload(&m, argv[3], argv[4]);
    else if (!strcmp(argv[2], "readmfg") && argc == 5)
        ret = do_readmfg(&m, argv[3], argv[4]);
    else if (!strcmp(argv[2], "writemfg") && argc == 5)
        ret = do_writemfg(&m, argv[3], argv[4]);
    else {
        close(m.fd);
        return -2;
    }
    close(m.fd);
    return !!ret;
}

static int is_mfg_op(const char *op)
{
    return !strcmp(op, "mfginfo") || !strcmp(op, "setsasaddr") ||
           !strcmp(op, "settracer") || !strcmp(op, "setassembly") || !strcmp(op, "readmfg") ||
           !strcmp(op, "writemfg") || !strcmp(op, "upload");
}

static int do_unbind(lsi_dev_t *d)
{
    return lsi_unbind_driver(d);
}

static int do_rescan(lsi_dev_t *d)
{
    int ret;

    ret = lsi_unbind_driver(d);
    if (ret < 0)
        return ret;

    return lsi_rescan(d);
}

static void usage(char *argv0)
{
    fprintf(stderr, "Usage: %s <PCI ID> <operation> [args...]\n", argv0);
    fprintf(stderr, "\n");
    fprintf(stderr, "PCI ID example: 0000:01:00.0\n");
    fprintf(stderr, "\n");
    fprintf(stderr, "Supported operations:\n");
    fprintf(stderr, "  info\n");
    fprintf(stderr, "    Print the device state and registers\n");
    fprintf(stderr, "  readsbr <sbr.bin> [256|512]\n");
    fprintf(stderr, "    Read the SBR (default 256 bytes).\n");
    fprintf(stderr, "  writesbr <sbr.bin>\n");
    fprintf(stderr, "    Write the SBR (256 or 512 byte file) and verify it.\n");
    fprintf(stderr, " *reset\n");
    fprintf(stderr, "    Perform a normal adapter reset. This also reloads\n");
    fprintf(stderr, "    the SBR.\n");
    fprintf(stderr, " *halt\n");
    fprintf(stderr, "    Perform an HCB reset, not allowing the IOC to boot.\n");
    fprintf(stderr, " *hostboot <firmware.bin>\n");
    fprintf(stderr, "    Reset the adapter and boot the specified firmware\n");
    fprintf(stderr, "    directly from host memory. Note: requires HugeTLB\n");
    fprintf(stderr, "    and is not compatible with IOMMUs.\n");
    fprintf(stderr, " *readflash <flash.bin>\n");
    fprintf(stderr, "    Halt the IOC and dump the whole flash chip.\n");
    fprintf(stderr, " *cleanflash\n");
    fprintf(stderr, "    Halt the IOC and erase the whole flash chip, like\n");
    fprintf(stderr, "    MegaRec -cleanflash. Back it up with readflash first!\n");
    fprintf(stderr, " *writeflash <flash.bin>\n");
    fprintf(stderr, "    Halt the IOC, then erase and program the erase blocks\n");
    fprintf(stderr, "    that differ from a full raw image (as saved by\n");
    fprintf(stderr, "    readflash), and verify the whole flash.\n");
    fprintf(stderr, "    LSIREC_FLASH_DRYRUN=1 only lists the blocks.\n");
    fprintf(stderr, " *unbind\n");
    fprintf(stderr, "    Unbind the kernel driver from the PCI device.\n");
    fprintf(stderr, " *rescan\n");
    fprintf(stderr, "    Tell the kernel to remove and rescan the PCI device.\n");
    fprintf(stderr, "    This automatically picks up VID/PID changes and\n");
    fprintf(stderr, "    rebinds the driver.\n");
    fprintf(stderr, "\n");
    fprintf(stderr, "Through the running firmware (mpt3sas bound, like\n");
    fprintf(stderr, "sas3flash; the IOC keeps running):\n");
    fprintf(stderr, "  mfginfo\n");
    fprintf(stderr, "    Show Manufacturing pages 0 and 5: board name,\n");
    fprintf(stderr, "    assembly, tracer number and the per-phy SAS address.\n");
    fprintf(stderr, "  setsasaddr <5xxxxxxxxxxxxxxx>\n");
    fprintf(stderr, "    Set the SAS address (sas3flash -o -sasadd).\n");
    fprintf(stderr, "  settracer <number>\n");
    fprintf(stderr, "    Set the board tracer number (sas3flash -o -tracer).\n");
    fprintf(stderr, "  setassembly <number>\n");
    fprintf(stderr, "    Set the board assembly number (sas3flash -o -assem).\n");
    fprintf(stderr, "  upload <region> <file>\n");
    fprintf(stderr, "    Have the firmware read a flash region back (sas3flash\n");
    fprintf(stderr, "    -ufirm / -ubios). Regions: fw, bios, fwcur, fwbackup,\n");
    fprintf(stderr, "    mfg, config1, config2, megaraid, complete, cbb.\n");
    fprintf(stderr, "    bios also lists the option ROM images.\n");
    fprintf(stderr, "  readmfg <n> <page.bin> / writemfg <n> <page.bin>\n");
    fprintf(stderr, "    Save or restore a raw Manufacturing page.\n");
    fprintf(stderr, "  Writes save the old page to mfg<n>-<time>.bin first.\n");
    fprintf(stderr, "\n");
    fprintf(stderr, "* Operation forcefully unbinds the kernel driver. Make\n");
    fprintf(stderr, "  sure your disks are not in use!\n");
    fprintf(stderr, "\n");
    fprintf(stderr, "Supported chips: SAS2008/2108/2208/2308 and\n");
    fprintf(stderr, "SAS3004/3008/3108/3216/3224/3316/3324. The register\n");
    fprintf(stderr, "layout is picked from the PCI device ID; set\n");
    fprintf(stderr, "LSIREC_GEN=2 or LSIREC_GEN=3 to override it.\n");
    fprintf(stderr, "\n");
    fprintf(stderr, "Example: %s 0000:01:00.0 readsbr sbr.bin\n", argv0);
    fprintf(stderr, "\n");
}

int main(int argc, char **argv)
{
    if (argc < 3) {
        usage(argv[0]);
        return 1;
    }

    if (is_mfg_op(argv[2])) {
        int ret = mfg_main(argc, argv);
        if (ret != -2)
            return ret;
        usage(argv[0]);
        return 1;
    }

    lsi_dev_t dev;

    if (lsi_open(argv[1], &dev))
        return 1;

    if (!strcmp(argv[2], "info")) {
        return !!do_info(&dev);
    } else if (!strcmp(argv[2], "readsbr") && (argc == 4 || argc == 5)) {
        return !!do_readsbr(&dev, argv[3], argc == 5 ? argv[4] : NULL);
    } else if (!strcmp(argv[2], "writesbr") && argc == 4) {
        return !!do_writesbr(&dev, argv[3]);
    } else if (!strcmp(argv[2], "reset")) {
        return !!do_reset(&dev);
    } else if (!strcmp(argv[2], "halt")) {
        return !!do_halt(&dev);
    } else if (!strcmp(argv[2], "hostboot") && argc == 4) {
        return !!do_hostboot(&dev, argv[3]);
    } else if (!strcmp(argv[2], "readflash") && argc == 4) {
        return !!do_readflash(&dev, argv[3]);
    } else if (!strcmp(argv[2], "cleanflash") && argc == 3) {
        return !!do_cleanflash(&dev);
    } else if (!strcmp(argv[2], "writeflash") && argc == 4) {
        return !!do_writeflash(&dev, argv[3]);
    } else if (!strcmp(argv[2], "unbind")) {
        return !!do_unbind(&dev);
    } else if (!strcmp(argv[2], "rescan")) {
        return !!do_rescan(&dev);
    } else {
        usage(argv[0]);
        return 1;
    }
    return 0;
}
