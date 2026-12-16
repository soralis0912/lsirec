/*
 * Host-side simulation test for lsirec.
 *
 * Builds lsirec.c against a register-level model of the parts it touches:
 * the MPI diag unlock, the DIAG_RW window into the chip address space, the
 * DCR window, the bit-banged I2C pins and a 24Cxx-style SBR EEPROM, plus the
 * flash window (BAR3 + MMIO 0x1030-0x1038) and a CFI NOR flash chip with
 * either the Intel or the AMD command set. The model
 * only answers at the addresses the given chip generation uses, so a wrong
 * DCR address or chip address high word shows up as a failed SBR access.
 *
 * This does not prove anything about real hardware: the SAS3 addresses come
 * from reverse engineering MegaRec, and the model encodes that same reading.
 * What it does check is that lsirec drives the I2C protocol correctly through
 * the per-generation addresses, and the size/verify logic around it.
 *
 * Build and run: make test
 */
#define LSIREC_SIM
#define SYSFS_PCI_DEVICES "sim-sysfs"
#define MPT_CTL_DIR "sim-dev"
#define main lsirec_main
#include "../lsirec.c"
#undef main

#include <assert.h>

/* ---- chip model ---- */

static struct {
    int gen;                    /* hardware generation being simulated */
    int dev_2208;               /* SAS2208/2308-class flash controller */
    uint32_t sbr_config;        /* DCR SBR config value */
    int eep_16bit;              /* EEPROM addressing actually used */
    uint8_t eep_addr;

    uint32_t diag;
    int seq_idx;
    uint32_t rw_low, rw_high;
    uint32_t dcr_addr;
    uint32_t i2c_select;

    int i2c_reset_busy;
    int host_scl_drv, host_sda_drv;
    int eep_sda_drv;
    int scl, sda;

    int bad_access;
    int write_protect;

    /* EEPROM state machine */
    enum { E_IDLE, E_RX, E_RX_ACK, E_TX, E_TX_ACK } phase;
    int bitcnt, rx_index, reading, master_ack, tx_bit, ack_next;
    uint8_t shift, tx_byte;
    uint16_t ptr;
    uint8_t mem[1024];
    int mem_size;

    /* reset / halt */
    int halted;

    /* flash window and controller */
    uint32_t win_low, win_high, win_enable;
    uint32_t fcfg, fctl;
    uint32_t max_win_base;

    /* CFI flash chip */
    int fl_cmdset;              /* 2 = AMD, 3 = Intel */
    enum { F_READ, F_CFI, F_STATUS, F_PROG, F_UNLOCK, F_ERASE } fl_mode;
    int amd_seq;                /* AMD unlock cycle tracking */
    int amd_erase_setup;
    int n_erases;
    int amd_program;
    uint16_t fl_status;
    uint8_t fl[256 * 1024];
    int fl_locked[64];
    int lock_stuck;
    uint8_t cfi[0x60];

    /* Manufacturing pages 0 and 5 behind the mpt3sas control device:
       [page][0 = current, 1 = NVRAM] */
    uint8_t mfg[2][2][512];
    int mfg_len[2];
    int mfg_refuse_write;
    int mpt_calls;
    uint8_t rom[200 * 1024];    /* option ROM region served by FW_UPLOAD */
    int rom_len;
    int max_upload_chunk;
} S;

static uint32_t hw_chip_high(void);

#define FL_SIZE   (256 * 1024)
#define WIN_SIZE  (64 * 1024)

static int hw_flash_2208(void)
{
    return S.gen == 3 || S.dev_2208;
}

static int fl_block(uint32_t a)
{
    /* region 0: 8 x 8 KiB, region 1: 3 x 64 KiB (same for both types) */
    if (a < 0x10000)
        return a / 0x2000;
    return 8 + (a - 0x10000) / 0x10000;
}

static void fl_block_range(int blk, uint32_t *start, uint32_t *len)
{
    if (blk < 8) {
        *start = blk * 0x2000;
        *len = 0x2000;
    } else {
        *start = 0x10000 + (blk - 8) * 0x10000;
        *len = 0x10000;
    }
}

static void fl_build_cfi(void)
{
    memset(S.cfi, 0, sizeof(S.cfi));
    S.cfi[0x10] = 'Q'; S.cfi[0x11] = 'R'; S.cfi[0x12] = 'Y';
    S.cfi[0x13] = S.fl_cmdset; S.cfi[0x14] = 0;
    S.cfi[0x27] = 18;           /* 256 KiB */
    S.cfi[0x2C] = 2;
    S.cfi[0x2D] = 7;  S.cfi[0x2E] = 0; S.cfi[0x2F] = 0x20; S.cfi[0x30] = 0;
    S.cfi[0x31] = 2;  S.cfi[0x32] = 0; S.cfi[0x33] = 0x00; S.cfi[0x34] = 1;
}

/* is the flash reachable through the window right now? */
static int fl_reachable(uint32_t *chip_off, uint32_t win_off)
{
    if (!(S.win_enable & 1))
        return 0;
    if (S.win_high != hw_chip_high())
        return 0;
    if (hw_flash_2208()) {
        if (S.fcfg != 0x3371011F || S.fctl != 2)
            return 0;
    } else {
        if ((S.fcfg & 0x33710016) != 0x33710016 || S.fctl != 2)
            return 0;
    }
    uint64_t a = (uint64_t)S.win_low + win_off;
    if (a < 0xFE000000ULL || a >= 0xFE000000ULL + FL_SIZE)
        return 0;
    *chip_off = a - 0xFE000000ULL;
    return 1;
}

static uint16_t fl_read16(uint32_t a)
{
    switch (S.fl_mode) {
    case F_CFI:
        return S.cfi[(a / 2) % sizeof(S.cfi)];
    case F_STATUS:
        return S.fl_status;
    default:
        return S.fl[a] | (S.fl[a + 1] << 8);
    }
}

static void fl_erase(int blk)
{
    uint32_t start, len;
    fl_block_range(blk, &start, &len);
    memset(S.fl + start, 0xff, len);
    S.n_erases++;
}

static void fl_write16(uint32_t a, uint16_t v)
{
    uint32_t word = a / 2;

    if (S.fl_cmdset == 2) {
        if (S.amd_program) {
            S.fl[a] &= v & 0xff;
            S.fl[a + 1] &= v >> 8;
            S.amd_program = 0;
            return;
        }
        if (v == 0xF0) {
            S.fl_mode = F_READ;
            S.amd_seq = S.amd_erase_setup = 0;
            return;
        }
        if (word == 0x55 && v == 0x98) {
            S.fl_mode = F_CFI;
            return;
        }
        if (S.amd_seq == 0 && word == 0x555 && v == 0xAA) {
            S.amd_seq = 1;
            return;
        }
        if (S.amd_seq == 1 && word == 0x2AA && v == 0x55) {
            S.amd_seq = 2;
            return;
        }
        if (S.amd_seq == 2) {
            S.amd_seq = 0;
            if (S.amd_erase_setup && v == 0x30) {
                fl_erase(fl_block(a));
                S.amd_erase_setup = 0;
                return;
            }
            if (word == 0x555 && v == 0x80) {
                S.amd_erase_setup = 1;
                return;
            }
            if (word == 0x555 && v == 0xA0) {
                S.amd_program = 1;
                return;
            }
        }
        S.amd_seq = 0;
        S.amd_erase_setup = 0;
        return;
    }

    /* Intel */
    switch (S.fl_mode) {
    case F_PROG:
        if (S.fl_locked[fl_block(a)]) {
            S.fl_status = 0x80 | 0x10 | 0x02;
        } else {
            S.fl[a] &= v & 0xff;
            S.fl[a + 1] &= v >> 8;
            S.fl_status |= 0x80;
        }
        S.fl_mode = F_STATUS;
        return;
    case F_UNLOCK:
        if (v == 0xD0 && !S.lock_stuck)
            S.fl_locked[fl_block(a)] = 0;
        S.fl_status |= 0x80;
        S.fl_mode = F_STATUS;
        return;
    case F_ERASE:
        if (v == 0xD0) {
            if (S.fl_locked[fl_block(a)])
                S.fl_status = 0x80 | 0x20 | 0x02;
            else
                fl_erase(fl_block(a));
            S.fl_status |= 0x80;
        }
        S.fl_mode = F_STATUS;
        return;
    default:
        break;
    }
    switch (v) {
    case 0xFF: S.fl_mode = F_READ; break;
    case 0xF0: S.fl_mode = F_READ; break;
    case 0x98: S.fl_mode = F_CFI; break;
    case 0x50: S.fl_status = 0x80; break;
    case 0x60: S.fl_mode = F_UNLOCK; break;
    case 0x20: S.fl_mode = F_ERASE; break;
    case 0x40:
    case 0x10: S.fl_mode = F_PROG; break;
    case 0x70: S.fl_mode = F_STATUS; break;
    default: break;
    }
}

static uint32_t sim_win_read32(uint32_t offset)
{
    uint32_t a;
    assert(!(offset & 3));
    if (!fl_reachable(&a, offset))
        return 0xffffffff;
    return fl_read16(a) | ((uint32_t)fl_read16(a + 2) << 16);
}

static void sim_win_write16(uint32_t offset, uint16_t data)
{
    uint32_t a;
    assert(!(offset & 1));
    if (!fl_reachable(&a, offset))
        return;
    fl_write16(a, data);
}

static uint32_t hw_dcr_i2c_select(void)
{
    return S.gen == 3 ? 0xE007 : 0x307;
}

static uint32_t hw_dcr_sbr_config(void)
{
    return S.gen == 3 ? 0xE040 : 0x340;
}

static uint32_t hw_chip_high(void)
{
    return S.gen == 3 ? 0x60 : 0x00;
}

static void eep_load_tx(void)
{
    S.tx_byte = S.mem[S.ptr % S.mem_size];
    S.tx_bit = 7;
    S.eep_sda_drv = !((S.tx_byte >> 7) & 1);
}

static void eep_rx_byte(void)
{
    uint8_t b = S.shift;
    int ack = 1;

    if (S.rx_index == 0) {
        if ((b >> 1) != S.eep_addr) {
            ack = 0;
        } else {
            S.reading = b & 1;
        }
    } else if (S.rx_index == 1) {
        if (S.eep_16bit)
            S.ptr = (uint16_t)b << 8;
        else
            S.ptr = b;
    } else if (S.rx_index == 2 && S.eep_16bit) {
        S.ptr |= b;
    } else {
        if (!S.write_protect)
            S.mem[S.ptr % S.mem_size] = b;
        S.ptr++;
    }
    S.rx_index++;
    S.ack_next = ack;
}

static void i2c_update(int old_scl, int old_sda)
{
    if (!(S.i2c_select & 0x800000)) {
        /* Pins not routed to the SBR bus: lines just follow the host. */
        S.eep_sda_drv = 0;
        S.scl = !S.host_scl_drv;
        S.sda = !S.host_sda_drv;
        return;
    }

    S.scl = !S.host_scl_drv;
    S.sda = !(S.host_sda_drv || S.eep_sda_drv);

    if (old_scl && S.scl && old_sda && !S.sda) {          /* START */
        S.phase = E_RX;
        S.bitcnt = 0;
        S.rx_index = 0;
        S.reading = 0;
        S.eep_sda_drv = 0;
        return;
    }
    if (old_scl && S.scl && !old_sda && S.sda) {          /* STOP */
        S.phase = E_IDLE;
        S.eep_sda_drv = 0;
        return;
    }

    if (!old_scl && S.scl) {                              /* rising */
        if (S.phase == E_RX) {
            S.shift = (S.shift << 1) | S.sda;
            S.bitcnt++;
        } else if (S.phase == E_TX_ACK) {
            S.master_ack = !S.sda;
        }
    } else if (old_scl && !S.scl) {                       /* falling */
        switch (S.phase) {
        case E_RX:
            if (S.bitcnt == 8) {
                eep_rx_byte();
                if (S.ack_next) {
                    S.eep_sda_drv = 1;
                    S.phase = E_RX_ACK;
                } else {
                    S.phase = E_IDLE;
                }
            }
            break;
        case E_RX_ACK:
            S.eep_sda_drv = 0;
            if (S.rx_index == 1 && S.reading) {
                S.phase = E_TX;
                eep_load_tx();
            } else {
                S.phase = E_RX;
                S.bitcnt = 0;
            }
            break;
        case E_TX:
            S.tx_bit--;
            if (S.tx_bit < 0) {
                S.eep_sda_drv = 0;
                S.phase = E_TX_ACK;
            } else {
                S.eep_sda_drv = !((S.tx_byte >> S.tx_bit) & 1);
            }
            break;
        case E_TX_ACK:
            if (S.master_ack) {
                S.ptr++;
                S.phase = E_TX;
                eep_load_tx();
            } else {
                S.phase = E_IDLE;
                S.eep_sda_drv = 0;
            }
            break;
        default:
            break;
        }
        S.sda = !(S.host_sda_drv || S.eep_sda_drv);
    }
}

static int chip_access_ok(void)
{
    if (!(S.diag & MPI2_DIAG_WRITE_ENABLE) || !(S.diag & MPI2_DIAG_RW_ENABLE)) {
        S.bad_access++;
        return 0;
    }
    if (S.rw_high != hw_chip_high())
        return 0;   /* nothing mapped there */
    return 1;
}

static uint32_t sim_read32(uint32_t offset)
{
    switch (offset) {
    case MPI2_DOORBELL:
        return S.halted ? 0 : MPI2_DOORBELL_READY;
    case 0x1030:
        return S.win_low;
    case 0x1034:
        return S.win_high;
    case 0x1038:
        return S.win_enable;
    case MPI2_DIAG:
        return S.diag;
    case MR_DIAG:
        return 0;
    case MPI2_DCR_DATA:
        if (S.dcr_addr == hw_dcr_i2c_select())
            return S.i2c_select;
        if (S.dcr_addr == hw_dcr_sbr_config())
            return S.sbr_config;
        return 0xffffffff;
    case MPI2_DIAG_RW_DATA:
        if (!chip_access_ok())
            return 0xffffffff;
        if (S.rw_low == CHIP_I2C_RESET) {
            if (S.i2c_reset_busy) {
                S.i2c_reset_busy--;
                return 1;
            }
            return 0;
        }
        if (hw_flash_2208() && S.rw_low == CHIP_FLASH_CFG_2208)
            return S.fcfg;
        if (hw_flash_2208() && S.rw_low == CHIP_FLASH_CTL_2208)
            return S.fctl;
        if (!hw_flash_2208() && S.rw_low == CHIP_FLASH_CFG_2008)
            return S.fcfg;
        if (!hw_flash_2208() && S.rw_low == CHIP_FLASH_CTL_2008)
            return S.fctl;
        if (S.rw_low == CHIP_I2C_PINS)
            return (S.scl ? CHIP_I2C_SCL_RD : 0) |
                   (S.sda ? CHIP_I2C_SDA_RD : 0) |
                   (S.host_scl_drv ? CHIP_I2C_SCL_DRV : 0) |
                   (S.host_sda_drv ? CHIP_I2C_SDA_DRV : 0);
        return 0xffffffff;
    }
    return 0;
}

static void sim_write32(uint32_t offset, uint32_t data)
{
    static const uint32_t seq[] = { 0x04, 0x0b, 0x02, 0x07, 0x0d };

    switch (offset) {
    case MPI2_WRSEQ:
        if (data == seq[S.seq_idx])
            S.seq_idx++;
        else
            S.seq_idx = (data == seq[0]);
        if (S.seq_idx == 5) {
            S.diag |= MPI2_DIAG_WRITE_ENABLE;
            S.seq_idx = 0;
        }
        break;
    case MPI2_DIAG:
        if (!(S.diag & MPI2_DIAG_WRITE_ENABLE))
            break;
        if (data & MPI2_DIAG_RESET_ADAPTER) {
            /* reset: drops the unlock, IOC stays down if FORCE_HCB */
            S.halted = !!(data & MPI2_DIAG_FORCE_HCB);
            S.diag = data & MPI2_DIAG_FORCE_HCB;
            S.fcfg = S.fctl = 0;
            S.win_enable = 0;
            break;
        }
        S.diag = (S.diag & MPI2_DIAG_WRITE_ENABLE) |
                 (data & ~MPI2_DIAG_WRITE_ENABLE);
        break;
    case 0x1030:
        S.win_low = data;
        if (data > S.max_win_base)
            S.max_win_base = data;
        break;
    case 0x1034:
        S.win_high = data;
        break;
    case 0x1038:
        S.win_enable = data & 1;
        break;
    case MPI2_DIAG_RW_ADDRESS_LOW:
        S.rw_low = data;
        break;
    case MPI2_DIAG_RW_ADDRESS_HIGH:
        S.rw_high = data;
        break;
    case MPI2_DCR_ADDRESS:
        S.dcr_addr = data;
        break;
    case MPI2_DCR_DATA:
        if (S.dcr_addr == hw_dcr_i2c_select())
            S.i2c_select = data;
        break;
    case MPI2_DIAG_RW_DATA:
        if (!chip_access_ok())
            break;
        if (hw_flash_2208() && S.rw_low == CHIP_FLASH_CFG_2208)
            S.fcfg = data;
        else if (hw_flash_2208() && S.rw_low == CHIP_FLASH_CTL_2208)
            S.fctl = data;
        else if (!hw_flash_2208() && S.rw_low == CHIP_FLASH_CFG_2008)
            S.fcfg = data;
        else if (!hw_flash_2208() && S.rw_low == CHIP_FLASH_CTL_2008)
            S.fctl = data;
        else if (S.rw_low == CHIP_I2C_RESET && (data & 1)) {
            S.i2c_reset_busy = 2;
            S.host_scl_drv = S.host_sda_drv = 0;
            S.eep_sda_drv = 0;
            S.phase = E_IDLE;
            S.scl = S.sda = 1;
        } else if (S.rw_low == CHIP_I2C_PINS) {
            int old_scl = S.scl, old_sda = S.sda;
            S.host_scl_drv = !!(data & CHIP_I2C_SCL_DRV);
            S.host_sda_drv = !!(data & CHIP_I2C_SDA_DRV);
            i2c_update(old_scl, old_sda);
        }
        break;
    }
}

/* ---- test harness ---- */

#define PCI_ID "0000:01:00.0"

static void write_file(const char *path, const void *buf, size_t len)
{
    FILE *f = fopen(path, "wb");
    assert(f);
    assert(fwrite(buf, 1, len, f) == len);
    fclose(f);
}

static size_t read_file(const char *path, uint8_t *buf, size_t max)
{
    FILE *f = fopen(path, "rb");
    if (!f)
        return 0;
    size_t n = fread(buf, 1, max, f);
    fclose(f);
    return n;
}

static void setup(int gen, uint16_t device, uint32_t sbr_config, int mem_size)
{
    char buf[64];

    memset(&S, 0, sizeof(S));
    S.gen = gen;
    S.sbr_config = sbr_config;
    S.eep_addr = (sbr_config & 2) ? 0x54 : 0x50;
    S.eep_16bit = (gen == 3) || (sbr_config & 8);
    S.mem_size = mem_size;
    S.scl = S.sda = 1;
    for (int i = 0; i < mem_size; i++)
        S.mem[i] = (uint8_t)(i * 7 + 3);

    mkdir("sim-sysfs", 0755);
    mkdir("sim-sysfs/" PCI_ID, 0755);
    write_file("sim-sysfs/" PCI_ID "/vendor", "0x1000\n", 7);
    snprintf(buf, sizeof(buf), "0x%04x\n", device);
    write_file("sim-sysfs/" PCI_ID "/device", buf, strlen(buf));
    /* BAR0 I/O, BAR1 64-bit memory, like SAS2008/SAS3008 */
    const char *res =
        "0x000000000000e000 0x000000000000e0ff 0x0000000000040101\n"
        "0x00000000fb240000 0x00000000fb24ffff 0x0000000000140204\n"
        "0x0000000000000000 0x0000000000000000 0x0000000000000000\n"
        "0x00000000fb200000 0x00000000fb20ffff 0x0000000000140204\n";
    write_file("sim-sysfs/" PCI_ID "/resource", res, strlen(res));
    static uint8_t page[4096];
    write_file("sim-sysfs/" PCI_ID "/resource1", page, sizeof(page));
    write_file("sim-sysfs/" PCI_ID "/resource3", page, sizeof(page));

    S.dev_2208 = (device >= 0x80 && device <= 0x8f) || device == 0x5b;
    S.fl_cmdset = 3;
    for (int i = 0; i < FL_SIZE; i++)
        S.fl[i] = (uint8_t)(i * 13 + (i >> 9));
    for (int i = 0; i < 64; i++)
        S.fl_locked[i] = 1;
    fl_build_cfi();
}

static void set_flash_type(int cmdset)
{
    S.fl_cmdset = cmdset;
    if (cmdset == 2)
        memset(S.fl_locked, 0, sizeof(S.fl_locked));
    fl_build_cfi();
}

static int run(const char *op, const char *arg1, const char *arg2)
{
    char *argv[6] = { "lsirec", PCI_ID, (char *)op, (char *)arg1,
                      (char *)arg2, NULL };
    int argc = 3 + !!arg1 + !!arg2;
    fflush(stdout);
    return lsirec_main(argc, argv);
}

static int failures;

#define CHECK(cond, ...) do { \
    if (cond) { printf("  ok: " __VA_ARGS__); printf("\n"); } \
    else { printf("  FAIL: " __VA_ARGS__); printf("\n"); failures++; } \
} while (0)

static void test_roundtrip(const char *name, int gen, uint16_t device,
                           uint32_t cfg, int size)
{
    uint8_t want[SBR_SIZE_MAX], got[SBR_SIZE_MAX + 1];
    char sz[8];

    printf("== %s (SAS%d hw, device %04x, cfg %x, %d bytes)\n",
           name, gen, device, cfg, size);
    setup(gen, device, cfg, 1024);
    snprintf(sz, sizeof(sz), "%d", size);

    CHECK(run("readsbr", "out.bin", size == 256 ? NULL : sz) == 0,
          "readsbr succeeds");
    CHECK(read_file("out.bin", got, sizeof(got)) == (size_t)size &&
          !memcmp(got, S.mem, size), "read data matches EEPROM");

    for (int i = 0; i < size; i++)
        want[i] = (uint8_t)(0xa5 ^ i ^ (i >> 8));
    write_file("in.bin", want, size);
    CHECK(run("writesbr", "in.bin", NULL) == 0, "writesbr succeeds");
    CHECK(!memcmp(S.mem, want, size), "EEPROM now holds the file");
    CHECK(S.mem[size] == (uint8_t)(size * 7 + 3),
          "byte after the SBR untouched");
    CHECK(!(S.i2c_select & 0x800000), "I2C select released afterwards");
    CHECK(S.bad_access == 0, "no chip access without diag unlock");
}

static void test_flash(const char *name, int gen, uint16_t device,
                       int cmdset)
{
    static uint8_t want[FL_SIZE], got[FL_SIZE + 1];

    printf("== Flash: %s\n", name);
    setup(gen, device, 0x0, 1024);
    set_flash_type(cmdset);

    CHECK(run("readflash", "flash.bin", NULL) == 0, "readflash succeeds");
    CHECK(read_file("flash.bin", got, sizeof(got)) == FL_SIZE &&
          !memcmp(got, S.fl, FL_SIZE), "dump matches flash contents");
    CHECK(S.halted, "IOC halted for flash access");
    CHECK(S.max_win_base >= 0xFE000000 + FL_SIZE - WIN_SIZE,
          "window paged across the whole chip");

    CHECK(run("cleanflash", NULL, NULL) == 0, "cleanflash succeeds");
    int blank = 1;
    for (int i = 0; i < FL_SIZE; i++)
        blank &= S.fl[i] == 0xff;
    CHECK(blank, "flash is blank");

    for (int i = 0; i < FL_SIZE; i++)
        want[i] = (i & 0x3ff) < 0x200 ? (uint8_t)(i ^ (i >> 8)) : 0xff;
    write_file("img.bin", want, FL_SIZE);
    CHECK(run("writeflash", "img.bin", NULL) == 0, "writeflash succeeds");
    CHECK(!memcmp(S.fl, want, FL_SIZE), "flash holds the image");
    CHECK(S.fl_mode == F_READ, "flash left in read-array mode");

    /* Same image again: nothing to erase */
    S.n_erases = 0;
    CHECK(run("writeflash", "img.bin", NULL) == 0, "rewrite succeeds");
    CHECK(S.n_erases == 0, "identical image erases no block");

    /* One byte changed in the last block: only that block is erased,
       the rest of the flash is left alone */
    want[FL_SIZE - 3] ^= 0x5a;
    write_file("img.bin", want, FL_SIZE);
    S.n_erases = 0;
    CHECK(run("writeflash", "img.bin", NULL) == 0, "partial write succeeds");
    CHECK(S.n_erases == 1, "only the changed block erased (%d)", S.n_erases);
    CHECK(!memcmp(S.fl, want, FL_SIZE), "flash holds the changed image");

    /* Dry run changes nothing */
    want[0] ^= 0xa5;
    write_file("img.bin", want, FL_SIZE);
    setenv("LSIREC_FLASH_DRYRUN", "1", 1);
    S.n_erases = 0;
    CHECK(run("writeflash", "img.bin", NULL) == 0, "dry run succeeds");
    unsetenv("LSIREC_FLASH_DRYRUN");
    CHECK(S.n_erases == 0 && S.fl[0] != want[0], "dry run wrote nothing");
}


/* ---- mpt3sas control device model (Manufacturing pages 0 and 5) ---- */

static void mfg_init(void)
{
    uint8_t *p0 = S.mfg[0][0], *p5 = S.mfg[1][0];

    S.mfg_len[0] = 0x4C;
    p0[0] = 0x00; p0[1] = 0x4C / 4; p0[2] = 0; p0[3] = 0x29;
    memcpy(p0 + 0x04, "LSISAS3008", 10);
    memcpy(p0 + 0x14, "ALL", 3);
    memcpy(p0 + 0x1C, "SAS9300-8i", 10);

    S.mfg_len[1] = 0x110;
    p5[0] = 0x03; p5[1] = 0x110 / 4; p5[2] = 5; p5[3] = 0x29;
    p5[4] = 8;
    for (int i = 0; i < 8; i++) {
        uint64_t w = 0x5003048001b0d982ULL + i;
        memcpy(p5 + 0x10 + 16 * i, &w, 8);
    }
    /* two chained PCI ROM images: 80 KB x86 BIOS + 112 KB UEFI */
    memset(S.rom, 0xff, sizeof(S.rom));
    S.rom_len = 192 * 1024 + 100;
    for (int img = 0, off = 0; img < 2; img++) {
        int ilen = img ? 112 * 1024 : 80 * 1024;
        uint8_t *r = S.rom + off;
        for (int i = 2; i < ilen; i++)
            r[i] = (uint8_t)(i * 31 + img);
        r[0] = 0x55; r[1] = 0xAA; r[0x18] = 0x40; r[0x19] = 0;
        memcpy(r + 0x40, "PCIR", 4);
        r[0x44] = 0x00; r[0x45] = 0x10; r[0x46] = 0x97; r[0x47] = 0x00;
        r[0x50] = (ilen / 512) & 0xff; r[0x51] = (ilen / 512) >> 8;
        r[0x54] = img ? 3 : 0;
        r[0x55] = img ? 0x80 : 0;
        memcpy(r + 0x100, img ? "@(#)UEFI-18.00.00.00" : "@(#)MPT3BIOS-8.37.00.00", img ? 20 : 23);
        r[0x100 + (img ? 20 : 23)] = 0;
        off += ilen;
    }
    memcpy(S.mfg[0][1], S.mfg[0][0], sizeof(S.mfg[0][0]));
    memcpy(S.mfg[1][1], S.mfg[1][0], sizeof(S.mfg[1][0]));
}

static int sim_mpt_ioctl(int fd, unsigned long req, void *arg)
{
    struct mpt_ioctl_command *c = arg;
    uint8_t *mf = c->mf, *reply = c->reply_frame_buf_ptr;
    uint16_t status = 0;

    (void)fd;
    S.mpt_calls++;
    assert(req == MPT_IOCTL_COMMAND);
    if (mf[3] == MPI2_FUNCTION_FW_UPLOAD) {
        /* MPI 2.5 layout, as sas3flash sends it on a SAS3008 */
        uint32_t off, len;
        assert(c->data_sge_offset * 4 == 0x20);
        assert(!memcmp(mf + 0x04, "\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0", 20));
        memcpy(&off, mf + 0x18, 4);
        memcpy(&len, mf + 0x1C, 4);
        memset(reply, 0, c->max_reply_bytes);
        reply[3] = MPI2_FUNCTION_FW_UPLOAD;
        assert(c->data_in_size == len);
        if ((int)len > S.max_upload_chunk)
            S.max_upload_chunk = len;
        if (mf[0] != 0x02 || off > (uint32_t)S.rom_len) {
            status = 0x0002;                /* INVALID_FIELD */
        } else {
            uint32_t n = S.rom_len - off < len ? S.rom_len - off : len;
            memcpy(c->data_in_buf_ptr, S.rom + off, n);
            uint32_t actual = S.rom_len;
            memcpy(reply + 0x14, &actual, 4);
        }
        memcpy(reply + 0x0E, &status, 2);
        return 0;
    }
    assert(c->data_sge_offset * 4 == MPI2_CONFIG_REQ_SIZE);
    assert(mf[3] == MPI2_FUNCTION_CONFIG);

    int n = mf[0x16];
    int pg = n == 0 ? 0 : n == 5 ? 1 : -1;
    memset(reply, 0, c->max_reply_bytes);
    reply[3] = MPI2_FUNCTION_CONFIG;
    if ((mf[0x17] & 0x0f) != MPI2_CONFIG_PAGETYPE_MANUFACTURING || pg < 0 ||
        c->hdr.ioc_number != 3) {
        status = 0x0022;                    /* CONFIG_INVALID_PAGE */
    } else {
        uint8_t *cur = S.mfg[pg][0], *nv = S.mfg[pg][1];
        int len = S.mfg_len[pg];
        switch (mf[0]) {
        case MPI2_CONFIG_ACTION_PAGE_HEADER:
            break;
        case MPI2_CONFIG_ACTION_PAGE_READ_CURRENT:
        case MPI2_CONFIG_ACTION_PAGE_READ_NVRAM:
            assert(c->data_in_size == (uint32_t)len);
            memcpy(c->data_in_buf_ptr, mf[0] == 1 ? cur : nv, len);
            break;
        case MPI2_CONFIG_ACTION_PAGE_WRITE_NVRAM:
            assert(c->data_out_size == (uint32_t)len);
            if (S.mfg_refuse_write)
                status = 0x0020;            /* CONFIG_INVALID_ACTION */
            else
                memcpy(nv, c->data_out_buf_ptr, len);
            break;
        default:
            status = 0x0020;
        }
        memcpy(reply + 0x14, cur, 4);
    }
    memcpy(reply + 0x0E, &status, 2);
    return 0;
}

static void mfg_setup(int bound)
{
    char cmd[256];
    mfg_init();
    S.mfg_refuse_write = 0;
    S.mpt_calls = 0;
    snprintf(cmd, sizeof(cmd), "rm -rf sim-dev sim-sysfs/" PCI_ID "/host3 mfg0-*.bin mfg5-*.bin");
    assert(system(cmd) == 0);
    mkdir("sim-dev", 0755);
    write_file("sim-dev/mpt3ctl", "", 0);
    write_file("sim-dev/mpt2ctl", "", 0);
    if (bound) {
        mkdir("sim-sysfs/" PCI_ID "/host3", 0755);
        mkdir("sim-sysfs/" PCI_ID "/host3/scsi_host", 0755);
        mkdir("sim-sysfs/" PCI_ID "/host3/scsi_host/host3", 0755);
        write_file("sim-sysfs/" PCI_ID "/host3/scsi_host/host3/unique_id", "3\n", 2);
    }
}

static int count_backups(int n)
{
    char cmd[64];
    snprintf(cmd, sizeof(cmd), "ls mfg%d-*.bin >/dev/null 2>&1", n);
    return system(cmd) == 0;
}

static uint64_t mfg5_wwid(int which, int phy)
{
    uint64_t w;
    memcpy(&w, S.mfg[1][which] + 0x10 + 16 * phy, 8);
    return w;
}

static void test_mfg(void)
{
    static uint8_t before[2][2][512];
    uint8_t buf[512];

    printf("== Manufacturing pages: mfginfo reads through the control device\n");
    setup(3, 0x0097, 0x0, 1024);
    mfg_setup(1);
    CHECK(run("mfginfo", NULL, NULL) == 0, "mfginfo succeeds");
    CHECK(S.mpt_calls >= 4, "config requests sent (%d)", S.mpt_calls);
    CHECK(!S.halted, "IOC left running");

    printf("== setsasaddr writes every phy, counting up from the base\n");
    CHECK(run("setsasaddr", "50030057:0233ff00", NULL) == 0, "setsasaddr succeeds");
    int ok = 1;
    for (int i = 0; i < 8; i++)
        ok &= mfg5_wwid(1, i) == 0x500300570233ff00ULL + i;
    CHECK(ok, "NVRAM WWIDs are base+phy");
    CHECK(mfg5_wwid(0, 0) == 0x5003048001b0d982ULL, "current page untouched");
    CHECK(S.mfg[1][1][4] == 8 && S.mfg[1][1][0] == 3, "rest of the page kept");
    CHECK(count_backups(5), "old page 5 saved to a file");

    printf("== settracer writes BoardTracerNumber only\n");
    CHECK(run("settracer", "48335740", NULL) == 0, "settracer succeeds");
    CHECK(!memcmp(S.mfg[0][1] + 0x3C, "48335740\0\0\0\0\0\0\0\0", 16),
          "tracer in NVRAM");
    CHECK(!memcmp(S.mfg[0][1] + 0x1C, "SAS9300-8i", 10), "board name kept");
    CHECK(count_backups(0), "old page 0 saved to a file");

    printf("== setassembly writes BoardAssembly only\n");
    CHECK(run("setassembly", "A3C40174126", NULL) == 0, "setassembly succeeds");
    CHECK(!memcmp(S.mfg[0][1] + 0x2C, "A3C40174126\0\0\0\0\0", 16),
          "assembly in NVRAM");
    CHECK(!memcmp(S.mfg[0][1] + 0x3C, "48335740", 8), "tracer kept");

    printf("== Bad arguments are refused before anything is written\n");
    mfg_setup(1);
    memcpy(before, S.mfg, sizeof(before));
    CHECK(run("setsasaddr", "12345", NULL) != 0, "short address refused");
    CHECK(run("setsasaddr", "4003005702330000", NULL) != 0, "non-NAA5 refused");
    CHECK(run("setsasaddr", "500300570233ff0g", NULL) != 0, "non-hex refused");
    CHECK(run("settracer", "12345678901234567", NULL) != 0, "17 chars refused");
    CHECK(!memcmp(before, S.mfg, sizeof(before)), "pages untouched");

    printf("== A write the firmware refuses is reported\n");
    S.mfg_refuse_write = 1;
    CHECK(run("setsasaddr", "500300570233ff00", NULL) != 0, "setsasaddr fails");
    CHECK(!memcmp(before, S.mfg, sizeof(before)), "pages untouched");
    S.mfg_refuse_write = 0;

    printf("== readmfg / writemfg round trip\n");
    CHECK(run("readmfg", "5", "page5.bin") == 0, "readmfg succeeds");
    CHECK(read_file("page5.bin", buf, sizeof(buf)) == 0x110 &&
          !memcmp(buf, S.mfg[1][0], 0x110), "file holds page 5");
    buf[0x10] ^= 0x01;
    write_file("page5.bin", buf, 0x110);
    CHECK(run("writemfg", "5", "page5.bin") == 0, "writemfg succeeds");
    CHECK(!memcmp(S.mfg[1][1], buf, 0x110), "NVRAM holds the file");
    write_file("page5.bin", buf, 0x100);
    CHECK(run("writemfg", "5", "page5.bin") != 0, "wrong-size file refused");

    printf("== upload bios reads the whole region in chunks\n");
    {
        static uint8_t got[sizeof(S.rom)];
        S.max_upload_chunk = 0;
        CHECK(run("upload", "bios", "rom.bin") == 0, "upload succeeds");
        CHECK(read_file("rom.bin", got, sizeof(got)) == (size_t)S.rom_len &&
              !memcmp(got, S.rom, S.rom_len), "file matches the region");
        CHECK(S.max_upload_chunk <= UPLOAD_CHUNK, "chunks <= %d (%d)",
              UPLOAD_CHUNK, S.max_upload_chunk);
        CHECK(run("upload", "fw", "rom.bin") != 0, "refused region reported");
        CHECK(run("upload", "nonsense", "rom.bin") != 0, "unknown region refused");
        assert(system("rm -f rom.bin") == 0);
    }

    printf("== Without a bound driver nothing is sent\n");
    mfg_setup(0);
    CHECK(run("mfginfo", NULL, NULL) != 0, "mfginfo fails");
    CHECK(S.mpt_calls == 0, "no requests sent");
    assert(system("rm -rf sim-dev mfg0-*.bin mfg5-*.bin page5.bin") == 0);
}

int main(void)
{
    /* CP400i (SAS3008 iMR), the case that motivated this */
    test_roundtrip("Fujitsu CP400i", 3, 0x005f, 0x0, 256);
    test_roundtrip("SAS3008 IT, 512-byte SBR", 3, 0x0097, 0x0, 512);
    test_roundtrip("SAS3108 MR, EEPROM at 0x54", 3, 0x005d, 0x2, 256);
    test_roundtrip("SAS2008 (unchanged path)", 2, 0x0072, 0x0, 256);
    test_roundtrip("SAS2308 16-bit EEPROM", 2, 0x0087, 0x8, 512);

    printf("== SAS2 8-bit EEPROM refuses 512 bytes\n");
    setup(2, 0x0072, 0x0, 256);
    CHECK(run("readsbr", "out.bin", "512") != 0, "readsbr 512 fails");
    CHECK(!(S.i2c_select & 0x800000), "I2C select released after error");

    printf("== Wrong layout on SAS3 hardware does not reach the EEPROM\n");
    setup(3, 0x0097, 0x0, 1024);
    setenv("LSIREC_GEN", "2", 1);
    CHECK(run("readsbr", "out.bin", NULL) != 0, "readsbr fails cleanly");
    unsetenv("LSIREC_GEN");

    printf("== LSIREC_GEN=3 on an unknown device ID\n");
    setup(3, 0x1234, 0x0, 1024);
    setenv("LSIREC_GEN", "3", 1);
    CHECK(run("readsbr", "out.bin", NULL) == 0, "readsbr succeeds");
    unsetenv("LSIREC_GEN");

    printf("== SAS3.5 is refused\n");
    setup(3, 0x00af, 0x0, 1024);
    CHECK(run("info", NULL, NULL) != 0, "SAS3408 rejected");

    printf("== Bad SBR file size is refused before touching the bus\n");
    setup(3, 0x005f, 0x0, 1024);
    uint8_t junk[300] = { 0 };
    write_file("in.bin", junk, sizeof(junk));
    uint8_t before[1024];
    memcpy(before, S.mem, sizeof(before));
    CHECK(run("writesbr", "in.bin", NULL) != 0, "300-byte file rejected");
    CHECK(!memcmp(before, S.mem, sizeof(before)), "EEPROM untouched");

    printf("== Verify catches a write that did not stick\n");
    setup(3, 0x005f, 0x0, 1024);
    S.write_protect = 1;
    uint8_t want[256];
    for (int i = 0; i < 256; i++)
        want[i] = (uint8_t)~S.mem[i];
    write_file("in.bin", want, sizeof(want));
    CHECK(run("writesbr", "in.bin", NULL) != 0, "writesbr reports failure");
    CHECK(!(S.i2c_select & 0x800000), "I2C select released after error");

    test_flash("SAS3008 iMR (CP400i), Intel flash", 3, 0x005f, 3);
    test_flash("SAS3108, AMD flash", 3, 0x005d, 2);
    test_flash("SAS2008, Intel flash", 2, 0x0072, 3);
    test_flash("SAS2308, AMD flash", 2, 0x0087, 2);

    printf("== Flash: wrong layout on SAS3 hardware is refused before erasing\n");
    setup(3, 0x0097, 0x0, 1024);
    {
        static uint8_t before[FL_SIZE];
        memcpy(before, S.fl, FL_SIZE);
        setenv("LSIREC_GEN", "2", 1);
        CHECK(run("cleanflash", NULL, NULL) != 0, "cleanflash fails");
        unsetenv("LSIREC_GEN");
        CHECK(!memcmp(before, S.fl, FL_SIZE), "flash untouched");
    }

    printf("== Flash: writeflash with a wrong-size image is refused\n");
    setup(3, 0x005f, 0x0, 1024);
    {
        static uint8_t before[FL_SIZE];
        memcpy(before, S.fl, FL_SIZE);
        uint8_t small[4096];
        memset(small, 0, sizeof(small));
        write_file("img.bin", small, sizeof(small));
        CHECK(run("writeflash", "img.bin", NULL) != 0, "writeflash fails");
        CHECK(!memcmp(before, S.fl, FL_SIZE), "flash untouched");
    }

    printf("== Flash: a block that will not unlock is reported\n");
    setup(3, 0x005f, 0x0, 1024);
    S.lock_stuck = 1;
    CHECK(run("cleanflash", NULL, NULL) != 0, "cleanflash fails");

    test_mfg();

    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED",
           failures, failures == 1 ? "" : "s");
    return !!failures;
}
