/*
 * Host-side simulation test for lsirec.
 *
 * Builds lsirec.c against a register-level model of the parts it touches:
 * the MPI diag unlock, the DIAG_RW window into the chip address space, the
 * DCR window, the bit-banged I2C pins and a 24Cxx-style SBR EEPROM. The model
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
#define main lsirec_main
#include "../lsirec.c"
#undef main

#include <assert.h>

/* ---- chip model ---- */

static struct {
    int gen;                    /* hardware generation being simulated */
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
} S;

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
        return MPI2_DOORBELL_READY;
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
        if (S.diag & MPI2_DIAG_WRITE_ENABLE)
            S.diag = (S.diag & MPI2_DIAG_WRITE_ENABLE) |
                     (data & ~MPI2_DIAG_WRITE_ENABLE);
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
        if (S.rw_low == CHIP_I2C_RESET && (data & 1)) {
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
        "0x0000000000000000 0x0000000000000000 0x0000000000000000\n";
    write_file("sim-sysfs/" PCI_ID "/resource", res, strlen(res));
    static uint8_t page[4096];
    write_file("sim-sysfs/" PCI_ID "/resource1", page, sizeof(page));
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

    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED",
           failures, failures == 1 ? "" : "s");
    return !!failures;
}
