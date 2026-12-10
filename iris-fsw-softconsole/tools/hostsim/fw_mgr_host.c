// Host build of the real firmware update manager (src/tasks/fw_update_mgr.c), for tools/sim_ota.py.
//
// The manager's source is compiled unchanged; the hardware and RTOS below it are replaced:
//   program flash  -> a 2 MB byte array saved to <dir>/progflash.bin (NOR rules: erase to 0xFF,
//                     programming can only clear bits, page program wraps within its 256-octet page)
//   littlefs       -> ordinary files in <dir>/fs
//   MRAM           -> reboot reason in <dir>/reboot_reason
//   IAP            -> records the programmed image's CRC as the "running design" and exits with
//                     code 3 (the CDH resets); authenticate compares against it
//   comms_send_*   -> "tm <apid> <hex>" lines on stdout
//
// Protocol on stdin, one command per line; every command is answered with zero or more "tm" lines
// then "ok":
//   tc <cmd hex> <args hex|->     run one CDH_FW_* TC through fwHandleTc()
//   tick <ms>                     advance the clock and run fwPeriodic()
//   desver <slot> <ver>           setFwDesignVer() (legacy CDH_FW_SET_DESVER_CMD)
//   quit
//
// Build (see sim_ota.py, which does this for you):
//   gcc -std=gnu99 -DMSS_CAN_USER_ISR <firmware include paths> tools/hostsim/fw_mgr_host.c
//       Libraries/libcrc/src/crc32.c src/drivers/protocol/comms_link.c -o fw_mgr_host
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <errno.h>

// The manager's debug printf goes to stderr so it doesn't mix with the protocol on stdout.
#define printf fw_host_printf
#include "../../src/tasks/fw_update_mgr.c"
#undef printf
int fw_host_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vfprintf(stderr, fmt, ap);
    va_end(ap);
    return n;
}

//------------------------------------------------------------------------------
// Clock and RTOS
//------------------------------------------------------------------------------
static uint32_t g_ms;
TickType_t xTaskGetTickCount(void) { return (TickType_t)g_ms; }
void vTaskDelay(const TickType_t t) { g_ms += (uint32_t)t; }
QueueHandle_t xQueueGenericCreate(const UBaseType_t a, const UBaseType_t b, const uint8_t c)
{ (void)a; (void)b; (void)c; return (QueueHandle_t)1; }
BaseType_t xQueueGenericReset(QueueHandle_t q, BaseType_t n) { (void)q; (void)n; return pdPASS; }
BaseType_t xQueueGenericSend(QueueHandle_t q, const void * const p, TickType_t t, const BaseType_t c)
{ (void)q; (void)p; (void)t; (void)c; return pdFALSE; }
BaseType_t xQueueGenericReceive(QueueHandle_t q, void * const p, TickType_t t, const BaseType_t c)
{ (void)q; (void)p; (void)t; (void)c; return pdFALSE; }

//------------------------------------------------------------------------------
// State directory
//------------------------------------------------------------------------------
static char g_dir[400];
static char *path_in(const char *sub, const char *name)
{
    static char p[2][600];
    static int k;
    k ^= 1;
    snprintf(p[k], sizeof(p[k]), "%s/%s%s%s", g_dir, sub, *sub ? "/" : "", name);
    return p[k];
}

//------------------------------------------------------------------------------
// Program flash (W25Q16, 2 MB)
//------------------------------------------------------------------------------
#define PF_SIZE 0x200000u
static uint8_t g_pf[PF_SIZE];
static int g_pf_dirty;
static FlashDev_t g_pfdev = { NULL, PF_SIZE, 256, 4096, PROGRAM_FLASH };
static FlashDev_t g_dfdev = { NULL, 0, 0, 0, DATA_FLASH };
FlashDev_t *flash_devices[NUM_FLASH_DEVICES] = { &g_dfdev, &g_pfdev };

static void pf_load(void)
{
    memset(g_pf, 0xFF, sizeof(g_pf));
    FILE *f = fopen(path_in("", "progflash.bin"), "rb");
    if (f) { fread(g_pf, 1, sizeof(g_pf), f); fclose(f); }
}
static void pf_save(void)
{
    if (!g_pf_dirty) return;
    FILE *f = fopen(path_in("", "progflash.bin"), "wb");
    if (f) { fwrite(g_pf, 1, sizeof(g_pf), f); fclose(f); }
    g_pf_dirty = 0;
}

FlashStatus_t flash_read(FlashDev_t *d, uint32_t a, uint8_t *buf, uint32_t n)
{
    if (d != &g_pfdev || a + n > PF_SIZE) return FLASH_INVALID_ADDRESS;
    memcpy(buf, &g_pf[a], n);
    return FLASH_OK;
}
FlashStatus_t flash_write(FlashDev_t *d, uint32_t a, uint8_t *buf, uint32_t n)
{
    if (d != &g_pfdev || a >= PF_SIZE) return FLASH_INVALID_ADDRESS;
    // W25Q page program: the address wraps within its 256-octet page; bits can only be cleared.
    uint32_t page = a & ~0xFFu;
    for (uint32_t i = 0; i < n; i++) {
        uint32_t addr = page | ((a + i) & 0xFFu);
        g_pf[addr] &= buf[i];
    }
    g_pf_dirty = 1;
    return FLASH_OK;
}
FlashStatus_t flash_erase(FlashDev_t *d, uint32_t a)
{
    if (d != &g_pfdev || a >= PF_SIZE) return FLASH_INVALID_ADDRESS;
    memset(&g_pf[a & ~0xFFFu], 0xFF, 4096);
    g_pf_dirty = 1;
    g_ms += 45;     // typical 4 KB sector erase
    return FLASH_OK;
}

//------------------------------------------------------------------------------
// SPI directory, IAP, watchdog, MRAM
//------------------------------------------------------------------------------
void update_spi_dir(uint8_t version, uint16_t design_ver)
{
    uint8_t dir[13];
    memcpy(dir, g_pf, 13);
    memcpy(&dir[version ? 10 : 4], &design_ver, 2);
    flash_erase(&g_pfdev, 0);
    flash_write(&g_pfdev, 0, dir, 13);
}

static uint32_t pf_crc(uint32_t addr, uint32_t size)
{
    uint32_t c = 0;
    checksum_program_flash_area(&c, addr, size);
    return c;
}

static uint32_t read_u32_file(const char *name, uint32_t dflt)
{
    uint32_t v = dflt;
    FILE *f = fopen(path_in("", name), "rb");
    if (f) { if (fread(&v, 4, 1, f) != 1) v = dflt; fclose(f); }
    return v;
}
static void write_u32_file(const char *name, uint32_t v)
{
    FILE *f = fopen(path_in("", name), "wb");
    if (f) { fwrite(&v, 4, 1, f); fclose(f); }
}

int authenticate_firmware(uint8_t version, uint16_t *design_ver)
{
    // The "running design" is the image IAP programmed last. Authenticate succeeds when the
    // image in program flash at that slot is the one running.
    uint32_t running = read_u32_file("running_crc", 0);
    uint32_t size    = read_u32_file("running_size", 0);
    uint32_t addr    = version ? FIRMWARE_UPDATE_ADDRESS : FIRMWARE_GOLDEN_ADDRESS;
    if (design_ver) *design_ver = (uint16_t)read_u32_file("running_designver", 0);
    if (size == 0) return -1;
    return pf_crc(addr, size) == running ? 0 : -2;
}

int initiate_firmware_update(uint8_t version)
{
    uint32_t addr = version ? FIRMWARE_UPDATE_ADDRESS : FIRMWARE_GOLDEN_ADDRESS;
    uint32_t size = fwFiles[version].filesize;
    if (getenv("FWSIM_IAP_FAIL")) return -7;
    write_u32_file("running_crc", pf_crc(addr, size));
    write_u32_file("running_size", size);
    write_u32_file("running_designver", fwFiles[version].designver);
    pf_save();
    printf("iap %u\n", (unsigned)version);
    printf("ok\n");
    fflush(stdout);
    exit(3);    // the CDH resets
}

void start_stop_external_wd(uint8_t s) { (void)s; }

int getLastRebootReason(uint8_t *r) { *r = (uint8_t)read_u32_file("reboot_reason", REBOOT_UNKNOWN); return MEM_MGR_OK; }
int setLastRebootReason(uint8_t r)  { write_u32_file("reboot_reason", r); return MEM_MGR_OK; }

//------------------------------------------------------------------------------
// Filesystem on host files. The FILE* lives in lfs_file_t.next.
//------------------------------------------------------------------------------
int fs_file_open(lfs_file_t *file, const char *path, int flags)
{
    const char *mode;
    FILE *f;
    if ((flags & 3) == LFS_O_RDONLY) mode = "rb";
    else if (flags & LFS_O_TRUNC)    mode = "w+b";
    else                              mode = "r+b";
    f = fopen(path_in("fs", path), mode);
    if (!f && (flags & LFS_O_CREAT)) f = fopen(path_in("fs", path), "w+b");
    if (!f) return -2;  // LFS_ERR_NOENT
    file->next = (struct lfs_file *)f;
    return 0;
}
int fs_file_close(lfs_file_t *file) { if (file->next) fclose((FILE *)file->next); file->next = NULL; return 0; }
lfs_ssize_t fs_file_read(lfs_file_t *file, void *b, lfs_size_t n) { return (lfs_ssize_t)fread(b, 1, n, (FILE *)file->next); }
lfs_ssize_t fs_file_write(lfs_file_t *file, const void *b, lfs_size_t n)
{
    if (getenv("FWSIM_FS_FULL")) return -28;    // LFS_ERR_NOSPC
    return (lfs_ssize_t)fwrite(b, 1, n, (FILE *)file->next);
}
lfs_soff_t fs_file_seek(lfs_file_t *file, lfs_soff_t off, int whence) { return fseek((FILE *)file->next, off, whence) == 0 ? off : -1; }
int fs_file_size_from_path(char *path)
{
    FILE *f = fopen(path_in("fs", path), "rb");
    if (!f) return 0;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fclose(f);
    return (int)n;
}
int fs_remove(const char *path) { remove(path_in("fs", path)); return 0; }
int fs_rename(const char *a, const char *b)
{
    char pa[600];
    snprintf(pa, sizeof(pa), "%s", path_in("fs", a));
    remove(path_in("fs", b));
    return rename(pa, path_in("fs", b)) == 0 ? 0 : -1;
}
int fs_copy_file(char *a, char *b)
{
    FILE *fa = fopen(path_in("fs", a), "rb");
    if (!fa) return -1;
    FILE *fb = fopen(path_in("fs", b), "wb");
    if (!fb) { fclose(fa); return -1; }
    char buf[4096];
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), fa)) > 0) fwrite(buf, 1, n, fb);
    fclose(fa); fclose(fb);
    return 0;
}
int fs_mount(void) { return 0; }
int fs_unmount(void) { return 0; }

//------------------------------------------------------------------------------
// Downlink
//------------------------------------------------------------------------------
int comms_send_tm(uint16_t apid, const uint8_t *data, uint16_t len)
{
    printf("tm %03x ", apid);
    for (uint16_t i = 0; i < len; i++) printf("%02x", data[i]);
    printf("\n");
    return 0;
}
int comms_send_reply(uint8_t cmd_id, uint8_t status, const uint8_t *data, uint16_t len)
{
    uint8_t buf[CLINK_DATA_MAX];
    buf[0] = cmd_id;
    buf[1] = status;
    if (len) memcpy(&buf[2], data, len);
    return comms_send_tm(CLINK_APID_CDH_TM, buf, (uint16_t)(len + 2));
}
int comms_tm_flush(uint32_t t) { (void)t; return 0; }

//------------------------------------------------------------------------------
// Driver
//------------------------------------------------------------------------------
static int unhex(const char *s, uint8_t *out, int max)
{
    int n = 0;
    if (!s || strcmp(s, "-") == 0) return 0;
    while (s[0] && s[1] && n < max) {
        unsigned v;
        if (sscanf(s, "%2x", &v) != 1) break;
        out[n++] = (uint8_t)v;
        s += 2;
    }
    return n;
}

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: fw_mgr_host <state dir>\n"); return 2; }
    snprintf(g_dir, sizeof(g_dir), "%s", argv[1]);
    setvbuf(stdout, NULL, _IOFBF, 1 << 16);
    pf_load();

    fwStartup();
    fwPeriodic();
    pf_save();
    printf("ok\n");
    fflush(stdout);

    char line[2048];
    static fwTc_t t;
    while (fgets(line, sizeof(line), stdin)) {
        char *cmd = strtok(line, " \r\n");
        if (!cmd) continue;
        if (strcmp(cmd, "tc") == 0) {
            char *id = strtok(NULL, " \r\n");
            char *args = strtok(NULL, " \r\n");
            t.cmd = (uint8_t)strtoul(id, NULL, 16);
            t.len = (uint16_t)unhex(args, t.args, sizeof(t.args));
            fwHandleTc(&t);
        } else if (strcmp(cmd, "tick") == 0) {
            g_ms += (uint32_t)strtoul(strtok(NULL, " \r\n"), NULL, 10);
            fwPeriodic();
        } else if (strcmp(cmd, "desver") == 0) {
            uint8_t slot = (uint8_t)strtoul(strtok(NULL, " \r\n"), NULL, 10);
            setFwDesignVer(slot, (uint8_t)strtoul(strtok(NULL, " \r\n"), NULL, 10));
        } else if (strcmp(cmd, "quit") == 0) {
            pf_save();
            return 0;
        }
        pf_save();
        printf("ok\n");
        fflush(stdout);
    }
    pf_save();
    return 0;
}
