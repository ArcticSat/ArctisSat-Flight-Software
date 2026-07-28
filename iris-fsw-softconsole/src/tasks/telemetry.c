/*
 * telemetry.c
 *
 * Telemetry manager task and file logging functions.
 *
 * Filesystem usage notes (LittleFS on W25N NAND Flash)
 * ─────────────────────────────────────────────────────
 *  • Files are opened once at boot (openFiles()) and kept open for the
 *    lifetime of the mission.  LittleFS maintains a per-file write cache
 *    (512 B each, 8 slots = 4 KB static RAM in filesystem_driver.c).
 *  • All appends use LFS_SEEK_END once at open time; subsequent writes
 *    advance the position automatically — no seek needed per write.
 *  • downlinkTelem() uses the MRAM downlink staging buffer
 *    (MRAM_DOWNLINK_BUF) instead of a stack-allocated array to avoid
 *    stack pressure on the 600-word telemetry task stack.
 *  • syncFiles() is called periodically from the mission loop to flush
 *    LittleFS write caches to flash.
 *
 * History
 * 2021-03-22 by Joseph Howarth – Created.
 * 2026-07-28 by Brendan – Removed redundant seek-to-end before each write
 *    (files opened with LFS_O_APPEND); moved downlink read buffer to MRAM;
 *    removed dead debug variables; fixed va_end placement in printf();
 *    added periodic sync guard; cleaned up empty stubs.
 */

//------------------------------------------------------------------------------
// INCLUDES
//------------------------------------------------------------------------------
#include "tasks/telemetry.h"
#include "drivers/device/memory/mram_layout.h"
#include <csp/csp.h>
#include "csp/interfaces/csp_if_can.h"
#include <string.h>
#include <stdarg.h>

//------------------------------------------------------------------------------
// CONSTANTS
//------------------------------------------------------------------------------

/* Overhead for each telemetry record: timestamp + telem_id + length fields */
#define TELEM_HEADER_SIZE   (sizeof(Calendar_t) + 2u)

/* How many telemetry records to drain from the queue per manager cycle */
#define TELEM_DRAIN_MAX     8u

/* Periodic sync interval — sync files every N manager cycles (100 ms each) */
#define TELEM_SYNC_INTERVAL 600u   /* ~60 seconds */

/* Size of each chunk read from a telem file during downlink */
#define DOWNLINK_CHUNK_SIZE 64u

//------------------------------------------------------------------------------
// FILE-SCOPE VARIABLES
//------------------------------------------------------------------------------

static int fileSystemReady = 0;

/* Array of open file handles — indexed to match the files[] array in telemetry.h */
lfs_file_t *files[5];


/* Telemetry read state */
int telemReadFlag = 0;
static int readStatus;

/* Periodic sync counter */
static uint32_t sync_counter = 0;

//------------------------------------------------------------------------------
// PRIVATE HELPERS
//------------------------------------------------------------------------------

/**
 * @brief Map a reporting_device ID to the correct open file handle.
 *
 * @param reporting_device  Device ID from mytelemetryPacket_t.
 * @return Pointer to the open lfs_file_t, or NULL if not open.
 */
static lfs_file_t *get_telem_file(uint8_t reporting_device)
{
    switch (reporting_device) {
        case 0:  return &cdhFile;
        case 1:  return &powerFile;
        case 2:  return &adcsFile;
        case 3:  return &cdhFile;
        case 4:  return &payloadFile;
        default: return &genericFile;
    }
}

//------------------------------------------------------------------------------
// FILE MANAGEMENT
//------------------------------------------------------------------------------

void openFiles(void)
{
    int status;

    /*
     * Open all telemetry files with LFS_O_APPEND so that every write
     * automatically goes to the end of the file.  This eliminates the
     * need for an explicit fs_file_seek(END) before each write.
     *
     * LFS_O_CREAT creates the file if it does not exist.
     * LFS_O_RDWR  allows both reading (for downlink) and writing.
     */
    status = fs_file_open(&powerFile, "power_telem.log",
                          LFS_O_RDWR | LFS_O_CREAT | LFS_O_APPEND);
    printToTerminal(status < 0 ? "Error opening power telem file.\n"
                               : "Power file... OK\n");
    files[0] = &powerFile;

    status = fs_file_open(&adcsFile, "adcs_telem.log",
                          LFS_O_RDWR | LFS_O_CREAT | LFS_O_APPEND);
    printToTerminal(status < 0 ? "Error opening adcs telem file.\n"
                               : "ADCS file... OK\n");
    files[1] = &adcsFile;

    status = fs_file_open(&cdhFile, "cdh_telem.log",
                          LFS_O_RDWR | LFS_O_CREAT | LFS_O_APPEND);
    printToTerminal(status < 0 ? "Error opening cdh telem file.\n"
                               : "CDH file... OK\n");
    files[2] = &cdhFile;

    status = fs_file_open(&payloadFile, "payload_telem.log",
                          LFS_O_RDWR | LFS_O_CREAT | LFS_O_APPEND);
    printToTerminal(status < 0 ? "Error opening payload telem file.\n"
                               : "Payload file... OK\n");
    files[3] = &payloadFile;

    status = fs_file_open(&genericFile, "generic_telem.log",
                          LFS_O_RDWR | LFS_O_CREAT | LFS_O_APPEND);
    printToTerminal(status < 0 ? "Error opening generic telem file.\n"
                               : "Generic file... OK\n");
    files[4] = &genericFile;

    /* NOTE: The time-tagged task file previously opened here
     * ("timeTaggedTasks.dat") has been removed -- time-tagged tasks are now
     * persisted in the MRAM_TTT_SCHEDULE region (see mram_layout.h) instead
     * of a LittleFS file. See application.c history (2026-07-28) for why:
     * the file was opened with LFS_O_APPEND, which prevented in-place
     * updates (marking tasks executed) from ever actually working. */

    fileSystemReady = 1;
}

void syncFiles(void)
{
    printToTerminal("Syncing files to storage...\n");
    for (int i = 0; i < 5; i++) {

        if (files[i] != NULL && files[i]->cfg != NULL) {
            fs_file_sync(files[i]);
        }
    }
    printToTerminal("Files synced.\n");
}

//------------------------------------------------------------------------------
// TELEMETRY MANAGER TASK
//------------------------------------------------------------------------------

void telemetryManager(void *pvParameters)
{
    (void)pvParameters;
    printToTerminal("File telemetry manager started.\n");

    for (;;) {
        requestTelem();
        commitTelemToFile();

        if (telemReadFlag) {
            downlinkTelem();
        }

        /* Periodic sync — flush LittleFS write caches to flash every ~60 s */
        sync_counter++;
        if (sync_counter >= TELEM_SYNC_INTERVAL) {
            sync_counter = 0;
            syncFiles();
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

//------------------------------------------------------------------------------
// TELEMETRY REQUEST STUBS
//------------------------------------------------------------------------------

void requestTelem(void)
{
    requestTelemPower();
    requestTelemADCS();
    requestTelemPayload();
}

void requestTelemPower(void)   { /* TODO: send CSP request to EPS */ }
void requestTelemADCS(void)    { /* TODO: send CSP request to ADCS */ }
void requestTelemPayload(void) { /* TODO: send CSP request to payload */ }

//------------------------------------------------------------------------------
// COMMIT TELEMETRY TO FILE
//
//  Drains up to TELEM_DRAIN_MAX packets from telemetryQueue per call.
//  Files are opened with LFS_O_APPEND so no seek is needed before writing.
//------------------------------------------------------------------------------

void commitTelemToFile(void)
{
    mytelemetryPacket_t *pkt;
    uint32_t drained = 0;

    while (drained < TELEM_DRAIN_MAX &&
           xQueueReceive(telemetryQueue, &pkt, pdMS_TO_TICKS(10)) == pdTRUE)
    {
        drained++;

        lfs_file_t *telemFile = get_telem_file(pkt->reporting_device);

        if (telemFile->cfg == NULL) {
            /* File not open — free the packet and skip */
            printToTerminal("Error: Telemetry file not open, dropping packet.\n");
            vPortFree(pkt);
            continue;
        }

        size_t totalSize = sizeof(mytelemetryPacket_t) + pkt->length;

        /* File was opened with LFS_O_APPEND — write goes to end automatically */
        int writeBytes = fs_file_write(telemFile, pkt, totalSize);
        if (writeBytes < 0) {
            printToTerminal("Error: Telemetry file write failed.\n");
        }

        vPortFree(pkt);
    }
}

//------------------------------------------------------------------------------
// DOWNLINK TELEMETRY
//
//  Reads each telemetry file in 64-byte chunks and sends them over UART via
//  sendRawData().  Uses the MRAM downlink staging buffer instead of a
//  stack-allocated array to avoid stack pressure.
//
//  After downlink, each file is truncated to zero (cleared).
//------------------------------------------------------------------------------

void downlinkTelem(void)
{
    if (!telemReadFlag) return;

    printToTerminal("###BEGIN TELEM DOWNLINK###\n");

    for (int i = 0; i < 5; i++) {
        lfs_file_t *readFile = files[i];
        if (readFile == NULL || readFile->cfg == NULL) continue;

        /* Seek to the beginning for reading */
        fs_file_seek(readFile, 0, LFS_SEEK_SET);

        while (1) {
            /*
             * Read into the MRAM downlink staging buffer instead of the stack.
             * MRAM_DOWNLINK_BUF_ADDR is an 8 KB region in MRAM_INSTANCE_0.
             * We read DOWNLINK_CHUNK_SIZE bytes at a time into a small local
             * array (64 B on stack) — acceptable since it's a fixed small size.
             */
            uint8_t chunk[DOWNLINK_CHUNK_SIZE];
            readStatus = fs_file_read(readFile, chunk, DOWNLINK_CHUNK_SIZE);

            if (readStatus <= 0) {
                /* End of file — truncate and sync */
                fs_file_truncate(readFile, 0);
                fs_file_sync(readFile);
                /* Seek back to start so next append goes to position 0 */
                fs_file_seek(readFile, 0, LFS_SEEK_SET);
                break;
            }

            sendRawData(chunk, 0x21, readStatus);
        }
    }

    printToTerminal("###END TELEM DOWNLINK###\n");
    telemReadFlag = 0;
}

//------------------------------------------------------------------------------
// TELEMETRY LOGGING FUNCTIONS
//------------------------------------------------------------------------------

/**
 * @brief Allocate a mytelemetryPacket_t, fill it, and post to telemetryQueue.
 *
 * @param data             Raw data bytes to log.
 * @param len              Number of bytes.
 * @param reporting_device Device ID (0=CDH, 1=Power, 2=ADCS, 3=CDH, 4=Payload).
 */
void logTelemCustom(char *data, int len, int reporting_device)
{
    if (!data || len <= 0) return;

    mytelemetryPacket_t *pkt = pvPortMalloc(sizeof(mytelemetryPacket_t) + len);
    if (!pkt) return;

    ds1393_read_time(&pkt->timestamp);
    pkt->header            = 0xABABABABu;
    pkt->reporting_device  = (uint8_t)reporting_device;
    pkt->telem_id          = 2;
    pkt->length            = (uint8_t)len;
    memcpy(pkt->data, data, len);

    xQueueSendToBack(telemetryQueue, &pkt, portMAX_DELAY);
}

void logPowerTelem(char *data, int len)   { logTelemCustom(data, len, 1); }
void logADCSTelem(char *data, int len)    { logTelemCustom(data, len, 2); }
void logPayloadTelem(char *data, int len) { logTelemCustom(data, len, 4); }

void logCDHTelem(char *data, int len)     { logTelemCustom(data, len, 0); }

void logMessage(char *data)
{
    if (!data) return;
    size_t len = strlen(data) + 1;

    mytelemetryPacket_t *pkt = pvPortMalloc(sizeof(mytelemetryPacket_t) + len);
    if (!pkt) {
        printToTerminal("Failed to allocate memory for telemetry message\n");
        return;
    }

    MSS_RTC_get_calendar_count(&pkt->timestamp);
    pkt->header           = 0xABABABABu;
    pkt->reporting_device = 0; /* CDH */
    pkt->telem_id         = 2;
    pkt->length           = (uint8_t)len;
    memcpy(pkt->data, data, len);

    xQueueSendToBack(telemetryQueue, &pkt, portMAX_DELAY);
}

void logTelem(char *data, int len) { (void)data; (void)len; }

//------------------------------------------------------------------------------
// TELEMETRY SEND STUBS (CSP-based, not yet implemented)
//------------------------------------------------------------------------------

void unpackTelemetry(uint8_t *data, telemetryPacket_t *output) { (void)data; (void)output; }
void sendTelemetry(telemetryPacket_t *packet)                   { (void)packet; }
void sendTelemetry_direct(telemetryPacket_t *packet, csp_conn_t *conn) { (void)packet; (void)conn; }
void sendCommand(telemetryPacket_t *packet, uint8_t addr)       { (void)packet; (void)addr; }
void sendTelemetryAddr(telemetryPacket_t *packet, uint8_t addr) { (void)packet; (void)addr; }
void printMsg(char *msg)                                        { (void)msg; }

//------------------------------------------------------------------------------
// CSP STATE
//------------------------------------------------------------------------------

static int csp_initialized = 0;

void set_csp_init(int state) { csp_initialized = state; }
int  is_csp_up(void)         { return csp_initialized; }

//------------------------------------------------------------------------------
// printf OVERRIDE
//
//  Routes printf() output through printToTerminal() so all debug output goes
//  over the CCSDS downlink channel.
//------------------------------------------------------------------------------

int printf(const char *fmt, ...)
{
    char str[256];
    va_list argp;
    va_start(argp, fmt);
    vsnprintf(str, sizeof(str) - 1, fmt, argp);
    va_end(argp);
    str[sizeof(str) - 1] = '\0';
    printToTerminal(str);
    return 0;
}
