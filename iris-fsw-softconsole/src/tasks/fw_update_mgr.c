//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// IrisSat 2019-2022
//
// Repository:
//  IrisSat-Flight-Software
//
// File Description:
//  Firmware Update Manager Module. Command layouts are in fw_update_mgr.h.
//
//  Flow (CDH_FW_* TCs through COMMS, processed in order by this task):
//    IDLE --RX_FW--> RX_FW --BLOCKs...--> (all blocks in, CRC-32 OK) --> IDLE   image committed to its slot
//    IDLE --PRE_VER--> verify all images --> IDLE
//    IDLE --ARM--> PRE_VERIFY --> ARMED --EXECUTE--> UPDATE --EXECUTE_CONFIRM--> CONFIRMED: IAP + reset
//    boot after OTA --> POST_VERIFY --> IDLE
//
//  Where the blocks go: blocks may arrive in any order and over several passes, and littlefs can't
//  write into the middle of a file without rewriting the rest of it. So blocks are written straight
//  into the slot's area of program flash (NOR, random access), which this module already treats as a
//  copy of the image in the filesystem: PRE_VERIFY rewrites it whenever it doesn't match. When the
//  last block is in, the CRC-32 is checked there, and the image is copied into the filesystem.
//  While an upload is in progress, that slot of program flash holds no valid image: the SPI directory
//  entry is zeroed for that time, and the old image is copied back if the upload is cancelled or the
//  CDH reboots before it finishes.
//
// History
// 2022-05  Joseph Howarth
// 2026-12  Brendan
// - Block-based upload over the COMMS link (COMMS-CDH Link ICD Draft D proposal 9.1): blocks into
//   program flash with a bitmap, missing-range status, CRC-32 check, commit to the filesystem.
//   Commands queued to and processed by this task; replies with a status octet (ICD 9.3).
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

#include <stdio.h>
#include <string.h>

#include "tasks/fw_update_mgr.h"
#include "drivers/filesystem_driver.h"
#include "drivers/device/memory/flash_common.h"
#include "Libraries/libcrc/include/checksum.h"
#include "drivers/software_update_driver.h"
#include "drivers/protocol/comms_link.h"
#include "FreeRTOS.h"
#include "task.h"
#include "tasks/telemetry.h"
#include "tasks/comms_handler.h"
#include "application/memory_manager.h"
#include "drivers/device/watchdog.h"

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// DEFINITIONS AND MACROS
//-------------------------------------------------------------------------------------------------------------------------------------------------------------
#define FW_TARGET_FILE_NAME     "fw_target.bin"   // Which image the last OTA flashed, for POST_VERIFY.
#define FW_LASTRX_FILE_NAME     "fw_lastrx.bin"   // Which slot the last completed upload went to (EXECUTE's target).
#define FW_RXACTIVE_FILE_NAME   "fw_rxactive.bin" // Exists while a slot of program flash is being overwritten.
#define FW_SUBMIT_TIMEOUT_MS    30000
#define FW_IDLE_WAIT_MS         500
#define FW_ARMED_WAIT_MS        100
#define FW_RX_CRC_MAX_FAILURES  3
#define FW_PROG_PAGE            256u
#define FW_PROG_SECTOR          4096u
#define FW_SLOT_NONE            0xFFu

static volatile uint8_t fwMgrState = FW_STATE_IDLE;
static TickType_t fwArmedDeadline = 0;
static uint8_t targetFw = FW_UPDATE_INDEX;  //Which image we upgrade to. Set by EXECUTE from the last upload.
static uint8_t lastRxSlot = FW_SLOT_NONE;   //Slot of the last completed upload.
static int32_t fw_user_timeout=0;
static uint8_t fw_update_attempts=0;
static volatile uint8_t fwResetRequested = 0;
static volatile uint8_t fwLastResult = FW_RESULT_NONE;

static Fw_metadata_t fwFiles[4]; //We keep up to 4 fw. Golden + backup, Upgrade + backup.

static char * fwFileNames[4]={
        "goldenFW.spi",
        "updateFW.spi",
        "goldenFW_bak.spi",
        "updateFW_bak.spi"
};

static const uint32_t progAddr[NUM_FIRMWARES] = {FIRMWARE_GOLDEN_ADDRESS, FIRMWARE_UPDATE_ADDRESS};
static const uint32_t slotMax[NUM_FIRMWARES]  = {FW_GOLDEN_MAX_SIZE, FW_UPDATE_MAX_SIZE};

fwVerificationData_t verifiedStatus;

// The image being received (or received last; GET_STATUS keeps reporting it until the next RX_FW/IDLE).
static struct {
    uint8_t  active;
    uint8_t  slot;
    uint8_t  block_size;
    uint8_t  crc_failures;
    uint32_t size;
    uint32_t crc;
    uint16_t nblocks;
    uint16_t received;
    uint32_t duplicates;
    uint32_t ignored;
    uint32_t write_errors;
} rx;
static uint8_t rxMap[FW_MAX_BLOCKS / 8u];

typedef struct {
    uint8_t  cmd;
    uint16_t len;
    uint8_t  args[FW_TC_ARGS_MAX];
} fwTc_t;

static QueueHandle_t fwTcQueue;

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// FUNCTION PROTOTYPES
//-------------------------------------------------------------------------------------------------------------------------------------------------------------
static int  checksumAllFw(void);
static void fwHandleTc(const fwTc_t *t);
static void fwSetResult(uint8_t result);
static int  commitFwMetaData(const Fw_metadata_t *data);
static void writeByteFile(const char *name, uint8_t value);
static uint8_t readByteFile(const char *name, uint8_t dflt);
static void fwRestoreSlot(uint8_t slot);

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// CHECKSUM AND COPY HELPERS
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

static int checksumAllFw(void){
    int result = 1;

    for(int i=0; i< NUM_FIRMWARES_TOTAL; i++){

        verifiedStatus.verified[i] = 0;

        uint32_t check = 0;
        checksum_file(&check,fwFileNames[i]);
        if(check == fwFiles[i].checksum && fwFiles[i].filesize>0 ){
            verifiedStatus.verified[i]=1;
        }
        printf("Firmware %d (%s) verify: %s  (%x, %x)\n",i,fwFileNames[i],(verifiedStatus.verified[i]?"PASS":"FAIL"),fwFiles[i].checksum,check);

        result &= verifiedStatus.verified[i];
    }
    return result;
}

void checksum_file(uint32_t * out, char * filename){

    //Based on the libcrc example/test program.
    uint32_t crc_32_val = 0xffffffffL;
    lfs_file_t file = {0};
    int result_fs = fs_file_open( &file, filename, LFS_O_RDONLY);
    if(result_fs < 0){
        printf("Could not open file to checksum: %d\n",result_fs);
        return;
    }

    fs_file_seek(&file, 0, SEEK_SET);

    uint8_t byte_buff[512];
    int bytes_to_process = 0;
    while( (bytes_to_process = fs_file_read(&file, byte_buff, 512)) >0 ) {
        for(int i =0; i < bytes_to_process; i++){
            crc_32_val = update_crc_32(     crc_32_val, byte_buff[i]);
        }
    }

    fs_file_close(&file);

    crc_32_val        ^= 0xffffffffL;

    *out = crc_32_val;
}

void checksum_file_area(uint32_t* out, char * filename, uint32_t start_byte, uint32_t len, int quiet){

    //Based on the libcrc example/test program.
    uint32_t crc_32_val = 0xffffffffL;
    lfs_file_t file = {0};
    int result_fs = fs_file_open( &file, filename, LFS_O_RDONLY);
    if(result_fs < 0){
        printf("Could not open file to checksum: %d\n",result_fs);
        return;
    }

    fs_file_seek(&file, start_byte, SEEK_SET);

    uint8_t byte_buff[256];

    TickType_t start = xTaskGetTickCount();

      int count = 0;
      int bytes_left = len;
      int bytes_to_process = bytes_left>256 ? 256:bytes_left;
      int actual = fs_file_read(&file, byte_buff, bytes_to_process);

      while( actual>0 && bytes_to_process > 0) {

          for(int i =0; i < actual; i++){
              crc_32_val = update_crc_32(     crc_32_val, byte_buff[i]);
              count ++;
          }
          bytes_left = bytes_left-bytes_to_process;
          bytes_to_process = bytes_left>256 ? 256:bytes_left;

          actual = fs_file_read(&file, byte_buff, bytes_to_process);

      }

    fs_file_close(&file);


    crc_32_val        ^= 0xffffffffL;

    *out = crc_32_val;

    TickType_t time = xTaskGetTickCount()-start;
    if(!quiet){
        printf("Checksum took %d ms\n",time);
        printf("crc32'd %d bytes\n",count);
    }
}

void checksum_program_flash_area(uint32_t *out,uint32_t address, uint32_t size){

    uint32_t crc_32_val = 0xffffffffL;
    uint8_t byte_buff[256];
    uint32_t addr_curr = address;
    uint32_t bytes_left = size;

    while(bytes_left > 0){
        uint32_t n = bytes_left > sizeof(byte_buff) ? sizeof(byte_buff) : bytes_left;
        if(flash_read(flash_devices[PROGRAM_FLASH], addr_curr, byte_buff, n) != FLASH_OK) break;
        for(uint32_t i = 0; i < n; i++){
            crc_32_val = update_crc_32(crc_32_val, byte_buff[i]);
        }
        addr_curr += n;
        bytes_left -= n;
    }

    *out = crc_32_val ^ 0xffffffffL;
}

static int erase_prog_flash(uint32_t address, uint32_t size){
    for(uint32_t off = 0; off < size; off += FW_PROG_SECTOR){
        if(flash_erase(flash_devices[PROGRAM_FLASH], address + off) != FLASH_OK) return -1;
    }
    return 0;
}

// Programs len octets at address, split at page boundaries (a W25Q page program wraps within its
// 256-octet page), then reads them back. Returns 0 if what's in flash matches.
static int write_prog_flash_verified(uint32_t address, const uint8_t *data, uint32_t len){
    uint32_t done = 0;
    while(done < len){
        uint32_t addr = address + done;
        uint32_t room = FW_PROG_PAGE - (addr % FW_PROG_PAGE);
        uint32_t n = (len - done) < room ? (len - done) : room;
        if(flash_write(flash_devices[PROGRAM_FLASH], addr, (uint8_t *)&data[done], n) != FLASH_OK) return -1;
        done += n;
    }

    uint8_t check[64];
    for(uint32_t off = 0; off < len; off += sizeof(check)){
        uint32_t n = (len - off) < sizeof(check) ? (len - off) : sizeof(check);
        if(flash_read(flash_devices[PROGRAM_FLASH], address + off, check, n) != FLASH_OK) return -1;
        if(memcmp(check, &data[off], n) != 0) return -1;
    }
    return 0;
}

int copy_to_prog_flash(char * filename, uint32_t address){

    uint32_t filesize = fs_file_size_from_path(filename);
    uint32_t chunksize = 256;
    uint8_t byte_buff[256] = {0};
    int addr_curr = address;

    if(filesize == 0){
        printf("%s: %s is empty or missing\n",__FUNCTION__,filename);
        return -1;
    }

    lfs_file_t file = {0};
    int result_fs = fs_file_open( &file, filename, LFS_O_RDONLY);
    if(result_fs < 0){
        printf("%s: Could not open fw file to read: %d\n",__FUNCTION__,result_fs);
        return -1;
    }

    //Erase the area first.
    erase_prog_flash(address, filesize);

    int bytes_to_process = 0;
    while( (bytes_to_process = fs_file_read(&file, byte_buff, chunksize)) >0 ) {
       flash_write(flash_devices[PROGRAM_FLASH],addr_curr,byte_buff,bytes_to_process);
       addr_curr += bytes_to_process;
    }

    fs_file_close(&file);
    return 0;

}

// Copies size octets of program flash at address into filename (created or truncated).
static int copy_prog_flash_to_file(uint32_t address, uint32_t size, const char *filename){

    lfs_file_t file = {0};
    if(fs_file_open(&file, (char *)filename, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC) < 0){
        return -1;
    }
    uint8_t buf[256];
    int ret = 0;
    for(uint32_t off = 0; off < size; off += sizeof(buf)){
        uint32_t n = (size - off) < sizeof(buf) ? (size - off) : sizeof(buf);
        if(flash_read(flash_devices[PROGRAM_FLASH], address + off, buf, n) != FLASH_OK ||
           fs_file_write(&file, buf, n) != (int)n){
            ret = -1;
            break;
        }
    }
    if(fs_file_close(&file) < 0) ret = -1;
    return ret;
}

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// TASK
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

// Boot: reload metadata, repair an interrupted upload, and post-verify if this boot follows an OTA.
static void fwStartup(void){

    initializeFwMgr();

    // Auto-trigger POST_VERIFY on boot if the last reboot was an OTA update, so post-verification
    // runs even if ground contact is lost after the reboot.
    uint8_t reboot_reason = REBOOT_UNKNOWN;
    getLastRebootReason(&reboot_reason);
    if (reboot_reason == REBOOT_OTA_UPDATE) {
        printf("Boot after OTA update detected - entering POST_VERIFY.\n");
        setLastRebootReason(REBOOT_UNKNOWN);
        fwMgrState = FW_STATE_POST_VERIFY;
    }
}

// Work that isn't triggered by a command: reset requests, post-verify, the arm timeout.
static void fwPeriodic(void){

    if(fwResetRequested){
        fwResetRequested = 0;
        if(fwMgrState == FW_STATE_RX_FW && rx.active) fwRestoreSlot(rx.slot);
        initializeFwMgr();
        if(fwTcQueue != NULL) xQueueReset(fwTcQueue);
        printf("FwMgr: reset.\n");
    }

    if(fwMgrState == FW_STATE_POST_VERIFY){
        uint16_t design_ver = 0;
        uint8_t target = readByteFile(FW_TARGET_FILE_NAME, FW_UPDATE_INDEX);
        if(target > 1) target = FW_UPDATE_INDEX;
        int res = authenticate_firmware(target,&design_ver);
        printf("FW post verify of image %d: %s (%d, design ver %d)\n",target,res == 0 ? "OK" : "FAILED",res,design_ver);
        fwMgrState = FW_STATE_IDLE;
        fwSetResult(res == 0 ? FW_RESULT_POSTVERIFY_OK : FW_RESULT_POSTVERIFY_FAIL);
    }

    //The arm timeout also covers waiting for EXECUTE_CONFIRM: the longer we stay armed,
    //the more chance the verified program-flash copy is stale.
    if((fwMgrState == FW_STATE_ARMED || fwMgrState == FW_STATE_UPDATE) &&
       (int32_t)(xTaskGetTickCount() - fwArmedDeadline) >= 0){
        for(int i=0; i<NUM_FIRMWARES_TOTAL;i++) verifiedStatus.verified[i]=0;
        fwMgrState = FW_STATE_IDLE;
        fwSetResult(FW_RESULT_ARM_TIMEOUT);
    }
}

void vFwUpdateMgr(void *pvParams) {

    (void)pvParams;
    static fwTc_t tc; //static to keep it off the task stack.

    fwTcQueue = xQueueCreate(FW_TC_QUEUE_LEN, sizeof(fwTc_t));
    if(fwTcQueue == NULL){
       printf("Cannot create fw command queue! Fw updates will not work...\n");
    }

    fwStartup();

    while(1){

        fwPeriodic();

        TickType_t wait = pdMS_TO_TICKS((fwMgrState == FW_STATE_ARMED || fwMgrState == FW_STATE_UPDATE) ? FW_ARMED_WAIT_MS : FW_IDLE_WAIT_MS);
        if(fwTcQueue != NULL && xQueueReceive(fwTcQueue, &tc, wait) == pdTRUE){
            fwHandleTc(&tc);
        }
        else if(fwTcQueue == NULL){
            vTaskDelay(wait);
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// RECEIVING
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

static int rxHave(uint16_t b){ return (rxMap[b >> 3] >> (b & 7u)) & 1u; }
static void rxMark(uint16_t b){ rxMap[b >> 3] |= (uint8_t)(1u << (b & 7u)); }

static int fwSlotFromName(const uint8_t *name, uint16_t len){
    while(len > 0 && name[len - 1] == 0) len--;     //allow a NUL-terminated name
    if(len == 0 || len > FW_NAME_MAX) return -1;
    for(int i = 0; i < NUM_FIRMWARES; i++){
        if(strlen(fwFileNames[i]) == len && memcmp(fwFileNames[i], name, len) == 0) return i;
    }
    return -1;
}

// Puts the slot's program flash back to the image in the filesystem (after a cancelled or failed
// upload overwrote it), and its SPI directory entry.
static void fwRestoreSlot(uint8_t slot){
    if(slot >= NUM_FIRMWARES) return;
    if(fwFiles[slot].filesize > 0 && copy_to_prog_flash(fwFileNames[slot], progAddr[slot]) == 0){
        update_spi_dir(slot, fwFiles[slot].designver);
        printf("FwMgr: restored %s to program flash.\n",fwFileNames[slot]);
    }
    else{
        printf("FwMgr: no image to restore for slot %d; PRE_VER will report it.\n",slot);
    }
    fs_remove(FW_RXACTIVE_FILE_NAME);
}

static void fwStartRx(const fwTc_t *t){

    if(t->len < 10){
        comms_send_reply(t->cmd, CDH_ST_BAD_ARG, NULL, 0);
        return;
    }
    uint32_t size  = clink_get_u32(&t->args[0]);
    uint32_t crc   = clink_get_u32(&t->args[4]);
    uint8_t  bs    = t->args[8];
    int      slot  = fwSlotFromName(&t->args[9], (uint16_t)(t->len - 9));

    if(fwMgrState != FW_STATE_IDLE && fwMgrState != FW_STATE_RX_FW){
        comms_send_reply(t->cmd, CDH_ST_REFUSED, NULL, 0);
        return;
    }
    if(slot < 0 || bs == 0 || size == 0 || size > slotMax[slot] ||
       (size + bs - 1u) / bs > FW_MAX_BLOCKS){
        printf("FwMgr: RX_FW rejected (slot %d, size %u, block size %u).\n",slot,(unsigned)size,(unsigned)bs);
        comms_send_reply(t->cmd, CDH_ST_BAD_ARG, NULL, 0);
        return;
    }

    //The same RX_FW again (the ground isn't sure it arrived, or a new pass): keep what we have.
    if(fwMgrState == FW_STATE_RX_FW && rx.active && rx.slot == slot && rx.size == size &&
       rx.crc == crc && rx.block_size == bs){
        comms_send_reply(t->cmd, CDH_ST_OK, NULL, 0);
        return;
    }

    //A different image while receiving: start over.
    if(fwMgrState == FW_STATE_RX_FW && rx.active && rx.slot != slot) fwRestoreSlot(rx.slot);

    memset(&rx, 0, sizeof(rx));
    memset(rxMap, 0, sizeof(rxMap));
    rx.slot = (uint8_t)slot;
    rx.size = size;
    rx.crc = crc;
    rx.block_size = bs;
    rx.nblocks = (uint16_t)((size + bs - 1u) / bs);
    fwMgrState = FW_STATE_RX_FW;
    fwLastResult = FW_RESULT_NONE;

    //From here on the slot's program flash is being overwritten: make sure the system controller
    //never takes it for a valid image, and that a reboot puts the old one back.
    writeByteFile(FW_RXACTIVE_FILE_NAME, (uint8_t)slot);
    update_spi_dir((uint8_t)slot, 0);
    verifiedStatus.verified[slot] = 0;

    printf("FwMgr: receiving %s: %u octets, %u blocks of %u, crc %08x. Erasing...\n",
           fwFileNames[slot],(unsigned)size,(unsigned)rx.nblocks,(unsigned)bs,(unsigned)crc);
    if(erase_prog_flash(progAddr[slot], size) < 0){
        printf("FwMgr: erase failed.\n");
        fwRestoreSlot((uint8_t)slot);
        fwMgrState = FW_STATE_IDLE;
        comms_send_reply(t->cmd, CDH_ST_FAILED, NULL, 0);
        fwSetResult(FW_RESULT_RX_FS_ERROR);
        return;
    }
    rx.active = 1;
    comms_send_reply(t->cmd, CDH_ST_OK, NULL, 0);
}

// All blocks are in program flash: check the CRC-32 and store the image in the filesystem.
static void fwFinishRx(void){

    uint32_t check = 0;
    uint8_t slot = rx.slot;
    checksum_program_flash_area(&check, progAddr[slot], rx.size);

    if(check != rx.crc){
        rx.crc_failures++;
        printf("FwMgr: image CRC %08x, expected %08x (failure %u).\n",(unsigned)check,(unsigned)rx.crc,(unsigned)rx.crc_failures);
        if(rx.crc_failures < FW_RX_CRC_MAX_FAILURES && erase_prog_flash(progAddr[slot], rx.size) == 0){
            //Ask for everything again: GET_STATUS now reports all blocks missing.
            memset(rxMap, 0, sizeof(rxMap));
            rx.received = 0;
            fwSetResult(FW_RESULT_RX_CRC_FAIL);
            return;
        }
        rx.active = 0;
        fwRestoreSlot(slot);
        fwMgrState = FW_STATE_IDLE;
        fwSetResult(FW_RESULT_RX_CRC_FAIL);
        return;
    }

    //Copy into <name>.tmp and rename over the real file: littlefs replaces it atomically, so the
    //slot never has no image. Metadata is committed after the rename; if power is lost in between,
    //the old .check doesn't match and PRE_VERIFY restores the backup, a consistent (old) image.
    char tempFileName[48];
    snprintf(tempFileName,sizeof(tempFileName),"%s.tmp",fwFileNames[slot]);
    uint8_t result = FW_RESULT_RX_OK;

    if(copy_prog_flash_to_file(progAddr[slot], rx.size, tempFileName) < 0){
        printf("FwMgr: could not write %s.\n",tempFileName);
        fs_remove(tempFileName);
        result = FW_RESULT_RX_FS_ERROR;
    }
    else{
        uint32_t fcheck = 0;
        checksum_file(&fcheck, tempFileName);
        if(fcheck != rx.crc || fs_rename(tempFileName, fwFileNames[slot]) < 0){
            printf("FwMgr: stored copy bad or rename failed.\n");
            fs_remove(tempFileName);
            result = FW_RESULT_RX_FS_ERROR;
        }
        else{
            Fw_metadata_t meta;
            meta.fileIndex = slot;
            meta.filesize = rx.size;
            meta.checksum = rx.crc;
            meta.designver = fwFiles[slot].designver;   //Set it with CDH_FW_SET_DESVER_CMD.
            if(commitFwMetaData(&meta) < 0) result = FW_RESULT_RX_FS_ERROR;
        }
    }

    if(result == FW_RESULT_RX_OK){
        lastRxSlot = slot;
        writeByteFile(FW_LASTRX_FILE_NAME, slot);
        fs_remove(FW_RXACTIVE_FILE_NAME);
        update_spi_dir(slot, fwFiles[slot].designver);
        printf("FwMgr: %s received and verified (%u octets).\n",fwFileNames[slot],(unsigned)rx.size);
    }
    else{
        rx.active = 0;
        fwRestoreSlot(slot);
    }
    fwMgrState = FW_STATE_IDLE;
    fwSetResult(result);
}

static void fwRxBlock(const fwTc_t *t){

    if(fwMgrState != FW_STATE_RX_FW || !rx.active || t->len < 3){
        rx.ignored++;
        return;
    }
    uint16_t b = clink_get_u16(&t->args[0]);
    uint16_t dlen = (uint16_t)(t->len - 2);
    if(b >= rx.nblocks){
        rx.ignored++;
        return;
    }
    uint32_t offset = (uint32_t)b * rx.block_size;
    uint32_t expect = (b == rx.nblocks - 1u) ? (rx.size - offset) : rx.block_size;
    if(dlen != expect){
        rx.ignored++;
        return;
    }
    if(rxHave(b)){
        rx.duplicates++;
        return;
    }
    if(write_prog_flash_verified(progAddr[rx.slot] + offset, &t->args[2], dlen) < 0){
        //Not marked: the ground will see it missing and send it again.
        rx.write_errors++;
        return;
    }
    rxMark(b);
    rx.received++;
    if(rx.received == rx.nblocks){
        fwFinishRx();
    }
}

static void fwSendStatusNow(void){

    static uint8_t buf[1 + 1 + 4 + 2 + 2 + FW_STATUS_MAX_RANGES * 4u];
    uint16_t n = 0;
    buf[n++] = CDH_FW_GET_STATUS_TC;
    buf[n++] = fwMgrState;
    clink_put_u32(&buf[n], rx.active ? rx.size : 0);        n += 4;
    clink_put_u16(&buf[n], rx.active ? rx.nblocks : 0);     n += 2;
    clink_put_u16(&buf[n], rx.active ? rx.received : 0);    n += 2;

    if(rx.active){
        uint32_t ranges = 0;
        uint16_t b = 0;
        while(b < rx.nblocks && ranges < FW_STATUS_MAX_RANGES){
            if(rxHave(b)){ b++; continue; }
            uint16_t first = b;
            while(b < rx.nblocks && !rxHave(b)) b++;
            clink_put_u16(&buf[n], first);                  n += 2;
            clink_put_u16(&buf[n], (uint16_t)(b - first));  n += 2;
            ranges++;
        }
    }
    comms_send_tm(CLINK_APID_CDH_TM, buf, n);
}

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// VERIFY / ARM / EXECUTE
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

// Checks every image and its backup, repairs from the other copy where possible, and syncs the
// program flash copies. Returns 0 if everything is verified.
static int fwPreVerify(void){

    int exit = 0;

    checksumAllFw();

#ifndef NO_FW_BACKUP
    //First we see if we can copy backup to replace original:
    for(int i=0; i<NUM_FIRMWARES; i++){
        if(verifiedStatus.verified[i] ==0 && verifiedStatus.verified[i+2]==1){
            fs_copy_file(fwFileNames[i+2], fwFileNames[i]);
            fwFiles[i].checksum = fwFiles[i+2].checksum;
            fwFiles[i].filesize = fs_file_size_from_path(fwFileNames[i+2]);
        }
    }
    //Now the opposite: if a backup is missing/bad, replace it with the original.
    for(int i=0; i<NUM_FIRMWARES; i++){
        if(verifiedStatus.verified[i+2] ==0 && verifiedStatus.verified[i]==1){
            fs_copy_file(fwFileNames[i], fwFileNames[i+2]);
            fwFiles[i+2].checksum = fwFiles[i].checksum;
            fwFiles[i+2].filesize = fs_file_size_from_path(fwFileNames[i]);
        }
    }
#endif

    checksumAllFw();

    for(int i=0; i< NUM_FIRMWARES_TOTAL;i++){
        if(verifiedStatus.verified[i] != 1){
            printf("Unrecoverable error: %s is missing or corrupt. Upload a new file...\n",fwFileNames[i]);
            exit = 1;
        }
    }

    //Sync the program flash copies.
    for(int i=0; i<NUM_FIRMWARES && !exit; i++){
        uint32_t check=0;
        checksum_program_flash_area(&check,progAddr[i], fwFiles[i].filesize);
        if(check != fwFiles[i].checksum){
            if(copy_to_prog_flash(fwFileNames[i],progAddr[i]) < 0){
                printf("Unrecoverable error: problem copying %s to program flash\n",fwFileNames[i]);
                exit = 1;
                break;
            }
            check = 0;
            checksum_program_flash_area(&check,progAddr[i], fwFiles[i].filesize);
            if(check != fwFiles[i].checksum){
                printf("Unrecoverable error: bad program flash copy of %s, even after copying\n",fwFileNames[i]);
                exit = 1;
            }
        }
    }

    if(exit){
        for(int i=0; i<NUM_FIRMWARES_TOTAL;i++) verifiedStatus.verified[i]=0;
        return -1;
    }

    update_spi_dir(0, fwFiles[0].designver);
    update_spi_dir(1, fwFiles[1].designver);
    return 0;
}

// EXECUTE_CONFIRM in UPDATE: final checks, reply, then IAP. Only returns if IAP failed or was refused.
static void fwExecuteConfirm(const fwTc_t *t){

    if(verifiedStatus.verified[targetFw] != 1){
        printf("Unverified FW in UPDATE state. Re-arm first.\n");
        fwMgrState = FW_STATE_IDLE;
        comms_send_reply(t->cmd, CDH_ST_FAILED, NULL, 0);
        fwSetResult(FW_RESULT_UPDATE_REJECTED);
        return;
    }

    uint32_t check = 0;
    checksum_program_flash_area(&check, progAddr[targetFw], fwFiles[targetFw].filesize);
    if(check != fwFiles[targetFw].checksum){
        printf("Unrecoverable error: bad checksum on program flash image %d.\n",targetFw);
        fwMgrState = FW_STATE_IDLE;
        comms_send_reply(t->cmd, CDH_ST_FAILED, NULL, 0);
        fwSetResult(FW_RESULT_UPDATE_REJECTED);
        return;
    }

    update_spi_dir(targetFw, fwFiles[targetFw].designver);
    writeByteFile(FW_TARGET_FILE_NAME, targetFw);

    //Record the reboot reason so we post-verify on the next boot.
    if(setLastRebootReason(REBOOT_OTA_UPDATE) != MEM_MGR_OK){
        if(fw_update_attempts < 1){
            printf("Could not set reboot reason, update aborted. EXECUTE+CONFIRM again to force (no auto post-verify).\n");
            fw_update_attempts++;
            fwMgrState = FW_STATE_IDLE;
            comms_send_reply(t->cmd, CDH_ST_FAILED, NULL, 0);
            fwSetResult(FW_RESULT_UPDATE_REJECTED);
            return;
        }
        printf("Reboot reason still not set, forcing update as requested.\n");
    }
    fw_update_attempts=0;

    fwMgrState = FW_STATE_CONFIRMED;
    comms_send_reply(t->cmd, CDH_ST_OK, NULL, 0);
    printf("FwMgr: starting IAP of image %d. CDH will reboot.\n",targetFw);
    //Get the reply out to COMMS before we go: COMMS keeps it for the next pass.
    comms_tm_flush(2000);

    fs_unmount();

    //Stop the external WD.
    start_stop_external_wd(0);
    vTaskDelay(pdMS_TO_TICKS(1000));//Since WD is seperate task, give some time to make sure it runs.

    int iap_res = initiate_firmware_update(targetFw);

    //We only get here if IAP failed. Put the system back the way it was.
    start_stop_external_wd(1);
    fs_mount();
    setLastRebootReason(REBOOT_UNKNOWN);
    printf("FW upgrade failed! (IAP result %d)\n",iap_res);
    fwMgrState = FW_STATE_IDLE;
    fwSetResult(FW_RESULT_UPDATE_FAIL);
}

static void fwHandleTc(const fwTc_t *t){

    switch(t->cmd){

        case CDH_FW_GET_STATUS_TC:
            fwSendStatusNow();
            break;

        case CDH_FW_BLOCK_TC:
            fwRxBlock(t);
            break;

        case CDH_FW_RX_FW_TC:
            fwStartRx(t);
            break;

        case CDH_FW_IDLE_TC:{
            if(fwMgrState == FW_STATE_RX_FW && rx.active){
                rx.active = 0;
                fwRestoreSlot(rx.slot);
                fwSetResult(FW_RESULT_RX_ABORTED);
            }
            if(fwMgrState == FW_STATE_ARMED || fwMgrState == FW_STATE_UPDATE){
                for(int i=0; i<NUM_FIRMWARES_TOTAL;i++) verifiedStatus.verified[i]=0;
            }
            fwMgrState = FW_STATE_IDLE;
            comms_send_reply(t->cmd, CDH_ST_OK, NULL, 0);
            break;
        }

        case CDH_FW_PRE_VER_TC:
        case CDH_FW_ARM_TC:{
            if(fwMgrState != FW_STATE_IDLE){
                comms_send_reply(t->cmd, CDH_ST_REFUSED, NULL, 0);
                break;
            }
            fwMgrState = FW_STATE_PRE_VERIFY;
            fwLastResult = FW_RESULT_NONE;
            int ok = (fwPreVerify() == 0);
            //CDH_FW_PRE_VER also checks the last upload against what RX_FW announced (ICD 9.1).
            if(ok && rx.active && rx.received == rx.nblocks &&
               (fwFiles[rx.slot].checksum != rx.crc || fwFiles[rx.slot].filesize != rx.size)){
                printf("FwMgr: stored image doesn't match the last RX_FW size/CRC.\n");
                ok = 0;
            }
            if(!ok){
                fwMgrState = FW_STATE_IDLE;
                comms_send_reply(t->cmd, CDH_ST_FAILED, NULL, 0);
                fwSetResult(FW_RESULT_PREVERIFY_FAIL);
            }
            else if(t->cmd == CDH_FW_ARM_TC){
                int32_t ms = (fw_user_timeout>0)?fw_user_timeout:FW_ARMED_TIMEOUT_MS;
                fwArmedDeadline = xTaskGetTickCount() + pdMS_TO_TICKS(ms);
                fwMgrState = FW_STATE_ARMED;
                comms_send_reply(t->cmd, CDH_ST_OK, NULL, 0);
                fwSetResult(FW_RESULT_ARMED);
            }
            else{
                fwMgrState = FW_STATE_IDLE;
                comms_send_reply(t->cmd, CDH_ST_OK, NULL, 0);
                fwSetResult(FW_RESULT_PREVERIFY_OK);
            }
            break;
        }

        case CDH_FW_EXECUTE_TC:{
            //Acts on the image received last (ICD 9.5).
            if(fwMgrState != FW_STATE_ARMED || lastRxSlot >= NUM_FIRMWARES){
                comms_send_reply(t->cmd, CDH_ST_REFUSED, NULL, 0);
                break;
            }
            targetFw = lastRxSlot;
            fwMgrState = FW_STATE_UPDATE;
            comms_send_reply(t->cmd, CDH_ST_OK, &targetFw, 1);
            break;
        }

        case CDH_FW_EXECUTE_CONFIRM_TC:{
            if(fwMgrState != FW_STATE_UPDATE){
                comms_send_reply(t->cmd, CDH_ST_REFUSED, NULL, 0);
                break;
            }
            fwExecuteConfirm(t);
            break;
        }

        case CDH_FW_POST_VER_TC:{
            if(fwMgrState != FW_STATE_IDLE){
                comms_send_reply(t->cmd, CDH_ST_REFUSED, NULL, 0);
                break;
            }
            uint16_t design_ver = 0;
            uint8_t target = readByteFile(FW_TARGET_FILE_NAME, FW_UPDATE_INDEX);
            if(target > 1) target = FW_UPDATE_INDEX;
            int res = authenticate_firmware(target,&design_ver);
            comms_send_reply(t->cmd, res == 0 ? CDH_ST_OK : CDH_ST_FAILED, NULL, 0);
            fwSetResult(res == 0 ? FW_RESULT_POSTVERIFY_OK : FW_RESULT_POSTVERIFY_FAIL);
            break;
        }

        default:
            comms_send_reply(t->cmd, CDH_ST_UNKNOWN_ID, NULL, 0);
            break;
    }
}

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// INTERFACE
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

int fw_mgr_is_fw_tc(uint8_t cmd_id){
    switch(cmd_id){
        case CDH_FW_GET_STATUS_TC:
        case CDH_FW_IDLE_TC:
        case CDH_FW_RX_FW_TC:
        case CDH_FW_PRE_VER_TC:
        case CDH_FW_ARM_TC:
        case CDH_FW_EXECUTE_TC:
        case CDH_FW_EXECUTE_CONFIRM_TC:
        case CDH_FW_POST_VER_TC:
        case CDH_FW_BLOCK_TC:
            return 1;
        default:
            return 0;
    }
}

void fw_mgr_submit_tc(uint8_t cmd_id, const uint8_t *args, uint16_t len){

    //Static: only the comms handler task calls this (and fw_mgr_send_status, from the same task).
    static fwTc_t item;

    if(len > FW_TC_ARGS_MAX){
        if(cmd_id != CDH_FW_BLOCK_TC) comms_send_reply(cmd_id, CDH_ST_BAD_ARG, NULL, 0);
        return;
    }
    if(fwTcQueue == NULL){
        if(cmd_id != CDH_FW_BLOCK_TC) comms_send_reply(cmd_id, CDH_ST_FAILED, NULL, 0);
        return;
    }
    item.cmd = cmd_id;
    item.len = len;
    if(len) memcpy(item.args, args, len);
    if(xQueueSendToBack(fwTcQueue, &item, pdMS_TO_TICKS(FW_SUBMIT_TIMEOUT_MS)) != pdTRUE){
        if(cmd_id != CDH_FW_BLOCK_TC) comms_send_reply(cmd_id, CDH_ST_FAILED, NULL, 0);
    }
}

void fw_mgr_send_status(void){
    fw_mgr_submit_tc(CDH_FW_GET_STATUS_TC, NULL, 0);
}

void listFwFiles(){

    for(int i=0; i< NUM_FIRMWARES_TOTAL; i++){
        printf("Slot %d: %s (size=%d b) (check=%0x) (design ver=%d)\n",fwFiles[i].fileIndex,fwFileNames[i],fwFiles[i].filesize,fwFiles[i].checksum,fwFiles[i].designver);
    }
    printf("Last upload: slot %d. Upload: %u/%u blocks, %u dup, %u ignored, %u write errors\n",
           lastRxSlot,(unsigned)rx.received,(unsigned)rx.nblocks,(unsigned)rx.duplicates,(unsigned)rx.ignored,(unsigned)rx.write_errors);
}

//Writes the slot's .check/.designver files and updates the in-memory table. The backup shares the
//same .check file on disk, so its in-memory checksum is updated too; PRE_VERIFY will then see the
//old backup as stale and refresh it from the new primary.
static int commitFwMetaData(const Fw_metadata_t *data){

    if(data->fileIndex > 1) return -1;

    uint8_t slot = data->fileIndex;
    int ret = 0;

    lfs_file_t checkFile = {0};
    char checksumFileName[64]={0};
    snprintf(checksumFileName,sizeof(checksumFileName),"%s.check",fwFileNames[slot]);
    int result_fs = fs_file_open(&checkFile,checksumFileName, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC);
    if(result_fs <0){
        printf("Could not open file to store checksum\n ");
        ret = -1;
    }
    else{
        if(fs_file_write(&checkFile, &data->checksum, sizeof(uint32_t)) != sizeof(uint32_t)) ret = -1;
        if(fs_file_close(&checkFile) < 0) ret = -1;
    }

    lfs_file_t designVerFile = {0};
    char designVerFileName[64]={0};
    snprintf(designVerFileName,sizeof(designVerFileName),"%s.designver",fwFileNames[slot]);
    result_fs = fs_file_open(&designVerFile,designVerFileName, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC);
    if(result_fs <0){
        printf("Could not open file to store design version\n ");
        ret = -1;
    }
    else{
        if(fs_file_write(&designVerFile, &data->designver, sizeof(uint8_t)) != sizeof(uint8_t)) ret = -1;
        if(fs_file_close(&designVerFile) < 0) ret = -1;
    }

    fwFiles[slot].checksum = data->checksum;
    fwFiles[slot].designver = data->designver;
    fwFiles[slot].filesize = fs_file_size_from_path(fwFileNames[slot]);
#ifndef NO_FW_BACKUP
    fwFiles[slot+2].checksum = data->checksum;
    fwFiles[slot+2].designver = data->designver;
#endif

    return ret;
}

int getFwManagerState(){

    return fwMgrState;
}

void setFwChecksum(uint8_t slot, uint32_t check){

    if(slot > 1) return;

    Fw_metadata_t metadata;
    memcpy(&metadata,&fwFiles[slot],sizeof(Fw_metadata_t));
    metadata.fileIndex = slot;
    metadata.checksum = check;

    commitFwMetaData(&metadata);
}
void setFwDesignVer(uint8_t slot, uint8_t ver){

    if(slot > 1) return;

    Fw_metadata_t metadata;
    memcpy(&metadata,&fwFiles[slot],sizeof(Fw_metadata_t));
    metadata.fileIndex = slot;
    metadata.designver = ver;

    commitFwMetaData(&metadata);
}

void forceFwManagerState(uint8_t state){

    // Ground-commanded recovery: bypasses the normal sequence, but never allows a direct jump into
    // UPDATE/CONFIRMED without going through PRE_VERIFY -> ARMED, nor into RX_FW without an RX_FW.
    if ((state == FW_STATE_UPDATE || state == FW_STATE_CONFIRMED) &&
        fwMgrState != FW_STATE_ARMED && fwMgrState != FW_STATE_UPDATE) {
        printf("forceFwManagerState: blocked jump to %d from state %d (must be ARMED first).\n", state, fwMgrState);
        return;
    }
    if (state == FW_STATE_RX_FW || state == FW_STATE_CONFIRMED || state > FW_STATE_POST_VERIFY) return;

    fwMgrState = state;
}

void fw_mgr_request_reset(void){
    fwResetRequested = 1;
}

void initializeFwMgr(){

    //Reset all our state variables:
    fwMgrState = FW_STATE_IDLE;
    fw_update_attempts=0;
    memset(&rx, 0, sizeof(rx));
    memset(rxMap, 0, sizeof(rxMap));

    //Load our file metadata. Backups (i>=2) share the primary's .check/.designver files.
    for(int i=0; i< NUM_FIRMWARES_TOTAL; i++){

        lfs_file_t metaFile = {0};
        char metaFileName[64]={0};

        uint32_t check =0;
        snprintf(metaFileName,sizeof(metaFileName),"%s.check",fwFileNames[i%2]);
        if(fs_file_open(&metaFile,metaFileName, LFS_O_RDONLY) >= 0){
            if (fs_file_read(&metaFile,&check,sizeof(uint32_t)) != sizeof(uint32_t)){
                printf("Checksum file %s incorrect size\n",metaFileName);
                check = 0; //0 should be impossibly rare as a valid checksum.
            }
            fs_file_close(&metaFile);
        }
        fwFiles[i].checksum = check;

        uint8_t ver = 0xFF;
        snprintf(metaFileName,sizeof(metaFileName),"%s.designver",fwFileNames[i%2]);
        if(fs_file_open(&metaFile,metaFileName, LFS_O_RDONLY) >= 0){
            if(fs_file_read(&metaFile, &ver, sizeof(uint8_t)) != sizeof(uint8_t)){
                printf("Invalid design version read from %s\n",metaFileName);
                ver = 0xFF;
            }
            fs_file_close(&metaFile);
        }
        fwFiles[i].designver = ver;

        fwFiles[i].filesize = fs_file_size_from_path(fwFileNames[i]);
        fwFiles[i].fileIndex = i;
    }

    lastRxSlot = readByteFile(FW_LASTRX_FILE_NAME, FW_SLOT_NONE);
    if(lastRxSlot >= NUM_FIRMWARES) lastRxSlot = FW_SLOT_NONE;

    //A reboot in the middle of an upload left that slot of program flash half written.
    uint8_t interrupted = readByteFile(FW_RXACTIVE_FILE_NAME, FW_SLOT_NONE);
    if(interrupted < NUM_FIRMWARES){
        printf("FwMgr: upload to slot %d was interrupted; restoring the old image.\n",interrupted);
        fwRestoreSlot(interrupted);
    }
}

void setFwTargetImage(uint8_t target){

    if(target == 0 || target == 1)
        targetFw = target;
}

static void fwSetResult(uint8_t result){
    fwLastResult = result;
    uint8_t ev[3] = {CDH_TM_FW_EVENT_ID, result, fwMgrState};
    comms_send_tm(CLINK_APID_CDH_TM, ev, sizeof(ev));
}

static void writeByteFile(const char *name, uint8_t value){
    lfs_file_t f = {0};
    if(fs_file_open(&f, (char *)name, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC) >= 0){
        fs_file_write(&f, &value, 1);
        fs_file_close(&f);
    }
}

static uint8_t readByteFile(const char *name, uint8_t dflt){
    uint8_t value = dflt;
    lfs_file_t f = {0};
    if(fs_file_open(&f, (char *)name, LFS_O_RDONLY) >= 0){
        if(fs_file_read(&f, &value, 1) != 1) value = dflt;
        fs_file_close(&f);
    }
    return value;
}

int fw_mgr_set_arm_timeout(int msec){

    if(msec>1000) fw_user_timeout = msec;

    return fw_user_timeout;
}
//-------------------------------------------------------------------------------------------------------------------------------------------------------------
