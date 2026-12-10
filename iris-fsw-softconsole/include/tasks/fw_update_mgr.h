#ifndef FW_UPDATE_MGR_H
#define FW_UPDATE_MGR_H
//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// File Description:
//  Firmware Update Manager.
//
//  Commands arrive as TCs on the CDH TC APID (0x011) through COMMS, and follow the firmware upload
//  proposal of the COMMS-CDH Link ICD Draft D (section 9.1, 9.3, 9.5). All multi-octet arguments
//  and reply fields are big-endian. Every TC data field is Command ID | execution time (6) | args;
//  the layouts below are the args.
//
//    CDH_FW_RX_FW      size u32 | CRC-32/ISO-HDLC u32 (as zlib) | block size u8 | file name (1..32 ASCII)
//                      The file name picks the slot: "goldenFW.spi" or "updateFW.spi".
//                      Reply [0x31][status]. Sent again with identical arguments while receiving,
//                      it resumes (nothing is erased).
//    CDH_FW_BLOCK      block number u16 | data (block size octets, fewer for the last block)
//                      No reply. Any order, duplicates ignored, may span passes.
//    CDH_FW_GET_STATUS reply [0x07] | state u8 | image size u32 | blocks u16 | blocks received u16 |
//                      up to 200 missing ranges (first block u16, count u16)
//    CDH_FW_IDLE, _PRE_VER, _ARM, _EXECUTE, _EXECUTE_CONFIRM, _POST_VER
//                      no args, reply [cmd][status]. PRE_VER/ARM/POST_VER reply when done.
//                      EXECUTE and EXECUTE_CONFIRM act on the image received last (implicit);
//                      EXECUTE's OK reply adds the target slot: [0x34][0x00][slot u8].
//
//  Status octets are CDH_ST_* in comms_handler.h. Results are also reported unsolicited as
//  [CDH_TM_FW_EVENT_ID][fwResult_t][state].
//
// History
// 2022-05 by Joseph Howarth
// - Created.
// 2026-12 by Brendan
// - Block-based upload over the COMMS link (ICD Draft D proposal 9.1).
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

#include <stdint.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "drivers/software_update_driver.h"

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// COMMAND IDS (CDH TC APID 0x011)
//
//  RX_FW (0x31), BLOCK (0x37) and GET_STATUS (0x07) are the IDs given in the link ICD. The space-ground
//  ICD (section 6.5) owns the others; it isn't available here, so they are assumed to follow RX_FW in
//  the order of the update states (ICD 9.5): IDLE 0x30 ... POST_VER 0x36. Check against the
//  space-ground ICD before flight. tools/ota_uart.py reads these values from this file.
//-------------------------------------------------------------------------------------------------------------------------------------------------------------
#define CDH_FW_GET_STATUS_TC        0x07u
#define CDH_FW_IDLE_TC              0x30u   // assumed
#define CDH_FW_RX_FW_TC             0x31u
#define CDH_FW_PRE_VER_TC           0x32u   // assumed
#define CDH_FW_ARM_TC               0x33u   // assumed
#define CDH_FW_EXECUTE_TC           0x34u   // assumed
#define CDH_FW_EXECUTE_CONFIRM_TC   0x35u   // assumed
#define CDH_FW_POST_VER_TC          0x36u   // assumed
#define CDH_FW_BLOCK_TC             0x37u

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// DEFINITIONS AND MACROS
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

//For testing only. Comment this out!
//With this we don't keep backup of the firmware, to reduce flash needed.
//#define NO_FW_BACKUP

#define NUM_FIRMWARES       2 //We keep a golden image and an update image.
#define FW_ARMED_TIMEOUT_MS  (2 * 60*1000) //2 minutes

// Largest image each slot can hold in program flash (see software_update_driver.h).
#define FW_GOLDEN_MAX_SIZE  (FIRMWARE_UPDATE_ADDRESS - FIRMWARE_GOLDEN_ADDRESS)
#define FW_UPDATE_MAX_SIZE  (0x200000 - FIRMWARE_UPDATE_ADDRESS)

#define FW_MAX_BLOCKS           8192u   // 1 KB bitmap; 1.1 MB at the proposed 144-octet blocks
#define FW_NAME_MAX             32u
#define FW_STATUS_MAX_RANGES    200u
#define FW_TC_ARGS_MAX          (2u + 255u)     // BLOCK: block number + largest block
#define FW_TC_QUEUE_LEN         4u

#ifdef NO_FW_BACKUP
#define NUM_FIRMWARES_TOTAL (NUM_FIRMWARES)  //Each firmware does NOT have backup
#else
#define NUM_FIRMWARES_TOTAL (NUM_FIRMWARES*2)  //Each firmware has a backup
#endif
//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// ENUMS AND ENUM TYPEDEFS
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

// Numbered as in ICD Draft D proposal 9.5 (also used by CDH_FORCE_FW_STATE_CMD).
typedef enum{
    FW_STATE_IDLE           = 0,
    FW_STATE_RX_FW          = 1,
    FW_STATE_PRE_VERIFY     = 2,
    FW_STATE_ARMED          = 3,
    FW_STATE_UPDATE         = 4,    // EXECUTE received, waiting for EXECUTE_CONFIRM
    FW_STATE_CONFIRMED      = 5,    // EXECUTE_CONFIRM received, IAP running
    FW_STATE_POST_VERIFY    = 6,
} fwMgrState_t;

// Result of the most recent firmware-manager operation, sent as [CDH_TM_FW_EVENT_ID][result][state].
typedef enum{
    FW_RESULT_NONE = 0,
    FW_RESULT_RX_OK,              // All blocks in, CRC-32 matched, image committed to its slot.
    FW_RESULT_RX_CRC_FAIL,        // All blocks in but CRC-32 differs. Slot re-erased; all blocks needed again.
    FW_RESULT_RX_FS_ERROR,        // Flash/filesystem error; upload aborted.
    FW_RESULT_RX_REJECTED,        // Reserved.
    FW_RESULT_PREVERIFY_OK,       // All images verified and synced to program flash (not armed).
    FW_RESULT_PREVERIFY_FAIL,     // An image is missing/corrupt and could not be recovered.
    FW_RESULT_ARMED,              // Pre-verify passed and the manager is armed.
    FW_RESULT_ARM_TIMEOUT,        // Armed state timed out before EXECUTE_CONFIRM.
    FW_RESULT_UPDATE_REJECTED,    // EXECUTE_CONFIRM refused (target unverified, program flash bad).
    FW_RESULT_UPDATE_FAIL,        // IAP did not reboot the device (auth/program failed).
    FW_RESULT_POSTVERIFY_OK,      // Running design matches the image we flashed.
    FW_RESULT_POSTVERIFY_FAIL,    // Running design does not match the image we flashed.
    FW_RESULT_RX_ABORTED,         // Upload cancelled by CDH_FW_IDLE; old image restored.
} fwResult_t;

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// STRUCTS AND STRUCT TYPEDEFS
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

typedef struct{
    uint8_t fileIndex; //Valid options are 0(GOLDEN image) or 1 (UPDATE image)
    uint32_t filesize;//Filesize in bytes. For use in receiving and as extra check.
    uint32_t checksum;//crc-32 full file checksum.
    uint8_t designver;//FPGA design version.

}Fw_metadata_t;

typedef struct {
    uint8_t verified[4];
}fwVerificationData_t;

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// FUNCTION PROTOTYPES
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

//------------------------------------------------------------------------------
// Description: This task manages the firmware update process. It processes the CDH_FW_* TCs in
// the order they arrive, so a GET_STATUS always reflects every BLOCK sent before it.
//------------------------------------------------------------------------------
void vFwUpdateMgr(void *pvParams);

// 1 if cmd_id is one of the CDH_FW_*_TC commands above.
int fw_mgr_is_fw_tc(uint8_t cmd_id);

// Hands a CDH_FW_*_TC to the manager task. Blocks while the manager is busy (verifying, erasing),
// which stops the link task from polling COMMS, so TCs wait in COMMS's queue instead of being lost.
void fw_mgr_submit_tc(uint8_t cmd_id, const uint8_t *args, uint16_t len);

// Queues a CDH_FW_GET_STATUS reply.
void fw_mgr_send_status(void);

void listFwFiles();
int getFwManagerState();
void forceFwManagerState(uint8_t state);

// Asks the manager task to abort any upload and reload its metadata from the filesystem.
void fw_mgr_request_reset(void);

//Computes the checksum of a file.
void checksum_file(uint32_t * out, char * filename);

//Computes the checksum of part of a file.
void checksum_file_area(uint32_t* out, char * filename, uint32_t start_byte, uint32_t len,int quiet);

//Will run the checksum algorithm on the program flash, starting at the specified address and using "size" bytes.
void checksum_program_flash_area(uint32_t *out,uint32_t address, uint32_t size);

//This will copy a file to the program flash at the specified address.
int  copy_to_prog_flash(char * filename, uint32_t address);

//This will update which image we will upgrade to. 0-> Golden, 1-> Update.
void setFwTargetImage(uint8_t target);

//Will reset the firmware update manager and try to recover any previous info.
void initializeFwMgr();

//In case we need to manually assign the checksum for the firmware.
//Slot  is 0(golden), 1(update).
void setFwChecksum(uint8_t slot, uint32_t check);

//Assigns the FPGA design version of a slot (not carried by CDH_FW_RX_FW).
//Slot  is 0(golden), 1(update).
void setFwDesignVer(uint8_t slot, uint8_t ver);

//Change the value of the arming timeout. returns the value. must be greater than 1000 (1 second)
int fw_mgr_set_arm_timeout(int msec);


#endif // FW_UPDATE_MGR_H
