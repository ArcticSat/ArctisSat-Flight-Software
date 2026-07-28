/*
 * memory_manager.c
 *
 * Manages persistent spacecraft state using the MR2xH40 MRAM chip instead of
 * the W25Q program flash.
 *
 * Why MRAM instead of program flash?
 * ────────────────────────────────────
 *  • ScStatus_t is written on every mode transition, deployment event, and
 *    reboot.  Program flash has ~100K erase cycles per sector; MRAM has
 *    unlimited write endurance.
 *  • Flash requires a sector erase (4 KB minimum) before every write.
 *    MRAM is byte-addressable — no erase step, no wear.
 *  • Program flash is shared with the firmware update manager.  Storing
 *    mutable state there risks corrupting the firmware image on a bad write.
 *
 * MRAM address layout is defined in mram_layout.h.
 *
 * History
 * 2022-12-02 by jpmckoy – Created.
 * 2026-07-28 by Brendan – Migrated from PROGRAM_FLASH to MRAM_INSTANCE_0;
 *                          added magic-word first-boot detection; added boot
 *                          count; removed flash_erase/flash_write calls.
 */

//------------------------------------------------------------------------------
// INCLUDES
//------------------------------------------------------------------------------
#include "application/memory_manager.h"
#include "drivers/device/memory/mram_layout.h"
#include "drivers/filesystem_driver.h"
#include "application/sc_deployment.h"
#include <string.h>
#include <stdint.h>

//------------------------------------------------------------------------------
// DEFINITIONS AND MACROS
//------------------------------------------------------------------------------
#define MM_FILENAME_MAX 50
#define NUM_FILES 2

//------------------------------------------------------------------------------
// ENUMS AND TYPEDEFS
//------------------------------------------------------------------------------
typedef enum
{
    SC_STATUS_FILE_IDX,
    CDH_TM_LOG_FILE_IDX
} eFilenameIndex;

//------------------------------------------------------------------------------
// FILE-SCOPE VARIABLES
//------------------------------------------------------------------------------
static bool verbosity = true;

/* In-RAM shadow of the MRAM ScStatus region.  Kept in sync with MRAM on every
 * commit.  Reads are served from this shadow to avoid unnecessary SPI traffic. */
static ScStatus_t scStatus = {0};
static int sc_status_read_result = MEM_MGR_NOT_INIT;

//------------------------------------------------------------------------------
// PRIVATE HELPERS
//------------------------------------------------------------------------------

/**
 * @brief Compute a simple 16-bit XOR checksum over a byte buffer.
 *
 * Used to detect first-boot (erased MRAM = 0xFF bytes) vs. valid data.
 * Not a cryptographic checksum — just a sanity check.
 */
static uint16_t compute_checksum(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i];
        crc  = (uint16_t)((crc << 1) | (crc >> 15)); /* rotate left 1 */
    }
    return crc;
}

/**
 * @brief Read ScStatus from MRAM into the in-RAM shadow.
 *
 * Validates the magic word and checksum.  On first boot (erased MRAM) the
 * magic will not match and the status is initialised to safe defaults.
 *
 * @return MEM_MGR_OK on success, MEM_MGR_READ_ERR on first boot / corruption.
 */
static int readScStatus(ScStatus_t *sc)
{
    /* Check magic word */
    uint32_t magic = mram_read_u32(MRAM_MAGIC_ADDR);
    if (magic != MRAM_MAGIC_VALUE) {
        /* First boot or MRAM was erased — initialise to safe defaults */
        sc->deployment_state   = 0;
        sc->detumble_state     = 0;
        sc->last_reboot_reason = REBOOT_UNKNOWN;
        return MEM_MGR_READ_ERR; /* caller will commit defaults */
    }

    /* Read the stored status */
    mram_read(MRAM_SC_STATUS_ADDR, (uint8_t *)sc, MRAM_SC_STATUS_LEN);

    /* Validate checksum */
    uint16_t stored_crc  = 0;
    mram_read(MRAM_CRC_ADDR, (uint8_t *)&stored_crc, sizeof(stored_crc));
    uint16_t computed_crc = compute_checksum((const uint8_t *)sc, MRAM_SC_STATUS_LEN);

    if (stored_crc != computed_crc) {
        /* Data corruption — reset to safe defaults */
        sc->deployment_state   = 0;
        sc->detumble_state     = 0;
        sc->last_reboot_reason = REBOOT_UNKNOWN;
        return MEM_MGR_READ_ERR;
    }

    return MEM_MGR_OK;
}

//------------------------------------------------------------------------------
// PUBLIC API
//------------------------------------------------------------------------------

void init_memory_manager(void)
{
    sc_status_read_result = readScStatus(&scStatus);

    if (sc_status_read_result != MEM_MGR_OK) {
        /* First boot or corruption — write safe defaults to MRAM */
        CommitSpacecraftStatus();
        sc_status_read_result = MEM_MGR_OK;
    }

    /* Increment and persist the boot count */
    uint32_t boot_count = mram_read_u32(MRAM_BOOT_COUNT_ADDR);
    if (boot_count == 0xFFFFFFFFu) {
        boot_count = 0; /* first boot after erase */
    }
    boot_count++;
    mram_write_u32(MRAM_BOOT_COUNT_ADDR, boot_count);
}

void set_telemetry_verbose(bool verbose)
{
    verbosity = verbose;
}

void log_telemetry(telemetryPacket_t *pkt)
{
    /* TODO: route to appropriate telemetry file via telemetryQueue */
}

void get_telemetry(TelemetryChannel_t channel_id)
{
    /* TODO: request telemetry from the appropriate subsystem */
}

void log_event(telemetryPacket_t *pkt)
{
    /* TODO: write event record to MRAM error log ring buffer */
}

//------------------------------------------------------------------------------
// SPACECRAFT STATUS
//------------------------------------------------------------------------------

int InitSpacecraftStatus(void)
{
    sc_status_read_result = readScStatus(&scStatus);
    return sc_status_read_result;
}

int getScStatus(ScStatus_t *sc_status)
{
    memcpy(sc_status, &scStatus, sizeof(ScStatus_t));
    return sc_status_read_result;
}

int CommitSpacecraftStatus(void)
{
    /* Write magic word */
    mram_write_u32(MRAM_MAGIC_ADDR, MRAM_MAGIC_VALUE);

    /* Write status struct */
    mram_write(MRAM_SC_STATUS_ADDR, (uint8_t *)&scStatus, MRAM_SC_STATUS_LEN);

    /* Write checksum */
    uint16_t crc = compute_checksum((const uint8_t *)&scStatus, MRAM_SC_STATUS_LEN);
    mram_write(MRAM_CRC_ADDR, (uint8_t *)&crc, sizeof(crc));

    /* Read back and verify */
    ScStatus_t readback = {0};
    mram_read(MRAM_SC_STATUS_ADDR, (uint8_t *)&readback, MRAM_SC_STATUS_LEN);

    if (memcmp(&scStatus, &readback, sizeof(ScStatus_t)) != 0) {
        sc_status_read_result = MEM_MGR_WRITE_ERR;
        return MEM_MGR_WRITE_ERR;
    }

    sc_status_read_result = MEM_MGR_OK;
    return MEM_MGR_OK;
}

//------------------------------------------------------------------------------
// DEPLOYMENT STATUS
//------------------------------------------------------------------------------

int getDeploymentStartupState(uint8_t *state)
{
    if (sc_status_read_result != MEM_MGR_OK) {
        *state = DPL_STATE_DEPLOYED; /* safe default */
    } else {
        *state = scStatus.deployment_state;
    }
    return sc_status_read_result;
}

int setDeploymentStartupState(uint8_t state)
{
    scStatus.deployment_state = state;
    return CommitSpacecraftStatus();
}

//------------------------------------------------------------------------------
// DETUMBLING STATUS
//------------------------------------------------------------------------------

int getDetumblingStartupState(uint8_t *state)
{
    if (sc_status_read_result != MEM_MGR_OK) {
        *state = DETUMBLING_COMPLETE; /* safe default */
    } else {
        *state = scStatus.detumble_state;
    }
    return sc_status_read_result;
}

int setDetumblingStartupState(uint8_t state)
{
    scStatus.detumble_state = state;
    return CommitSpacecraftStatus();
}

//------------------------------------------------------------------------------
// REBOOT REASON
//------------------------------------------------------------------------------

int getLastRebootReason(uint8_t *reason)
{
    if (sc_status_read_result != MEM_MGR_OK) {
        *reason = REBOOT_UNKNOWN;
    } else {
        *reason = scStatus.last_reboot_reason;
    }
    return sc_status_read_result;
}

int setLastRebootReason(uint8_t reason)
{
    scStatus.last_reboot_reason = reason;
    return CommitSpacecraftStatus();
}
